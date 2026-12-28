#pragma once

// Keyframe helpers for the texture-mesh joint pose optimisation.
//
// The joint optimiser is run on keyframe views only (matches between
// keyframes are remapped to the keyframe index space so that only keyframe
// frames are passed in).  After it converges the keyframe depth / face normals
// are regenerated from the mesh with the final poses; every non-keyframe view
// is then aligned to its reference keyframe with a threaded PnP
// (Gauss-Newton with a Huber loss) on the keyframe's 3D keypoint points.

#include "MeshKeypointDepth.h"
#include "common/BaseTriMesh.h"
#include "common/projector.h"
#include "ImageCommon/dataTex.h"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <atomic>
#include <climits>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace FASTSFM_LYJ
{
namespace TextureMeshKeyframes
{
    // Optional env override for tuning (FASTSFM_TEXTURE_MESH_KEYFRAME_OVERLAP).
    inline double configuredOverlap(double configured)
    {
        const char* env = std::getenv("FASTSFM_TEXTURE_MESH_KEYFRAME_OVERLAP");
        if (env != nullptr)
        {
            const double value = std::atof(env);
            if (value > 0.0 && value <= 1.0)
                return value;
        }
        return configured;
    }

    inline int popcount64(std::uint64_t v)
    {
        int c = 0;
        while (v)
        {
            v &= v - 1;
            ++c;
        }
        return c;
    }

    struct Selection
    {
        bool filtered = false;
        std::vector<SLAM_LYJ_Tex::FrameDataTex*> key_frames;
        std::vector<std::unique_ptr<SLAM_LYJ_Tex::MatchDataTex>> remapped_matches;
        std::vector<SLAM_LYJ_Tex::MatchDataTex*> key_matches;
    };

    // Keyframe selection by visible-face projection overlap.
    //
    // Every view's visibleFaceIds is filled from the GPU projector
    // (Projector::projectVisibleFaces: this renders the mesh and reads back
    // only the visible-face flags, no depth / faceId image copy).  Captures
    // (a MultiFrameDataTex stereo pair shares one frameId; for single-camera
    // frames every view is its own capture) are compared by the overlap of
    // their visible face sets: |A & B| / min(|A|, |B|), computed on bitsets.
    // A capture becomes a keyframe when its overlap with the last keyframe
    // drops below 'overlap_threshold'.  Every non-keyframe capture gets up to
    // 'max_refs' reference keyframes: the keyframes with the highest overlap.
    // The keyframe-only frame / match arrays are returned for the joint
    // optimiser (matches are remapped to the keyframe index space).
    struct KeyframeSelectorOptions
    {
        double overlap_threshold = 0.88;
        int max_refs = 3;
    };

    // Keyframe selector: runs the GPU visible-face pass, computes the
    // projection-overlap and marks every FrameDataTex:
    //   isKeyframe     -- sparse keyframe chosen by overlap with the last one
    //   refKeyframeIds -- up to max_refs reference keyframes of a non-keyframe
    class KeyframeSelector
    {
    public:
        explicit KeyframeSelector(KeyframeSelectorOptions options) : options_(options) {}

        void selectFrames(std::vector<SLAM_LYJ_Tex::FrameDataTex*>& frames,
                          COMMON_LYJ::Projector& projector) const;

    private:
        KeyframeSelectorOptions options_;
    };

    inline void KeyframeSelector::selectFrames(std::vector<SLAM_LYJ_Tex::FrameDataTex*>& frames,
                                               COMMON_LYJ::Projector& projector) const
    {
        const double overlap_threshold = options_.overlap_threshold;
        const int max_refs = options_.max_refs;
        const auto kf_t0 = std::chrono::steady_clock::now();
        const int n = static_cast<int>(frames.size());
        for (int i = 0; i < n; ++i)
        {
            if (frames[static_cast<size_t>(i)] == nullptr)
                continue;
            frames[static_cast<size_t>(i)]->isKeyframe = false;
            frames[static_cast<size_t>(i)]->refKeyframeIds.clear();
            frames[static_cast<size_t>(i)]->visibleFaceIds.clear();
        }
        if (n == 0)
            return;

        // ---- visible faces from the GPU projector (flags only) ----
        size_t face_count = 0;
        for (int i = 0; i < n; ++i)
        {
            SLAM_LYJ_Tex::FrameDataTex* frame = frames[static_cast<size_t>(i)];
            if (frame == nullptr)
                continue;
            COMMON_LYJ::ProBuffer* buffer = projector.projectVisibleFaces(frame->getTcw(), 0);
            if (buffer == nullptr)
                continue;
            const std::vector<char>& flags = buffer->allVisibleFIds;
            face_count = std::max(face_count, flags.size());
            std::vector<int> ids;
            for (size_t f = 0; f < flags.size(); ++f)
            {
                if (flags[f] != 0)
                    ids.push_back(static_cast<int>(f));
            }
            frame->visibleFaceIds = std::move(ids);
        }

        const auto kf_t1 = std::chrono::steady_clock::now();
        // ---- capture grouping: capture index (frameId) -> view indices ----
        std::vector<std::vector<int>> captures;
        std::map<unsigned int, int> capture_map;
        std::vector<int> capture_of_view(static_cast<size_t>(n), 0);
        for (int i = 0; i < n; ++i)
        {
            if (frames[static_cast<size_t>(i)] == nullptr)
                continue;
            auto* multi = dynamic_cast<SLAM_LYJ_Tex::MultiFrameDataTex*>(frames[static_cast<size_t>(i)]);
            const unsigned int cap = (multi != nullptr && multi->cameraRig != nullptr)
                ? multi->frameId : static_cast<unsigned int>(i);
            const auto it = capture_map.find(cap);
            if (it == capture_map.end())
            {
                capture_map[cap] = static_cast<int>(captures.size());
                captures.push_back(std::vector<int>(1, i));
            }
            else
            {
                captures[static_cast<size_t>(it->second)].push_back(i);
            }
            capture_of_view[static_cast<size_t>(i)] = static_cast<int>(captures.size()) - 1;
        }

        // ---- bitsets of the visible faces per capture ----
        const size_t words = (face_count + 63) / 64;
        std::vector<std::vector<std::uint64_t>> bits(captures.size(), std::vector<std::uint64_t>(words, 0));
        std::vector<size_t> counts(captures.size(), 0);
        for (size_t c = 0; c < captures.size(); ++c)
        {
            std::vector<std::uint64_t>& b = bits[c];
            for (int vi : captures[c])
            {
                for (int fid : frames[static_cast<size_t>(vi)]->visibleFaceIds)
                {
                    b[static_cast<size_t>(fid) >> 6] |= (std::uint64_t(1) << (fid & 63));
                }
            }
            size_t count = 0;
            for (std::uint64_t w : b)
                count += static_cast<size_t>(popcount64(w));
            counts[c] = count;
        }
        // visibleFaceIds no longer needed: release the memory.
        for (int i = 0; i < n; ++i)
        {
            if (frames[static_cast<size_t>(i)] != nullptr)
            {
                frames[static_cast<size_t>(i)]->visibleFaceIds.clear();
                frames[static_cast<size_t>(i)]->visibleFaceIds.shrink_to_fit();
            }
        }
        auto overlap = [&](size_t a, size_t b) -> double
        {
            if (counts[a] == 0 || counts[b] == 0)
                return 0.0;
            size_t inter = 0;
            for (size_t w = 0; w < words; ++w)
                inter += static_cast<size_t>(popcount64(bits[a][w] & bits[b][w]));
            return static_cast<double>(inter) / static_cast<double>(std::min(counts[a], counts[b]));
        };

        const auto kf_t2 = std::chrono::steady_clock::now();
        // ---- keyframes: sequential greedy on overlap with the last keyframe ----
        std::vector<int> keyframe_captures;
        keyframe_captures.push_back(0);
        for (size_t c = 1; c < captures.size(); ++c)
        {
            const double ov = overlap(c, static_cast<size_t>(keyframe_captures.back()));
            if (ov < overlap_threshold)
            {
                keyframe_captures.push_back(static_cast<int>(c));
                std::cout << "[texture-mesh-keyframes] keyframe capture " << c
                          << " overlap_to_last_kf=" << ov << "\n";
            }
        }
        for (int c : keyframe_captures)
            for (int vi : captures[static_cast<size_t>(c)])
                frames[static_cast<size_t>(vi)]->isKeyframe = true;

        const auto kf_t3 = std::chrono::steady_clock::now();
        // ---- reference keyframe groups: top max_refs keyframes by overlap ----
        for (size_t c = 0; c < captures.size(); ++c)
        {
            bool is_keyframe_capture = false;
            for (int kc : keyframe_captures)
                if (kc == static_cast<int>(c))
                    is_keyframe_capture = true;
            if (is_keyframe_capture)
                continue;
            // Reference candidates: the keyframes closest to this capture in
            // sequence order (overlap decays smoothly, the top-3 overlapping
            // keyframes are among these neighbours).  This avoids an O(n*K)
            // bitset scan that was very slow for 1000-view datasets.
            std::vector<std::pair<double, int>> ovs;
            const size_t centre = static_cast<size_t>(
                std::lower_bound(keyframe_captures.begin(), keyframe_captures.end(),
                                 static_cast<int>(c)) - keyframe_captures.begin());
            const size_t lo = centre >= 3 ? centre - 3 : 0;
            const size_t hi = std::min(keyframe_captures.size(), centre + 3);
            ovs.reserve(hi - lo);
            for (size_t k = lo; k < hi; ++k)
                ovs.emplace_back(overlap(c, static_cast<size_t>(keyframe_captures[k])), keyframe_captures[k]);
            std::stable_sort(ovs.begin(), ovs.end(),
                [](const auto& a, const auto& b) { return a.first > b.first; });
            const int take = std::min(max_refs, static_cast<int>(ovs.size()));
            for (int vi : captures[c])
            {
                SLAM_LYJ_Tex::FrameDataTex* view = frames[static_cast<size_t>(vi)];
                auto* multi_view = dynamic_cast<SLAM_LYJ_Tex::MultiFrameDataTex*>(view);
                const unsigned int sub = multi_view != nullptr ? multi_view->subTexId : 0;
                for (int t = 0; t < take; ++t)
                {
                    const int kc = ovs[static_cast<size_t>(t)].second;
                    for (int kv : captures[static_cast<size_t>(kc)])
                    {
                        auto* multi_kv = dynamic_cast<SLAM_LYJ_Tex::MultiFrameDataTex*>(frames[static_cast<size_t>(kv)]);
                        const unsigned int sub_kv = multi_kv != nullptr ? multi_kv->subTexId : 0;
                        if (sub == sub_kv)
                        {
                            view->refKeyframeIds.push_back(kv);
                            break;
                        }
                    }
                }
            }
        }
        {
            const auto kf_t4 = std::chrono::steady_clock::now();
            auto ms = [](const auto& a, const auto& b) {
                return std::chrono::duration<double, std::milli>(b - a).count();
            };
            std::cout << "[texture-mesh-keyframes] select timing: visible=" << ms(kf_t0, kf_t1)
                      << " bitsets=" << ms(kf_t1, kf_t2) << " keyframes=" << ms(kf_t2, kf_t3)
                      << " refs=" << ms(kf_t3, kf_t4) << " ms\n";
        }
        std::cout << "[texture-mesh-keyframes] overlap selection: captures=" << captures.size()
                  << " keyframes=" << keyframe_captures.size()
                  << " (overlap threshold " << overlap_threshold << ", max refs " << max_refs << ")\n";
    }

    // Builds the keyframe-only frame / match arrays for the joint optimiser
    // from the flags set by KeyframeSelector::selectFrames (matches remapped to
    // the keyframe index space).
    inline Selection buildSelectionFromKeyframes(std::vector<SLAM_LYJ_Tex::FrameDataTex*>& frames,
                                                 std::vector<SLAM_LYJ_Tex::MatchDataTex*>& matches)
    {
        Selection sel;
        const int n = static_cast<int>(frames.size());
        std::vector<int> old_to_new(static_cast<size_t>(n), -1);
        for (int i = 0; i < n; ++i)
        {
            SLAM_LYJ_Tex::FrameDataTex* frame = frames[static_cast<size_t>(i)];
            if (frame != nullptr && frame->isKeyframe)
            {
                old_to_new[static_cast<size_t>(i)] = static_cast<int>(sel.key_frames.size());
                sel.key_frames.push_back(frame);
            }
        }
        sel.remapped_matches.reserve(matches.size());
        for (SLAM_LYJ_Tex::MatchDataTex* match : matches)
        {
            if (match == nullptr)
                continue;
            unsigned int id1 = 0;
            unsigned int id2 = 0;
            SLAM_LYJ_Abstract::MatchDataTexAbr::uint64toTwoUint32(match->id, id1, id2);
            if (id1 >= static_cast<unsigned int>(n) || id2 >= static_cast<unsigned int>(n))
                continue;
            if (old_to_new[static_cast<size_t>(id1)] < 0 || old_to_new[static_cast<size_t>(id2)] < 0)
                continue;
            auto copy = std::make_unique<SLAM_LYJ_Tex::MatchDataTex>(*match);
            std::uint64_t new_id = 0;
            SLAM_LYJ_Abstract::MatchDataTexAbr::twoUint32toUint64(
                static_cast<unsigned int>(old_to_new[static_cast<size_t>(id1)]),
                static_cast<unsigned int>(old_to_new[static_cast<size_t>(id2)]), new_id);
            copy->id = new_id;
            sel.key_matches.push_back(copy.get());
            sel.remapped_matches.push_back(std::move(copy));
        }
        sel.filtered = true;
        return sel;
    }


    // Filter a pair matrix down to keyframe-related pairs: keyframe-keyframe
    // pairs and non-keyframe -> reference-keyframe-group pairs.  Reference
    // pairs not present in the input matrix are added.  Returns the number of
    // pairs in the filtered matrix.
    inline size_t filterPairsForKeyframes(std::vector<SLAM_LYJ_Tex::FrameDataTex*>& frames,
                                          std::vector<std::vector<bool>>& pair_data)
    {
        const size_t view_count = frames.size();
        pair_data.resize(view_count);
        for (auto& row : pair_data)
            row.resize(view_count, false);
        size_t original_pairs = 0;
        for (size_t a = 0; a < view_count; ++a)
            for (size_t b = a + 1; b < view_count; ++b)
                if (pair_data[a][b]) ++original_pairs;
        std::vector<std::vector<bool>> filtered(view_count, std::vector<bool>(view_count, false));
        size_t kept = 0;
        for (size_t a = 0; a < view_count; ++a)
        for (size_t b = a + 1; b < view_count; ++b)
        {
            if (!pair_data[a][b]) continue;
            const SLAM_LYJ_Tex::FrameDataTex* fa = frames[a];
            const SLAM_LYJ_Tex::FrameDataTex* fb = frames[b];
            bool keep = fa->isKeyframe && fb->isKeyframe;
            if (!keep && fa->isKeyframe && !fb->isKeyframe)
                keep = std::find(fb->refKeyframeIds.begin(), fb->refKeyframeIds.end(), static_cast<int>(a)) !=
                       fb->refKeyframeIds.end();
            if (!keep && !fa->isKeyframe && fb->isKeyframe)
                keep = std::find(fa->refKeyframeIds.begin(), fa->refKeyframeIds.end(), static_cast<int>(b)) !=
                       fa->refKeyframeIds.end();
            if (keep) { filtered[a][b] = true; ++kept; }
        }
        size_t ref_added = 0;
        for (size_t v = 0; v < view_count; ++v)
        {
            if (frames[v]->isKeyframe) continue;
            for (int ref : frames[v]->refKeyframeIds)
            {
                if (ref < 0 || ref >= static_cast<int>(view_count)) continue;
                const size_t a = std::min(v, static_cast<size_t>(ref));
                const size_t b = std::max(v, static_cast<size_t>(ref));
                if (!filtered[a][b]) { filtered[a][b] = true; ++ref_added; }
            }
        }
        pair_data.swap(filtered);
        std::cout << "[texture-mesh-keyframes] pairs: temporal=" << original_pairs
                  << " kept=" << kept << " (+ reference-group pairs=" << ref_added << ")\n";
        return kept + ref_added;
    }

    // Convenience wrapper: select frames and return the keyframe-only arrays.
    inline Selection selectByOverlap(std::vector<SLAM_LYJ_Tex::FrameDataTex*>& frames,
                                     std::vector<SLAM_LYJ_Tex::MatchDataTex*>& matches,
                                     COMMON_LYJ::Projector& projector,
                                     double overlap_threshold,
                                     int max_refs)
    {
        KeyframeSelectorOptions options;
        options.overlap_threshold = overlap_threshold;
        options.max_refs = max_refs;
        KeyframeSelector selector(options);
        selector.selectFrames(frames, projector);
        return buildSelectionFromKeyframes(frames, matches);
    }
    // After the keyframe optimiser converged, the keyframe keypoint depths /
    // fIds are re-generated with the GPU projector (ExtractorTex::
    // generate3DInfoSparse, same path as the optimisation iterations); this
    // computes the world-space face normal per keypoint from the new fIds.
    inline void refreshKeyframeNormals(std::vector<SLAM_LYJ_Tex::FrameDataTex*>& frames,
                                       const COMMON_LYJ::BaseTriMesh& mesh)
    {
        const std::vector<Eigen::Vector3f>& face_normals = mesh.getFNormals();
        int count = 0;
        for (SLAM_LYJ_Tex::FrameDataTex* frame : frames)
        {
            if (frame == nullptr || !frame->isKeyframe)
                continue;
            frame->keypointNormals.assign(frame->orbKeypoints.size(), Eigen::Vector3f::Zero());
            for (size_t k = 0; k < frame->orbKeypoints.size(); ++k)
            {
                const int fid = k < frame->fIds.size() ? frame->fIds[k] : -1;
                if (fid >= 0 && static_cast<size_t>(fid) < face_normals.size())
                    frame->keypointNormals[k] = face_normals[static_cast<size_t>(fid)];
            }
            ++count;
        }
        std::cout << "[texture-mesh-keyframes] normals refreshed for " << count << " keyframe views\n";
    }

    struct PnpStats
    {
        int groups = 0;
        int solved = 0;
        int failed = 0;
        size_t correspondences = 0;
        double mean_reprojection_error = 0.0;
    };

    inline Eigen::Matrix3d expSo3(const Eigen::Vector3d& w)
    {
        const double theta = w.norm();
        Eigen::Matrix3d K;
        K << 0.0, -w.z(), w.y(),
             w.z(), 0.0, -w.x(),
             -w.y(), w.x(), 0.0;
        if (theta < 1e-12)
            return Eigen::Matrix3d::Identity() + K;
        return Eigen::Matrix3d::Identity() + (std::sin(theta) / theta) * K +
            ((1.0 - std::cos(theta)) / (theta * theta)) * (K * K);
    }

    inline COMMON_LYJ::Pose3D perturbedPose(const COMMON_LYJ::Pose3D& pose,
                                             const Eigen::Matrix<double, 6, 1>& delta)
    {
        COMMON_LYJ::Pose3D out;
        out.setR(expSo3(delta.head<3>()) * pose.getR());
        out.sett(pose.gett() + delta.tail<3>());
        return out;
    }

    // PnP for all non-keyframe views: each view uses the inlier matches to its
    // reference keyframe (keyframe keypoint depth -> world point -> reprojection
    // residual of the non-keyframe pixel).  Fixed-rig sub-cameras of a capture
    // share the main-camera pose variable; otherwise each view is its own group.
    inline PnpStats refineNonKeyframesByPnp(std::vector<SLAM_LYJ_Tex::FrameDataTex*>& frames,
                                            std::vector<SLAM_LYJ_Tex::MatchDataTex*>& matches,
                                            int threadCount = 0)
    {
        PnpStats stats;
        const int n = static_cast<int>(frames.size());
        if (n == 0)
            return stats;

        std::vector<std::vector<int>> groups;
        std::map<std::pair<const void*, unsigned int>, int> group_map;
        for (int i = 0; i < n; ++i)
        {
            SLAM_LYJ_Tex::FrameDataTex* frame = frames[static_cast<size_t>(i)];
            if (frame == nullptr || frame->isKeyframe)
                continue;
            auto* multi = dynamic_cast<SLAM_LYJ_Tex::MultiFrameDataTex*>(frame);
            std::pair<const void*, unsigned int> key;
            if (multi != nullptr && multi->cameraRig != nullptr && multi->fixedRig)
                key = std::make_pair(static_cast<const void*>(multi->cameraRig), multi->frameId);
            else
                key = std::make_pair(static_cast<const void*>(nullptr), static_cast<unsigned int>(i));
            const auto it = group_map.find(key);
            if (it == group_map.end())
            {
                const int gi = static_cast<int>(groups.size());
                group_map[key] = gi;
                groups.push_back(std::vector<int>(1, i));
            }
            else
            {
                groups[static_cast<size_t>(it->second)].push_back(i);
            }
        }
        stats.groups = static_cast<int>(groups.size());
        if (groups.empty())
            return stats;

        std::unordered_map<std::uint64_t, SLAM_LYJ_Tex::MatchDataTex*> match_by_id;
        match_by_id.reserve(matches.size() * 2 + 1);
        for (SLAM_LYJ_Tex::MatchDataTex* match : matches)
        {
            if (match != nullptr)
                match_by_id[match->id] = match;
        }

        const double huber = 4.0;
        const double eps = 1e-6;
        struct GroupResult
        {
            bool solved = false;
            size_t correspondences = 0;
            double mean_error = 0.0;
        };
        std::vector<GroupResult> results(groups.size());

        auto effectivePose = [&](int view_index, const COMMON_LYJ::Pose3D& main_pose)
        {
            auto* multi = dynamic_cast<SLAM_LYJ_Tex::MultiFrameDataTex*>(frames[static_cast<size_t>(view_index)]);
            if (multi != nullptr && multi->cameraRig != nullptr && multi->fixedRig)
                return multi->cameraRig->getSubCameraTcw(multi->subTexId, main_pose);
            return main_pose;
        };

        auto solve_group = [&](size_t gi)
        {
            GroupResult result;
            const std::vector<int>& views = groups[gi];
            struct Corr
            {
                int view_in_group = 0;
                Eigen::Vector3d point_world = Eigen::Vector3d::Zero();
                Eigen::Vector2d observed = Eigen::Vector2d::Zero();
            };
            std::vector<Corr> corrs;
            for (size_t vi = 0; vi < views.size(); ++vi)
            {
                const int v = views[vi];
                SLAM_LYJ_Tex::FrameDataTex* frame = frames[static_cast<size_t>(v)];
                for (int ref : frame->refKeyframeIds)
                {
                    if (ref < 0 || ref >= n)
                        continue;
                    SLAM_LYJ_Tex::FrameDataTex* keyframe = frames[static_cast<size_t>(ref)];
                    if (keyframe == nullptr || !keyframe->isKeyframe)
                        continue;
                    std::uint64_t pid = 0;
                    SLAM_LYJ_Abstract::MatchDataTexAbr::twoUint32toUint64(
                        static_cast<unsigned int>(v), static_cast<unsigned int>(ref), pid);
                    const auto mit = match_by_id.find(pid);
                    if (mit == match_by_id.end())
                        continue;
                    SLAM_LYJ_Tex::MatchDataTex* match = mit->second;
                    const unsigned int first_id = static_cast<unsigned int>(pid >> 32);
                    const bool view_is_first = (static_cast<unsigned int>(v) == first_id);
                    for (int mi = 0; mi < static_cast<int>(match->orbMatches.size()); ++mi)
                    {
                        if (mi >= static_cast<int>(match->orbMatchInliers.size()) ||
                            match->orbMatchInliers[static_cast<size_t>(mi)] == 0)
                            continue;
                        const cv::DMatch& dm = match->orbMatches[static_cast<size_t>(mi)];
                        const int kp_view = view_is_first ? dm.queryIdx : dm.trainIdx;
                        const int kp_key = view_is_first ? dm.trainIdx : dm.queryIdx;
                        if (kp_view < 0 || kp_key < 0 ||
                            kp_view >= static_cast<int>(frame->orbKeypoints.size()) ||
                            kp_key >= static_cast<int>(keyframe->orbKeypoints.size()) ||
                            kp_key >= static_cast<int>(keyframe->keypointDepths.size()) ||
                            kp_key >= static_cast<int>(keyframe->fIds.size()))
                            continue;
                        const float depth = keyframe->keypointDepths[static_cast<size_t>(kp_key)];
                        if (!std::isfinite(depth) || depth <= 1e-6f ||
                            keyframe->fIds[static_cast<size_t>(kp_key)] < 0)
                            continue;
                        const cv::Point2f& kpt = keyframe->orbKeypoints[static_cast<size_t>(kp_key)].pt;
                        Eigen::Vector3d point_camera;
                        keyframe->cam->image2World(kpt.x, kpt.y, static_cast<double>(depth), point_camera);
                        const COMMON_LYJ::Pose3D key_pose = keyframe->getTcw();
                        Eigen::Vector3d point_world =
                            key_pose.getR().transpose() * (point_camera - key_pose.gett());
                        if (!point_world.allFinite())
                            continue;
                        Corr corr;
                        corr.view_in_group = static_cast<int>(vi);
                        corr.point_world = point_world;
                        const cv::Point2f& vt = frame->orbKeypoints[static_cast<size_t>(kp_view)].pt;
                        corr.observed = Eigen::Vector2d(vt.x, vt.y);
                        corrs.push_back(corr);
                    }
                }
                }
            result.correspondences = corrs.size();
            if (corrs.size() < 8)
                return result;

            std::vector<COMMON_LYJ::Pose3D> view_poses(views.size());
            std::vector<Eigen::Vector2d> residuals;
            std::vector<unsigned char> valid;
            auto evaluate = [&](const COMMON_LYJ::Pose3D& main_pose) -> double
            {
                for (size_t vi = 0; vi < views.size(); ++vi)
                    view_poses[vi] = effectivePose(views[vi], main_pose);
                residuals.assign(corrs.size(), Eigen::Vector2d::Zero());
                valid.assign(corrs.size(), 0);
                double cost = 0.0;
                for (size_t k = 0; k < corrs.size(); ++k)
                {
                    const Corr& corr = corrs[k];
                    const COMMON_LYJ::Pose3D& vp = view_poses[static_cast<size_t>(corr.view_in_group)];
                    const Eigen::Vector3d pc = vp.getR() * corr.point_world + vp.gett();
                    const auto* cam = frames[static_cast<size_t>(views[static_cast<size_t>(corr.view_in_group)])]->cam.get();
                    if (cam == nullptr)
                        continue;
                    if (cam->getType() != COMMON_LYJ::FISHEYE && pc.z() <= 1e-6)
                        continue;
                    if (pc.squaredNorm() < 1e-12)
                        continue;
                    Eigen::Vector2d uv;
                    cam->world2Image(pc, uv);
                    if (!uv.allFinite())
                        continue;
                    residuals[k] = uv - corr.observed;
                    valid[k] = 1;
                    const double e = residuals[k].norm();
                    cost += e <= huber ? 0.5 * e * e : huber * (e - 0.5 * huber);
                }
                return cost;
            };

            COMMON_LYJ::Pose3D pose = frames[static_cast<size_t>(views[0])]->Tcw;
            double cost = evaluate(pose);
            if (!std::isfinite(cost))
                return result;

            std::vector<Eigen::Vector2d> base_residuals = residuals;
            std::vector<unsigned char> base_valid = valid;

            for (int it = 0; it < 25; ++it)
            {
                Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
                Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
                std::vector<std::vector<Eigen::Vector2d>> jac_res(6);
                std::vector<std::vector<unsigned char>> jac_valid(6);
                for (int j = 0; j < 6; ++j)
                {
                    Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
                    d[j] = eps;
                    evaluate(perturbedPose(pose, d));
                    jac_res[static_cast<size_t>(j)] = residuals;
                    jac_valid[static_cast<size_t>(j)] = valid;
                }
                evaluate(pose);
                for (size_t k = 0; k < corrs.size(); ++k)
                {
                    if (!base_valid[k])
                        continue;
                    const double e = base_residuals[k].norm();
                    const double w = e <= huber ? 1.0 : huber / e;
                    Eigen::Matrix<double, 2, 6> Jk = Eigen::Matrix<double, 2, 6>::Zero();
                    for (int j = 0; j < 6; ++j)
                    {
                        if (jac_valid[static_cast<size_t>(j)][k])
                            Jk.col(j) = (jac_res[static_cast<size_t>(j)][k] - base_residuals[k]) / eps;
                    }
                    H += w * Jk.transpose() * Jk;
                    g += w * Jk.transpose() * base_residuals[k];
                }
                Eigen::Matrix<double, 6, 1> delta = H.ldlt().solve(-g);
                if (!delta.allFinite())
                    break;
                double alpha = 1.0;
                bool accepted = false;
                for (int ls = 0; ls < 6; ++ls)
                {
                    const COMMON_LYJ::Pose3D np = perturbedPose(pose, alpha * delta);
                    const double new_cost = evaluate(np);
                    if (std::isfinite(new_cost) && new_cost < cost)
                    {
                        pose = np;
                        cost = new_cost;
                        base_residuals = residuals;
                        base_valid = valid;
                        accepted = true;
                        break;
                    }
                    alpha *= 0.5;
                }
                if (!accepted)
                    break;
                if (delta.norm() * alpha < 1e-10)
                    break;
            }

            double err_sum = 0.0;
            int count = 0;
            for (size_t k = 0; k < base_residuals.size(); ++k)
            {
                if (base_valid[k])
                {
                    err_sum += base_residuals[k].norm();
                    ++count;
                }
            }
            if (count < 6)
                return result;
            result.mean_error = err_sum / static_cast<double>(count);
            result.solved = true;
            for (int v : views)
            {
                auto* multi = dynamic_cast<SLAM_LYJ_Tex::MultiFrameDataTex*>(frames[static_cast<size_t>(v)]);
                if (multi != nullptr && multi->cameraRig != nullptr && multi->fixedRig)
                    multi->Tcw = pose;
                else
                    frames[static_cast<size_t>(v)]->setTcw(pose);
            }
            return result;
        };

        unsigned int hc = std::thread::hardware_concurrency();
        int threads = threadCount > 0 ? threadCount : static_cast<int>(hc);
        threads = std::max(1, std::min(threads, static_cast<int>(groups.size())));
        std::atomic<size_t> next{ 0 };
        auto worker = [&]()
        {
            for (;;)
            {
                const size_t gi = next.fetch_add(1, std::memory_order_relaxed);
                if (gi >= groups.size())
                    break;
                results[gi] = solve_group(gi);
            }
        };
        std::vector<std::thread> pool;
        pool.reserve(static_cast<size_t>(threads));
        for (int t = 0; t < threads; ++t)
            pool.emplace_back(worker);
        for (auto& th : pool)
            th.join();

        double err_sum = 0.0;
        int solved = 0;
        for (const GroupResult& r : results)
        {
            stats.correspondences += r.correspondences;
            if (r.solved)
            {
                ++solved;
                err_sum += r.mean_error;
            }
        }
        stats.solved = solved;
        stats.failed = stats.groups - solved;
        stats.mean_reprojection_error = solved > 0 ? err_sum / solved : 0.0;
        return stats;
    }
}
}
