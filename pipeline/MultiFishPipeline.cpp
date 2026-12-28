#include "ImageCommon/dataTex.h"
#include "pipeline/MultiFishPipeline.h"
#include "pipeline/FastSfmPipeline.h"
#include "tex_data_io.h"
#include "extractor/extractorTex.h"
#include "matcher/matcherTex.h"
#include "pairGenerator/pairGeneratorTex.h"
#include "PipelineTex/processorTex.h"
#include "PipelineTex/reconstructorTex.h"
#include "IO/MeshIO.h"
#include "ImageCommon/FisheyeViews.h"
#include "IO/SimpleIO.h"
#include "optimizerImp/optimizerTex.h"
#include "pipeline/MeshKeypointDepth.h"
#include "pipeline/TextureMeshKeyframes.h"
#include "common/projector.h"
#include "base/Triangler.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <unordered_map>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/features2d.hpp>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using namespace SLAM_LYJ_Tex;

namespace
{
    std::vector<FASTSFM_LYJ::FeatureFrameRecord> makeFeatureRecords(
        const std::vector<MultiFrameDataTex>& frames, bool single_camera, bool use_cam0)
    {
        std::vector<FASTSFM_LYJ::FeatureFrameRecord> records(frames.size());
        for (size_t index = 0; index < frames.size(); ++index)
        {
            const MultiFrameDataTex& frame = frames[index];
            FASTSFM_LYJ::FeatureFrameRecord& record = records[index];
            record.id = static_cast<int>(index);
            if (frame.cam)
            {
                record.width = frame.cam->wide();
                record.height = frame.cam->height();
                record.camera_model = frame.cam->getType() == COMMON_LYJ::FISHEYE ? "fisheye" : "pinhole";
                record.camera_params = frame.cam->parameters();
            }
            record.keypoints.reserve(frame.orbKeypoints.size());
            for (const cv::KeyPoint& keypoint : frame.orbKeypoints)
                record.keypoints.push_back(keypoint.pt);
            char image_name[96];
            if (single_camera)
                std::snprintf(image_name, sizeof(image_name), "images/%s/frame_%04d.jpg",
                              use_cam0 ? "cam0" : "cam1", static_cast<int>(index) + 1);
            else
                std::snprintf(image_name, sizeof(image_name), "images/%s/frame_%04d.jpg",
                              index % 2 == 0 ? "cam0" : "cam1", static_cast<int>(index / 2) + 1);
            record.image_path = image_name;
        }
        return records;
    }

    std::vector<FASTSFM_LYJ::PoseRecord> makePoseRecords(
        const std::vector<MultiFrameDataTex>& frames)
    {
        std::vector<FASTSFM_LYJ::PoseRecord> records(frames.size());
        for (size_t index = 0; index < frames.size(); ++index)
        {
            const COMMON_LYJ::Pose3D pose = frames[index].getTcw();
            records[index].id = static_cast<int>(index);
            records[index].R = pose.getR();
            records[index].t = pose.gett();
        }
        return records;
    }

    std::vector<FASTSFM_LYJ::PoseRecord> makePoseRecords(
        const std::vector<FrameDataTex*>& frames)
    {
        std::vector<FASTSFM_LYJ::PoseRecord> records(frames.size());
        for (size_t index = 0; index < frames.size(); ++index)
        {
            records[index].id = static_cast<int>(index);
            if (frames[index] != nullptr)
            {
                const COMMON_LYJ::Pose3D pose = frames[index]->getTcw();
                records[index].R = pose.getR();
                records[index].t = pose.gett();
            }
        }
        return records;
    }

    std::vector<FASTSFM_LYJ::MatchPairRecord> makeMatchRecords(
        const std::vector<MatchDataTex>& matches)
    {
        std::vector<FASTSFM_LYJ::MatchPairRecord> records;
        records.reserve(matches.size());
        for (const MatchDataTex& match : matches)
        {
            if (match.orbMatches.size() < 80 || !match.orbInitialCandidate.valid)
                continue;
            uint32_t id1 = 0, id2 = 0;
            MatchDataAbr::uint64toTwoUint32(match.id, id1, id2);
            FASTSFM_LYJ::MatchPairRecord record;
            record.id1 = static_cast<int>(id1);
            record.id2 = static_cast<int>(id2);
            record.model = match.orbInitialCandidate.model_type == 2 ? "homography" : "essential";
            record.matches.reserve(match.orbMatchInlierCount);
            for (size_t k = 0; k < match.orbMatches.size(); ++k)
            {
                if (match.orbMatchInliers[k] == 0)
                    continue;
                record.matches.emplace_back(match.orbMatches[k].queryIdx, match.orbMatches[k].trainIdx);
            }
            records.push_back(std::move(record));
        }
        return records;
    }

    bool readCamera(const fs::path& path, std::vector<double>& params)
    {
        COMMON_LYJ::CameraType model;
        return COMMON_LYJ::readCameraFile(path.string(), COMMON_LYJ::FISHEYE, model, params);
    }

    bool writeRigInfo(const fs::path& output, const COMMON_LYJ::Pose3D& tlr,
                      bool single_camera)
    {
        std::ofstream file(output / "multi_camera_rig.txt");
        if (!file.is_open()) return false;
        Matrix3x4d matrix;
        tlr.getMatrix34d(matrix);
        file << "main_camera_id 0\nsub_camera_id "
             << (single_camera ? -1 : 1) << "\n";
        file << "convention p_left = Tlr * p_right\n";
        file << "Tlr\n" << matrix << "\n";
        return true;
    }

    bool writePose(const fs::path& path, const COMMON_LYJ::Pose3D& pose)
    {
        std::ofstream file(path);
        if (!file.is_open()) return false;
        Matrix3x4d matrix;
        pose.getMatrix34d(matrix);
        file << std::setprecision(17) << matrix << "\n";
        return true;
    }

    bool writeCamera(const fs::path& path, const std::vector<double>& params)
    {
        if (params.size() != 8) return false;
        std::ofstream file(path);
        if (!file.is_open()) return false;
        file << std::setprecision(17)
             << params[0] << " " << params[1] << "\n"
             << params[2] << " " << params[3] << "\n"
             << params[4] << " " << params[5] << " "
             << params[6] << " " << params[7] << "\n";
        return true;
    }

    bool writeReconstructionCalibration(
        const fs::path& output,
        const std::vector<double>& left_params,
        const std::vector<double>& right_params,
        const COMMON_LYJ::Pose3D& tlr,
        const std::vector<MultiFrameDataTex>& frames,
        int frame_count,
        bool single_camera)
    {
        std::error_code error;
        fs::create_directories(output / "Tcws", error);
        fs::create_directories(output / "cams", error);
        if (error || !writeCamera(output / "cams/cam_0.txt", left_params) ||
            (!single_camera && !writeCamera(output / "cams/cam_1.txt", right_params)) ||
            !writePose(output / "Tlr.txt", tlr))
            return false;
        for (int frame_id = 0; frame_id < frame_count; ++frame_id)
        {
            const size_t view_id = single_camera
                ? static_cast<size_t>(frame_id)
                : static_cast<size_t>(2 * frame_id);
            if (view_id >= frames.size() ||
                !writePose(output / "Tcws" / ("rt_" + std::to_string(frame_id) + ".txt"),
                           frames[view_id].getTcw()))
                return false;
        }
        return true;
    }

    bool writeTriangulatedPoints(
        const fs::path& output,
        const std::vector<std::shared_ptr<Landmark>>& landmarks)
    {
        std::vector<Eigen::Vector3f> points;
        std::vector<Eigen::Vector3f> colors;
        points.reserve(landmarks.size());
        colors.reserve(landmarks.size());
        std::ofstream text(output / "landmarks.txt");
        if (!text.is_open()) return false;
        text << "# landmark_id x y z r g b observations\n";
        for (const auto& landmark : landmarks)
        {
            if (!landmark || landmark->observations.size() < 3 ||
                !std::isfinite(landmark->position.x) ||
                !std::isfinite(landmark->position.y) ||
                !std::isfinite(landmark->position.z))
                continue;
            points.emplace_back(
                static_cast<float>(landmark->position.x),
                static_cast<float>(landmark->position.y),
                static_cast<float>(landmark->position.z));
            colors.emplace_back(
                landmark->color[2] / 255.0f,
                landmark->color[1] / 255.0f,
                landmark->color[0] / 255.0f);
            text << landmark->id << " "
                 << std::setprecision(17)
                 << landmark->position.x << " " << landmark->position.y << " "
                 << landmark->position.z << " "
                 << static_cast<int>(landmark->color[2]) << " "
                 << static_cast<int>(landmark->color[1]) << " "
                 << static_cast<int>(landmark->color[0]) << " "
                 << landmark->observations.size() << "\n";
        }
        text.close();

        COMMON_LYJ::BaseTriMesh cloud;
        cloud.setVertexs(points);
        cloud.enableVColors();
        cloud.setVColors(colors);
        COMMON_LYJ::writePLY((output / "triangulated_points.ply").string(), cloud);
        return !points.empty();
    }

    struct ColmapObservation
    {
        int keypoint_id = -1;
        int64_t landmark_id = -1;
        double x = 0.0;
        double y = 0.0;
    };

    // Export the reconstruction in COLMAP text format (cameras.txt /
    // images.txt / points3D.txt) so the map points and their observations
    // can be inspected with the COLMAP GUI. The runtime FisheyeCamera layout
    // (fx fy cx cy k1 k2 k3 k4) matches COLMAP's OPENCV_FISHEYE model, and
    // images.txt only lists keypoints that belong to an exported landmark,
    // which keeps the point2D track indices of points3D.txt consistent.
    // COLMAP >= 3.12 packs all of one image's (X Y POINT3D_ID) triplets onto
    // a single line after the image header (an empty line when there are no
    // features); one line per feature crashes its text reader. rigs.txt and
    // frames.txt must exist for the 3.13 reader (empty files are fine and
    // make it auto-create one rig/frame per image).
    bool writeColmapModel(
        const fs::path& output,
        const std::vector<MultiFrameDataTex>& frames,
        const std::vector<std::shared_ptr<Landmark>>& landmarks,
        const std::string& image_dir_0 = "images/cam0",
        const std::string& image_dir_1 = "images/cam1")
    {
        if (frames.empty() || landmarks.empty())
            return false;
        for (const MultiFrameDataTex& frame : frames)
        {
            if (!frame.cam || frame.cam->getType() != COMMON_LYJ::FISHEYE ||
                frame.cam->parameters().size() != 8)
                return false;
        }
        const fs::path model_dir = output / "sparse" / "0";
        std::error_code error;
        fs::create_directories(model_dir, error);
        if (error) return false;

        std::ofstream cameras_file(model_dir / "cameras.txt");
        if (!cameras_file.is_open()) return false;
        cameras_file << std::setprecision(17);
        size_t max_sub_id = 0;
        for (const MultiFrameDataTex& frame : frames)
            max_sub_id = std::max(max_sub_id, static_cast<size_t>(frame.subTexId));
        std::vector<char> camera_written(max_sub_id + 1, 0);
        for (const MultiFrameDataTex& frame : frames)
        {
            if (camera_written[static_cast<size_t>(frame.subTexId)]) continue;
            camera_written[static_cast<size_t>(frame.subTexId)] = 1;
            cameras_file << frame.subTexId << " OPENCV_FISHEYE "
                         << frame.cam->wide() << " " << frame.cam->height();
            for (double value : frame.cam->parameters())
                cameras_file << " " << value;
            cameras_file << "\n";
        }
        cameras_file.close();

        std::vector<std::vector<ColmapObservation>> view_observations(frames.size());
        std::vector<std::vector<int>> keypoint_index(frames.size());
        for (const auto& landmark : landmarks)
        {
            if (!landmark || landmark->id < 0 ||
                landmark->observations.size() < 2 ||
                !std::isfinite(landmark->position.x) ||
                !std::isfinite(landmark->position.y) ||
                !std::isfinite(landmark->position.z))
                continue;
            for (const auto& observation : landmark->observations)
            {
                const int view_id = observation.first;
                const int keypoint_id = observation.second;
                if (view_id < 0 || view_id >= static_cast<int>(frames.size()) ||
                    keypoint_id < 0 ||
                    keypoint_id >= static_cast<int>(
                        frames[static_cast<size_t>(view_id)].orbKeypoints.size()))
                    continue;
                const cv::KeyPoint& keypoint =
                    frames[static_cast<size_t>(view_id)].orbKeypoints[static_cast<size_t>(keypoint_id)];
                ColmapObservation entry;
                entry.keypoint_id = keypoint_id;
                entry.landmark_id = landmark->id;
                entry.x = keypoint.pt.x;
                entry.y = keypoint.pt.y;
                view_observations[static_cast<size_t>(view_id)].push_back(entry);
            }
        }

        std::ofstream images_file(model_dir / "images.txt");
        if (!images_file.is_open()) return false;
        images_file << std::setprecision(17);
        for (size_t view_id = 0; view_id < frames.size(); ++view_id)
        {
            const MultiFrameDataTex& frame = frames[view_id];
            const COMMON_LYJ::Pose3D tcw = frame.getTcw();
            const Eigen::Matrix3d rotation = tcw.getR();
            const Eigen::Vector3d translation = tcw.gett();
            const Eigen::Quaterniond quaternion(rotation);
            char image_name[96];
            std::snprintf(image_name, sizeof(image_name), "%s/frame_%04d.jpg",
                (frame.subTexId == 0 ? image_dir_0 : image_dir_1).c_str(),
                static_cast<int>(frame.frameId) + 1);
            images_file << view_id << " "
                        << quaternion.w() << " " << quaternion.x() << " "
                        << quaternion.y() << " " << quaternion.z() << " "
                        << translation.x() << " " << translation.y() << " "
                        << translation.z() << " " << frame.subTexId << " "
                        << image_name << "\n";
            std::sort(view_observations[view_id].begin(), view_observations[view_id].end(),
                [](const ColmapObservation& lhs, const ColmapObservation& rhs)
                { return lhs.keypoint_id < rhs.keypoint_id; });
            keypoint_index[view_id].assign(frames[view_id].orbKeypoints.size(), -1);
            for (size_t index = 0; index < view_observations[view_id].size(); ++index)
            {
                const ColmapObservation& observation = view_observations[view_id][index];
                keypoint_index[view_id][static_cast<size_t>(observation.keypoint_id)] =
                    static_cast<int>(index);
                // All triplets of one image stay on a single line; the
                // trailing newline below leaves an empty line for images
                // without exported features.
                images_file << observation.x << " " << observation.y << " "
                            << observation.landmark_id << " ";
            }
            images_file << "\n";
        }
        images_file.close();

        // Empty rig/frame files keep the 3.13 reader happy (it auto-creates
        // one rig and one frame per image).
        std::ofstream rigs_file(model_dir / "rigs.txt");
        std::ofstream frames_file(model_dir / "frames.txt");
        if (!rigs_file.is_open() || !frames_file.is_open())
            return false;
        rigs_file.close();
        frames_file.close();

        std::ofstream points_file(model_dir / "points3D.txt");
        if (!points_file.is_open()) return false;
        points_file << std::setprecision(17);
        size_t exported = 0;
        for (const auto& landmark : landmarks)
        {
            if (!landmark || landmark->id < 0 ||
                landmark->observations.size() < 2 ||
                !std::isfinite(landmark->position.x) ||
                !std::isfinite(landmark->position.y) ||
                !std::isfinite(landmark->position.z))
                continue;
            double error_sum = 0.0;
            int error_count = 0;
            for (const auto& observation : landmark->observations)
            {
                const int view_id = observation.first;
                const int keypoint_id = observation.second;
                if (view_id < 0 || view_id >= static_cast<int>(frames.size()) ||
                    keypoint_id < 0 ||
                    keypoint_id >= static_cast<int>(
                        frames[static_cast<size_t>(view_id)].orbKeypoints.size()))
                    continue;
                const MultiFrameDataTex& frame = frames[static_cast<size_t>(view_id)];
                const Eigen::Vector3d camera_point =
                    frame.getTcw() * Eigen::Vector3d(
                        landmark->position.x, landmark->position.y, landmark->position.z);
                if (!camera_point.allFinite() || camera_point.norm() <= 1e-6)
                    continue;
                Eigen::Vector2d projected;
                frame.cam->world2Image(camera_point, projected);
                const cv::KeyPoint& keypoint =
                    frame.orbKeypoints[static_cast<size_t>(keypoint_id)];
                const double dx = projected.x() - keypoint.pt.x;
                const double dy = projected.y() - keypoint.pt.y;
                if (std::isfinite(dx) && std::isfinite(dy))
                {
                    error_sum += dx * dx + dy * dy;
                    ++error_count;
                }
            }
            const double error = error_count > 0
                ? std::sqrt(error_sum / static_cast<double>(error_count))
                : 1.0;
            points_file << landmark->id << " "
                        << landmark->position.x << " " << landmark->position.y << " "
                        << landmark->position.z << " "
                        << static_cast<int>(landmark->color[2]) << " "
                        << static_cast<int>(landmark->color[1]) << " "
                        << static_cast<int>(landmark->color[0]) << " "
                        << error;
            for (const auto& observation : landmark->observations)
            {
                const int view_id = observation.first;
                const int keypoint_id = observation.second;
                if (view_id < 0 || view_id >= static_cast<int>(frames.size()) ||
                    keypoint_id < 0 ||
                    keypoint_id >= static_cast<int>(
                        keypoint_index[static_cast<size_t>(view_id)].size()))
                    continue;
                const int index = keypoint_index[static_cast<size_t>(view_id)]
                    [static_cast<size_t>(keypoint_id)];
                if (index < 0) continue;
                points_file << " " << view_id << " " << index;
            }
            points_file << "\n";
            ++exported;
        }
        points_file.close();
        return exported > 0;
    }

    struct PriorPoint
    {
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
        unsigned int view_a = 0;
        unsigned int view_b = 0;
        int match_index = -1;
        double ray_error = 0.0;
        double depth_a = 0.0;
        double depth_b = 0.0;
        double reprojection_a = 0.0;
        double reprojection_b = 0.0;
        double parallax_deg = 0.0;
        bool prior_geometry_valid = false;
        bool filtered_inlier = false;
    };

    bool triangulatePriorMatch(
        const FrameDataTex* frame_a,
        const FrameDataTex* frame_b,
        const cv::DMatch& match,
        Eigen::Vector3d& point,
        double& depth_a,
        double& depth_b,
        double& ray_error,
        double& reprojection_a,
        double& reprojection_b,
        double& parallax_deg)
    {
        if (frame_a == nullptr || frame_b == nullptr || !frame_a->cam || !frame_b->cam ||
            match.queryIdx < 0 || match.trainIdx < 0 ||
            match.queryIdx >= static_cast<int>(frame_a->orbKeypoints.size()) ||
            match.trainIdx >= static_cast<int>(frame_b->orbKeypoints.size()))
            return false;

        const COMMON_LYJ::Pose3D pose_a = frame_a->getTcw();
        const COMMON_LYJ::Pose3D pose_b = frame_b->getTcw();
        const Eigen::Vector2d uv_a(
            frame_a->orbKeypoints[static_cast<size_t>(match.queryIdx)].pt.x,
            frame_a->orbKeypoints[static_cast<size_t>(match.queryIdx)].pt.y);
        const Eigen::Vector2d uv_b(
            frame_b->orbKeypoints[static_cast<size_t>(match.trainIdx)].pt.x,
            frame_b->orbKeypoints[static_cast<size_t>(match.trainIdx)].pt.y);

        // Use the shared camera-model-aware triangulator for prior-pose points.
        // This is important for fisheye observations, whose rays cannot be
        // treated as pinhole pixels.
        COMMON_LYJ::TrianglerPoint3D triangulator;
        const std::vector<Eigen::Vector2d> uvs{uv_a, uv_b};
        const std::vector<COMMON_LYJ::Pose3D> poses{pose_a, pose_b};
        const std::vector<const COMMON_LYJ::CameraModule*> cameras{
            frame_a->cam.get(), frame_b->cam.get()};
        Eigen::Vector3d point_eigen;
        if (!triangulator.runDirect(uvs, poses, cameras, point_eigen) ||
            !point_eigen.allFinite())
            return false;

        const Eigen::Vector3d center_a = COMMON_LYJ::Pose3D::center3D(pose_a);
        const Eigen::Vector3d center_b = COMMON_LYJ::Pose3D::center3D(pose_b);
        Eigen::Vector3d ray_a_camera, ray_b_camera;
        frame_a->cam->image2Ray(uv_a.x(), uv_a.y(), ray_a_camera);
        frame_b->cam->image2Ray(uv_b.x(), uv_b.y(), ray_b_camera);
        if (!ray_a_camera.allFinite() || !ray_b_camera.allFinite() ||
            ray_a_camera.norm() < 1e-9 || ray_b_camera.norm() < 1e-9)
            return false;
        Eigen::Vector3d direction_a = pose_a.getR().transpose() * ray_a_camera.normalized();
        Eigen::Vector3d direction_b = pose_b.getR().transpose() * ray_b_camera.normalized();
        if (!direction_a.allFinite() || !direction_b.allFinite()) return false;
        direction_a.normalize();
        direction_b.normalize();

        // Signed distance along each viewing ray is useful for both pinhole
        // and fisheye cameras and makes the exported positive-depth statistic
        // meaningful even when a fisheye ray points below the optical axis.
        depth_a = direction_a.dot(point_eigen - center_a);
        depth_b = direction_b.dot(point_eigen - center_b);
        const Eigen::Vector3d closest_a = center_a + depth_a * direction_a;
        const Eigen::Vector3d closest_b = center_b + depth_b * direction_b;
        ray_error = (closest_a - closest_b).norm();
        const double ray_dot = std::clamp(direction_a.dot(direction_b), -1.0, 1.0);
        parallax_deg = std::acos(ray_dot) * 180.0 / CV_PI;
        Eigen::Vector2d projected_a, projected_b;
        frame_a->cam->world2Image(pose_a * point_eigen, projected_a);
        frame_b->cam->world2Image(pose_b * point_eigen, projected_b);
        reprojection_a = (projected_a - uv_a).norm();
        reprojection_b = (projected_b - uv_b).norm();
        point = point_eigen;
        return std::isfinite(depth_a) && std::isfinite(depth_b) &&
            point.allFinite() && std::isfinite(ray_error) &&
            std::isfinite(reprojection_a) && std::isfinite(reprojection_b);
    }

    bool writePriorTriangulation(
        const fs::path& output,
        const std::vector<FrameDataTexAbr*>& frame_ptrs,
        const std::vector<MatchDataTexAbr*>& match_ptrs)
    {
        std::vector<PriorPoint> points;
        std::vector<PriorPoint> filtered_points;
        std::vector<PriorPoint> raw_points;
        std::vector<PriorPoint> prior_valid_points;
        points.reserve(match_ptrs.size() * 32U);
        for (const MatchDataTexAbr* match_abr : match_ptrs)
        {
            const auto* match = static_cast<const MatchDataTex*>(match_abr);
            if (match == nullptr) continue;
            uint32_t view_a = 0, view_b = 0;
            MatchDataAbr::uint64toTwoUint32(match->id, view_a, view_b);
            if (view_a >= frame_ptrs.size() || view_b >= frame_ptrs.size()) continue;
            const auto* frame_a = static_cast<const FrameDataTex*>(frame_ptrs[view_a]);
            const auto* frame_b = static_cast<const FrameDataTex*>(frame_ptrs[view_b]);
            size_t inlier_count = 0;
            if (match->orbMatchInliers.size() == match->orbMatches.size())
                for (char inlier : match->orbMatchInliers)
                    inlier_count += inlier != 0 ? 1U : 0U;
            const bool use_filtered = inlier_count > 0;
            for (size_t match_index = 0; match_index < match->orbMatches.size(); ++match_index)
            {
                if (use_filtered && match->orbMatchInliers[match_index] == 0)
                    continue;
                PriorPoint prior;
                prior.view_a = view_a;
                prior.view_b = view_b;
                prior.match_index = static_cast<int>(match_index);
                prior.filtered_inlier = use_filtered;
                if (!triangulatePriorMatch(
                        frame_a, frame_b, match->orbMatches[match_index], prior.position,
                        prior.depth_a, prior.depth_b, prior.ray_error,
                        prior.reprojection_a, prior.reprojection_b,
                        prior.parallax_deg))
                    continue;
                prior.prior_geometry_valid =
                    prior.depth_a > 1e-6 && prior.depth_b > 1e-6 &&
                    prior.reprojection_a <= 2.0 && prior.reprojection_b <= 2.0 &&
                    prior.parallax_deg >= 1.5;
                points.push_back(prior);
                (prior.filtered_inlier ? filtered_points : raw_points).push_back(prior);
                if (prior.prior_geometry_valid)
                    prior_valid_points.push_back(prior);
            }
        }

        std::ofstream text(output / "prior_triangulation.txt");
        if (!text.is_open()) return false;
        text << "# x y z view_a view_b match_index depth_a depth_b ray_error "
                "reprojection_a reprojection_b parallax_deg positive_depth "
                "prior_geometry_valid filtered_inlier\n";
        text << std::setprecision(17);
        for (const PriorPoint& point : points)
            text << point.position.x() << " " << point.position.y() << " "
                 << point.position.z() << " " << point.view_a << " " << point.view_b << " "
                 << point.match_index << " " << point.depth_a << " " << point.depth_b << " "
                 << point.ray_error << " "
                 << point.reprojection_a << " " << point.reprojection_b << " "
                 << point.parallax_deg << " "
                 << (point.depth_a > 1e-6 && point.depth_b > 1e-6 ? 1 : 0) << " "
                 << (point.prior_geometry_valid ? 1 : 0) << " "
                 << (point.filtered_inlier ? 1 : 0) << "\n";
        text.close();

        auto writePointCloud = [&](const fs::path& path, const std::vector<PriorPoint>& source,
                                   bool clean_only) -> bool
        {
            std::vector<Eigen::Vector3f> vertices;
            std::vector<Eigen::Vector3f> colors;
            vertices.reserve(source.size());
            colors.reserve(source.size());
            for (const PriorPoint& point : source)
            {
                const bool positive_depth = point.depth_a > 1e-6 && point.depth_b > 1e-6;
                if (clean_only && (!positive_depth || point.ray_error > 0.05))
                    continue;
                vertices.push_back(point.position.cast<float>());
                colors.emplace_back(positive_depth ? 0.2f : 0.9f,
                                    positive_depth ? 0.85f : 0.1f,
                                    positive_depth ? 0.2f : 0.1f);
            }
            COMMON_LYJ::BaseTriMesh cloud;
            cloud.setVertexs(vertices);
            cloud.enableVColors();
            cloud.setVColors(colors);
            COMMON_LYJ::writePLY(path.string(), cloud);
            return true;
        };
        // Keep the RANSAC-selected cloud as a diagnostic, but make the
        // canonical prior cloud obey the prior-pose geometry checks.  The
        // previous output mixed an independently estimated relative-pose mask
        // with the prior poses and therefore contained many invalid points.
        writePointCloud(output / "prior_candidate_inlier_points.ply", filtered_points, false);
        writePointCloud(output / "prior_candidate_clean_points.ply", filtered_points, true);
        writePointCloud(output / "prior_triangulated_points.ply", prior_valid_points, false);
        writePointCloud(output / "prior_raw_match_triangulated_points.ply", raw_points, false);
        writePointCloud(output / "prior_triangulated_clean_points.ply", prior_valid_points, false);
        writePointCloud(output / "prior_pose_valid_points.ply", prior_valid_points, false);

        std::ofstream summary(output / "prior_triangulation_summary.txt");
        if (summary.is_open())
        {
            summary << "prior_pose_triangulated_points " << points.size() << "\n";
            summary << "filtered_inlier_points " << filtered_points.size() << "\n";
            summary << "candidate_inlier_points " << filtered_points.size() << "\n";
            summary << "raw_match_points " << raw_points.size() << "\n";
            summary << "prior_pose_valid_points " << prior_valid_points.size() << "\n";
            size_t positive_depth_count = 0;
            for (const PriorPoint& point : points)
                positive_depth_count += point.depth_a > 1e-6 && point.depth_b > 1e-6 ? 1U : 0U;
            summary << "positive_depth_points " << positive_depth_count << "\n";
            summary << "source_matches " << match_ptrs.size() << "\n";
            size_t clean_count = 0;
            for (const PriorPoint& point : filtered_points)
                clean_count += point.depth_a > 1e-6 && point.depth_b > 1e-6 && point.ray_error <= 0.05 ? 1U : 0U;
            summary << "candidate_clean_positive_low_error_points " << clean_count << "\n";
            summary << "prior_geometry_rules depth_positive=1 reprojection_px<=2 parallax_deg>=1.5\n";
        }
        return true;
    }

    struct PriorEssentialMatch
    {
        cv::DMatch match;
        double epipolar_error = 0.0;
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
        double depth_a = 0.0;
        double depth_b = 0.0;
        double ray_error = 0.0;
    };

    bool filterByPriorEssential(
        const MultiFrameDataTex& frame_a,
        const MultiFrameDataTex& frame_b,
        const std::vector<cv::DMatch>& matches,
        double threshold,
        std::vector<PriorEssentialMatch>& inliers,
        Eigen::Matrix3d& essential)
    {
        if (!frame_a.cam || !frame_b.cam) return false;
        COMMON_LYJ::Pose3D pose_a = frame_a.getTcw();
        COMMON_LYJ::Pose3D pose_b = frame_b.getTcw();
        const COMMON_LYJ::Pose3D relative = pose_b * pose_a.inversed();
        const Eigen::Matrix3d R = relative.getR();
        const Eigen::Vector3d t = relative.gett();
        const double t_norm = t.norm();
        if (!R.allFinite() || !t.allFinite() || t_norm < 1e-12) return false;
        Eigen::Matrix3d tx;
        tx << 0.0, -t.z(), t.y(),
              t.z(), 0.0, -t.x(),
              -t.y(), t.x(), 0.0;
        essential = tx * R;
        inliers.clear();
        inliers.reserve(matches.size());
        for (const cv::DMatch& match : matches)
        {
            if (match.queryIdx < 0 || match.trainIdx < 0 ||
                match.queryIdx >= static_cast<int>(frame_a.orbKeypoints.size()) ||
                match.trainIdx >= static_cast<int>(frame_b.orbKeypoints.size()))
                continue;
            Eigen::Vector3d ray_a, ray_b;
            const cv::Point2f& pixel_a = frame_a.orbKeypoints[static_cast<size_t>(match.queryIdx)].pt;
            const cv::Point2f& pixel_b = frame_b.orbKeypoints[static_cast<size_t>(match.trainIdx)].pt;
            frame_a.cam->image2Ray(pixel_a.x, pixel_a.y, ray_a);
            frame_b.cam->image2Ray(pixel_b.x, pixel_b.y, ray_b);
            if (!ray_a.allFinite() || !ray_b.allFinite() ||
                ray_a.norm() < 1e-12 || ray_b.norm() < 1e-12)
                continue;
            ray_a.normalize();
            ray_b.normalize();
            const Eigen::Vector3d epipolar_normal = t.cross(R * ray_a);
            const double normal_norm = epipolar_normal.norm();
            if (normal_norm < 1e-12) continue;
            const double error = std::abs(ray_b.dot(epipolar_normal)) / normal_norm;
            if (!std::isfinite(error) || error > threshold) continue;
            PriorEssentialMatch entry;
            entry.match = match;
            entry.epipolar_error = error;
            inliers.push_back(entry);
        }
        return true;
    }

    bool writePriorEssentialTriangulation(
        const fs::path& output,
        const MultiFrameDataTex& frame_a,
        const MultiFrameDataTex& frame_b,
        const std::vector<cv::DMatch>& matches,
        double essential_threshold,
        size_t& inlier_count,
        size_t& finite_count,
        size_t& positive_depth_count)
    {
        std::vector<PriorEssentialMatch> inliers;
        Eigen::Matrix3d essential = Eigen::Matrix3d::Zero();
        if (!filterByPriorEssential(frame_a, frame_b, matches, essential_threshold,
                                    inliers, essential))
            return false;
        inlier_count = inliers.size();
        finite_count = 0;
        positive_depth_count = 0;
        std::vector<Eigen::Vector3f> points;
        std::vector<Eigen::Vector3f> colors;
        points.reserve(inliers.size());
        colors.reserve(inliers.size());
        std::ofstream text(output / "prior_essential_triangulation.txt");
        if (!text.is_open()) return false;
        text << "# x y z match_index epipolar_error depth_a depth_b ray_error positive_depth\n";
        text << std::setprecision(17);
        for (size_t index = 0; index < inliers.size(); ++index)
        {
            PriorEssentialMatch& entry = inliers[index];
            double reprojection_a = 0.0;
            double reprojection_b = 0.0;
            double parallax_deg = 0.0;
            if (!triangulatePriorMatch(&frame_a, &frame_b, entry.match, entry.position,
                                       entry.depth_a, entry.depth_b, entry.ray_error,
                                       reprojection_a, reprojection_b, parallax_deg))
                continue;
            if (!entry.position.allFinite() || !std::isfinite(entry.ray_error)) continue;
            ++finite_count;
            const bool positive = entry.depth_a > 1e-6 && entry.depth_b > 1e-6;
            positive_depth_count += positive ? 1U : 0U;
            points.push_back(entry.position.cast<float>());
            colors.emplace_back(entry.ray_error <= 0.05 ? 0.2f : 0.9f,
                                entry.ray_error <= 0.05 ? 0.85f : 0.1f,
                                0.2f);
            text << entry.position.x() << " " << entry.position.y() << " "
                 << entry.position.z() << " " << index << " "
                 << entry.epipolar_error << " " << entry.depth_a << " "
                 << entry.depth_b << " " << entry.ray_error << " "
                 << (positive ? 1 : 0) << "\n";
        }
        text.close();
        COMMON_LYJ::BaseTriMesh cloud;
        cloud.setVertexs(points);
        cloud.enableVColors();
        cloud.setVColors(colors);
        COMMON_LYJ::writePLY((output / "prior_essential_triangulated_points.ply").string(), cloud);
        std::ofstream efile(output / "prior_essential_matrix.txt");
        if (!efile.is_open()) return false;
        efile << std::setprecision(17) << essential << "\n";
        efile.close();
        std::ofstream summary(output / "prior_essential_summary.txt");
        if (summary.is_open())
        {
            summary << "raw_matches " << matches.size() << "\n";
            summary << "essential_threshold " << essential_threshold << "\n";
            summary << "prior_essential_inliers " << inlier_count << "\n";
            summary << "finite_ray_intersections " << finite_count << "\n";
            summary << "positive_depth_intersections_diagnostic_only " << positive_depth_count << "\n";
        }
        return true;
    }

    // Repeated textures can make every match of a pair wrong while the
    // filtered matches still yield a self-consistent (but wrong) relative
    // pose. The prior Tcws give an independent relative rotation: if the
    // rotation estimated from the filtered matches deviates too much from
    // it, discard the whole pair.
    bool rejectByPriorRotation(MatchDataTex& match, const FrameDataTex& frame_a,
                               const FrameDataTex& frame_b, double max_angle_deg)
    {
        if (max_angle_deg <= 0.0) return false;
        const InitialPairCandidate& candidate = match.orbInitialCandidate;
        if (!candidate.valid || match.orbMatchInlierCount <= 0) return false;
        if (MatcherTex::isRelativeRotationConsistent(
                frame_a.getTcw(), frame_b.getTcw(), candidate.relative_pose, max_angle_deg))
            return false;
        match.orbMatches.clear();
        match.orbMatchInliers.clear();
        match.orbMatchInlierCount = 0;
        match.orbInitialCandidate = InitialPairCandidate{};
        return true;
    }

    // Perturb the prior main-camera poses in place (sub-camera poses derive
    // from the rig transform) to simulate imperfect priors and evaluate how
    // well triangulation + BA recover from them.
    void perturbPriorPoses(std::vector<MultiFrameDataTex>& frames,
                           double rot_std_deg, double trans_std_m,
                           unsigned int seed = 42)
    {
        if (rot_std_deg <= 0.0 && trans_std_m <= 0.0)
            return;
        std::mt19937 rng(seed);
        std::normal_distribution<double> rot_noise(0.0, rot_std_deg * CV_PI / 180.0);
        std::normal_distribution<double> trans_noise(0.0, trans_std_m);
        for (MultiFrameDataTex& frame : frames)
        {
            if (frame.cameraRig == nullptr ||
                frame.subTexId != frame.cameraRig->mainCameraId)
                continue;
            const Eigen::Vector3d axis = Eigen::Vector3d::Random().normalized();
            const double angle = rot_noise(rng);
            const Eigen::Matrix3d rotation =
                Eigen::AngleAxisd(angle, axis).toRotationMatrix();
            const Eigen::Vector3d translation(
                trans_noise(rng), trans_noise(rng), trans_noise(rng));
            const COMMON_LYJ::Pose3D delta(rotation, translation);
            frame.Tcw = frame.Tcw * delta;
        }
    }

    // Additional per-match filter against the prior poses: keep only the
    // matches that already survived filerMatches AND whose epipolar error
    // w.r.t. the prior essential matrix stays below the threshold.
    int filterMatchesByPriorEpipolar(
        MatchDataTex& match,
        const FrameDataTex& frame_a,
        const FrameDataTex& frame_b,
        double max_epipolar_error)
    {
        if (max_epipolar_error <= 0.0 || match.orbMatches.empty())
            return match.orbMatchInlierCount;
        COMMON_LYJ::Pose3D pose_a = frame_a.getTcw();
        COMMON_LYJ::Pose3D pose_b = frame_b.getTcw();
        const COMMON_LYJ::Pose3D relative = pose_b * pose_a.inversed();
        const Eigen::Matrix3d R = relative.getR();
        const Eigen::Vector3d t = relative.gett();
        if (!R.allFinite() || !t.allFinite() || t.norm() < 1e-12)
            return match.orbMatchInlierCount;

        std::vector<cv::DMatch> kept_matches;
        std::vector<char> kept_mask;
        kept_matches.reserve(match.orbMatches.size());
        kept_mask.reserve(match.orbMatches.size());
        for (size_t index = 0; index < match.orbMatches.size(); ++index)
        {
            if (!match.orbMatchInliers.empty() && match.orbMatchInliers[index] == 0)
                continue;
            const cv::DMatch& dm = match.orbMatches[index];
            if (dm.queryIdx < 0 || dm.trainIdx < 0 ||
                dm.queryIdx >= static_cast<int>(frame_a.orbKeypoints.size()) ||
                dm.trainIdx >= static_cast<int>(frame_b.orbKeypoints.size()))
                continue;
            Eigen::Vector3d ray_a, ray_b;
            frame_a.cam->image2Ray(frame_a.orbKeypoints[static_cast<size_t>(dm.queryIdx)].pt.x,
                                   frame_a.orbKeypoints[static_cast<size_t>(dm.queryIdx)].pt.y, ray_a);
            frame_b.cam->image2Ray(frame_b.orbKeypoints[static_cast<size_t>(dm.trainIdx)].pt.x,
                                   frame_b.orbKeypoints[static_cast<size_t>(dm.trainIdx)].pt.y, ray_b);
            if (!ray_a.allFinite() || !ray_b.allFinite() ||
                ray_a.norm() < 1e-12 || ray_b.norm() < 1e-12)
                continue;
            ray_a.normalize();
            ray_b.normalize();
            const Eigen::Vector3d epipolar_normal = t.cross(R * ray_a);
            const double normal_norm = epipolar_normal.norm();
            if (normal_norm < 1e-12)
                continue;
            const double error = std::abs(ray_b.dot(epipolar_normal)) / normal_norm;
            if (!std::isfinite(error) || error > max_epipolar_error)
                continue;
            kept_matches.push_back(dm);
            kept_mask.push_back(1);
        }
        match.orbMatches.swap(kept_matches);
        match.orbMatchInliers.swap(kept_mask);
        match.orbMatchInlierCount = static_cast<int>(kept_mask.size());
        if (match.orbMatchInlierCount < 20)
        {
            match.orbMatches.clear();
            match.orbMatchInliers.clear();
            match.orbMatchInlierCount = 0;
            match.orbInitialCandidate = InitialPairCandidate{};
        }
        return match.orbMatchInlierCount;
    }

    // Import LightGlue/SuperPoint features and raw matches (features.txt +
    // rawmatches.txt from lightglue_feature_match.py). The imported pairs
    // still go through MatcherTex::filerMatches (our geometric filter) at
    // the call site, so our filtering stays unchanged.
    bool loadLightGlueMatches(
        const fs::path& import_dir,
        std::vector<MultiFrameDataTex>& frames,
        std::vector<MatchDataTex>& matches,
        std::vector<MatchDataTexAbr*>& match_ptrs)
    {
        std::ifstream features_file(import_dir / "features.txt");
        if (!features_file.is_open())
            return false;
        std::cout << "[lightglue-import] reading features" << std::endl;
        std::string tag;
        int version = 0;
        int frame_count = 0;
        features_file >> tag >> version >> tag >> frame_count;  // "FeatureTextVersion 3 FrameSize N"
        if (tag != "FrameSize" || frame_count <= 0 ||
            frame_count > static_cast<int>(frames.size()))
            return false;
        for (int f = 0; f < frame_count; ++f)
        {
            int fid = -1;
            features_file >> tag >> fid;
            if (tag != "fid" || fid < 0 || fid >= static_cast<int>(frames.size()))
                return false;
            std::string model;
            int width = 0, height = 0, param_count = 0;
            double param = 0.0;
            features_file >> tag >> model >> width >> height >> param_count;
            if (tag != "camera" || param_count < 0 || param_count > 16)
                return false;
            for (int i = 0; i < param_count; ++i)
                features_file >> param;
            int keypoint_count = 0;
            features_file >> tag >> keypoint_count;
            if (tag != "kpSize" || keypoint_count < 0)
                return false;
            std::vector<cv::KeyPoint>& keypoints = frames[static_cast<size_t>(fid)].orbKeypoints;
            keypoints.clear();
            keypoints.reserve(static_cast<size_t>(keypoint_count));
            double x = 0.0, y = 0.0;
            for (int k = 0; k < keypoint_count; ++k)
            {
                features_file >> x >> y;
                keypoints.emplace_back(static_cast<float>(x), static_cast<float>(y), 0.0f);
            }
        }

        std::cout << "[lightglue-import] features loaded" << std::endl;
        std::ifstream matches_file(import_dir / "rawmatches.txt");
        if (!matches_file.is_open())
            return false;
        int pair_count = 0;
        matches_file >> tag >> version >> tag >> pair_count;  // "RawMatchTextVersion 2 PairSize M"
        if (tag != "PairSize" || pair_count < 0 || pair_count > 1000000)
            return false;
        // Reserve up front: match_ptrs stores pointers into matches, which
        // dangle if the vector reallocates after the first push.
        matches.reserve(matches.size() + static_cast<size_t>(pair_count));
        match_ptrs.reserve(matches.capacity());
        std::cout << "[lightglue-import] reading " << pair_count << " match pairs" << std::endl;
        for (int p = 0; p < pair_count; ++p)
        {
            if (p % 5000 == 0)
                std::cout << "[lightglue-import] pair " << p << "/" << pair_count << std::endl;
            int id1 = -1, id2 = -1, match_count = 0;
            matches_file >> tag >> id1 >> tag >> id2 >> tag >> match_count;
            if (tag != "matchSize" || id1 < 0 || id1 >= static_cast<int>(frames.size()) ||
                id2 < 0 || id2 >= static_cast<int>(frames.size()) || match_count < 0)
                return false;
            matches.emplace_back();
            MatchDataTex& match = matches.back();
            MatchDataAbr::twoUint32toUint64(
                static_cast<uint32_t>(id1), static_cast<uint32_t>(id2), match.id);
            match.orbMatches.reserve(static_cast<size_t>(match_count));
            int q = 0, t = 0;
            for (int k = 0; k < match_count; ++k)
            {
                matches_file >> q >> t;
                match.orbMatches.emplace_back(q, t, 0.0f);
            }
            match.orbMatchInliers.assign(match.orbMatches.size(), 1);
            match.orbMatchInlierCount = static_cast<int>(match.orbMatches.size());
            match_ptrs.push_back(&match);
        }
        return !match_ptrs.empty();
    }

    // Import keypoints and geometrically verified matches exported from a
    // COLMAP database, so the relative-pose pipeline runs on COLMAP's
    // filtered correspondences instead of our own matching/filtering.
    bool loadColmapMatches(
        const fs::path& import_dir,
        std::vector<MultiFrameDataTex>& frames,
        std::vector<MatchDataTex>& matches,
        std::vector<MatchDataTexAbr*>& match_ptrs,
        double max_prior_rotation_angle_deg,
        int& prior_rotation_rejected)
    {
        std::unordered_map<int, size_t> id_to_view;
        {
            std::ifstream images_file(import_dir / "images.txt");
            int image_id = 0;
            std::string name;
            std::unordered_map<std::string, int> name_to_id;
            while (images_file >> image_id >> name)
                name_to_id[name] = image_id;
            for (size_t view = 0; view < frames.size(); ++view)
            {
                const MultiFrameDataTex& frame = frames[view];
                char buffer[64];
                std::snprintf(buffer, sizeof(buffer), "%s/frame_%04d.jpg",
                    frame.subTexId == 0 ? "cam0" : "cam1",
                    static_cast<int>(frame.frameId) + 1);
                const auto it = name_to_id.find(buffer);
                if (it != name_to_id.end())
                    id_to_view[it->second] = view;
            }
        }
        if (id_to_view.empty())
            return false;

        for (const auto& entry : id_to_view)
        {
            std::ifstream keypoints_file(
                import_dir / "keypoints" / (std::to_string(entry.first) + ".txt"));
            std::vector<cv::KeyPoint>& keypoints = frames[entry.second].orbKeypoints;
            keypoints.clear();
            double x = 0.0, y = 0.0, size = 0.0, angle = 0.0;
            while (keypoints_file >> x >> y >> size >> angle)
                keypoints.emplace_back(static_cast<float>(x), static_cast<float>(y),
                    static_cast<float>(size), static_cast<float>(angle));
        }

        auto quaternionToRotation = [](const Eigen::Vector4d& q) -> Eigen::Matrix3d
        {
            const double w = q[0], x = q[1], y = q[2], z = q[3];
            Eigen::Matrix3d R;
            R << 1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y),
                 2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
                 2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y);
            return R;
        };

        std::ifstream pairs_file(import_dir / "pairs.txt");
        int id1 = 0, id2 = 0, matrix_kind = 0, count = 0;
        while (pairs_file >> id1 >> id2 >> matrix_kind >> count)
        {
            double values[9] = {};
            const int value_count = (matrix_kind == 2) ? 7 : 9;
            for (int i = 0; i < value_count; ++i)
                pairs_file >> values[i];
            const auto a = id_to_view.find(id1);
            const auto b = id_to_view.find(id2);
            if (a == id_to_view.end() || b == id_to_view.end() || count < 8)
            {
                uint32_t dummy = 0;
                for (int k = 0; k < count; ++k)
                    pairs_file >> dummy >> dummy;
                continue;
            }
            const size_t view_a = a->second;
            const size_t view_b = b->second;

            Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
            Eigen::Vector3d t = Eigen::Vector3d::Zero();
            if (matrix_kind == 2)
            {
                // COLMAP's relative pose (qvec/tvec) as exported.
                R = quaternionToRotation(
                    Eigen::Vector4d(values[0], values[1], values[2], values[3]));
                t = Eigen::Vector3d(values[4], values[5], values[6]);
            }
            else
            {
                Eigen::Matrix3d matrix = Eigen::Matrix3d::Zero();
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c)
                        matrix(r, c) = values[r * 3 + c];
                if (matrix.norm() < 1e-9)
                {
                    uint32_t dummy = 0;
                    for (int k = 0; k < count; ++k)
                        pairs_file >> dummy >> dummy;
                    continue;
                }
                // F-verified pairs become essential matrices with the known
                // intrinsics, as COLMAP's mapper does: E = K_b^T * F * K_a.
                Eigen::Matrix3d essential = matrix;
                if (matrix_kind == 1)
                    essential = frames[view_b].cam->getK().transpose() *
                                matrix * frames[view_a].cam->getK();

                // Decompose E = [t]x R and disambiguate the four solutions
                // with the prior relative pose (which also resolves the
                // scale and sign).
                COMMON_LYJ::Pose3D pose_a = frames[view_a].getTcw();
                COMMON_LYJ::Pose3D pose_b = frames[view_b].getTcw();
                const COMMON_LYJ::Pose3D prior_relative = pose_b * pose_a.inversed();
                const Eigen::Matrix3d prior_R = prior_relative.getR();
                const Eigen::Vector3d prior_t = prior_relative.gett().normalized();
                Eigen::JacobiSVD<Eigen::Matrix3d> svd(
                    essential, Eigen::ComputeFullU | Eigen::ComputeFullV);
                const Eigen::Matrix3d U = svd.matrixU();
                const Eigen::Matrix3d V = svd.matrixV();
                Eigen::Matrix3d W;
                W << 0.0, -1.0, 0.0,
                     1.0, 0.0, 0.0,
                     0.0, 0.0, 1.0;
                Eigen::Matrix3d rotation_a = U * W * V.transpose();
                Eigen::Matrix3d rotation_b = U * W.transpose() * V.transpose();
                if (rotation_a.determinant() < 0.0) rotation_a = -rotation_a;
                if (rotation_b.determinant() < 0.0) rotation_b = -rotation_b;
                const Eigen::Vector3d t_unit = U.col(2).normalized();
                R = rotation_a;
                t = t_unit;
                double best_score = -1.0;
                const std::array<const Eigen::Matrix3d*, 2> candidates{&rotation_a, &rotation_b};
                for (const Eigen::Matrix3d* candidate_R : candidates)
                {
                    for (double sign : {1.0, -1.0})
                    {
                        const Eigen::Vector3d candidate_t = sign * t_unit;
                        const double rot_cos = std::clamp(
                            0.5 * ((candidate_R->transpose() * prior_R).trace() - 1.0),
                            -1.0, 1.0);
                        const double score = rot_cos + candidate_t.dot(prior_t);
                        if (score > best_score)
                        {
                            best_score = score;
                            R = *candidate_R;
                            t = candidate_t;
                        }
                    }
                }
            }

            matches.emplace_back();
            MatchDataTex& match = matches.back();
            MatchDataAbr::twoUint32toUint64(
                static_cast<uint32_t>(view_a), static_cast<uint32_t>(view_b), match.id);
            InitialPairCandidate& candidate = match.orbInitialCandidate;
            candidate.relative_pose.R = cv::Matx33d(
                R(0, 0), R(0, 1), R(0, 2),
                R(1, 0), R(1, 1), R(1, 2),
                R(2, 0), R(2, 1), R(2, 2));
            candidate.relative_pose.t = cv::Vec3d(t.x(), t.y(), t.z());
            candidate.view_a = static_cast<int>(view_a);
            candidate.view_b = static_cast<int>(view_b);
            candidate.model_type = 1;
            candidate.valid = true;

            // The exported matches are COLMAP's verified inliers; the mask
            // is all ones. The prior-rotation check is skipped because
            // COLMAP already verified the geometry and its sequential
            // strides pair far frames whose true relative rotation can
            // legitimately exceed the threshold.
            int inlier_count = 0;
            for (int k = 0; k < count; ++k)
            {
                uint32_t qi = 0, ti = 0;
                pairs_file >> qi >> ti;
                if (qi >= frames[view_a].orbKeypoints.size() ||
                    ti >= frames[view_b].orbKeypoints.size())
                    continue;
                match.orbMatches.emplace_back(
                    static_cast<int>(qi), static_cast<int>(ti), 0.0f);
                match.orbMatchInliers.push_back(1);
                ++inlier_count;
            }
            match.orbMatchInlierCount = inlier_count;
            candidate.inliers = inlier_count;
            match_ptrs.push_back(&match);
        }
        return !match_ptrs.empty();
    }


}

int FASTSFM_LYJ::runMultiFish(const MultiFishOptions& config, const MultiFishCallbacks& callbacks)
{
    const fs::path dataset = config.dataset_dir;
    const fs::path output = config.output_dir;
    const int max_frames = std::max(1, config.max_frames);
    const int sequence_window = std::max(1, config.sequence_window);
    const std::string camera_selection = config.camera.empty() ? "both" : config.camera;

    auto multiFishStageStarted = [&](MultiFishStage stage, const char* name)
    {
        if (callbacks.stage_started)
            callbacks.stage_started(stage, name);
    };
    auto multiFishStageFinished = [&](MultiFishStage stage, bool ok, const char* message)
    {
        if (callbacks.stage_finished)
            callbacks.stage_finished(stage, ok, message);
    };

    if (camera_selection != "both" && camera_selection != "cam0" && camera_selection != "cam1")
    {
        std::cerr << "--camera must be cam0, cam1, or both\n";
        return 1;
    }
    const bool single_camera = camera_selection != "both";
    const bool use_cam0 = camera_selection != "cam1";

    COMMON_LYJ::BaseTriMesh texture_mesh;
    if (config.texture_mesh_align)
    {
        fs::path mesh_path = config.mesh_path.empty()
            ? (dataset / "1.stl")
            : fs::path(config.mesh_path);
        if (config.mesh_path.empty() && !fs::exists(mesh_path) && fs::exists(dataset / "1.obj"))
            mesh_path = dataset / "1.obj";
        if (!fs::exists(mesh_path) ||
            !COMMON_LYJ::readMeshAuto(mesh_path.string(), texture_mesh) ||
            texture_mesh.getFn() <= 0)
        {
            std::cerr << "[texture-mesh-align] requires a mesh input: "
                      << mesh_path.string() << " (1.stl / 1.obj in the dataset)\n";
            return 1;
        }
        if (!fs::exists(dataset / "Tcws" / "tcw_0.txt"))
        {
            std::cerr << "[texture-mesh-align] requires initial poses: " << (dataset / "Tcws").string() << "\n";
            return 1;
        }
        std::cout << "[texture-mesh-align] mesh=" << mesh_path.string()
                  << " faces=" << texture_mesh.getFn()
                  << " (match filtering / relative pose stages are skipped)\n";
    }

    std::error_code error;
    fs::create_directories(output, error);
    if (error) { std::cerr << "failed to create output: " << error.message() << "\n"; return 1; }

    std::vector<double> left_params, right_params;
    if ((use_cam0 && !readCamera(dataset / "cams/cam_0.txt", left_params)) ||
        (!use_cam0 && !readCamera(dataset / "cams/cam_1.txt", right_params)) ||
        (!single_camera && !readCamera(dataset / "cams/cam_1.txt", right_params)))
    {
        std::cerr << "failed to read cams/cam_0.txt and cams/cam_1.txt\n";
        return 1;
    }
    COMMON_LYJ::Pose3D tlr;
    if (!COMMON_LYJ::readT34((dataset / "Tlr.txt").string(), tlr,
                                COMMON_LYJ::PoseLayout::RotationThenTranslation))
    {
        std::cerr << "failed to read Tlr.txt\n";
        return 1;
    }

    MultiCameraRig rig;
    rig.mainCameraId = 0;
    rig.setSubCameraPose(1, tlr);
    std::vector<MultiFrameDataTex> frames;
    std::vector<COMMON_LYJ::CompressedImage> images;
    std::vector<FrameDataTexAbr*> frame_ptrs;
    const size_t views_per_frame = single_camera ? 1U : 2U;
    frames.reserve(static_cast<size_t>(views_per_frame * max_frames));
    images.resize(static_cast<size_t>(views_per_frame * max_frames));
    frame_ptrs.reserve(static_cast<size_t>(views_per_frame * max_frames));

    int loaded_frames = 0;
    for (int frame_id = 0; frame_id < max_frames; ++frame_id)
    {
        char name[32];
        std::snprintf(name, sizeof(name), "frame_%04d.jpg", frame_id + 1);
        const std::string camera_name = use_cam0 ? "cam0" : "cam1";
        const size_t left_index = static_cast<size_t>(views_per_frame * loaded_frames);
        const size_t right_index = left_index + 1;
        // Keep the original JPEG bytes in memory instead of decoding and
        // re-encoding every frame at load time. The extractor decodes them
        // once on demand; decoded RGB pixels are consumed without BGR round trips.
        const fs::path left_image_path = dataset / "images" / camera_name / name;
        if (!images[left_index].readJPG(left_image_path.string()))
        {
            if (frame_id == 0)
                std::cerr << "failed to read image: " << left_image_path << "\n";
            break;
        }
        if (!single_camera)
        {
            const fs::path right_image_path = dataset / "images/cam1" / name;
            if (!images[right_index].readJPG(right_image_path.string()))
            {
                if (frame_id == 0)
                    std::cerr << "failed to read image: " << right_image_path << "\n";
                break;
            }
        }
        auto left_camera = std::make_shared<COMMON_LYJ::FisheyeCamera>(
            images[left_index].getWidth(), images[left_index].getheight(),
            use_cam0 ? left_params : right_params);
        std::shared_ptr<COMMON_LYJ::FisheyeCamera> right_camera;
        if (!single_camera)
            right_camera = std::make_shared<COMMON_LYJ::FisheyeCamera>(
                images[right_index].getWidth(), images[right_index].getheight(), right_params);
        MultiFrameDataTex left_frame;
        left_frame.id = static_cast<unsigned int>(left_index);
        left_frame.frameId = static_cast<unsigned int>(loaded_frames);
        left_frame.subTexId = 0;
        left_frame.cameraRig = &rig;
        left_frame.cam = left_camera;
        left_frame.comImg = &images[left_index];
        const fs::path pose_path = dataset / "Tcws" /
            ("tcw_" + std::to_string(loaded_frames) + ".txt");
        if (!COMMON_LYJ::readT34(pose_path.string(), left_frame.Tcw))
        {
            std::cerr << "failed to read pose: " << pose_path << "\n";
            break;
        }
        frames.push_back(left_frame);
        if (!single_camera)
        {
            MultiFrameDataTex right_frame = left_frame;
            right_frame.id = static_cast<unsigned int>(right_index);
            right_frame.subTexId = 1;
            right_frame.cam = right_camera;
            right_frame.comImg = &images[right_index];
            frames.push_back(right_frame);
        }
        ++loaded_frames;
    }
    images.resize(static_cast<size_t>(views_per_frame * loaded_frames));
    if (loaded_frames < 2) { std::cerr << "fewer than two frames found\n"; return 1; }
    if (!writeUndistortedViews(output, frames[0], use_cam0 ? "cam0" : "cam1") ||
        (!single_camera && !writeUndistortedViews(output, frames[1], "cam1")))
    {
        std::cerr << "failed to write undistorted fisheye views\n";
        return 1;
    }
    if (config.undistort_only)
    {
        std::cout << "undistorted fisheye views written to " << (output / "undistorted") << "\n";
        return 0;
    }
    if (config.subimage_match_only && !config.pair_test_only)
    {
        if (loaded_frames < 2 ||
            !writeSubimageMatches(output, frames[0], frames[views_per_frame],
                                  use_cam0 ? "cam0" : "cam1") ||
            (!single_camera &&
             !writeSubimageMatches(output, frames[1], frames[views_per_frame + 1], "cam1")))
        {
            std::cerr << "failed to write subimage matching diagnostics\n";
            return 1;
        }
        std::cout << "subimage matching diagnostics written to "
                  << (output / "subimage_matches") << "\n";
        return 0;
    }
    frame_ptrs.resize(frames.size());
    for (size_t index = 0; index < frames.size(); ++index)
        frame_ptrs[index] = &frames[index];
    multiFishStageStarted(FASTSFM_LYJ::MultiFishStage::LoadDataset, "load dataset");
    multiFishStageFinished(FASTSFM_LYJ::MultiFishStage::LoadDataset, true, "dataset loaded");

    ProcessorTex::Options options;
    options.output_directory = output.string();
    options.sequence_window = sequence_window;
    options.feature_type = config.feature_type;
    options.descriptor_type = config.descriptor_type;
    options.aliked = config.aliked;
    if (isAliked(config.feature_type) && config.aliked.guided)
    {
        options.pre_tcws.reserve(frames.size());
        for (const auto& frame : frames)
            options.pre_tcws.push_back(frame.getTcw());
    }
    options.sequence_only = true;
    options.mesh = nullptr;
    ProcessorTex processor(nullptr, options);

    if (config.dump_pairs_only)
    {
        std::vector<std::vector<bool>> pair_data;
        if (!processor.generatPairsTex(frame_ptrs, pair_data)) return 1;
        size_t pair_count = 0;
        for (size_t i = 0; i < pair_data.size(); ++i)
            for (size_t j = i + 1; j < pair_data[i].size(); ++j)
                if (pair_data[i][j]) ++pair_count;
        std::cout << "pairs dumped: " << pair_count
                  << " (frames=" << pair_data.size() << ", pairs.bin)\n";
        return 0;
    }

    std::vector<MatchDataTex> matches;
    std::vector<MatchDataTexAbr*> match_ptrs;
    int prior_rotation_rejected = 0;
    // Keyframe selection state (filled before pair generation, used again by
    // the texture-mesh alignment block after matching).
    std::vector<FrameDataTex*> keyframe_view_ptrs;
    std::unique_ptr<COMMON_LYJ::Projector> keyframe_projector;
    bool keyframes_selected = false;
    if (!config.colmap_matches_dir.empty())
    {
        matches.reserve(10000);
        match_ptrs.reserve(matches.capacity());
        if (!loadColmapMatches(config.colmap_matches_dir, frames, matches, match_ptrs,
                               config.max_prior_rotation_angle_deg, prior_rotation_rejected))
        {
            std::cerr << "failed to load colmap matches from " << config.colmap_matches_dir << "\n";
            return 1;
        }
    }
    else if (!config.lightglue_dir.empty())
    {
        matches.reserve(20000);
        match_ptrs.reserve(matches.capacity());
        if (!loadLightGlueMatches(config.lightglue_dir, frames, matches, match_ptrs))
        {
            std::cerr << "failed to load lightglue matches from " << config.lightglue_dir << "\n";
            return 1;
        }
        // Our geometric filter runs on the imported raw matches, unchanged.
        int filter_index = 0;
        for (MatchDataTexAbr* match_ptr : match_ptrs)
        {
            if (filter_index % 5000 == 0)
                std::cout << "[lightglue-filter] pair " << filter_index
                          << "/" << match_ptrs.size() << std::endl;
            ++filter_index;
            auto* match = static_cast<MatchDataTex*>(match_ptr);
            uint32_t view_a = 0, view_b = 0;
            MatchDataAbr::uint64toTwoUint32(match->id, view_a, view_b);
            MatcherTex::filerMatches(frame_ptrs[view_a], frame_ptrs[view_b], match,
                                     config.center_match_fraction);
            if (config.prior_epipolar_threshold > 0.0)
                filterMatchesByPriorEpipolar(*match,
                    *static_cast<FrameDataTex*>(frame_ptrs[view_a]),
                    *static_cast<FrameDataTex*>(frame_ptrs[view_b]),
                    config.prior_epipolar_threshold);
            if (rejectByPriorRotation(*match,
                    *static_cast<FrameDataTex*>(frame_ptrs[view_a]),
                    *static_cast<FrameDataTex*>(frame_ptrs[view_b]),
                    config.max_prior_rotation_angle_deg))
                ++prior_rotation_rejected;
        }
    }
    else
    {
    multiFishStageStarted(FASTSFM_LYJ::MultiFishStage::FeatureExtraction, "feature extraction");
    const char* backend = "SIFT";
    switch (config.feature_type)
    {
    case FeatureType::Orb: backend = "ORB"; break;
    case FeatureType::AlikedT16: backend = "ALIKED T16"; break;
    case FeatureType::AlikedN16: backend = "ALIKED N16"; break;
    case FeatureType::SiftGpu:
#ifdef SLAM_LYJ_WITH_SIFTGPU
        backend = "SIFT GPU";
#else
        std::cout << "[multi-fish] SIFT GPU unavailable, using OpenCV SIFT\n";
#endif
        break;
    case FeatureType::Sift: break;
    }
    std::cout << "[multi-fish] feature=" << backend << ", views=" << frames.size() << "\n";
    if (!processor.extractFeaturesTex(frame_ptrs))
    {
        multiFishStageFinished(FASTSFM_LYJ::MultiFishStage::FeatureExtraction, false, "feature extraction failed");
        return 1;
    }
    const auto& desc = frames.front().orbDescriptors;
    std::cout << "[multi-fish] first view: " << desc.rows << " features, descriptor="
              << desc.cols << (desc.type() == CV_8U ? " bytes" : " floats") << "\n";
    if (!FASTSFM_LYJ::writeFeatureBin((output / "features.bin").string(), makeFeatureRecords(frames, single_camera, use_cam0)))
        std::cerr << "[multi-fish] failed to write features.bin\n";
    multiFishStageFinished(FASTSFM_LYJ::MultiFishStage::FeatureExtraction, true, "features extracted");
    if (config.pair_test_only)
    {
        if (config.test_frame_a < 0 || config.test_frame_b < 0 || config.test_frame_a >= loaded_frames ||
            config.test_frame_b >= loaded_frames || config.test_frame_a == config.test_frame_b)
        {
            std::cerr << "test frame ids must be distinct and within loaded range\n";
            return 1;
        }
        const size_t left_a = static_cast<size_t>(views_per_frame * config.test_frame_a);
        const size_t left_b = static_cast<size_t>(views_per_frame * config.test_frame_b);
        const size_t right_a = left_a + 1;
        const size_t right_b = left_b + 1;
        const fs::path pair_output = output /
            ("pair_test_" + std::to_string(config.test_frame_a) + "_" + std::to_string(config.test_frame_b));
        fs::create_directories(pair_output);
        auto testCameraPair = [&](size_t view_a, size_t view_b, const std::string& name,
                                  size_t& raw_count, size_t& inlier_count) -> bool
        {
            std::vector<MatchDataTex> pair(1);
            MatchDataTex& match = pair.front();
            MatchDataAbr::twoUint32toUint64(
                static_cast<uint32_t>(view_a), static_cast<uint32_t>(view_b), match.id);
            if (!processor.matchDescriptorPairs(frame_ptrs, pair, false)) return false;
            raw_count = match.orbMatches.size();
            const fs::path side_output = pair_output / name;
            fs::create_directories(side_output);
            size_t finite_count = 0;
            size_t positive_depth_count = 0;
            const bool triangulation_ok = writePriorEssentialTriangulation(
                side_output, frames[view_a], frames[view_b], match.orbMatches,
                0.02, inlier_count, finite_count, positive_depth_count);
            std::ofstream pair_details(side_output / "pair_match_summary.txt");
            if (pair_details.is_open())
            {
                pair_details << "frame_a " << frames[view_a].frameId << "\n";
                pair_details << "frame_b " << frames[view_b].frameId << "\n";
                pair_details << "raw_matches " << raw_count << "\n";
                pair_details << "prior_essential_inliers " << inlier_count << "\n";
                pair_details << "finite_ray_intersections " << finite_count << "\n";
                pair_details << "positive_depth_intersections_diagnostic_only "
                             << positive_depth_count << "\n";
            }
            return triangulation_ok &&
                writeSubimageMatches(side_output, frames[view_a], frames[view_b], name);
        };
        size_t left_raw = 0, left_inliers = 0, right_raw = 0, right_inliers = 0;
        if (!testCameraPair(left_a, left_b, use_cam0 ? "cam0" : "cam1",
                            left_raw, left_inliers) ||
            (!single_camera &&
             !testCameraPair(right_a, right_b, "cam1", right_raw, right_inliers)))
        {
            std::cerr << "failed to write arbitrary frame-pair diagnostics\n";
            return 1;
        }
        std::ofstream pair_summary(pair_output / "pair_summary.txt");
        if (pair_summary.is_open())
        {
            pair_summary << "frame_a " << config.test_frame_a << "\nframe_b " << config.test_frame_b << "\n";
            pair_summary << "cam0_raw_matches " << left_raw << "\n";
            pair_summary << "cam0_prior_essential_inliers " << left_inliers << "\n";
            if (!single_camera)
            {
                pair_summary << "cam1_raw_matches " << right_raw << "\n";
                pair_summary << "cam1_prior_essential_inliers " << right_inliers << "\n";
            }
        }
        std::cout << "pair test finished: frameId=" << config.test_frame_a << " vs " << config.test_frame_b
                  << ", " << (use_cam0 ? "cam0" : "cam1")
                  << "(raw/inliers)=" << left_raw << "/" << left_inliers;
        if (!single_camera)
            std::cout << ", cam1(raw/inliers)=" << right_raw << "/" << right_inliers;
        std::cout << ", output=" << pair_output << "\n";
        return 0;
    }

    std::vector<std::vector<bool>> pair_data;
    // ---- keyframe selection by visible-face projection overlap ----
    // Runs BEFORE pair generation: only keyframes take part in the joint
    // optimisation, and pairs are generated only between keyframes or between
    // a non-keyframe and (one of) its reference keyframes (its ref group).
    keyframe_view_ptrs.reserve(frame_ptrs.size());
    for (FrameDataTexAbr* frame : frame_ptrs)
        keyframe_view_ptrs.push_back(static_cast<FrameDataTex*>(frame));
    keyframes_selected = false;
    if (config.texture_mesh_align)
    {
        if (!keyframe_view_ptrs.empty() && keyframe_view_ptrs[0] != nullptr &&
            keyframe_view_ptrs[0]->cam != nullptr)
            keyframe_projector = std::make_unique<COMMON_LYJ::Projector>(
                &texture_mesh, keyframe_view_ptrs[0]->cam.get(), 1);
        if (keyframe_projector && keyframe_projector->valid())
        {
            FASTSFM_LYJ::TextureMeshKeyframes::KeyframeSelectorOptions keyframe_options;
            keyframe_options.overlap_threshold =
                FASTSFM_LYJ::TextureMeshKeyframes::configuredOverlap(config.texture_mesh_keyframe_overlap);
            keyframe_options.max_refs = config.texture_mesh_keyframe_max_refs;
            FASTSFM_LYJ::TextureMeshKeyframes::KeyframeSelector selector(keyframe_options);
            selector.selectFrames(keyframe_view_ptrs, *keyframe_projector);
            keyframes_selected = true;
        }
        else
        {
            keyframe_projector.reset();
            for (FrameDataTex* frame : keyframe_view_ptrs)
                frame->isKeyframe = true;
            std::cerr << "[texture-mesh-keyframes] GPU projector unavailable; falling back to all views\n";
        }
    }
    multiFishStageStarted(FASTSFM_LYJ::MultiFishStage::PairGeneration, "pair generation");
    if (!processor.generatPairsTex(frame_ptrs, pair_data)) return 1;
    if (config.texture_mesh_align && keyframes_selected)
        FASTSFM_LYJ::TextureMeshKeyframes::filterPairsForKeyframes(keyframe_view_ptrs, pair_data);
    multiFishStageFinished(FASTSFM_LYJ::MultiFishStage::PairGeneration, true, "pairs generated");
    multiFishStageStarted(FASTSFM_LYJ::MultiFishStage::Matching, "feature matching");
    for (size_t first = 0; first < pair_data.size(); ++first)
        for (size_t second = first + 1; second < pair_data.size(); ++second)
            if (pair_data[first][second])
            {
                matches.emplace_back();
                MatchDataAbr::twoUint32toUint64(static_cast<uint32_t>(first),
                    static_cast<uint32_t>(second), matches.back().id);
            }

    // Texture-mesh alignment mode keeps the geometric match verification but
    // with relaxed thresholds (initial poses are only approximate).
    if (!processor.matchDescriptorPairs(frame_ptrs, matches, true,
                                        config.center_match_fraction, callbacks.should_stop,
                                        config.texture_mesh_align))
    {
        const bool stopped = callbacks.should_stop && callbacks.should_stop();
        multiFishStageFinished(FASTSFM_LYJ::MultiFishStage::Matching, false,
                               stopped ? "stopped" : "feature matching failed");
        return 1;
    }
    match_ptrs.reserve(matches.size());
    for (auto& match : matches)
    {
        match_ptrs.push_back(&match);
        uint32_t first, second;
        MatchDataAbr::uint64toTwoUint32(match.id, first, second);
        // In texture-mesh alignment mode the prior-based checks use relaxed
        // thresholds (the poses will be refined by the joint optimisation).
        const double epipolar_threshold = config.prior_epipolar_threshold > 0.0
            ? config.prior_epipolar_threshold * (config.texture_mesh_align ? 2.0 : 1.0) : 0.0;
        const double rotation_angle_deg = config.max_prior_rotation_angle_deg * (config.texture_mesh_align ? 2.0 : 1.0);
        if (epipolar_threshold > 0.0)
            filterMatchesByPriorEpipolar(match, frames[first], frames[second], epipolar_threshold);
        if (rejectByPriorRotation(match, frames[first], frames[second], rotation_angle_deg))
            ++prior_rotation_rejected;
    }
    }
    std::cout << "prior-rotation check: rejected pairs=" << prior_rotation_rejected
              << " (max angle deg=" << config.max_prior_rotation_angle_deg << ")\n";
    if (!FASTSFM_LYJ::writeMatchBin((output / "matches.bin").string(),
                                    static_cast<int>(frames.size()), makeMatchRecords(matches)))
        std::cerr << "[multi-fish] failed to write matches.bin\n";
    multiFishStageFinished(FASTSFM_LYJ::MultiFishStage::Matching, true, "matching finished");
    writeRigInfo(output, tlr, single_camera);
    if (config.prior_only)
    {
        std::cout << "prior-pose triangulation finished; optimization skipped\n";
        return 0;
    }

    if (config.prior_pose_init && (config.prior_perturb_rot_deg > 0.0 || config.prior_perturb_trans_m > 0.0))
    {
        perturbPriorPoses(frames, config.prior_perturb_rot_deg, config.prior_perturb_trans_m);
        // Export the perturbed (pre-optimization) poses for diagnostics.
        const fs::path perturbed_dir = output / "perturbed_Tcws";
        fs::create_directories(perturbed_dir, error);
        for (const MultiFrameDataTex& frame : frames)
        {
            if (frame.cameraRig == nullptr ||
                frame.subTexId != frame.cameraRig->mainCameraId)
                continue;
            writePose(perturbed_dir / ("tcw_" + std::to_string(frame.frameId) + ".txt"),
                      frame.getTcw());
        }
    }

    ReconstructorTex reconstructor;
    reconstructor.setFastMap(config.fastmap);
    reconstructor.setOptimizeRigExtrinsics(config.optimize_rig_extrinsics);
    reconstructor.setFastLongTrackTriangulation(config.fast_long_track_triangulation);
    reconstructor.setStageCallback([&callbacks](int stage, const std::string& name) {
        if (callbacks.reconstruction_stage)
            callbacks.reconstruction_stage(stage, name);
    });
    reconstructor.setStopCallback([&callbacks]() {
        return callbacks.should_stop &&
               callbacks.should_stop();
    });
    reconstructor.setArtifactCallback([&](int stage,
                                          const std::vector<FrameDataTex*>& stage_frames,
                                          const std::vector<std::shared_ptr<Landmark>>& stage_landmarks) {
        if (stage >= 3 && stage <= 5)
        {
            const char* name = stage == 3 ? "poses_init.bin"
                              : stage == 4 ? "poses_rotation.bin"
                                           : "poses_translation.bin";
            if (!FASTSFM_LYJ::writePoseBin((output / name).string(),
                                           makePoseRecords(stage_frames)))
                std::cerr << "[multi-fish] failed to write " << name << "\n";
        }
        if (callbacks.map_updated)
            callbacks.map_updated(stage_frames, stage_landmarks);
        if (callbacks.reconstruction_stage_finished)
            callbacks.reconstruction_stage_finished(stage);
    });
    if (config.prior_pose_init)
    {
        // Keep the pre-BA poses for the viewer's "initialisation" layer.
        if (!FASTSFM_LYJ::writePoseBin((output / "poses_init.bin").string(), makePoseRecords(frames)))
            std::cerr << "[multi-fish] failed to write poses_init.bin\n";
    }
    if (config.texture_mesh_align)
    {
        // Joint texture-mesh pose optimisation: use the loaded Tcws as the
        // initial poses and refine them on the mesh with the raw matches.
        // By default keep the rig: sub-cameras stay rigidly attached to their
        // main camera (one shared main-camera pose variable + calibrated
        // T_main_sub in the texture-mesh depth factor).  Only when the caller
        // asks to optimise the rig extrinsics do we drop that link and treat
        // every view as an independent camera.
        if (config.optimize_rig_extrinsics)
        {
            for (MultiFrameDataTex& frame : frames)
            {
                if (frame.cameraRig != nullptr && frame.fixedRig)
                {
                    frame.Tcw = frame.getTcw();
                    frame.fixedRig = false;
                }
            }
        }
        // Keep the inlier masks produced by the (relaxed) geometric match
        // verification: only those matches go to the joint optimisation.
        const FASTSFM_LYJ::MeshKeypointDepth texture_depth_caster(texture_mesh);
        std::vector<FrameDataTex*> texture_frames;
        texture_frames.reserve(frame_ptrs.size());
        for (FrameDataTexAbr* frame : frame_ptrs)
            texture_frames.push_back(static_cast<FrameDataTex*>(frame));
        std::vector<MatchDataTex*> texture_matches;
        texture_matches.reserve(matches.size());
        for (MatchDataTex& match : matches)
            texture_matches.push_back(&match);
        OptimizerTex::TextureMeshJointOptions texture_options;
        texture_options.max_iter = 10;
        texture_options.reprojection_weight = 1.0;
        texture_options.plane_weight = 1.0;
        texture_options.robust_scale = 1.0;
        texture_options.bidirectional_matches = false;
        texture_options.update_depth_from_mesh_each_iteration = true;
        texture_options.remap_depth_from_mesh = [&texture_depth_caster, &texture_frames]() {
            for (FrameDataTex* frame : texture_frames)
                texture_depth_caster.fill(*frame);
        };
        // Keyframe flags were set before pair generation (overlap selector);
        // build the keyframe-only frame / match arrays from them here.
        FASTSFM_LYJ::TextureMeshKeyframes::Selection keyframe_selection =
            FASTSFM_LYJ::TextureMeshKeyframes::buildSelectionFromKeyframes(texture_frames, texture_matches);
        OptimizerTex::TextureMeshJointResult texture_result;
        std::cout << "[texture-mesh-align] frames=" << texture_frames.size()
                  << " matches=" << texture_matches.size()
                  << " keyframes=" << keyframe_selection.key_frames.size()
                  << " keymatches=" << keyframe_selection.key_matches.size() << "\n";
        if (!OptimizerTex::optimizeTextureMeshJoint(&texture_mesh, keyframe_selection.key_frames,
                                                    keyframe_selection.key_matches,
                                                    texture_options, &texture_result))
        {
            std::cerr << "[texture-mesh-align] optimisation failed\n";
            multiFishStageFinished(FASTSFM_LYJ::MultiFishStage::Reconstruction, false,
                                   "texture mesh alignment failed");
            return 1;
        }
        std::cout << "[texture-mesh-align] iterations=" << texture_result.iterations
                  << " observations=" << texture_result.observation_count
                  << " final_error=" << texture_result.final_error << "\n";
        if (keyframe_selection.filtered)
        {
            // Re-generate the keyframe keypoint depth / face ids with the GPU
            // projector (same path / convention as the optimiser iterations),
            // then the world-space face normals from the new face ids.
            {
                const std::vector<std::vector<uint32_t>> no_face_subset;
                SLAM_LYJ_Tex::ExtractorTex::generate3DInfoSparse(
                    keyframe_projector.get(), keyframe_selection.key_frames, 1, no_face_subset);
            }
            FASTSFM_LYJ::TextureMeshKeyframes::refreshKeyframeNormals(texture_frames, texture_mesh);
            const FASTSFM_LYJ::TextureMeshKeyframes::PnpStats pnp =
                FASTSFM_LYJ::TextureMeshKeyframes::refineNonKeyframesByPnp(
                    texture_frames, texture_matches, 0);
            std::cout << "[texture-mesh-keyframes] keyframes=" << keyframe_selection.key_frames.size()
                      << "/" << texture_frames.size() << " pnp_groups=" << pnp.groups
                      << " pnp_solved=" << pnp.solved << " pnp_failed=" << pnp.failed
                      << " pnp_correspondences=" << pnp.correspondences
                      << " pnp_mean_reproj_px=" << pnp.mean_reprojection_error << "\n";
        }
        if (!FASTSFM_LYJ::writePoseBin((output / "poses_texture_mesh.bin").string(),
                                       makePoseRecords(frames)))
            std::cerr << "[texture-mesh-align] failed to write poses_texture_mesh.bin\n";
        // Same outputs as texture_mesh_joint.cpp and, like that flow, stop
        // after the joint optimisation: no triangulation or BA afterwards.
        std::vector<FrameDataTex> texture_pose_frames;
        texture_pose_frames.reserve(frames.size());
        for (const MultiFrameDataTex& frame : frames)
        {
            // Slicing to FrameDataTex drops MultiFrameDataTex::getTcw(), so the
            // stored Tcw field (the shared main-camera pose when fixedRig is
            // true) would be written for the sub-camera views as well.  Copy the
            // effective per-view pose instead.
            FrameDataTex pose_frame = static_cast<const FrameDataTex&>(frame);
            pose_frame.Tcw = frame.getTcw();
            texture_pose_frames.push_back(std::move(pose_frame));
        }
        TexDataIo::writeGlobalPoses(
            (output / "globalPoses_texture_mesh_joint.txt").string(),
            texture_pose_frames, "[texture-mesh-align]");
        const fs::path rt_output = output / "textureMeshJointOptimization_rt";
        fs::create_directories(rt_output, error);
        for (size_t i = 0; i < texture_pose_frames.size(); ++i)
        {
            std::ofstream out(rt_output / ("rt_" + std::to_string(i) + ".txt"));
            const COMMON_LYJ::Pose3D& pose = texture_pose_frames[i].getTcw();
            const Eigen::Matrix3d Rcw = pose.getR();
            const Eigen::Vector3d tcw = pose.gett();
            out << std::setprecision(17);
            out << Rcw(0, 0) << " " << Rcw(0, 1) << " " << Rcw(0, 2) << " " << tcw(0) << "\n";
            out << Rcw(1, 0) << " " << Rcw(1, 1) << " " << Rcw(1, 2) << " " << tcw(1) << "\n";
            out << Rcw(2, 0) << " " << Rcw(2, 1) << " " << Rcw(2, 2) << " " << tcw(2) << "\n";
            out << "0 0 0 1\n";
        }
        std::cout << "[texture-mesh-align] finished; poses written to "
                     "globalPoses_texture_mesh_joint.txt / textureMeshJointOptimization_rt\n";
        return 0;
    }
    multiFishStageStarted(FASTSFM_LYJ::MultiFishStage::Reconstruction, "reconstruction");
    const bool reconstruct_ok = config.prior_pose_init
        ? reconstructor.reconstructWithPriorPoses(frame_ptrs, match_ptrs)
        : reconstructor.reconstructRelativePoseAlignedOnly(frame_ptrs, match_ptrs);
    if (!reconstruct_ok)
    {
        multiFishStageFinished(FASTSFM_LYJ::MultiFishStage::Reconstruction, false, "reconstruction failed");
        std::cerr << "multi-camera sparse reconstruction failed after feature/match dump\n";
        return 1;
    }
    multiFishStageFinished(FASTSFM_LYJ::MultiFishStage::Reconstruction, true, "reconstruction finished");

    // Final-stage artifacts for the Qt viewer.
    {
        if (!FASTSFM_LYJ::writePoseBin((output / "poses_optimized.bin").string(),
                                       makePoseRecords(frames)))
            std::cerr << "[multi-fish] failed to write poses_optimized.bin\n";
        std::vector<Eigen::Vector3f> points;
        points.reserve(reconstructor.getLandMarks().size());
        for (const auto& landmark : reconstructor.getLandMarks())
        {
            if (!landmark || !std::isfinite(landmark->position.x) ||
                !std::isfinite(landmark->position.y) ||
                !std::isfinite(landmark->position.z))
                continue;
            points.emplace_back(static_cast<float>(landmark->position.x),
                                static_cast<float>(landmark->position.y),
                                static_cast<float>(landmark->position.z));
        }
        if (!FASTSFM_LYJ::writePointBin((output / "points_optimized.bin").string(), points))
            std::cerr << "[multi-fish] failed to write points_optimized.bin\n";
    }
    if (!writeReconstructionCalibration(output, left_params, right_params, tlr,
                                        frames, loaded_frames, single_camera))
    {
        std::cerr << "failed to write multi-camera calibration/poses to output\n";
        return 1;
    }
    if (callbacks.should_stop && callbacks.should_stop())
    {
        std::cout << "[multi-fish] stop requested after reconstruction\n";
        return 1;
    }
    const auto colmap_start = std::chrono::steady_clock::now();
    const fs::path colmap_output = output / "colmap";
    if (!writeColmapModel(colmap_output, frames, reconstructor.getLandMarks(),
                          use_cam0 ? "images/cam0" : "images/cam1", "images/cam1"))
    {
        std::cerr << "failed to write colmap model to " << colmap_output << "\n";
        return 1;
    }
    std::cout << "[multi-fish] write colmap "
              << std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now() - colmap_start).count()
              << " ms\n";
    std::cout << "multi-camera sparse reconstruction finished: frames=" << loaded_frames
              << ", views=" << frames.size() << ", output=" << output
              << ", colmap=" << colmap_output << "\n";
    return 0;
}
