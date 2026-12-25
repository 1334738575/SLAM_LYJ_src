#include "reconstructorTex.h"
#include "FastMapTracks.h"
#include "pipeline/tex_data_io.h"
#include "optimizerImp/optimizerTex.h"
#include "matcher/matcherTex.h"
#include "ImageCommon/TexCorrespondGraph.h"
#include "keydrive/Optimizer/optimizerAbr.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <Eigen/SVD>
#include <cmath>
#include <deque>
#include <fstream>
#include <iterator>
#include <memory>
#include <queue>
#include <thread>

#include "common/Timer.h"
#include "common/ThreadPool.h"
#include "base/Triangler.h"

using namespace SLAM_LYJ_Abstract;
namespace SLAM_LYJ_Tex
{

    static bool isFinitePoint(const cv::Point3d& point)
    {
        return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
    }

    // Relative reconstruction has an arbitrary gauge. Align it back to the
    // prior camera trajectory so the initial and optimized poses stay in the
    // same world frame as Tcws.
    static bool alignPosesToPrior(const std::vector<FrameDataTex*>& frames,
                                  const std::vector<COMMON_LYJ::Pose3D>& prior,
                                  bool rotation_only)
    {
        std::vector<Eigen::Vector3d> source;
        std::vector<Eigen::Vector3d> destination;
        std::vector<int> indices;
        for (int i = 0; i < static_cast<int>(frames.size()) && i < static_cast<int>(prior.size()); ++i)
        {
            if (frames[i] == nullptr || !frames[i]->registered)
                continue;
            source.push_back(COMMON_LYJ::Pose3D::center3D(frames[i]->getTcw()));
            destination.push_back(COMMON_LYJ::Pose3D::center3D(prior[static_cast<size_t>(i)]));
            indices.push_back(i);
        }
        if (indices.size() < 3)
            return false;

        Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
        double scale = 1.0;
        Eigen::Vector3d translation = Eigen::Vector3d::Zero();
        if (rotation_only)
        {
            const int seed = indices.front();
            rotation = prior[static_cast<size_t>(seed)].getR() *
                       frames[seed]->getTcw().getR().transpose();
        }
        else
        {
            Eigen::Vector3d source_mean = Eigen::Vector3d::Zero();
            Eigen::Vector3d destination_mean = Eigen::Vector3d::Zero();
            for (size_t i = 0; i < source.size(); ++i)
            {
                source_mean += source[i];
                destination_mean += destination[i];
            }
            source_mean /= static_cast<double>(source.size());
            destination_mean /= static_cast<double>(source.size());

            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            double variance = 0.0;
            for (size_t i = 0; i < source.size(); ++i)
            {
                const Eigen::Vector3d a = source[i] - source_mean;
                const Eigen::Vector3d b = destination[i] - destination_mean;
                covariance += a * b.transpose();
                variance += a.squaredNorm();
            }
            if (variance < 1e-12)
                return false;
            Eigen::JacobiSVD<Eigen::Matrix3d> svd(
                covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
            Eigen::Matrix3d correction = Eigen::Matrix3d::Identity();
            if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0)
                correction(2, 2) = -1.0;
            rotation = svd.matrixV() * correction * svd.matrixU().transpose();
            scale = (svd.singularValues().array() * correction.diagonal().array()).sum() / variance;
            if (!std::isfinite(scale) || scale <= 0.0)
                return false;
            translation = destination_mean - scale * rotation * source_mean;
        }

        for (int i : indices)
        {
            FrameDataTex* frame = frames[static_cast<size_t>(i)];
            auto* multi = dynamic_cast<MultiFrameDataTex*>(frame);
            if (multi != nullptr && multi->cameraRig != nullptr && multi->fixedRig &&
                multi->subTexId != multi->cameraRig->mainCameraId)
                continue;
            const COMMON_LYJ::Pose3D current = frame->getTcw();
            const Eigen::Vector3d center =
                rotation_only ? COMMON_LYJ::Pose3D::center3D(current)
                              : scale * rotation * COMMON_LYJ::Pose3D::center3D(current) + translation;
            Eigen::Matrix3d new_rotation = rotation * current.getR();
            if (rotation_only)
            {
                new_rotation = rotation * current.getR();
                frame->setTcw(COMMON_LYJ::Pose3D(new_rotation, current.gett()));
            }
            else
            {
                frame->setTcw(COMMON_LYJ::Pose3D(new_rotation, -new_rotation * center));
            }
        }
        synchronizeMultiCameraRigPoses(frames);
        return true;
    }
    static bool hasPositiveDepth(const COMMON_LYJ::Pose3D& Tcw, const cv::Point3d& point,
        const COMMON_LYJ::CameraModule* camera = nullptr)
    {
        const Eigen::Vector3d x_cam = Tcw * Eigen::Vector3d(point.x, point.y, point.z);
        return camera != nullptr && camera->getType() == COMMON_LYJ::FISHEYE
            ? x_cam.norm() > 1e-6
            : x_cam(2) > 1e-6;
    }
    static cv::Point2d projectPoint(const COMMON_LYJ::CameraModule& cam,
        const COMMON_LYJ::Pose3D& Tcw,
        const cv::Point3d& point)
    {
        const Eigen::Vector3d x_cam = Tcw * Eigen::Vector3d(point.x, point.y, point.z);
        Eigen::Vector2d uv;
        cam.world2Image(x_cam, uv);
        return cv::Point2d(uv(0), uv(1));
    }
    static double reprojectionError(const COMMON_LYJ::CameraModule& cam,
        const COMMON_LYJ::Pose3D& Tcw,
        const cv::Point3d& point,
        const cv::Point2f& observation)
    {
        if (!isFinitePoint(point))
        {
            return std::numeric_limits<double>::infinity();
        }
        if (!hasPositiveDepth(Tcw, point, &cam))
        {
            return std::numeric_limits<double>::infinity();
        }

        const cv::Point2d projected = projectPoint(cam, Tcw, point);
        const cv::Point2d diff = projected - cv::Point2d(observation.x, observation.y);
        return diff.x * diff.x + diff.y * diff.y;
    }

    static cv::Point3d triangulatePair(
        const COMMON_LYJ::CameraModule& camera_a,
        const COMMON_LYJ::Pose3D& tcw_a,
        const cv::Point2f& pixel_a,
        const COMMON_LYJ::CameraModule& camera_b,
        const COMMON_LYJ::Pose3D& tcw_b,
        const cv::Point2f& pixel_b)
    {
        const std::vector<Eigen::Vector2d> observations{
            Eigen::Vector2d(pixel_a.x, pixel_a.y),
            Eigen::Vector2d(pixel_b.x, pixel_b.y)};
        const std::vector<COMMON_LYJ::Pose3D> poses{tcw_a, tcw_b};
        const std::vector<const COMMON_LYJ::CameraModule*> cameras{
            &camera_a, &camera_b};
        Eigen::Vector3d point;
        COMMON_LYJ::TrianglerPoint3D triangulator;
        if (!triangulator.runDirect(observations, poses, cameras, point) ||
            !point.allFinite())
        {
            return cv::Point3d(std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN());
        }
        return cv::Point3d(point.x(), point.y(), point.z());
    }
    static cv::Point3d cameraCenter(const COMMON_LYJ::Pose3D& Tcw)
    {
        const Eigen::Vector3d center = COMMON_LYJ::Pose3D::center3D(Tcw);
        return cv::Point3d(center(0), center(1), center(2));
    }
    static double triangulationParallaxCosine(const COMMON_LYJ::Pose3D& Tcw_a,
        const COMMON_LYJ::Pose3D& Tcw_b,
        const cv::Point3d& point)
    {
        const cv::Point3d center_a = cameraCenter(Tcw_a);
        const cv::Point3d center_b = cameraCenter(Tcw_b);
        const cv::Vec3d ray_a(point.x - center_a.x, point.y - center_a.y, point.z - center_a.z);
        const cv::Vec3d ray_b(point.x - center_b.x, point.y - center_b.y, point.z - center_b.z);
        const double denom = cv::norm(ray_a) * cv::norm(ray_b);
        if (denom < 1e-9)
        {
            return 1.0;
        }
        return ray_a.dot(ray_b) / denom;
    }

    static bool hasSufficientTriangulationAngle(
        const Landmark& landmark,
        const std::vector<FrameDataTex*>& frames,
        double min_angle_deg)
    {
        if (!isFinitePoint(landmark.position) || landmark.observations.size() < 2)
        {
            return false;
        }
        const double max_allowed_cos = std::cos(min_angle_deg * CV_PI / 180.0);
        double best_cos = 1.0;
        int valid_observations = 0;
        for (int i = 0; i < static_cast<int>(landmark.observations.size()); ++i)
        {
            const int view_i = landmark.observations[i].first;
            if (view_i < 0 ||
                view_i >= static_cast<int>(frames.size()) ||
                frames[view_i] == nullptr ||
                !frames[view_i]->registered ||
                !hasPositiveDepth(frames[view_i]->getTcw(), landmark.position, frames[view_i]->cam.get()))
            {
                continue;
            }
            ++valid_observations;
            for (int j = i + 1; j < static_cast<int>(landmark.observations.size()); ++j)
            {
                const int view_j = landmark.observations[j].first;
                if (view_j < 0 ||
                    view_j >= static_cast<int>(frames.size()) ||
                    frames[view_j] == nullptr ||
                    !frames[view_j]->registered ||
                    !hasPositiveDepth(frames[view_j]->getTcw(), landmark.position, frames[view_j]->cam.get()))
                {
                    continue;
                }
                best_cos = std::min(best_cos, triangulationParallaxCosine(
                    frames[view_i]->getTcw(), frames[view_j]->getTcw(), landmark.position));
            }
        }
        return valid_observations >= 2 && best_cos <= max_allowed_cos;
    }

    struct InitialPairTriangulationStats
    {
        int valid_points = 0;
        double median_parallax_deg = 0.0;
        std::vector<cv::DMatch> usable_matches;
        std::vector<cv::Point3d> usable_points;
    };

    static int ransacFilterLandmarkObservations(Landmark& landmark, std::vector<FrameDataTex*>& frames);
    static int deleteLandmark(Landmark& landmark, std::vector<FrameDataTex*>& frames);
    static bool addObservationToLandmarkUnchecked(
        Landmark& lmk,
        FrameDataTex& frame,
        int keypoint_id,
        std::set<int>* modified_landmark_ids = nullptr);
    static int mergeLandmarkUnchecked(
        std::vector<FrameDataTex*>& frames,
        std::vector<std::shared_ptr<Landmark>>& landmarks,
        int dst_landmark_id,
        int src_landmark_id,
        std::set<int>* modified_landmark_ids = nullptr);

    static bool addObservationToLandmark(
        Landmark& lmk,
        FrameDataTex& frame,
        int keypoint_id,
        std::set<int>* modified_landmark_ids = nullptr)
    {
        if (frame.keypoint_to_landmark[keypoint_id] >= 0)
        {
            return frame.keypoint_to_landmark[keypoint_id] == lmk.id;
        }

        const double error = reprojectionError(*frame.cam,
            frame.getTcw(),
            lmk.position,
            frame.orbKeypoints[keypoint_id].pt);
        if (!std::isfinite(error) || error > 4.0)
        {
            return false;
        }

        frame.keypoint_to_landmark[keypoint_id] = lmk.id;
        lmk.observations.emplace_back(frame.id, keypoint_id);
        if (modified_landmark_ids != nullptr && lmk.id >= 0)
        {
            modified_landmark_ids->insert(static_cast<int>(lmk.id));
        }
        return true;
    }

    static int deleteLandmark(Landmark& landmark, std::vector<FrameDataTex*>& frames)
    {
        int removed_count = 0;
        for (const auto& observation : landmark.observations)
        {
            const int view_id = observation.first;
            const int keypoint_id = observation.second;
            if (view_id >= 0 &&
                view_id < static_cast<int>(frames.size()) &&
                frames[view_id] != nullptr &&
                keypoint_id >= 0 &&
                keypoint_id < static_cast<int>(frames[view_id]->keypoint_to_landmark.size()) &&
                frames[view_id]->keypoint_to_landmark[keypoint_id] == landmark.id)
            {
                frames[view_id]->keypoint_to_landmark[keypoint_id] = -1;
                ++removed_count;
            }
        }
        landmark.observations.clear();
        landmark.position = cv::Point3d(
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::quiet_NaN());
        return removed_count;
    }

    static int ransacFilterLandmarkObservations(Landmark& landmark, std::vector<FrameDataTex*>& frames)
    {
        constexpr double kMaxRansacReprojectionSqError = 4.0;
        constexpr double kMaxTriangulationParallaxCosine = 0.9995;
        if (landmark.observations.size() <= 5)
        {
            return 0;
        }

        struct ObservationRef
        {
            int view_id = -1;
            int keypoint_id = -1;
            cv::Point2f uv;
        };

        std::vector<ObservationRef> observations;
        observations.reserve(landmark.observations.size());
        for (const auto& observation : landmark.observations)
        {
            const int view_id = observation.first;
            const int keypoint_id = observation.second;
            if (view_id < 0 ||
                view_id >= static_cast<int>(frames.size()) ||
                frames[view_id] == nullptr ||
                !frames[view_id]->registered ||
                keypoint_id < 0 ||
                keypoint_id >= static_cast<int>(frames[view_id]->orbKeypoints.size()))
            {
                continue;
            }
            observations.push_back({ view_id, keypoint_id, frames[view_id]->orbKeypoints[keypoint_id].pt });
        }
        if (observations.size() < 2)
        {
            return deleteLandmark(landmark, frames);
        }
        if (observations.size() <= 5)
        {
            return 0;
        }

        int best_inliers = 0;
        cv::Point3d best_point = landmark.position;
        std::vector<unsigned char> best_mask(observations.size(), 0);
        for (int i = 0; i < static_cast<int>(observations.size()); ++i)
        {
            for (int j = i + 1; j < static_cast<int>(observations.size()); ++j)
            {
                FrameDataTex* frame_i = frames[observations[i].view_id];
                FrameDataTex* frame_j = frames[observations[j].view_id];
                const cv::Point3d point = triangulatePair(
                    *frame_i->cam, frame_i->getTcw(), observations[i].uv,
                    *frame_j->cam, frame_j->getTcw(), observations[j].uv);
                if (!isFinitePoint(point) ||
                    !hasPositiveDepth(frame_i->getTcw(), point, frame_i->cam.get()) ||
                    !hasPositiveDepth(frame_j->getTcw(), point, frame_j->cam.get()) ||
                    triangulationParallaxCosine(
                        frame_i->getTcw(), frame_j->getTcw(), point) > kMaxTriangulationParallaxCosine)
                {
                    continue;
                }

                int inliers = 0;
                std::vector<unsigned char> mask(observations.size(), 0);
                for (int k = 0; k < static_cast<int>(observations.size()); ++k)
                {
                    FrameDataTex* frame_k = frames[observations[k].view_id];
                    if (!hasPositiveDepth(frame_k->getTcw(), point, frame_k->cam.get()))
                    {
                        continue;
                    }
                    const double error = reprojectionError(*frame_k->cam, frame_k->getTcw(), point, observations[k].uv);
                    if (std::isfinite(error) && error <= kMaxRansacReprojectionSqError)
                    {
                        mask[k] = 1;
                        ++inliers;
                    }
                }
                if (inliers > best_inliers)
                {
                    best_inliers = inliers;
                    best_point = point;
                    best_mask.swap(mask);
                }
            }
        }

        if (best_inliers < 2)
        {
            const int removed_count = deleteLandmark(landmark, frames);
            std::cout << "[landmark-ransac] landmark=" << landmark.id
                << " deleted=1 removed=" << removed_count << "\n";
            return removed_count;
        }

        if (best_inliers == static_cast<int>(observations.size()))
        {
            if (isFinitePoint(best_point))
            {
                landmark.position = best_point;
            }
            return 0;
        }

        std::set<std::pair<int, int>> keep_observations;
        for (int i = 0; i < static_cast<int>(observations.size()); ++i)
        {
            if (best_mask[i] != 0)
            {
                keep_observations.emplace(observations[i].view_id, observations[i].keypoint_id);
            }
        }

        int removed_count = 0;
        std::vector<std::pair<int, int>> filtered_observations;
        filtered_observations.reserve(landmark.observations.size());
        for (const auto& observation : landmark.observations)
        {
            if (keep_observations.count(observation) > 0)
            {
                filtered_observations.push_back(observation);
                continue;
            }

            const int view_id = observation.first;
            const int keypoint_id = observation.second;
            if (view_id >= 0 &&
                view_id < static_cast<int>(frames.size()) &&
                frames[view_id] != nullptr &&
                keypoint_id >= 0 &&
                keypoint_id < static_cast<int>(frames[view_id]->keypoint_to_landmark.size()) &&
                frames[view_id]->keypoint_to_landmark[keypoint_id] == landmark.id)
            {
                frames[view_id]->keypoint_to_landmark[keypoint_id] = -1;
            }
            ++removed_count;
        }

        landmark.observations.swap(filtered_observations);
        if (landmark.observations.size() < 2)
        {
            removed_count += deleteLandmark(landmark, frames);
            std::cout << "[landmark-ransac] landmark=" << landmark.id
                << " deleted=1 removed=" << removed_count << "\n";
            return removed_count;
        }
        if (isFinitePoint(best_point))
        {
            landmark.position = best_point;
        }
        if (removed_count > 0)
        {
            std::cout << "[landmark-ransac] landmark=" << landmark.id
                << " obs_before=" << (removed_count + landmark.observations.size())
                << " obs_after=" << landmark.observations.size()
                << " removed=" << removed_count << "\n";
        }
        return removed_count;
    }

    static int filterLandmarkObservationsByReprojection(
        std::vector<FrameDataTex*>& frames,
        const std::vector<int>& landmark_ids,
        std::vector<std::shared_ptr<Landmark>>& landmarks,
        double max_squared_error)
    {
        constexpr double kMinTriangulationAngleDeg = 1.5;
        struct FilterResult
        {
            bool valid = false;
            std::vector<std::pair<int, int>> kept_observations;
            std::vector<std::pair<int, int>> removed_observations;
        };

        std::vector<FilterResult> results(landmark_ids.size());
        auto prepareFilter = [&](uint64_t begin, uint64_t end)
            {
                for (uint64_t idx = begin; idx < end; ++idx)
                {
                    const int landmark_id = landmark_ids[static_cast<int>(idx)];
                    if (landmark_id < 0 || landmark_id >= static_cast<int>(landmarks.size()) || !landmarks[landmark_id])
                    {
                        continue;
                    }

                    Landmark& landmark = *landmarks[landmark_id];
                    FilterResult& result = results[static_cast<int>(idx)];
                    result.valid = true;
                    result.kept_observations.reserve(landmark.observations.size());
                    result.removed_observations.reserve(landmark.observations.size());
                    for (int observation_index = 0; observation_index < static_cast<int>(landmark.observations.size()); ++observation_index)
                    {
                        const auto& observation = landmark.observations[observation_index];
                        const int view_id = observation.first;
                        const int keypoint_id = observation.second;
                        bool keep = false;
                        if (view_id >= 0 && view_id < static_cast<int>(frames.size()) &&
                            frames[view_id] != nullptr &&
                            frames[view_id]->registered &&
                            keypoint_id >= 0 &&
                            keypoint_id < static_cast<int>(frames[view_id]->orbKeypoints.size()))
                        {
                            const double error = reprojectionError(
                                *frames[view_id]->cam,
                                frames[view_id]->getTcw(),
                                landmark.position,
                                frames[view_id]->orbKeypoints[keypoint_id].pt);
                            keep = std::isfinite(error) && error <= max_squared_error;
                        }
                        if (keep)
                        {
                            result.kept_observations.push_back(observation);
                        }
                        else
                        {
                            result.removed_observations.push_back(observation);
                        }
                    }
                }
            };

        if (landmark_ids.size() >= 64)
        {
            const unsigned int hw = std::thread::hardware_concurrency();
            const int thread_count = static_cast<int>(std::max(1u, hw > 2 ? hw - 2 : 1u));
            COMMON_LYJ::ThreadPool thread_pool(thread_count);
            thread_pool.process(prepareFilter, 0, static_cast<uint64_t>(landmark_ids.size()));
        }
        else
        {
            prepareFilter(0, static_cast<uint64_t>(landmark_ids.size()));
        }

        int removed_count = 0;
        for (int result_index = 0; result_index < static_cast<int>(landmark_ids.size()); ++result_index)
        {
            const int landmark_id = landmark_ids[result_index];
            if (landmark_id < 0 || landmark_id >= static_cast<int>(landmarks.size()) || !landmarks[landmark_id])
            {
                continue;
            }
            Landmark& landmark = *landmarks[landmark_id];

            FilterResult& result = results[result_index];
            if (!result.valid)
            {
                continue;
            }

            for (const auto& observation : result.removed_observations)
            {
                const int view_id = observation.first;
                const int keypoint_id = observation.second;
                if (view_id >= 0 && view_id < static_cast<int>(frames.size()) &&
                    frames[view_id] != nullptr &&
                    keypoint_id >= 0 &&
                    keypoint_id < static_cast<int>(frames[view_id]->keypoint_to_landmark.size()) &&
                    frames[view_id]->keypoint_to_landmark[keypoint_id] == landmark.id)
                {
                    frames[view_id]->keypoint_to_landmark[keypoint_id] = -1;
                }
                ++removed_count;
            }
            landmark.observations.swap(result.kept_observations);
            if (landmark.observations.size() < 2)
            {
                removed_count += deleteLandmark(landmark, frames);
            }
            else if (!hasSufficientTriangulationAngle(landmark, frames, kMinTriangulationAngleDeg))
            {
                removed_count += deleteLandmark(landmark, frames);
            }
        }
        return removed_count;
    }

    static int filterLandmarkObservationsByReprojection(
        std::vector<FrameDataTex*>& frames,
        const std::vector<int>& landmark_ids,
        std::vector<Landmark*>& landmarks,
        double max_squared_error)
    {
        constexpr double kMinTriangulationAngleDeg = 1.5;
        struct FilterResult
        {
            bool valid = false;
            std::vector<std::pair<int, int>> kept_observations;
            std::vector<std::pair<int, int>> removed_observations;
        };

        std::vector<FilterResult> results(landmark_ids.size());
        auto prepareFilter = [&](uint64_t begin, uint64_t end)
            {
                for (uint64_t idx = begin; idx < end; ++idx)
                {
                    const int landmark_id = landmark_ids[static_cast<int>(idx)];
                    if (landmark_id < 0 || landmark_id >= static_cast<int>(landmarks.size()) || landmarks[landmark_id] == nullptr)
                    {
                        continue;
                    }

                    Landmark& landmark = *landmarks[landmark_id];
                    FilterResult& result = results[static_cast<int>(idx)];
                    result.valid = true;
                    result.kept_observations.reserve(landmark.observations.size());
                    result.removed_observations.reserve(landmark.observations.size());
                    for (int observation_index = 0; observation_index < static_cast<int>(landmark.observations.size()); ++observation_index)
                    {
                        const auto& observation = landmark.observations[observation_index];
                        const int view_id = observation.first;
                        const int keypoint_id = observation.second;
                        bool keep = false;
                        if (view_id >= 0 && view_id < static_cast<int>(frames.size()) &&
                            frames[view_id] != nullptr &&
                            frames[view_id]->registered &&
                            keypoint_id >= 0 &&
                            keypoint_id < static_cast<int>(frames[view_id]->orbKeypoints.size()))
                        {
                            const double error = reprojectionError(
                                *frames[view_id]->cam,
                                frames[view_id]->getTcw(),
                                landmark.position,
                                frames[view_id]->orbKeypoints[keypoint_id].pt);
                            keep = std::isfinite(error) && error <= max_squared_error;
                        }
                        if (keep)
                        {
                            result.kept_observations.push_back(observation);
                        }
                        else
                        {
                            result.removed_observations.push_back(observation);
                        }
                    }
                }
            };

        if (landmark_ids.size() >= 64)
        {
            const unsigned int hw = std::thread::hardware_concurrency();
            const int thread_count = static_cast<int>(std::max(1u, hw > 2 ? hw - 2 : 1u));
            COMMON_LYJ::ThreadPool thread_pool(thread_count);
            thread_pool.process(prepareFilter, 0, static_cast<uint64_t>(landmark_ids.size()));
        }
        else
        {
            prepareFilter(0, static_cast<uint64_t>(landmark_ids.size()));
        }

        int removed_count = 0;
        for (int result_index = 0; result_index < static_cast<int>(landmark_ids.size()); ++result_index)
        {
            const int landmark_id = landmark_ids[result_index];
            if (landmark_id < 0 || landmark_id >= static_cast<int>(landmarks.size()) || landmarks[landmark_id] == nullptr)
            {
                continue;
            }
            Landmark& landmark = *landmarks[landmark_id];

            FilterResult& result = results[result_index];
            if (!result.valid)
            {
                continue;
            }

            for (const auto& observation : result.removed_observations)
            {
                const int view_id = observation.first;
                const int keypoint_id = observation.second;
                if (view_id >= 0 && view_id < static_cast<int>(frames.size()) &&
                    frames[view_id] != nullptr &&
                    keypoint_id >= 0 &&
                    keypoint_id < static_cast<int>(frames[view_id]->keypoint_to_landmark.size()) &&
                    frames[view_id]->keypoint_to_landmark[keypoint_id] == landmark.id)
                {
                    frames[view_id]->keypoint_to_landmark[keypoint_id] = -1;
                }
                ++removed_count;
            }
            landmark.observations.swap(result.kept_observations);
            if (landmark.observations.size() < 2)
            {
                removed_count += deleteLandmark(landmark, frames);
            }
            else if (!hasSufficientTriangulationAngle(landmark, frames, kMinTriangulationAngleDeg))
            {
                removed_count += deleteLandmark(landmark, frames);
            }
        }
        return removed_count;
    }

    static int propagateLandmarkObservationsFromCorrespondGraph(
        std::vector<FrameDataTex*>& frames,
        const COMMON_LYJ::CorrespondGraph& correspond_graph,
        std::vector<std::shared_ptr<Landmark>>& landmarks)
    {
        int added = 0;
        for (const std::shared_ptr<Landmark>& landmark_ptr : landmarks)
        {
            if (!landmark_ptr)
            {
                continue;
            }
            Landmark& landmark = *landmark_ptr;
            if (!isFinitePoint(landmark.position) || landmark.observations.empty())
            {
                continue;
            }

            std::vector<std::pair<int, int>> seed_observations = landmark.observations;
            for (const std::pair<int, int>& observation : seed_observations)
            {
                const int view_id = observation.first;
                const int keypoint_id = observation.second;
                if (view_id < 0 ||
                    view_id >= static_cast<int>(frames.size()) ||
                    frames[view_id] == nullptr ||
                    !frames[view_id]->registered ||
                    keypoint_id < 0)
                {
                    continue;
                }

                std::shared_ptr<const COMMON_LYJ::CorrespondImage> correspond_image =
                    correspond_graph.getCorresponds(static_cast<uint32_t>(view_id));
                if (!correspond_image ||
                    keypoint_id >= static_cast<int>(correspond_image->corrPoints_.size()))
                {
                    continue;
                }

                const std::vector<COMMON_LYJ::CorrespondPoint>& correspond_points =
                    correspond_image->corrPoints_[keypoint_id];
                for (const COMMON_LYJ::CorrespondPoint& correspond_point : correspond_points)
                {
                    const int other_view_id = static_cast<int>(correspond_point.imageId_);
                    const int other_keypoint_id = static_cast<int>(correspond_point.pointId_);
                    if (other_view_id < 0 ||
                        other_view_id >= static_cast<int>(frames.size()) ||
                        frames[other_view_id] == nullptr ||
                        !frames[other_view_id]->registered ||
                        other_keypoint_id < 0 ||
                        other_keypoint_id >= static_cast<int>(frames[other_view_id]->orbKeypoints.size()))
                    {
                        continue;
                    }

                    if (addObservationToLandmark(
                        landmark,
                        *frames[other_view_id],
                        other_keypoint_id))
                    {
                        ++added;
                    }
                }
            }
        }
        return added;
    }

    static int propagateLandmarkObservationsFromCorrespondGraph(
        std::vector<FrameDataTex*>& frames,
        const COMMON_LYJ::CorrespondGraph& correspond_graph,
        std::vector<std::shared_ptr<Landmark>>& landmarks,
        std::set<int>& modified_landmark_ids)
    {
        int added = 0;
        for (const std::shared_ptr<Landmark>& landmark_ptr : landmarks)
        {
            if (!landmark_ptr)
            {
                continue;
            }
            Landmark& landmark = *landmark_ptr;
            if (!isFinitePoint(landmark.position) || landmark.observations.empty())
            {
                continue;
            }

            std::vector<std::pair<int, int>> seed_observations = landmark.observations;
            for (const std::pair<int, int>& observation : seed_observations)
            {
                const int view_id = observation.first;
                const int keypoint_id = observation.second;
                if (view_id < 0 ||
                    view_id >= static_cast<int>(frames.size()) ||
                    frames[view_id] == nullptr ||
                    !frames[view_id]->registered ||
                    keypoint_id < 0)
                {
                    continue;
                }

                std::shared_ptr<const COMMON_LYJ::CorrespondImage> correspond_image =
                    correspond_graph.getCorresponds(static_cast<uint32_t>(view_id));
                if (!correspond_image ||
                    keypoint_id >= static_cast<int>(correspond_image->corrPoints_.size()))
                {
                    continue;
                }

                const std::vector<COMMON_LYJ::CorrespondPoint>& correspond_points =
                    correspond_image->corrPoints_[keypoint_id];
                for (const COMMON_LYJ::CorrespondPoint& correspond_point : correspond_points)
                {
                    const int other_view_id = static_cast<int>(correspond_point.imageId_);
                    const int other_keypoint_id = static_cast<int>(correspond_point.pointId_);
                    if (other_view_id < 0 ||
                        other_view_id >= static_cast<int>(frames.size()) ||
                        frames[other_view_id] == nullptr ||
                        !frames[other_view_id]->registered ||
                        other_keypoint_id < 0 ||
                        other_keypoint_id >= static_cast<int>(frames[other_view_id]->orbKeypoints.size()))
                    {
                        continue;
                    }

                    if (addObservationToLandmark(
                        landmark,
                        *frames[other_view_id],
                        other_keypoint_id,
                        &modified_landmark_ids))
                    {
                        ++added;
                    }
                }
            }
        }
        return added;
    }

    static bool optimizeWithLandMarkImpl(
        std::vector<FrameDataTex*>& frame_datas,
        std::vector<MatchDataTex*>& match_datas,
        std::vector<Landmark*>& landmarks,
        double robust_scale,
        bool filter_observations,
        bool enforce_rig_extrinsics)
    {
        (void)match_datas;
        OptimizerTex::LandmarkOptimizeOptions options;
        options.max_iter = 10;
        options.min_observations_per_landmark = 3;
        options.robust_scale = robust_scale;
        options.filter_observations = filter_observations;
        options.max_reprojection_sq_error = 4.0;
        options.enforce_rig_extrinsics = enforce_rig_extrinsics;
        OptimizerTex::LandmarkOptimizeResult result;
        if (!OptimizerTex::optimizeLandmarksKeyDrive(frame_datas, landmarks, options, &result))
        {
            return false;
        }
        return true;
    }

    static bool addObservationToLandmarkUnchecked(
        Landmark& lmk,
        FrameDataTex& frame,
        int keypoint_id,
        std::set<int>* modified_landmark_ids)
    {
        if (keypoint_id < 0 ||
            keypoint_id >= static_cast<int>(frame.keypoint_to_landmark.size()))
        {
            return false;
        }

        const int current_landmark_id = frame.keypoint_to_landmark[keypoint_id];
        if (current_landmark_id >= 0)
        {
            return current_landmark_id == lmk.id;
        }

        const double error = reprojectionError(*frame.cam,
            frame.getTcw(),
            lmk.position,
            frame.orbKeypoints[keypoint_id].pt);
        frame.keypoint_to_landmark[keypoint_id] = static_cast<int>(lmk.id);
        lmk.observations.emplace_back(frame.id, keypoint_id);
        if (modified_landmark_ids != nullptr && lmk.id >= 0)
        {
            modified_landmark_ids->insert(static_cast<int>(lmk.id));
        }
        return true;
    }

    static int mergeLandmarkUnchecked(
        std::vector<FrameDataTex*>& frames,
        std::vector<std::shared_ptr<Landmark>>& landmarks,
        int dst_landmark_id,
        int src_landmark_id,
        std::set<int>* modified_landmark_ids)
    {
        if (dst_landmark_id < 0 ||
            src_landmark_id < 0 ||
            dst_landmark_id == src_landmark_id ||
            dst_landmark_id >= static_cast<int>(landmarks.size()) ||
            src_landmark_id >= static_cast<int>(landmarks.size()) ||
            !landmarks[dst_landmark_id] ||
            !landmarks[src_landmark_id])
        {
            return 0;
        }

        Landmark& dst = *landmarks[dst_landmark_id];
        Landmark& src = *landmarks[src_landmark_id];
        if (!isFinitePoint(dst.position) || !isFinitePoint(src.position))
        {
            return 0;
        }

        int moved = 0;
        const std::vector<std::pair<int, int>> src_observations = src.observations;
        for (const auto& observation : src_observations)
        {
            const int view_id = observation.first;
            const int keypoint_id = observation.second;
            if (view_id < 0 ||
                view_id >= static_cast<int>(frames.size()) ||
                frames[view_id] == nullptr ||
                keypoint_id < 0 ||
                keypoint_id >= static_cast<int>(frames[view_id]->keypoint_to_landmark.size()))
            {
                continue;
            }

            FrameDataTex& frame = *frames[view_id];
            if (frame.keypoint_to_landmark[keypoint_id] == src_landmark_id)
            {
                frame.keypoint_to_landmark[keypoint_id] = -1;
            }
            if (addObservationToLandmarkUnchecked(dst, frame, keypoint_id, modified_landmark_ids))
            {
                ++moved;
            }
        }

        deleteLandmark(src, frames);
        if (modified_landmark_ids != nullptr)
        {
            modified_landmark_ids->insert(dst_landmark_id);
        }
        return moved;
    }

    namespace
    {
        constexpr int kMaxLandmarksPerFastMapTrack = 3;
        constexpr int kLongTrackObservationThreshold = 32;
        constexpr int kLongTrackAnchorCount = 32;

        struct SparseTrackLandmarkCandidate
        {
            cv::Point3d point;
            std::vector<std::pair<int, int>> observations;
        };

        struct SparseTrackTriangulation
        {
            std::array<SparseTrackLandmarkCandidate, kMaxLandmarksPerFastMapTrack> landmarks;
            int count = 0;
        };

        SparseTrackTriangulation triangulateFastMapTrack(
            const std::vector<FrameDataTex*>& frames,
            const FastMapTrack& track,
            bool accelerate_long_tracks)
        {
            constexpr double kMinTriangulationAngleDeg = 1.5;
            constexpr double kMaxReprojectionSqError = 4.0;
            constexpr double kDuplicatePointDistance = 0.01;

            SparseTrackTriangulation result;
            std::vector<int> usable;
            usable.reserve(track.observations.size());
            for (int index = 0; index < static_cast<int>(track.observations.size()); ++index)
            {
                const FastMapTrackObservation& observation = track.observations[static_cast<size_t>(index)];
                if (observation.view_id < 0 ||
                    observation.view_id >= static_cast<int>(frames.size()) ||
                    frames[static_cast<size_t>(observation.view_id)] == nullptr ||
                    !frames[static_cast<size_t>(observation.view_id)]->registered)
                {
                    continue;
                }
                usable.push_back(index);
            }
            if (usable.size() < 2)
                return result;

            // Cache the effective multi-camera poses once per observation instead
            // of recomputing getTcw() for every candidate pair and reprojection.
            std::vector<COMMON_LYJ::Pose3D> poses;
            poses.reserve(usable.size());
            for (int observation_index : usable)
            {
                const int view_id = track.observations[static_cast<size_t>(observation_index)].view_id;
                poses.push_back(frames[static_cast<size_t>(view_id)]->getTcw());
            }

            // Enumerating all C(n,2) pairs is inexpensive for short tracks and
            // stays the default exact behavior. Long tracks dominate the cubic
            // reprojection cost, so the optional accelerator probes evenly
            // spread anchor observations instead.
            const bool accelerate =
                accelerate_long_tracks &&
                static_cast<int>(usable.size()) > kLongTrackObservationThreshold;
            std::vector<std::pair<int, int>> candidate_pairs;
            if (!accelerate)
            {
                candidate_pairs.reserve(usable.size() * (usable.size() - 1) / 2);
                for (size_t a = 0; a < usable.size(); ++a)
                {
                    for (size_t b = a + 1; b < usable.size(); ++b)
                        candidate_pairs.emplace_back(static_cast<int>(a), static_cast<int>(b));
                }
            }
            else
            {
                // Triangulation benefits from a wide baseline; sample anchors
                // evenly in temporal (view-id) order so the probes cover the
                // whole track instead of only its first few observations.
                std::vector<int> by_view(usable.size());
                for (size_t index = 0; index < by_view.size(); ++index)
                    by_view[index] = static_cast<int>(index);
                std::sort(by_view.begin(), by_view.end(), [&](int a, int b) {
                    return track.observations[static_cast<size_t>(usable[static_cast<size_t>(a)])].view_id <
                           track.observations[static_cast<size_t>(usable[static_cast<size_t>(b)])].view_id;
                });
                const int anchor_count = std::min<int>(kLongTrackAnchorCount,
                                                       static_cast<int>(by_view.size()));
                std::vector<int> anchors;
                anchors.reserve(static_cast<size_t>(anchor_count));
                for (int anchor = 0; anchor < anchor_count; ++anchor)
                {
                    const size_t position = anchor_count > 1
                        ? static_cast<size_t>(static_cast<long long>(anchor) *
                                              (static_cast<long long>(by_view.size()) - 1) /
                                              (anchor_count - 1))
                        : 0;
                    anchors.push_back(by_view[position]);
                }
                std::sort(anchors.begin(), anchors.end());
                candidate_pairs.reserve(static_cast<size_t>(anchor_count) *
                                        static_cast<size_t>(anchor_count - 1) / 2);
                for (int a = 0; a < anchor_count; ++a)
                {
                    for (int b = a + 1; b < anchor_count; ++b)
                        candidate_pairs.emplace_back(anchors[static_cast<size_t>(a)],
                                                     anchors[static_cast<size_t>(b)]);
                }
            }

            std::vector<cv::Point3d> track_landmark_points;
            track_landmark_points.reserve(kMaxLandmarksPerFastMapTrack);
            for (int pass = 0; pass < kMaxLandmarksPerFastMapTrack; ++pass)
            {
                cv::Point3d best_point(
                    std::numeric_limits<double>::quiet_NaN(),
                    std::numeric_limits<double>::quiet_NaN(),
                    std::numeric_limits<double>::quiet_NaN());
                std::vector<std::pair<int, int>> best_observations;
                int best_inlier_count = 0;
                double best_cos = 1.0;
                double best_total_error = std::numeric_limits<double>::infinity();

                for (const auto& pair : candidate_pairs)
                {
                    const int usable_a = pair.first;
                    const int usable_b = pair.second;
                    const FastMapTrackObservation& obs_a =
                        track.observations[static_cast<size_t>(usable[static_cast<size_t>(usable_a)])];
                    const FastMapTrackObservation& obs_b =
                        track.observations[static_cast<size_t>(usable[static_cast<size_t>(usable_b)])];
                    FrameDataTex* frame_a = frames[static_cast<size_t>(obs_a.view_id)];
                    FrameDataTex* frame_b = frames[static_cast<size_t>(obs_b.view_id)];
                    const cv::Point3d point = triangulatePair(
                        *frame_a->cam, poses[static_cast<size_t>(usable_a)],
                        frame_a->orbKeypoints[static_cast<size_t>(obs_a.keypoint_id)].pt,
                        *frame_b->cam, poses[static_cast<size_t>(usable_b)],
                        frame_b->orbKeypoints[static_cast<size_t>(obs_b.keypoint_id)].pt);
                    if (!isFinitePoint(point) ||
                        !hasPositiveDepth(poses[static_cast<size_t>(usable_a)], point, frame_a->cam.get()) ||
                        !hasPositiveDepth(poses[static_cast<size_t>(usable_b)], point, frame_b->cam.get()))
                    {
                        continue;
                    }

                    const double pair_cos = triangulationParallaxCosine(
                        poses[static_cast<size_t>(usable_a)],
                        poses[static_cast<size_t>(usable_b)], point);
                    if (pair_cos > std::cos(kMinTriangulationAngleDeg * CV_PI / 180.0))
                        continue;

                    // Skip triangulations that reproduce a landmark already
                    // created for this track in an earlier pass.
                    bool duplicate_point = false;
                    for (const cv::Point3d& existing : track_landmark_points)
                    {
                        const cv::Vec3d delta(point.x - existing.x,
                            point.y - existing.y, point.z - existing.z);
                        if (cv::norm(delta) <= kDuplicatePointDistance)
                        {
                            duplicate_point = true;
                            break;
                        }
                    }
                    if (duplicate_point)
                        continue;

                    std::vector<std::pair<int, int>> kept_observations;
                    double total_error = 0.0;
                    for (size_t usable_index = 0; usable_index < usable.size(); ++usable_index)
                    {
                        const FastMapTrackObservation& observation =
                            track.observations[static_cast<size_t>(usable[usable_index])];
                        FrameDataTex* frame = frames[static_cast<size_t>(observation.view_id)];
                        const double error = reprojectionError(
                            *frame->cam, poses[usable_index], point,
                            frame->orbKeypoints[static_cast<size_t>(observation.keypoint_id)].pt);
                        if (!std::isfinite(error) || error > kMaxReprojectionSqError)
                            continue;

                        kept_observations.emplace_back(observation.view_id, observation.keypoint_id);
                        total_error += error;
                    }

                    if (static_cast<int>(kept_observations.size()) < 2)
                        continue;

                    const bool better_candidate =
                        static_cast<int>(kept_observations.size()) > best_inlier_count ||
                        (static_cast<int>(kept_observations.size()) == best_inlier_count && pair_cos < best_cos) ||
                        (static_cast<int>(kept_observations.size()) == best_inlier_count &&
                            std::abs(pair_cos - best_cos) < 1e-9 &&
                            total_error < best_total_error);
                    if (!better_candidate)
                        continue;

                    best_point = point;
                    best_observations.swap(kept_observations);
                    best_inlier_count = static_cast<int>(best_observations.size());
                    best_cos = pair_cos;
                    best_total_error = total_error;
                }

                if (!isFinitePoint(best_point) || best_inlier_count < 3)
                    break;  // no further landmarks for this track

                SparseTrackLandmarkCandidate& candidate =
                    result.landmarks[static_cast<size_t>(result.count)];
                candidate.point = best_point;
                candidate.observations = std::move(best_observations);
                ++result.count;
                track_landmark_points.push_back(best_point);
            }
            return result;
        }
    }

    static int reconstructSparseLandmarksFromFastMapTracks(
        std::vector<FrameDataTex*>& frames,
        const std::vector<FastMapTrack>& tracks,
        std::vector<std::shared_ptr<Landmark>>& landmarks,
        bool fast_long_track_triangulation)
    {
        const auto start_time = std::chrono::steady_clock::now();
        landmarks.clear();
        for (FrameDataTex* frame : frames)
        {
            if (frame != nullptr)
            {
                frame->keypoint_to_landmark.assign(frame->orbKeypoints.size(), -1);
            }
        }
        const size_t track_count = tracks.size();
        if (track_count == 0)
            return 0;

        // Tracks are independent until the keypoint-to-landmark map and the
        // landmark id order are committed. Each worker grabs the next track
        // dynamically because long tracks have much higher cost than short ones.
        std::vector<SparseTrackTriangulation> track_results(track_count);
        COMMON_LYJ::ThreadPool pool(0);
        const int worker_count = std::max(1, pool.currentThreadNum());
        std::atomic<size_t> next_track{0};
        const bool accelerate_long_tracks = fast_long_track_triangulation;
        auto triangulate_track = [&]() {
            for (;;)
            {
                const size_t track_index = next_track.fetch_add(1, std::memory_order_relaxed);
                if (track_index >= track_count)
                    break;
                track_results[track_index] =
                    triangulateFastMapTrack(frames, tracks[track_index], accelerate_long_tracks);
            }
        };
        for (int worker = 0; worker < worker_count; ++worker)
            pool.addTask(triangulate_track);
        pool.finish();
        const auto candidates_done = std::chrono::steady_clock::now();

        // Commit candidates in the original track order so landmark ids and
        // first-landmark-wins keypoint mappings stay deterministic. Colors are
        // sampled afterwards: group requests by source view and decode each
        // JPEG at most once per view instead of thrashing a small FIFO cache.
        struct ColorRequest
        {
            int keypoint_id = -1;
            Landmark* landmark = nullptr;
        };
        std::vector<std::vector<ColorRequest>> color_requests(frames.size());
        int added = 0;
        for (size_t track_index = 0; track_index < track_count; ++track_index)
        {
            const SparseTrackTriangulation& track_result = track_results[track_index];
            for (int candidate_index = 0; candidate_index < track_result.count; ++candidate_index)
            {
                const SparseTrackLandmarkCandidate& candidate =
                    track_result.landmarks[static_cast<size_t>(candidate_index)];
                auto landmark = std::make_shared<Landmark>();
                landmark->id = static_cast<int64_t>(landmarks.size());
                landmark->position = candidate.point;
                landmark->observations = candidate.observations;
                if (!candidate.observations.empty())
                {
                    const auto& first = candidate.observations.front();
                    if (first.first >= 0 && first.first < static_cast<int>(frames.size()) &&
                        frames[static_cast<size_t>(first.first)] != nullptr &&
                        frames[static_cast<size_t>(first.first)]->comImg != nullptr)
                    {
                        color_requests[static_cast<size_t>(first.first)].push_back(
                            { first.second, landmark.get() });
                    }
                }
                for (const auto& observation : landmark->observations)
                {
                    if (observation.first >= 0 &&
                        observation.first < static_cast<int>(frames.size()) &&
                        frames[static_cast<size_t>(observation.first)] != nullptr &&
                        observation.second >= 0 &&
                        observation.second < static_cast<int>(
                            frames[static_cast<size_t>(observation.first)]->keypoint_to_landmark.size()) &&
                        frames[static_cast<size_t>(observation.first)]
                                ->keypoint_to_landmark[static_cast<size_t>(observation.second)] < 0)
                    {
                        // First landmark wins the keypoint mapping; a keypoint
                        // may still be observed by up to three landmarks.
                        frames[static_cast<size_t>(observation.first)]
                            ->keypoint_to_landmark[static_cast<size_t>(observation.second)] =
                            static_cast<int>(landmark->id);
                    }
                }
                landmarks.push_back(std::move(landmark));
                ++added;
            }
        }

        const auto commit_done = std::chrono::steady_clock::now();
        std::atomic<size_t> next_color_view{0};
        auto sample_colors = [&]() {
            cv::Mat image;
            for (;;)
            {
                const size_t view_id = next_color_view.fetch_add(1, std::memory_order_relaxed);
                if (view_id >= frames.size())
                    break;
                const std::vector<ColorRequest>& requests = color_requests[view_id];
                if (requests.empty())
                    continue;
                FrameDataTex* frame = frames[view_id];
                if (frame == nullptr || frame->comImg == nullptr)
                    continue;
                try
                {
                    frame->comImg->decompressCVMat(image);
                }
                catch (const std::exception&)
                {
                    image.release();
                    continue;
                }
                if (image.empty())
                    continue;

                for (const ColorRequest& request : requests)
                {
                    if (request.landmark == nullptr || request.keypoint_id < 0 ||
                        request.keypoint_id >= static_cast<int>(frame->orbKeypoints.size()))
                    {
                        continue;
                    }
                    const cv::Point2f& uv = frame->orbKeypoints[static_cast<size_t>(request.keypoint_id)].pt;
                    const int x = std::max(0, std::min(image.cols - 1, static_cast<int>(std::round(uv.x))));
                    const int y = std::max(0, std::min(image.rows - 1, static_cast<int>(std::round(uv.y))));
                    if (image.type() == CV_8UC3)
                        request.landmark->color = image.at<cv::Vec3b>(y, x);
                    else if (image.type() == CV_8UC1)
                    {
                        const unsigned char gray = image.at<unsigned char>(y, x);
                        request.landmark->color = cv::Vec3b(gray, gray, gray);
                    }
                }
            }
        };
        for (int worker = 0; worker < worker_count; ++worker)
            pool.addTask(sample_colors);
        pool.finish();
        const auto finished = std::chrono::steady_clock::now();
        const auto candidate_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            candidates_done - start_time).count();
        const auto commit_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            commit_done - candidates_done).count();
        const auto color_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            finished - commit_done).count();
        std::cout << "[triangulation] tracks=" << track_count
                  << ", landmarks=" << added
                  << ", workers=" << worker_count
                  << ", long_track_fast=" << (accelerate_long_tracks ? "on" : "off")
                  << ", candidates_ms=" << candidate_ms
                  << ", commit_ms=" << commit_ms
                  << ", color_ms=" << color_ms << std::endl;
        return added;
    }

    ReconstructorTex::ReconstructorTex(COMMON_LYJ::ThreadPool* _parallel)
        : ReconstructorTexAbr(_parallel)
    {
    }
    ReconstructorTex::~ReconstructorTex()
    {
    }

    static void recordCamera(std::string _name, std::vector<COMMON_LYJ::Pose3D>& _Tcws)
    {
        std::ofstream f2(_name);
        Eigen::Vector3d X(10, 0, 0);
        Eigen::Vector3d Y(0, 10, 0);
        Eigen::Vector3d Z(0, 0, 10);
        for (int i = 0; i < _Tcws.size(); ++i)
        {
            COMMON_LYJ::Pose3D Twc = _Tcws[i].inversed();
            Twc.gett() *= 1;
            Eigen::Vector3d c = Twc.gett();
            Eigen::Vector3d xw = Twc * X;
            Eigen::Vector3d yw = Twc * Y;
            Eigen::Vector3d zw = Twc * Z;
            f2 << c(0) << " " << c(1) << " " << c(2) << " " << 255 << " " << 255 << " " << 255 << " " << std::endl;
            f2 << xw(0) << " " << xw(1) << " " << xw(2) << " " << 255 << " " << 0 << " " << 0 << " " << std::endl;
            f2 << yw(0) << " " << yw(1) << " " << yw(2) << " " << 0 << " " << 255 << " " << 0 << " " << std::endl;
            f2 << zw(0) << " " << zw(1) << " " << zw(2) << " " << 0 << " " << 0 << " " << 255 << " " << std::endl;
        }
        f2.close();

    };
    bool ReconstructorTex::reconstructRelativePoseAligned(
        const std::vector<FrameDataTexAbr*>& _frameDatas,
        const std::vector<MatchDataTexAbr*>& _matchDatas)
    {
        std::cout << "[reconstruct-relative-pose] start frames=" << _frameDatas.size()
            << " matches=" << _matchDatas.size() << "\n";

        const int frameSz = static_cast<int>(_frameDatas.size());
        const int matchSz = static_cast<int>(_matchDatas.size());
        if (frameSz < 2 || matchSz <= 0)
        {
            return false;
        }

        std::vector<FrameDataTex*> frameDatas(frameSz, nullptr);
        std::vector<MatchDataTex*> matchDatas(matchSz, nullptr);
        for (int i = 0; i < frameSz; ++i)
        {
            frameDatas[i] = static_cast<FrameDataTex*>(_frameDatas[i]);
            if (frameDatas[i] == nullptr)
            {
                return false;
            }
            if (auto* multi = dynamic_cast<MultiFrameDataTex*>(frameDatas[i]))
                multi->fixedRig = !optimize_rig_extrinsics_;
        }
        for (int i = 0; i < matchSz; ++i)
        {
            matchDatas[i] = static_cast<MatchDataTex*>(_matchDatas[i]);
        }

        std::vector<RelativePoseEdge> relative_edges;
        notifyArtifacts(3, frameDatas, landmarks_);
        notifyStage(3, "global pose initialisation");
        if (stopRequested())
            return false;
        OptimizerTex::RelativePoseBuildOptions build_options;
        OptimizerTex::RelativePoseBuildResult build_result;
        if (!OptimizerTex::buildRelativePoseEdges(frameDatas, matchDatas, build_options, relative_edges, &build_result))
        {
            std::cout << "[reconstruct-relative-pose] relative-edge-build-failed edges="
                << build_result.edge_count
                << ", prior_dir_filtered=" << build_result.prior_direction_filtered_count << "\n";
            return false;
        }
        std::cout << "[reconstruct-relative-pose] relative_edges=" << build_result.edge_count
            << ", prior_dir_filtered=" << build_result.prior_direction_filtered_count
            << ", prior_distance=" << build_result.prior_distance_count << "\n";

        std::unordered_set<uint64_t> accepted_pair_ids;
        accepted_pair_ids.reserve(relative_edges.size());
        for (const RelativePoseEdge& edge : relative_edges)
        {
            uint64_t pair_id = 0;
            MatchDataAbr::twoUint32toUint64(
                static_cast<uint32_t>(edge.view_a),
                static_cast<uint32_t>(edge.view_b), pair_id);
            accepted_pair_ids.insert(pair_id);
        }

        std::vector<MatchDataTex*> geometry_matches;
        std::vector<MatchDataTexAbr*> geometry_matches_abstract;
        std::vector<MatchDataTex> matchDatasValue;
        geometry_matches.reserve(accepted_pair_ids.size());
        geometry_matches_abstract.reserve(accepted_pair_ids.size());
        matchDatasValue.reserve(accepted_pair_ids.size());
        for (MatchDataTex* match : matchDatas)
        {
            if (match == nullptr || accepted_pair_ids.count(match->id) == 0)
            {
                continue;
            }
            geometry_matches.push_back(match);
            geometry_matches_abstract.push_back(match);
            matchDatasValue.push_back(*match);
        }

        std::vector<FrameDataTex> frameDatasValue;
        frameDatasValue.reserve(frameDatas.size());
        for (FrameDataTex* frame : frameDatas)
        {
            frameDatasValue.push_back(*frame);
        }
        COMMON_LYJ::CorrespondGraph correspondGraph;
        if (!correspondGraph.generate(frameDatasValue, matchDatasValue))
        {
            std::cout << "[reconstruct-relative-pose] correspond-graph-failed\n";
            return false;
        }

        std::vector<FastMapTrack> tracks;
        const int track_count = buildFastMapTracks(frameDatas, correspondGraph, tracks);
        if (track_count <= 0)
        {
            std::cout << "[reconstruct-relative-pose] track-build-failed\n";
            return false;
        }
        std::cout << "[reconstruct-relative-pose] geometry_matches="
            << geometry_matches.size() << "\n";

        OptimizerTex::RelativeRotationOptions rotation_options;
        rotation_options.fastmap = fastmap_;
        notifyStage(4, "relative rotation optimisation");
        if (stopRequested())
            return false;
        OptimizerTex::RelativeRotationResult rotation_result;
        if (!OptimizerTex::optimizeRelativeRotations(frameDatas, relative_edges, rotation_options, &rotation_result))
        {
            std::cout << "[reconstruct-relative-pose] rotation-align-failed edges="
                << build_result.edge_count << "\n";
            return false;
        }

        OptimizerTex::RelativeTranslationOptions translation_options;
        translation_options.fastmap = fastmap_;
        notifyArtifacts(4, frameDatas, landmarks_);
        notifyStage(5, "relative translation optimisation");
        if (stopRequested())
            return false;
        if (fastmap_)
        {
            const size_t added = completeTrackMatches(tracks, matchDatasValue);
            geometry_matches = TexDataIo::makeMatchPtrs(matchDatasValue);
            const int refined = OptimizerTex::refineRelativeDirections(
                frameDatas, geometry_matches, relative_edges);
            std::cout << "[fastmap] added_matches=" << added << " refined_directions=" << refined << "\n";
        }
        OptimizerTex::RelativeTranslationResult translation_result;
        if (!OptimizerTex::optimizeRelativeTranslations(frameDatas, relative_edges, rotation_result.fixed_roots, translation_options, &translation_result))
        {
            std::cout << "[reconstruct-relative-pose] translation-align-failed edges="
                << relative_edges.size() << "\n";
            return false;
        }
        {
            std::vector<COMMON_LYJ::Pose3D> TcwsTmp(frameDatas.size());
            for (int i = 0; i < frameDatas.size(); ++i)
            {
                TcwsTmp[i] = frameDatas[i]->getTcw();
            }
            recordCamera("tmp/ttt.txt", TcwsTmp);
        }

        OptimizerTex::EpipolarPoseOptions epipolar_options;
        epipolar_options.fastmap = fastmap_;
        notifyStage(5, "epipolar pose refinement");
        if (stopRequested())
            return false;
        OptimizerTex::EpipolarPoseResult epipolar_result;
        if (!OptimizerTex::optimizeEpipolarPoses(
            frameDatas,
            geometry_matches,
            build_result.seed_view_a,
            build_result.seed_view_b,
            epipolar_options,
            &epipolar_result))
        {
            std::cout << "[reconstruct-relative-pose] epipolar-pose-optimize-failed\n";
            return false;
        }

        notifyStage(6, "map triangulation");
        notifyArtifacts(5, frameDatas, landmarks_);
        if (stopRequested())
            return false;
        const int triangulated_landmarks =
            reconstructSparseLandmarksFromFastMapTracks(frameDatas, tracks, landmarks_, fast_long_track_triangulation_);
        if (triangulated_landmarks <= 0 || landmarks_.empty())
        {
            std::cout << "[reconstruct-relative-pose] triangulation-failed\n";
            return false;
        }

        int valid_landmark_count = 0;
        for (const std::shared_ptr<Landmark>& landmark : landmarks_)
        {
            if (landmark &&
                isFinitePoint(landmark->position) &&
                landmark->observations.size() >= 2)
            {
                ++valid_landmark_count;
            }
        }
        if (valid_landmark_count <= 0)
        {
            return false;
        }

        notifyArtifacts(6, frameDatas, landmarks_);
        if (stopRequested())
            return false;
        notifyStage(7, "global bundle adjustment");
        if (!globalOptimize(_frameDatas, geometry_matches_abstract))
        {
            std::cout << "[reconstruct-relative-pose] global-optimize-failed\n";
            return false;
        }

        std::cout << "[reconstruct-relative-pose] registered_views=" << rotation_result.registered_count
            << " relative_edges=" << relative_edges.size()
            << " tracks=" << track_count
            << " translation_edges=" << translation_result.optimized_edges
            << " translation_priors=" << translation_result.prior_edges
            << " epipolar_edges=" << epipolar_result.contributing_edges
            << " epipolar_constraints=" << epipolar_result.constraint_count
            << " triangulated_landmarks=" << triangulated_landmarks
            << " valid_landmarks=" << valid_landmark_count
            << " trans_final_err=" << translation_result.final_error
            << " epi_res_avg=" << epipolar_result.average_residual
            << " epi_res_max=" << epipolar_result.max_residual << "\n";
        return true;
    }

    bool ReconstructorTex::reconstructRelativePoseAlignedOnly(
        const std::vector<FrameDataTexAbr*>& _frameDatas,
        const std::vector<MatchDataTexAbr*>& _matchDatas)
    {
        return reconstructRelativePoseAligned(_frameDatas, _matchDatas);
    }

    bool ReconstructorTex::reconstructWithPriorPoses(
        const std::vector<FrameDataTexAbr*>& _frameDatas,
        const std::vector<MatchDataTexAbr*>& _matchDatas)
    {
        std::cout << "[prior-pose-recon] start frames=" << _frameDatas.size()
            << " matches=" << _matchDatas.size() << "\n";

        const int frameSz = static_cast<int>(_frameDatas.size());
        const int matchSz = static_cast<int>(_matchDatas.size());
        if (frameSz < 2 || matchSz <= 0)
        {
            return false;
        }

        std::vector<FrameDataTex*> frameDatas(frameSz, nullptr);
        for (int i = 0; i < frameSz; ++i)
        {
            frameDatas[i] = static_cast<FrameDataTex*>(_frameDatas[i]);
            if (frameDatas[i] == nullptr)
            {
                return false;
            }
            // Keep the loaded Tcws as the initial poses: no relative-pose
            // estimation or global pose alignment is performed.
            frameDatas[i]->registered = true;
        }

        // Only pairs that survived match filtering contribute tracks.
        constexpr int kMinMatchCount = 120;
        std::vector<FrameDataTex> frameDatasValue;
        std::vector<MatchDataTex> matchDatasValue;
        frameDatasValue.reserve(frameDatas.size());
        for (FrameDataTex* frame : frameDatas)
        {
            frameDatasValue.push_back(*frame);
        }
        matchDatasValue.reserve(static_cast<size_t>(matchSz));
        for (MatchDataTexAbr* match_abr : _matchDatas)
        {
            auto* match = static_cast<MatchDataTex*>(match_abr);
            if (match == nullptr || match->orbInitialCandidate.model_type == 2)
            {
                continue;
            }
            const int score = std::max(match->orbMatchInlierCount,
                static_cast<int>(match->orbMatches.size()));
            if (score < kMinMatchCount)
            {
                continue;
            }
            matchDatasValue.push_back(*match);
        }
        if (matchDatasValue.empty())
        {
            std::cout << "[prior-pose-recon] no-filtered-matches\n";
            return false;
        }

        std::cout << "[prior-pose-recon] mem-before-correspond priv_mib="
                  << OPTIMIZE_KEY_LYJ::processPrivateMemoryMiB() << "\n";
        COMMON_LYJ::CorrespondGraph correspondGraph;
        if (!correspondGraph.generate(frameDatasValue, matchDatasValue))
        {
            std::cout << "[prior-pose-recon] correspond-graph-failed\n";
            return false;
        }
        std::cout << "[prior-pose-recon] mem-after-correspond priv_mib="
                  << OPTIMIZE_KEY_LYJ::processPrivateMemoryMiB() << "\n";

        std::vector<FastMapTrack> tracks;
        const int track_count = buildFastMapTracks(frameDatas, correspondGraph, tracks);
        if (track_count <= 0)
        {
            std::cout << "[prior-pose-recon] track-build-failed\n";
            return false;
        }
        std::cout << "[prior-pose-recon] mem-after-tracks priv_mib="
                  << OPTIMIZE_KEY_LYJ::processPrivateMemoryMiB() << "\n";

        const int triangulated_landmarks =
            reconstructSparseLandmarksFromFastMapTracks(frameDatas, tracks, landmarks_, fast_long_track_triangulation_);
        if (triangulated_landmarks <= 0 || landmarks_.empty())
        {
            std::cout << "[prior-pose-recon] triangulation-failed\n";
            return false;
        }
        std::cout << "[prior-pose-recon] mem-after-triangulation priv_mib="
                  << OPTIMIZE_KEY_LYJ::processPrivateMemoryMiB() << "\n";

        notifyArtifacts(6, frameDatas, landmarks_);
        if (stopRequested())
            return false;
        notifyStage(7, "global bundle adjustment");
        if (!globalOptimize(_frameDatas, _matchDatas))
        {
            std::cout << "[prior-pose-recon] global-optimize-failed\n";
            return false;
        }
        std::cout << "[prior-pose-recon] mem-after-ba priv_mib="
                  << OPTIMIZE_KEY_LYJ::processPrivateMemoryMiB() << "\n";

        std::cout << "[prior-pose-recon] tracks=" << track_count
            << " triangulated_landmarks=" << triangulated_landmarks << "\n";
        return true;
    }

    bool ReconstructorTex::globalOptimizeOnly(
        const std::vector<FrameDataTexAbr*>& _frameDatas,
        const std::vector<MatchDataTexAbr*>& _matchDatas)
    {
        return globalOptimize(_frameDatas, _matchDatas);
    }


    bool ReconstructorTex::optimizeWithLandMark(std::vector<FrameDataTex*>& _frameDatas,
        std::vector<MatchDataTex*>& _matchDatas,
        std::vector<Landmark*>& _landmarks)
    {
        return optimizeWithLandMarkImpl(_frameDatas, _matchDatas, _landmarks, 4.0, true,
                                        !optimize_rig_extrinsics_);
    }

    bool ReconstructorTex::optimizeWithMeshDepthPoseOnly(COMMON_LYJ::BaseTriMesh* _btm,
        std::vector<FrameDataTexAbr*>& _frameDatas,
        std::vector<MatchDataTexAbr*>& _matchDatas,
        int max_iter)
    {
        const int frameSz = static_cast<int>(_frameDatas.size());
        const int matchSz = static_cast<int>(_matchDatas.size());
        if (frameSz < 2 || matchSz == 0)
        {
            return false;
        }

        std::vector<FrameDataTex*> frameDatas(frameSz, nullptr);
        std::vector<MatchDataTex*> matchDatas(matchSz, nullptr);
        for (int i = 0; i < frameSz; ++i)
        {
            frameDatas[i] = static_cast<FrameDataTex*>(_frameDatas[i]);
        }
        for (int i = 0; i < matchSz; ++i)
        {
            matchDatas[i] = static_cast<MatchDataTex*>(_matchDatas[i]);
        }

        OptimizerTex::TextureMeshJointOptions options;
        options.max_iter = max_iter;
        options.bidirectional_matches = false;
        return OptimizerTex::optimizeTextureMeshJoint(_btm, frameDatas, matchDatas, options);
    }

    struct GlobalOptimizeTriggerState
    {
        bool has_reference_pose = false;
        COMMON_LYJ::Pose3D reference_tcw;
        int reference_landmark_count = 0;
        int registered_since_last = 0;
    };

    void ReconstructorTex::reconstructTex(const std::vector<FrameDataTexAbr*>& _frameDatas, const std::vector<MatchDataTexAbr*>& _matchDatas)
    {
        if (!reconstructRelativePoseAligned(_frameDatas, _matchDatas))
        {
            std::cout << "[reconstruct-mode] relative-pose-pipeline-failed\n";
            return;
        }
    }

    bool ReconstructorTex::globalOptimize(const std::vector<FrameDataTexAbr*>& _frameDatas, const std::vector<MatchDataTexAbr*>& _matchDatas)
    {
        int frameSz = _frameDatas.size();
        int matchSz = _matchDatas.size();
        int landmarkSz = landmarks_.size();
        if (frameSz < 2 || landmarks_.empty())
        {
            return false;
        }

        std::vector<FrameDataTex*> frameDatas(frameSz, nullptr);
        std::vector<MatchDataTex*> matchDatas(matchSz, nullptr);
        std::vector<Landmark*> landmarkDatas(landmarkSz, nullptr);
        for (int i = 0; i < frameSz; ++i)
            frameDatas[i] = static_cast<FrameDataTex*>(_frameDatas[i]);
        for (int i = 0; i < matchSz; ++i)
            matchDatas[i] = static_cast<MatchDataTex*>(_matchDatas[i]);
        for (int i = 0; i < landmarkSz; ++i)
            landmarkDatas[i] = landmarks_[i].get();

        if (!optimizeWithLandMarkImpl(frameDatas, matchDatas, landmarkDatas, 4.0, true,
                                      !optimize_rig_extrinsics_))
            return false;
        notifyArtifacts(7, frameDatas, landmarks_);
        return true;
    }

}
