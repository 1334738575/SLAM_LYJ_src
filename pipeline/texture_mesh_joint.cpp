#include "globalOpt.h"

#include "optimizerImp/optimizerTex.h"
#include "IO/MeshIO.h"
#include "IO/SimpleIO.h"
#include "tex_data_io.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <system_error>
#include <vector>

namespace
{
    bool readInitialPoseFolder(const std::string &folder,
                               std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames)
    {
        namespace fs = std::filesystem;

        const fs::path pose_folder(folder);
        for (int frame_id = 0; frame_id < static_cast<int>(frames.size()); ++frame_id)
        {
            const fs::path pose_path = pose_folder / ("rt_" + std::to_string(frame_id) + ".txt");
            SLAM_LYJ_Tex::FrameDataTex &frame = frames[static_cast<size_t>(frame_id)];
            if (!COMMON_LYJ::readT34(pose_path.string(), frame.Tcw))
            {
                std::cerr << "[texture-mesh-joint] failed to read initial pose "
                          << pose_path.string() << "\n";
                return false;
            }
            frame.registered = true;
        }
        return true;
    }

    bool isRtPoseFile(const std::filesystem::path &path)
    {
        const std::string name = path.filename().string();
        if (name.size() <= 7 || name.rfind("rt_", 0) != 0 || path.extension() != ".txt")
        {
            return false;
        }
        return std::all_of(name.begin() + 3, name.end() - 4, [](char ch)
                           { return std::isdigit(static_cast<unsigned char>(ch)); });
    }

    bool writeRtPoseFolder(const std::string &folder, const std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames)
    {
        namespace fs = std::filesystem;

        std::error_code ec;
        fs::create_directories(folder, ec);
        if (ec)
        {
            std::cerr << "[texture-mesh-joint] failed to create pose folder " << folder
                      << ": " << ec.message() << "\n";
            return false;
        }

        for (const fs::directory_entry &entry : fs::directory_iterator(folder, ec))
        {
            if (ec)
            {
                break;
            }
            if (entry.is_regular_file(ec) && !ec && isRtPoseFile(entry.path()))
            {
                fs::remove(entry.path(), ec);
            }
            if (ec)
            {
                std::cerr << "[texture-mesh-joint] failed to clean old pose file in "
                          << folder << ": " << ec.message() << "\n";
                return false;
            }
        }

        for (int i = 0; i < static_cast<int>(frames.size()); ++i)
        {
            const fs::path path = fs::path(folder) / ("rt_" + std::to_string(i) + ".txt");
            std::ofstream out(path);
            if (!out)
            {
                std::cerr << "[texture-mesh-joint] failed to open output pose " << path.string() << "\n";
                return false;
            }

            const COMMON_LYJ::Pose3D &pose = frames[static_cast<size_t>(i)].Tcw;
            const Eigen::Matrix3d Rcw = pose.getR();
            const Eigen::Vector3d tcw = pose.gett();
            out << std::setprecision(17);
            out << Rcw(0, 0) << " " << Rcw(0, 1) << " " << Rcw(0, 2) << " " << tcw(0) << "\n";
            out << Rcw(1, 0) << " " << Rcw(1, 1) << " " << Rcw(1, 2) << " " << tcw(1) << "\n";
            out << Rcw(2, 0) << " " << Rcw(2, 1) << " " << Rcw(2, 2) << " " << tcw(2) << "\n";
            out << "0 0 0 1\n";
        }
        return true;
    }

    bool readDepthMap(const std::string &path, int width, int height, std::vector<float> &depths)
    {
        std::ifstream in(path);
        if (!in)
        {
            return false;
        }
        depths.clear();
        depths.reserve(static_cast<size_t>(width) * static_cast<size_t>(height));
        float depth = 0.0f;
        while (in >> depth)
        {
            depths.push_back(depth);
        }
        return depths.size() == static_cast<size_t>(width) * static_cast<size_t>(height);
    }

    bool loadRpgDepthForFrame(const std::string &preTcwPath,
                              int frame_id,
                              const std::vector<cv::KeyPoint> &keypoints,
                              int image_width,
                              int image_height,
                              std::vector<float> &keypoint_depths)
    {
        std::string dir = preTcwPath;
        std::replace(dir.begin(), dir.end(), '\\', '/');
        if (!dir.empty() && dir.back() != '/')
        {
            dir.push_back('/');
        }
        const std::string depth_path = dir + "depth/" + std::to_string(frame_id) + ".depth";

        constexpr int kRpgDepthWidth = 640;
        constexpr int kRpgDepthHeight = 480;
        std::vector<float> depth_map;
        if (!readDepthMap(depth_path, kRpgDepthWidth, kRpgDepthHeight, depth_map))
        {
            return false;
        }

        const double sx = static_cast<double>(kRpgDepthWidth) / static_cast<double>(std::max(1, image_width));
        const double sy = static_cast<double>(kRpgDepthHeight) / static_cast<double>(std::max(1, image_height));
        keypoint_depths.assign(keypoints.size(), std::numeric_limits<float>::quiet_NaN());
        for (size_t keypoint_id = 0; keypoint_id < keypoints.size(); ++keypoint_id)
        {
            const cv::Point2f &pt = keypoints[keypoint_id].pt;
            const int u = std::clamp(static_cast<int>(std::lround(pt.x * sx)), 0, kRpgDepthWidth - 1);
            const int v = std::clamp(static_cast<int>(std::lround(pt.y * sy)), 0, kRpgDepthHeight - 1);
            const float depth = depth_map[static_cast<size_t>(v) * kRpgDepthWidth + static_cast<size_t>(u)];
            if (std::isfinite(depth) && depth > 1e-6f)
            {
                keypoint_depths[keypoint_id] = depth;
            }
        }
        return true;
    }
}

int textureMeshJointOptimization(const std::string &preTcwPath,
                                 const std::string &outputDirectory,
                                 COMMON_LYJ::CameraType cameraType)
{
    const std::filesystem::path output_dir(outputDirectory);
    const std::string epipolar_path = (output_dir / "epipolar.txt").string();
    const std::string mesh_path = (std::filesystem::path(preTcwPath) / "1.stl").string();
    const std::string output_path = (output_dir / "globalPoses_texture_mesh_joint.txt").string();
    const std::string output_rt_folder = (output_dir / "textureMeshJointOptimization_rt").string();

    std::vector<SLAM_LYJ_Tex::FrameDataTex> frame_storage;
    std::vector<SLAM_LYJ_Tex::MatchDataTex> match_storage;
    if (!SLAM_LYJ_Tex::TexDataIo::readEpipolarFile(
            epipolar_path,
            frame_storage,
            match_storage,
            cameraType,
            nullptr,
            "[texture-mesh-joint]"))
    {
        return 1;
    }
    if (!readInitialPoseFolder(preTcwPath, frame_storage))
    {
        return 1;
    }
    std::cout << "[texture-mesh-joint] using initial poses from "
              << std::filesystem::path(preTcwPath).string() << "\n";

    COMMON_LYJ::BaseTriMesh mesh;
    if (!COMMON_LYJ::readMeshAuto(mesh_path, mesh))
    {
        std::cerr << "[texture-mesh-joint] failed to read mesh " << mesh_path << "\n";
        return 1;
    }

    for (int frame_id = 0; frame_id < static_cast<int>(frame_storage.size()); ++frame_id)
    {
        SLAM_LYJ_Tex::FrameDataTex &frame = frame_storage[static_cast<size_t>(frame_id)];
        frame.fIds.assign(frame.orbKeypoints.size(), mesh.getFn() > 0 ? 0 : -1);
    }
    std::vector<SLAM_LYJ_Tex::FrameDataTex *> frame_ptrs =
        SLAM_LYJ_Tex::TexDataIo::makeFramePtrs(frame_storage);

    int depth_loaded_frames = 0;
    for (int frame_id = 0; frame_id < static_cast<int>(frame_storage.size()); ++frame_id)
    {
        SLAM_LYJ_Tex::FrameDataTex &frame = frame_storage[static_cast<size_t>(frame_id)];
        if (loadRpgDepthForFrame(preTcwPath,
                                 frame_id,
                                 frame.orbKeypoints,
                                 frame.cam->wide(),
                                 frame.cam->height(),
                                 frame.keypointDepths))
        {
            ++depth_loaded_frames;
        }
    }

    std::vector<SLAM_LYJ_Tex::MatchDataTex *> match_ptrs =
        SLAM_LYJ_Tex::TexDataIo::makeMatchPtrs(match_storage);
    if (match_ptrs.empty())
    {
        std::cerr << "[texture-mesh-joint] no valid filtered matches in " << epipolar_path << "\n";
        return 1;
    }

    SLAM_LYJ_Tex::OptimizerTex::TextureMeshJointOptions options;
    options.max_iter = 10;
    options.reprojection_weight = 1.0;
    options.plane_weight = 1.0;
    options.robust_scale = 1.0;
    options.bidirectional_matches = false;
    options.update_depth_from_mesh_each_iteration = true;
    if (depth_loaded_frames == static_cast<int>(frame_storage.size()))
    {
        options.update_depth_from_mesh_each_iteration = false;
        options.reject_by_face_center_distance = false;
        options.plane_weight = 0.0;
        std::cout << "[texture-mesh-joint] using RPG depth fallback for "
                  << depth_loaded_frames << " frames\n";
    }

    SLAM_LYJ_Tex::OptimizerTex::TextureMeshJointResult result;
    std::cout << "[texture-mesh-joint] frames=" << frame_ptrs.size()
              << " pairs=" << match_ptrs.size()
              << " first_image=" << frame_storage.front().cam->wide()
              << "x" << frame_storage.front().cam->height()
              << " mesh_faces=" << mesh.getFn() << "\n";
    if (!SLAM_LYJ_Tex::OptimizerTex::optimizeTextureMeshJoint(
            &mesh,
            frame_ptrs,
            match_ptrs,
            options,
            &result))
    {
        std::cerr << "[texture-mesh-joint] optimize failed\n";
        return 1;
    }

    if (!SLAM_LYJ_Tex::TexDataIo::writeGlobalPoses(
            output_path,
            frame_storage,
            "[texture-mesh-joint]") ||
        !writeRtPoseFolder(output_rt_folder, frame_storage))
    {
        return 1;
    }

    std::cout << "[texture-mesh-joint] iterations=" << result.iterations
              << " observations=" << result.observation_count
              << " final_error=" << result.final_error
              << " wrote " << output_path << " and " << output_rt_folder << "\n";
    return 0;
}
