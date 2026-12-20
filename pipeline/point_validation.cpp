#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <system_error>
#include <vector>

#include <Eigen/Dense>

#include "globalOpt.h"
#include "base/Pose.h"
#include "common/BaseTriMesh.h"
#include "IO/MeshIO.h"
#include "common/PointAlign.h"

namespace
{
    std::string cleanNumberToken(const std::string &token)
    {
        std::string cleaned;
        cleaned.reserve(token.size());
        for (char ch : token)
        {
            if (std::isdigit(static_cast<unsigned char>(ch)) || ch == '+' || ch == '-' ||
                ch == '.' || ch == 'e' || ch == 'E')
            {
                cleaned.push_back(ch);
            }
        }
        return cleaned;
    }

    bool readNumber(std::istream &in, double &value)
    {
        std::string token;
        while (in >> token)
        {
            const std::string cleaned = cleanNumberToken(token);
            if (cleaned.empty() || cleaned == "+" || cleaned == "-" || cleaned == "." ||
                cleaned == "e" || cleaned == "E")
            {
                continue;
            }
            try
            {
                size_t consumed = 0;
                value = std::stod(cleaned, &consumed);
                if (consumed == cleaned.size())
                    return true;
            }
            catch (const std::exception &)
            {
            }
        }
        return false;
    }

    bool readGlobalPoses(const std::string &path, std::vector<COMMON_LYJ::Pose3D> &poses)
    {
        std::ifstream in(path);
        if (!in)
        {
            std::cerr << "failed to open " << path << "\n";
            return false;
        }

        std::string tag;
        int frameCount = 0;
        in >> tag >> frameCount;
        if (tag != "FrameSize" || frameCount <= 0)
        {
            std::cerr << "invalid pose header: " << path << "\n";
            return false;
        }

        poses.assign(static_cast<size_t>(frameCount), COMMON_LYJ::Pose3D());
        for (int i = 0; i < frameCount; ++i)
        {
            int id = -1;
            std::string idTag;
            std::string rTag;
            std::string tTag;
            if (!(in >> idTag >> id >> rTag) || idTag != "id" || rTag != "R" ||
                id < 0 || id >= frameCount)
            {
                std::cerr << "invalid pose record near " << i << "\n";
                return false;
            }
            Eigen::Matrix3d R;
            Eigen::Vector3d t;
            for (int r = 0; r < 3; ++r)
            {
                for (int c = 0; c < 3; ++c)
                {
                    if (!readNumber(in, R(r, c)))
                        return false;
                }
            }
            if (!(in >> tTag) || tTag != "t")
                return false;
            for (int r = 0; r < 3; ++r)
            {
                if (!readNumber(in, t(r)))
                    return false;
            }
            poses[static_cast<size_t>(id)] = COMMON_LYJ::Pose3D(R, t);
        }
        return true;
    }

    bool writeGlobalPoses(const std::string &path, const std::vector<COMMON_LYJ::Pose3D> &poses)
    {
        std::ofstream out(path);
        if (!out)
            return false;
        out << std::setprecision(17);
        out << "FrameSize " << poses.size() << "\n";
        for (int i = 0; i < static_cast<int>(poses.size()); ++i)
        {
            out << "id " << i << "\n";
            out << "R\n";
            out << poses[static_cast<size_t>(i)].getR() << "\n";
            out << "t\n";
            out << poses[static_cast<size_t>(i)].gett() << "\n";
        }
        return true;
    }

    bool isRtPoseFile(const std::filesystem::path &path)
    {
        const std::string name = path.filename().string();
        if (name.size() <= 7 || name.rfind("rt_", 0) != 0 || path.extension() != ".txt")
            return false;
        return std::all_of(name.begin() + 3, name.end() - 4, [](char ch) {
            return std::isdigit(static_cast<unsigned char>(ch));
        });
    }

    bool writeRtPoseFolder(const std::string &folder, const std::vector<COMMON_LYJ::Pose3D> &poses)
    {
        namespace fs = std::filesystem;

        std::error_code ec;
        fs::create_directories(folder, ec);
        if (ec)
        {
            std::cerr << "[point-validation] failed to create pose folder " << folder
                      << ": " << ec.message() << "\n";
            return false;
        }

        for (const fs::directory_entry &entry : fs::directory_iterator(folder, ec))
        {
            if (ec)
                break;
            if (entry.is_regular_file(ec) && !ec && isRtPoseFile(entry.path()))
                fs::remove(entry.path(), ec);
            if (ec)
            {
                std::cerr << "[point-validation] failed to clean old pose file in "
                          << folder << ": " << ec.message() << "\n";
                return false;
            }
        }

        for (int i = 0; i < static_cast<int>(poses.size()); ++i)
        {
            const fs::path path = fs::path(folder) / ("rt_" + std::to_string(i) + ".txt");
            std::ofstream out(path);
            if (!out)
            {
                std::cerr << "[point-validation] failed to open output pose " << path.string() << "\n";
                return false;
            }
            const COMMON_LYJ::Pose3D &pose = poses[static_cast<size_t>(i)];
            out << std::setprecision(17);
            out << pose.getR()(0, 0) << " " << pose.getR()(0, 1) << " " << pose.getR()(0, 2) << " " << pose.gett()(0) << "\n";
            out << pose.getR()(1, 0) << " " << pose.getR()(1, 1) << " " << pose.getR()(1, 2) << " " << pose.gett()(1) << "\n";
            out << pose.getR()(2, 0) << " " << pose.getR()(2, 1) << " " << pose.getR()(2, 2) << " " << pose.gett()(2) << "\n";
            out << "0 0 0 1\n";
        }
        return true;
    }

    bool readXYZPoints(const std::string &path, std::vector<Eigen::Vector3f> &points)
    {
        points.clear();
        std::ifstream in(path);
        if (!in)
            return false;
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        while (in >> x >> y >> z)
        {
            Eigen::Vector3f point(x, y, z);
            if (point.allFinite())
                points.push_back(point);
        }
        return !points.empty();
    }

    bool writeXYZPoints(const std::string &path, const std::vector<Eigen::Vector3f> &points)
    {
        std::ofstream out(path);
        if (!out)
            return false;
        out << std::setprecision(9);
        for (const Eigen::Vector3f &point : points)
        {
            if (point.allFinite())
                out << point(0) << " " << point(1) << " " << point(2) << "\n";
        }
        return true;
    }

    bool writePointCloudPly(const std::string &path, const std::vector<Eigen::Vector3f> &points)
    {
        COMMON_LYJ::BaseTriMesh cloud;
        std::vector<Eigen::Vector3f> finitePoints;
        finitePoints.reserve(points.size());
        for (const Eigen::Vector3f &point : points)
        {
            if (point.allFinite())
                finitePoints.push_back(point);
        }
        cloud.setVertexs(finitePoints);
        COMMON_LYJ::writePLY(path, cloud);
        return !finitePoints.empty();
    }

    std::vector<Eigen::Vector3f> samplePointCloud(const std::vector<Eigen::Vector3f> &points, int maxPoints)
    {
        if (maxPoints <= 0 || static_cast<int>(points.size()) <= maxPoints)
            return points;
        const int step = std::max(1, static_cast<int>(points.size()) / maxPoints);
        std::vector<Eigen::Vector3f> sampled;
        sampled.reserve(static_cast<size_t>(maxPoints) + 1);
        for (int i = 0; i < static_cast<int>(points.size()); i += step)
        {
            if (points[static_cast<size_t>(i)].allFinite())
                sampled.push_back(points[static_cast<size_t>(i)]);
        }
        return sampled;
    }

    void transformW2CPoseByWorldSim3(const COMMON_LYJ::PointAlignResult &transform, COMMON_LYJ::Pose3D &Tcw)
    {
        const Eigen::Matrix3d RcwNew = Tcw.getR() * transform.R.transpose();
        const Eigen::Vector3d tcwNew = transform.scale * Tcw.gett() - RcwNew * transform.t;
        Tcw.setR(RcwNew);
        Tcw.sett(tcwNew);
    }

    void transformPoints(const COMMON_LYJ::PointAlignResult &transform, std::vector<Eigen::Vector3f> &points)
    {
        for (Eigen::Vector3f &point : points)
        {
            if (point.allFinite())
                point = transform.transform(point);
        }
    }
}

int pointValidation(const std::string &preTcwPath, const std::string &outputDirectory)
{
    const std::filesystem::path outputDir(outputDirectory);
    const std::string pointsPath = (outputDir / "pointsAfterOptimize_pose_aligned.txt").string();
    const std::string posePath = (outputDir / "globalPoses3.txt").string();
    const std::string stlPath = preTcwPath + "1.stl";
    const std::string outputPointsTxt = (outputDir / "pointsAfterOptimize_mesh_aligned.txt").string();
    const std::string outputPointsPly = (outputDir / "pointsAfterOptimize_mesh_aligned.ply").string();
    const std::string outputPosePath = (outputDir / "globalPoses3_point_aligned.txt").string();
    const std::string outputRtFolder = (outputDir / "pointValidation_rt").string();

    std::vector<Eigen::Vector3f> points;
    if (!readXYZPoints(pointsPath, points))
    {
        std::cerr << "[point-validation] failed to read " << pointsPath << "\n";
        return 1;
    }

    COMMON_LYJ::BaseTriMesh stlMesh;
    if (!COMMON_LYJ::readMeshAuto(stlPath, stlMesh))
    {
        std::cerr << "[point-validation] failed to read mesh " << stlPath << "\n";
        return 1;
    }
    std::vector<Eigen::Vector3f> target = stlMesh.getVertexs();
    if (target.empty())
    {
        std::cerr << "[point-validation] mesh has no vertices " << stlPath << "\n";
        return 1;
    }

    std::vector<COMMON_LYJ::Pose3D> poses;
    if (!readGlobalPoses(posePath, poses))
    {
        std::cerr << "[point-validation] failed to read " << posePath << "\n";
        return 1;
    }

    const std::vector<Eigen::Vector3f> sampledSource = samplePointCloud(points, 200000);
    const std::vector<Eigen::Vector3f> sampledTarget = samplePointCloud(target, 300000);

    COMMON_LYJ::PointAlignOptions options;
    options.max_iterations = 300;
    options.sample_step = 10;
    options.min_correspondences = 10;
    options.keep_ratio = 1.0;
    options.mad_sigma = 1.0;
    options.max_match_distance = 500.0;

    COMMON_LYJ::PointAlignResult transform;
    if (!COMMON_LYJ::PointAlign::alignWithScale(sampledSource, sampledTarget, transform, options))
    {
        std::cerr << "[point-validation] point align failed\n";
        return 1;
    }

    transformPoints(transform, points);
    for (COMMON_LYJ::Pose3D &pose : poses)
        transformW2CPoseByWorldSim3(transform, pose);

    if (!writeXYZPoints(outputPointsTxt, points) ||
        !writePointCloudPly(outputPointsPly, points) ||
        !writeGlobalPoses(outputPosePath, poses) ||
        !writeRtPoseFolder(outputRtFolder, poses))
    {
        std::cerr << "[point-validation] failed to write outputs\n";
        return 1;
    }

    std::cout << "[point-validation] scale=" << transform.scale
              << " rmse=" << transform.rmse
              << " correspondences=" << transform.correspondences
              << " wrote " << outputPointsTxt << ", " << outputPosePath
              << ", and " << outputRtFolder << "\n";
    return 0;
}
