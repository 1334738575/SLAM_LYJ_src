#include <Eigen/Dense>
#include "base/Triangler.h"

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    template <typename T>
    bool read(std::ifstream& in, T& value)
    {
        return static_cast<bool>(in.read(reinterpret_cast<char*>(&value), sizeof(T)));
    }

    struct CameraRecord
    {
        int32_t model = -1;
        uint64_t width = 0, height = 0;
        std::vector<double> params;
        std::shared_ptr<COMMON_LYJ::CameraModule> camera;
    };

    struct Observation
    {
        uint32_t image_id = 0;
        uint64_t point2d_idx = 0;
        Eigen::Vector2d uv = Eigen::Vector2d::Zero();
    };

    struct ImageRecord
    {
        uint32_t id = 0;
        int32_t camera_id = -1;
        std::string name;
        COMMON_LYJ::Pose3D tcw;
    };

    struct PointRecord
    {
        Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
        double error = 0.0;
    };

    struct Result
    {
        uint64_t id = 0;
        Eigen::Vector3d colmap = Eigen::Vector3d::Zero();
        Eigen::Vector3d cpp = Eigen::Vector3d::Zero();
        double distance = 0.0;
        double cpp_rmse = 0.0;
        double cpp_max = 0.0;
        double colmap_rmse = 0.0;
        double colmap_max = 0.0;
        double colmap_error = 0.0;
        size_t observations = 0;
    };

    bool readCString(std::ifstream& in, std::string& value)
    {
        value.clear();
        char c = 0;
        while (in.get(c))
        {
            if (c == '\0') return true;
            value.push_back(c);
        }
        return false;
    }

    bool readCameras(const fs::path& path,
                     std::unordered_map<int32_t, CameraRecord>& cameras)
    {
        std::ifstream in(path, std::ios::binary);
        if (!in) return false;
        uint64_t count = 0;
        if (!read(in, count)) return false;
        cameras.reserve(static_cast<size_t>(count));
        for (uint64_t i = 0; i < count; ++i)
        {
            int32_t id = 0, model = 0;
            uint64_t width = 0, height = 0;
            if (!read(in, id) || !read(in, model) || !read(in, width) || !read(in, height)) return false;
            const size_t parameter_count = model == 1 ? 4u : (model == 5 ? 8u : 0u);
            if (parameter_count == 0)
            {
                std::cerr << "Unsupported COLMAP camera model id " << model << " for camera " << id << "\n";
                return false;
            }
            CameraRecord record;
            record.model = model;
            record.width = width;
            record.height = height;
            record.params.resize(parameter_count);
            for (double& parameter : record.params)
                if (!read(in, parameter)) return false;
            if (model == 1)
                record.camera = std::make_shared<COMMON_LYJ::PinholeCamera>(static_cast<int>(width), static_cast<int>(height), record.params);
            else
                record.camera = std::make_shared<COMMON_LYJ::FisheyeCamera>(static_cast<int>(width), static_cast<int>(height), record.params);
            cameras.emplace(id, std::move(record));
        }
        return true;
    }

    Eigen::Matrix3d colmapRotation(const double q[4])
    {
        Eigen::Quaterniond quat(q[0], q[1], q[2], q[3]);
        quat.normalize();
        return quat.toRotationMatrix();
    }

    bool readImages(const fs::path& path,
                    std::unordered_map<uint32_t, ImageRecord>& images,
                    std::unordered_map<uint64_t, std::vector<Observation>>& observations)
    {
        std::ifstream in(path, std::ios::binary);
        if (!in) return false;
        uint64_t count = 0;
        if (!read(in, count)) return false;
        images.reserve(static_cast<size_t>(count));
        for (uint64_t i = 0; i < count; ++i)
        {
            ImageRecord image;
            uint32_t id = 0;
            double q[4] = {}, t[3] = {};
            if (!read(in, id)) return false;
            for (double& value : q) if (!read(in, value)) return false;
            for (double& value : t) if (!read(in, value)) return false;
            if (!read(in, image.camera_id) || !readCString(in, image.name)) return false;
            image.id = id;
            image.tcw = COMMON_LYJ::Pose3D(colmapRotation(q), Eigen::Vector3d(t[0], t[1], t[2]));
            uint64_t point_count = 0;
            if (!read(in, point_count)) return false;
            for (uint64_t point_idx = 0; point_idx < point_count; ++point_idx)
            {
                double x = 0.0, y = 0.0;
                int64_t point3d_id = -1;
                if (!read(in, x) || !read(in, y) || !read(in, point3d_id)) return false;
                if (point3d_id >= 0)
                    observations[static_cast<uint64_t>(point3d_id)].push_back({id, point_idx, Eigen::Vector2d(x, y)});
            }
            images.emplace(id, std::move(image));
        }
        return true;
    }

    bool readPoints(const fs::path& path, std::unordered_map<uint64_t, PointRecord>& points)
    {
        std::ifstream in(path, std::ios::binary);
        if (!in) return false;
        uint64_t count = 0;
        if (!read(in, count)) return false;
        points.reserve(static_cast<size_t>(count));
        for (uint64_t i = 0; i < count; ++i)
        {
            uint64_t id = 0;
            PointRecord point;
            uint8_t rgb[3] = {};
            uint64_t track_length = 0;
            if (!read(in, id) || !read(in, point.xyz.x()) || !read(in, point.xyz.y()) || !read(in, point.xyz.z()) ||
                !read(in, rgb[0]) || !read(in, rgb[1]) || !read(in, rgb[2]) || !read(in, point.error) || !read(in, track_length))
                return false;
            for (uint64_t j = 0; j < track_length; ++j)
            {
                uint32_t image_id = 0, point2d_idx = 0;
                if (!read(in, image_id) || !read(in, point2d_idx)) return false;
            }
            points.emplace(id, point);
        }
        return true;
    }

    bool validProjection(const COMMON_LYJ::CameraModule& camera,
                         const COMMON_LYJ::Pose3D& tcw,
                         const Eigen::Vector3d& point,
                         const Eigen::Vector2d& observed,
                         double& error)
    {
        const Eigen::Vector3d pc = tcw * point;
        if (!pc.allFinite()) return false;
        Eigen::Vector3d ray;
        camera.image2Ray(observed.x(), observed.y(), ray);
        if (!ray.allFinite() || ray.norm() < 1e-12) return false;
        if (camera.getType() == COMMON_LYJ::FISHEYE ? ray.dot(pc) <= 0.0 : pc.z() <= 0.0) return false;
        Eigen::Vector2d projected;
        camera.world2Image(pc, projected);
        error = (projected - observed).norm();
        return std::isfinite(error);
    }

    void writePly(const fs::path& path, const std::vector<Result>& results, bool cpp)
    {
        std::ofstream out(path);
        out << "ply\nformat ascii 1.0\nelement vertex " << results.size()
            << "\nproperty float x\nproperty float y\nproperty float z\n"
            << "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
        out << std::setprecision(17);
        for (const Result& result : results)
        {
            const Eigen::Vector3d& p = cpp ? result.cpp : result.colmap;
            if (cpp) out << p.x() << ' ' << p.y() << ' ' << p.z() << " 40 210 100\n";
            else out << p.x() << ' ' << p.y() << ' ' << p.z() << " 60 120 240\n";
        }
    }

    void writeSummary(const fs::path& path, const std::vector<Result>& results, size_t attempted, size_t failed)
    {
        double sum = 0.0, sum2 = 0.0, max_distance = 0.0;
        std::vector<double> distances;
        distances.reserve(results.size());
        for (const Result& result : results)
        {
            sum += result.distance;
            sum2 += result.distance * result.distance;
            max_distance = std::max(max_distance, result.distance);
            distances.push_back(result.distance);
        }
        std::sort(distances.begin(), distances.end());
        auto percentile = [&](double p) { return distances.empty() ? 0.0 : distances[std::min(distances.size() - 1, static_cast<size_t>(p * (distances.size() - 1)))]; };
        const double n = static_cast<double>(results.size());
        std::ofstream out(path);
        out << std::setprecision(17) << "{\n"
            << "  \"attempted\": " << attempted << ",\n"
            << "  \"successful\": " << results.size() << ",\n"
            << "  \"failed\": " << failed << ",\n"
            << "  \"distance_3d_mean\": " << (n > 0 ? sum / n : 0.0) << ",\n"
            << "  \"distance_3d_rmse\": " << (n > 0 ? std::sqrt(sum2 / n) : 0.0) << ",\n"
            << "  \"distance_3d_median\": " << percentile(0.5) << ",\n"
            << "  \"distance_3d_p95\": " << percentile(0.95) << ",\n"
            << "  \"distance_3d_max\": " << max_distance << "\n}\n";
    }
}

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: colmap_cpp_triangulation <model_dir> [output_dir] [max_points]\n";
        return 2;
    }
    const fs::path model_dir(argv[1]);
    const fs::path output_dir = argc >= 3 ? fs::path(argv[2]) : model_dir;
    const size_t max_points = argc >= 4 ? static_cast<size_t>(std::stoull(argv[3])) : std::numeric_limits<size_t>::max();
    fs::create_directories(output_dir);

    std::unordered_map<int32_t, CameraRecord> cameras;
    std::unordered_map<uint32_t, ImageRecord> images;
    std::unordered_map<uint64_t, std::vector<Observation>> observations;
    std::unordered_map<uint64_t, PointRecord> points;
    if (!readCameras(model_dir / "cameras.bin", cameras) ||
        !readImages(model_dir / "images.bin", images, observations) ||
        !readPoints(model_dir / "points3D.bin", points))
    {
        std::cerr << "Failed to read COLMAP model from " << model_dir << "\n";
        return 1;
    }
    std::cerr << "Loaded cameras=" << cameras.size() << " images=" << images.size()
              << " points=" << points.size() << " observed_ids=" << observations.size() << "\n";

    std::vector<Result> results;
    results.reserve(std::min(points.size(), max_points));
    size_t attempted = 0, failed = 0;
    COMMON_LYJ::TrianglerPoint3D triangulator;
    COMMON_LYJ::TrianglerPoint3DOption option;
    option.inlineErrTh = 5.0;
    for (const auto& entry : points)
    {
        if (results.size() >= max_points) break;
        const uint64_t point_id = entry.first;
        const auto obs_it = observations.find(point_id);
        if (obs_it == observations.end() || obs_it->second.size() < 2) continue;
        ++attempted;
        std::vector<Eigen::Vector2d> uvs;
        std::vector<COMMON_LYJ::Pose3D> poses;
        std::vector<const COMMON_LYJ::CameraModule*> cams;
        uvs.reserve(obs_it->second.size()); poses.reserve(obs_it->second.size()); cams.reserve(obs_it->second.size());
        for (const Observation& observation : obs_it->second)
        {
            const auto image_it = images.find(observation.image_id);
            if (image_it == images.end()) continue;
            const auto camera_it = cameras.find(image_it->second.camera_id);
            if (camera_it == cameras.end() || !camera_it->second.camera) continue;
            uvs.push_back(observation.uv);
            poses.push_back(image_it->second.tcw);
            cams.push_back(camera_it->second.camera.get());
        }
        if (uvs.size() < 2) { ++failed; continue; }
        Eigen::Vector3d triangulated;
        if (!triangulator.runDirect(uvs, poses, cams, triangulated)) { ++failed; continue; }
        Result result;
        result.id = point_id;
        result.colmap = entry.second.xyz;
        result.cpp = triangulated;
        result.distance = (result.cpp - result.colmap).norm();
        result.colmap_error = entry.second.error;
        result.observations = uvs.size();
        double cpp_sum2 = 0.0, colmap_sum2 = 0.0;
        for (size_t i = 0; i < uvs.size(); ++i)
        {
            double cpp_error = 0.0, colmap_error = 0.0;
            if (validProjection(*cams[i], poses[i], result.cpp, uvs[i], cpp_error))
            {
                cpp_sum2 += cpp_error * cpp_error;
                result.cpp_max = std::max(result.cpp_max, cpp_error);
            }
            if (validProjection(*cams[i], poses[i], result.colmap, uvs[i], colmap_error))
            {
                colmap_sum2 += colmap_error * colmap_error;
                result.colmap_max = std::max(result.colmap_max, colmap_error);
            }
        }
        result.cpp_rmse = std::sqrt(cpp_sum2 / static_cast<double>(uvs.size()));
        result.colmap_rmse = std::sqrt(colmap_sum2 / static_cast<double>(uvs.size()));
        results.push_back(result);
        if ((results.size() % 10000) == 0) std::cerr << "Triangulated " << results.size() << " points\n";
    }

    std::sort(results.begin(), results.end(), [](const Result& a, const Result& b) { return a.id < b.id; });
    writePly(output_dir / "cpp_triangulated_points.ply", results, true);
    writePly(output_dir / "colmap_points_matched.ply", results, false);
    std::ofstream csv(output_dir / "cpp_vs_colmap_triangulation.csv");
    csv << "point3d_id,observation_count,colmap_x,colmap_y,colmap_z,cpp_x,cpp_y,cpp_z,distance_3d,cpp_reprojection_rmse_px,cpp_reprojection_max_px,colmap_reprojection_rmse_px,colmap_reprojection_max_px,colmap_point_error\n";
    csv << std::setprecision(17);
    for (const Result& r : results)
        csv << r.id << ',' << r.observations << ',' << r.colmap.x() << ',' << r.colmap.y() << ',' << r.colmap.z() << ','
            << r.cpp.x() << ',' << r.cpp.y() << ',' << r.cpp.z() << ',' << r.distance << ',' << r.cpp_rmse << ',' << r.cpp_max << ','
            << r.colmap_rmse << ',' << r.colmap_max << ',' << r.colmap_error << '\n';
    writeSummary(output_dir / "cpp_vs_colmap_triangulation_summary.json", results, attempted, failed);
    std::cout << "attempted=" << attempted << " successful=" << results.size() << " failed=" << failed << '\n';
    std::cout << "output_dir=" << output_dir << '\n';
    return 0;
}
