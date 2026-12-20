#include "globalOpt.h"

#include "extractor/extractorTex.h"
#include "matcher/matcherTex.h"
#include "optimizerImp/optimizerTex.h"
#include "IO/MeshIO.h"
#include "IO/SimpleIO.h"
#include "common/ThreadPool.h"
#include "common/projector.h"
#include "tex_data_io.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <map>
#include <sstream>
#include <thread>
#include <vector>

namespace
{
    using EdgeFeature = SLAM_LYJ_Tex::SurfaceLineFeatureTex;

    double surfaceLineMatchDistance(
        double initialDistance,
        int iteration,
        int iterationCount)
    {
        constexpr double kMinimumDistance = 0.5;
        if (!std::isfinite(initialDistance))
            return kMinimumDistance;
        const double clampedInitial = std::max(kMinimumDistance, initialDistance);
        if (iterationCount <= 1)
            return clampedInitial;
        const double progress = std::clamp(
            static_cast<double>(std::max(0, iteration)) /
                static_cast<double>(iterationCount - 1),
            0.0, 1.0);
        return clampedInitial + (kMinimumDistance - clampedInitial) * progress;
    }

    int boundedThreadCount(int requestedThreads, size_t taskCount, int automaticCap = 0)
    {
        if (taskCount == 0)
            return 1;
        const unsigned int hardwareThreads = std::max(1u, std::thread::hardware_concurrency());
        int automaticThreads = static_cast<int>(
            hardwareThreads > 2 ? hardwareThreads - 2 : 1u);
        if (automaticCap > 0)
            automaticThreads = std::min(automaticThreads, automaticCap);
        const int desiredThreads = requestedThreads > 0
            ? requestedThreads
            : automaticThreads;
        return std::max(1, std::min(desiredThreads, static_cast<int>(taskCount)));
    }

    bool readPinholeParameters(const std::filesystem::path &path,
                               double &fx, double &fy, double &cx, double &cy)
    {
        std::ifstream in(path);
        if (!in)
            return false;
        std::map<std::string, double> values;
        std::string line;
        while (std::getline(in, line))
        {
            std::replace(line.begin(), line.end(), '=', ' ');
            std::istringstream stream(line);
            std::string key;
            double value = 0.0;
            if (stream >> key >> value)
                values[key] = value;
        }
        if (values.count("fx") == 0 || values.count("fy") == 0 ||
            values.count("cx") == 0 || values.count("cy") == 0)
            return false;
        fx = values["fx"];
        fy = values["fy"];
        cx = values["cx"];
        cy = values["cy"];
        return std::isfinite(fx) && std::isfinite(fy) &&
               std::isfinite(cx) && std::isfinite(cy) && fx > 0.0 && fy > 0.0;
    }

    std::filesystem::path findFrameImage(const std::filesystem::path &dataset, int frameId)
    {
        for (const char *extension : {".jpg", ".png", ".jpeg"})
        {
            const std::filesystem::path path =
                dataset / (std::to_string(frameId) + extension);
            if (std::filesystem::exists(path))
                return path;
        }
        return {};
    }

    bool loadSequentialFrames(
        const std::filesystem::path &dataset,
        int maxImages,
        std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames,
        std::vector<int> *loadedSourceFrameIds = nullptr)
    {
        std::vector<int> sourceFrameIds;
        std::error_code error;
        for (const auto &entry : std::filesystem::directory_iterator(dataset, error))
        {
            if (error || !entry.is_regular_file())
                continue;
            const std::string name = entry.path().filename().string();
            if (name.size() <= 7 || name.rfind("rt_", 0) != 0 ||
                entry.path().extension() != ".txt")
                continue;
            const std::string idText = name.substr(3, name.size() - 7);
            if (idText.empty() || !std::all_of(idText.begin(), idText.end(),
                    [](unsigned char ch) { return std::isdigit(ch) != 0; }))
                continue;
            sourceFrameIds.push_back(std::stoi(idText));
        }
        if (error || sourceFrameIds.empty())
            return false;
        std::sort(sourceFrameIds.begin(), sourceFrameIds.end());
        sourceFrameIds.erase(
            std::unique(sourceFrameIds.begin(), sourceFrameIds.end()), sourceFrameIds.end());
        if (maxImages > 0 && maxImages < static_cast<int>(sourceFrameIds.size()))
            sourceFrameIds.resize(static_cast<size_t>(maxImages));

        frames.clear();
        frames.reserve(sourceFrameIds.size());
        for (size_t compactId = 0; compactId < sourceFrameIds.size(); ++compactId)
        {
            const int sourceId = sourceFrameIds[compactId];
            const std::filesystem::path imagePath = findFrameImage(dataset, sourceId);
            const std::filesystem::path cameraPath =
                dataset / ("cam_" + std::to_string(sourceId) + ".txt");
            if (imagePath.empty() || !std::filesystem::exists(cameraPath))
            {
                std::cerr << "[canny-line] missing image or camera for frame "
                          << sourceId << "\n";
                return false;
            }
            cv::Mat image = cv::imread(imagePath.string(), cv::IMREAD_COLOR);
            double fx = 0.0;
            double fy = 0.0;
            double cx = 0.0;
            double cy = 0.0;
            if (image.empty() ||
                !readPinholeParameters(cameraPath, fx, fy, cx, cy))
            {
                std::cerr << "[canny-line] failed to load image or camera for frame "
                          << sourceId << "\n";
                return false;
            }

            frames.emplace_back();
            auto &frame = frames.back();
            frame.id = static_cast<unsigned int>(compactId);
            frame.cam = std::make_shared<COMMON_LYJ::PinholeCamera>(
                image.cols, image.rows, fx, fy, cx, cy);
            if (!COMMON_LYJ::readT34(
                    (dataset / ("rt_" + std::to_string(sourceId) + ".txt")).string(),
                    frame.Tcw) ||
                !frame.ownedComImg.compressCVMat(image))
                return false;
            frame.comImg = &frame.ownedComImg;
            frame.registered = true;
            frame.syncToPose();
        }
        if (loadedSourceFrameIds != nullptr)
            *loadedSourceFrameIds = sourceFrameIds;
        return frames.size() >= 2;
    }

    bool loadFramesWithMatches(const std::filesystem::path &dataset,
                               const std::string &epipolarPath,
                               COMMON_LYJ::CameraType cameraType,
                               int maxImages,
                               std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames,
                               std::vector<SLAM_LYJ_Tex::MatchDataTex> &matches,
                               std::vector<int> *loadedSourceFrameIds = nullptr)
    {
        std::vector<SLAM_LYJ_Tex::FrameDataTex> allFrames;
        if (!SLAM_LYJ_Tex::TexDataIo::readEpipolarFile(
                epipolarPath, allFrames, matches, cameraType, nullptr,
                "[orb-plane-canny-line]"))
            return false;

        std::vector<int> sourceFrameIds;
        sourceFrameIds.reserve(allFrames.size());
        for (int frameId = 0; frameId < static_cast<int>(allFrames.size()); ++frameId)
            sourceFrameIds.push_back(frameId);
        if (maxImages == 2 && allFrames.size() > 2)
        {
            // Frame 0 and frame 1 are not necessarily a matched pair. Pick the
            // first pair present in the epipolar data, then compact it to 0, 1.
            int first = -1;
            int second = -1;
            for (const auto &match : matches)
            {
                uint32_t matchFirst = 0;
                uint32_t matchSecond = 0;
                SLAM_LYJ_Abstract::MatchDataAbr::uint64toTwoUint32(
                    match.id, matchFirst, matchSecond);
                if (matchFirst < allFrames.size() && matchSecond < allFrames.size() &&
                    matchFirst != matchSecond)
                {
                    first = static_cast<int>(matchFirst);
                    second = static_cast<int>(matchSecond);
                    break;
                }
            }
            if (first < 0 || second < 0)
                return false;
            sourceFrameIds = {first, second};
        }
        else if (maxImages > 0 && maxImages < static_cast<int>(allFrames.size()))
        {
            sourceFrameIds.resize(static_cast<size_t>(maxImages));
        }

        if (sourceFrameIds.size() != allFrames.size())
        {
            std::map<int, uint32_t> compactIds;
            frames.reserve(sourceFrameIds.size());
            for (uint32_t compactId = 0; compactId < sourceFrameIds.size(); ++compactId)
            {
                const int sourceId = sourceFrameIds[compactId];
                compactIds[sourceId] = compactId;
                frames.push_back(std::move(allFrames[static_cast<size_t>(sourceId)]));
            }
            matches.erase(std::remove_if(matches.begin(), matches.end(),
                [&compactIds](SLAM_LYJ_Tex::MatchDataTex &match)
                {
                    uint32_t first = 0;
                    uint32_t second = 0;
                    SLAM_LYJ_Abstract::MatchDataAbr::uint64toTwoUint32(
                        match.id, first, second);
                    const auto firstIt = compactIds.find(static_cast<int>(first));
                    const auto secondIt = compactIds.find(static_cast<int>(second));
                    if (firstIt == compactIds.end() || secondIt == compactIds.end())
                        return true;
                    SLAM_LYJ_Abstract::MatchDataAbr::twoUint32toUint64(
                        firstIt->second, secondIt->second, match.id);
                    return false;
                }), matches.end());
        }
        else
        {
            frames = std::move(allFrames);
        }

        for (size_t frameId = 0; frameId < frames.size(); ++frameId)
        {
            auto &frame = frames[frameId];
            if (!COMMON_LYJ::readT34(
                    (dataset / ("rt_" + std::to_string(sourceFrameIds[frameId]) + ".txt")).string(),
                    frame.Tcw))
                return false;
            cv::Mat image = cv::imread(
                (dataset / (std::to_string(sourceFrameIds[frameId]) + ".jpg")).string(),
                cv::IMREAD_COLOR);
            if (image.empty())
                return false;
            if (image.cols != frame.cam->wide() || image.rows != frame.cam->height())
                cv::resize(image, image, cv::Size(frame.cam->wide(), frame.cam->height()),
                           0.0, 0.0, cv::INTER_AREA);
            if (!frame.ownedComImg.compressCVMat(image))
                return false;
            frame.comImg = &frame.ownedComImg;
            frame.registered = true;
        }
        if (loadedSourceFrameIds != nullptr)
            *loadedSourceFrameIds = sourceFrameIds;
        return !matches.empty();
    }

    std::vector<std::pair<int, int>> collectViewPairs(
        const std::vector<SLAM_LYJ_Tex::MatchDataTex> &matches,
        size_t frameCount)
    {
        std::vector<std::pair<int, int>> pairs;
        pairs.reserve(matches.size());
        for (const auto &match : matches)
        {
            uint32_t first = 0;
            uint32_t second = 0;
            SLAM_LYJ_Abstract::MatchDataAbr::uint64toTwoUint32(match.id, first, second);
            if (first < frameCount && second < frameCount && first != second)
                pairs.emplace_back(static_cast<int>(first), static_cast<int>(second));
        }
        std::sort(pairs.begin(), pairs.end());
        pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
        return pairs;
    }

    std::vector<std::pair<int, int>> collectSequentialViewPairs(
        size_t frameCount,
        int window)
    {
        std::vector<std::pair<int, int>> pairs;
        if (frameCount < 2 || window <= 0)
            return pairs;

        const size_t pairWindow = static_cast<size_t>(window);
        for (size_t first = 0; first < frameCount; ++first)
        {
            const size_t end = std::min(frameCount, first + pairWindow + 1);
            for (size_t second = first + 1; second < end; ++second)
                pairs.emplace_back(static_cast<int>(first), static_cast<int>(second));
        }
        return pairs;
    }

    bool buildSurfaceFeatures(
        const COMMON_LYJ::BaseTriMesh &mesh,
        COMMON_LYJ::Projector &projector,
        const SLAM_LYJ_Tex::FrameDataTex &frame,
        const std::vector<SLAM_LYJ_Tex::CannyFeatureTex> &cannyFeatures,
        double minGradientNorm,
        std::vector<EdgeFeature> &surfaceFeatures,
        std::vector<SLAM_LYJ_Tex::SurfaceLine3DFeatureTex> &worldFeatures,
        int projectorSlot = 0)
    {
        COMMON_LYJ::ProBuffer *projection = projector.project(frame.Tcw, projectorSlot);
        if (projection == nullptr)
            return false;
        std::vector<cv::Point2f> imagePoints;
        imagePoints.reserve(cannyFeatures.size());
        for (const auto &feature : cannyFeatures)
            imagePoints.emplace_back(static_cast<float>(feature.x), static_cast<float>(feature.y));

        std::vector<SLAM_LYJ_Tex::Feature3DInfoTex> featureInfo;
        if (!SLAM_LYJ_Tex::ExtractorTex::generate3DInfo(
                &frame, imagePoints, projection->depthsM, projection->fIds, featureInfo))
            return false;

        surfaceFeatures.clear();
        worldFeatures.clear();
        surfaceFeatures.reserve(cannyFeatures.size());
        worldFeatures.reserve(cannyFeatures.size());
        const auto &normals = mesh.getFNormals();
        const COMMON_LYJ::Pose3D Twc = frame.Tcw.inversed();
        for (size_t featureId = 0; featureId < cannyFeatures.size(); ++featureId)
        {
            if (featureId >= featureInfo.size() || !featureInfo[featureId].valid)
                continue;
            const auto &info = featureInfo[featureId];
            if (info.face_id < 0 || info.face_id >= static_cast<int>(normals.size()))
                continue;
            EdgeFeature surfaceFeature;
            const Eigen::Vector3d normalWorld =
                normals[static_cast<size_t>(info.face_id)].cast<double>();
            if (!SLAM_LYJ_Tex::ExtractorTex::makeSurfaceLineFeature(
                    info.point_camera.cast<double>(),
                    frame.Tcw.transformNormal(normalWorld),
                    cannyFeatures[featureId].gradient, *frame.cam,
                    minGradientNorm, surfaceFeature))
                continue;
            Eigen::Vector3d directionWorld =
                Twc.transformNormal(surfaceFeature.line_direction_camera);
            Eigen::Vector3d gradientWorld =
                Twc.transformNormal(surfaceFeature.cross_plane_normal_camera);
            const Eigen::Vector3d pointWorld = Twc * surfaceFeature.point_camera;
            if (!pointWorld.allFinite() || !directionWorld.allFinite() ||
                !gradientWorld.allFinite() || directionWorld.norm() <= 1e-12 ||
                gradientWorld.norm() <= 1e-12)
                continue;
            directionWorld.normalize();
            gradientWorld.normalize();
            surfaceFeatures.push_back(surfaceFeature);
            worldFeatures.push_back({pointWorld.cast<float>(), directionWorld.cast<float>(),
                                     gradientWorld.cast<float>()});
        }
        return !surfaceFeatures.empty();
    }

    bool buildAllSurfaceFeatures(
        const COMMON_LYJ::BaseTriMesh &mesh,
        COMMON_LYJ::Projector &projector,
        const std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames,
        const std::vector<std::vector<SLAM_LYJ_Tex::CannyFeatureTex>> &cannyFeatures,
        double minGradientNorm,
        COMMON_LYJ::ThreadPool &threadPool,
        std::vector<std::vector<EdgeFeature>> &surfaceFeatures,
        std::vector<std::vector<SLAM_LYJ_Tex::SurfaceLine3DFeatureTex>> &worldFeatures,
        size_t &projectedCount)
    {
        if (frames.size() != cannyFeatures.size())
            return false;
        surfaceFeatures.resize(frames.size());
        worldFeatures.resize(frames.size());
        std::vector<int> frameOk(frames.size(), 0);
        threadPool.processWithId(
            [&](uint64_t begin, uint64_t end, uint32_t threadId)
            {
                for (uint64_t frameId = begin; frameId < end; ++frameId)
                {
                    frameOk[static_cast<size_t>(frameId)] = static_cast<int>(
                        buildSurfaceFeatures(
                            mesh, projector, frames[static_cast<size_t>(frameId)],
                            cannyFeatures[static_cast<size_t>(frameId)], minGradientNorm,
                            surfaceFeatures[static_cast<size_t>(frameId)],
                            worldFeatures[static_cast<size_t>(frameId)],
                            static_cast<int>(threadId)));
                }
            },
            0, static_cast<uint64_t>(frames.size()));

        projectedCount = 0;
        for (size_t frameId = 0; frameId < frames.size(); ++frameId)
        {
            if (frameOk[frameId] == 0)
                return false;
            projectedCount += worldFeatures[frameId].size();
        }
        return projectedCount > 0;
    }

    void sampleCannyFeatures(
        std::vector<SLAM_LYJ_Tex::CannyFeatureTex> &features,
        int sampleStride)
    {
        const size_t stride = static_cast<size_t>(std::max(1, sampleStride));
        if (stride <= 1 || features.size() <= 1)
            return;
        std::vector<SLAM_LYJ_Tex::CannyFeatureTex> sampled;
        sampled.reserve((features.size() + stride - 1) / stride);
        for (size_t featureId = 0; featureId < features.size(); featureId += stride)
            sampled.push_back(features[featureId]);
        features.swap(sampled);
    }

    bool matchSurfaceLines3DParallel(
        const std::vector<std::vector<SLAM_LYJ_Tex::SurfaceLine3DFeatureTex>> &featuresByView,
        const std::vector<std::pair<int, int>> &viewPairs,
        const SLAM_LYJ_Tex::SurfaceLine3DMatchOptions &options,
        int requestedThreads,
        std::vector<SLAM_LYJ_Tex::SurfaceLine3DMatchPairTex> &matchPairs,
        int &usedThreads)
    {
        matchPairs.clear();
        usedThreads = 1;
        if (viewPairs.empty())
            return false;

        const int boundedThreads = boundedThreadCount(
            requestedThreads, viewPairs.size());
        if (boundedThreads <= 1)
        {
            return SLAM_LYJ_Tex::MatcherTex::matchSurfaceLines3D(
                featuresByView, viewPairs, options, matchPairs);
        }

        COMMON_LYJ::ThreadPool threadPool(boundedThreads);
        usedThreads = std::max(1, threadPool.currentThreadNum());
        if (usedThreads <= 1)
        {
            return SLAM_LYJ_Tex::MatcherTex::matchSurfaceLines3D(
                featuresByView, viewPairs, options, matchPairs);
        }

        std::vector<std::vector<SLAM_LYJ_Tex::SurfaceLine3DMatchPairTex>> threadMatches(
            static_cast<size_t>(usedThreads));
        threadPool.processWithId(
            [&](uint64_t begin, uint64_t end, uint32_t threadId)
            {
                std::vector<std::pair<int, int>> localPairs(
                    viewPairs.begin() + static_cast<std::ptrdiff_t>(begin),
                    viewPairs.begin() + static_cast<std::ptrdiff_t>(end));
                SLAM_LYJ_Tex::MatcherTex::matchSurfaceLines3D(
                    featuresByView, localPairs, options,
                    threadMatches[static_cast<size_t>(threadId)]);
            },
            0, static_cast<uint64_t>(viewPairs.size()));

        for (auto &localMatches : threadMatches)
        {
            matchPairs.insert(
                matchPairs.end(),
                std::make_move_iterator(localMatches.begin()),
                std::make_move_iterator(localMatches.end()));
        }
        return !matchPairs.empty();
    }

    bool writePoseFolder(const std::filesystem::path &folder,
                         const std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames)
    {
        std::error_code error;
        std::filesystem::create_directories(folder, error);
        if (error)
            return false;
        for (size_t frameId = 0; frameId < frames.size(); ++frameId)
        {
            std::ofstream out(folder / ("rt_" + std::to_string(frameId) + ".txt"));
            if (!out)
                return false;
            const auto &pose = frames[frameId].Tcw;
            out << std::setprecision(17);
            for (int row = 0; row < 3; ++row)
                out << pose.getR()(row, 0) << " " << pose.getR()(row, 1) << " "
                    << pose.getR()(row, 2) << " " << pose.gett()(row) << "\n";
            out << "0 0 0 1\n";
        }
        return true;
    }

    bool writeCannyFeatureText(
        const std::filesystem::path &path,
        const std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames,
        const std::vector<std::vector<SLAM_LYJ_Tex::CannyFeatureTex>> &features)
    {
        if (frames.size() != features.size())
            return false;
        std::ofstream out(path);
        if (!out)
            return false;
        out << std::setprecision(9);
        out << "EdgeFeatureTextVersion 1\n";
        out << "FrameSize " << frames.size() << "\n";
        for (size_t frameId = 0; frameId < frames.size(); ++frameId)
        {
            if (!frames[frameId].cam)
                return false;
            out << "fid " << frameId << "\n";
            out << "imageSize " << frames[frameId].cam->wide() << " "
                << frames[frameId].cam->height() << "\n";
            out << "edgeSize " << features[frameId].size() << "\n";
            for (const auto &feature : features[frameId])
            {
                out << feature.x << " " << feature.y << " "
                    << feature.gradient.x() << " " << feature.gradient.y() << "\n";
            }
        }
        return true;
    }

    bool writeSurfaceLinePly(
        const std::filesystem::path &path,
        const std::vector<SLAM_LYJ_Tex::SurfaceLine3DFeatureTex> &features)
    {
        std::ofstream out(path);
        if (!out)
            return false;
        out << "ply\nformat ascii 1.0\n";
        out << "comment 3D surface line points; nx ny nz are line directions\n";
        out << "element vertex " << features.size() << "\n";
        out << "property float x\nproperty float y\nproperty float z\n";
        out << "property float nx\nproperty float ny\nproperty float nz\n";
        out << "element face 0\nproperty list uchar int vertex_indices\nend_header\n";
        out << std::setprecision(9);
        for (const auto &feature : features)
        {
            Eigen::Vector3f direction = feature.direction_world;
            if (direction.squaredNorm() > 1e-12f)
                direction.normalize();
            out << feature.point_world.x() << " " << feature.point_world.y() << " "
                << feature.point_world.z() << " " << direction.x() << " "
                << direction.y() << " " << direction.z() << "\n";
        }
        return true;
    }

    std::filesystem::path iterationPointCloudPath(
        const std::filesystem::path &output,
        int iteration,
        const char *stage)
    {
        std::ostringstream name;
        name << "canny_point_cloud_iter_" << std::setw(3) << std::setfill('0')
             << iteration << "_" << stage << ".ply";
        return output / name.str();
    }

    bool writeGlobalSurfacePointCloudPly(
        const std::filesystem::path &path,
        const std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames,
        const std::vector<std::vector<EdgeFeature>> &surfaceFeatures,
        size_t &pointCount)
    {
        pointCount = 0;
        if (frames.size() != surfaceFeatures.size())
            return false;
        for (const auto &viewFeatures : surfaceFeatures)
        {
            pointCount += static_cast<size_t>(std::count_if(
                viewFeatures.begin(), viewFeatures.end(),
                [](const EdgeFeature &feature)
                {
                    return feature.point_valid && feature.point_camera.allFinite();
                }));
        }

        std::ofstream out(path, std::ios::binary);
        if (!out)
            return false;
        out << "ply\nformat binary_little_endian 1.0\n";
        out << "comment edge points transformed from camera to world coordinates\n";
        out << "element vertex " << pointCount << "\n";
        out << "property float x\nproperty float y\nproperty float z\n";
        out << "property uchar red\nproperty uchar green\nproperty uchar blue\n";
        out << "property int view_id\nend_header\n";

        static constexpr unsigned char kViewColors[][3] = {
            {230,  57,  70}, { 29,  53,  87}, { 69, 123, 157},
            { 42, 157, 143}, {233, 196, 106}, {244, 162,  97},
            {231, 111,  81}, {106,  76, 147}, { 88, 129,  87},
            {241, 143,   1}, {  0, 150, 199}, {188,  71,  73}};
        constexpr size_t kColorCount = sizeof(kViewColors) / sizeof(kViewColors[0]);
        for (size_t viewId = 0; viewId < frames.size(); ++viewId)
        {
            const COMMON_LYJ::Pose3D Twc = frames[viewId].Tcw.inversed();
            const unsigned char *color = kViewColors[viewId % kColorCount];
            const int storedViewId = static_cast<int>(viewId);
            for (const EdgeFeature &feature : surfaceFeatures[viewId])
            {
                if (!feature.point_valid || !feature.point_camera.allFinite())
                    continue;
                const Eigen::Vector3f pointWorld =
                    (Twc * feature.point_camera).cast<float>();
                if (!pointWorld.allFinite())
                    continue;
                out.write(reinterpret_cast<const char *>(pointWorld.data()),
                          sizeof(float) * 3);
                out.write(reinterpret_cast<const char *>(color), 3);
                out.write(reinterpret_cast<const char *>(&storedViewId), sizeof(storedViewId));
            }
        }
        return out.good();
    }

    bool projectSurfaceFeatureToImage(
        const SLAM_LYJ_Tex::FrameDataTex &frame,
        const SLAM_LYJ_Tex::SurfaceLineFeatureTex &feature,
        cv::Point2f &pixel)
    {
        if (!frame.cam || !feature.point_valid || !feature.point_camera.allFinite())
            return false;
        Eigen::Vector2d uv;
        frame.cam->world2Image(feature.point_camera, uv);
        if (!uv.allFinite())
            return false;
        pixel = cv::Point2f(static_cast<float>(uv.x()), static_cast<float>(uv.y()));
        return true;
    }

    bool writeSurfaceMatchVisualization(
        const std::filesystem::path &output,
        const std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames,
        const std::vector<std::vector<EdgeFeature>> &surfaceFeatures,
        const std::vector<SLAM_LYJ_Tex::SurfaceLine3DMatchPairTex> &matchedPairs,
        int iteration)
    {
        for (const auto &pair : matchedPairs)
        {
            if (pair.view_i < 0 || pair.view_j < 0 ||
                pair.view_i >= static_cast<int>(frames.size()) ||
                pair.view_j >= static_cast<int>(frames.size()) ||
                pair.view_i >= static_cast<int>(surfaceFeatures.size()) ||
                pair.view_j >= static_cast<int>(surfaceFeatures.size()))
                continue;
            cv::Mat imageI;
            cv::Mat imageJ;
            if (frames[static_cast<size_t>(pair.view_i)].comImg == nullptr ||
                frames[static_cast<size_t>(pair.view_j)].comImg == nullptr ||
                !frames[static_cast<size_t>(pair.view_i)].comImg->decompressCVMat(imageI) ||
                !frames[static_cast<size_t>(pair.view_j)].comImg->decompressCVMat(imageJ) ||
                imageI.empty() || imageJ.empty())
                return false;
            if (imageI.channels() == 1)
                cv::cvtColor(imageI, imageI, cv::COLOR_GRAY2BGR);
            if (imageJ.channels() == 1)
                cv::cvtColor(imageJ, imageJ, cv::COLOR_GRAY2BGR);

            const int canvasWidth = imageI.cols + imageJ.cols;
            const int canvasHeight = std::max(imageI.rows, imageJ.rows);
            cv::Mat canvas(canvasHeight, canvasWidth, CV_8UC3, cv::Scalar(0, 0, 0));
            imageI.copyTo(canvas(cv::Rect(0, 0, imageI.cols, imageI.rows)));
            imageJ.copyTo(canvas(cv::Rect(imageI.cols, 0, imageJ.cols, imageJ.rows)));
            for (size_t matchId = 0; matchId < pair.matches.size(); ++matchId)
            {
                const cv::DMatch &match = pair.matches[matchId];
                if (match.queryIdx < 0 || match.trainIdx < 0 ||
                    match.queryIdx >= static_cast<int>(surfaceFeatures[static_cast<size_t>(pair.view_i)].size()) ||
                    match.trainIdx >= static_cast<int>(surfaceFeatures[static_cast<size_t>(pair.view_j)].size()))
                    continue;
                cv::Point2f pointI;
                cv::Point2f pointJ;
                if (!projectSurfaceFeatureToImage(
                        frames[static_cast<size_t>(pair.view_i)],
                        surfaceFeatures[static_cast<size_t>(pair.view_i)][static_cast<size_t>(match.queryIdx)],
                        pointI) ||
                    !projectSurfaceFeatureToImage(
                        frames[static_cast<size_t>(pair.view_j)],
                        surfaceFeatures[static_cast<size_t>(pair.view_j)][static_cast<size_t>(match.trainIdx)],
                        pointJ))
                    continue;
                const cv::Scalar color(
                    static_cast<double>((37 * matchId + 71) % 255),
                    static_cast<double>((83 * matchId + 29) % 255),
                    static_cast<double>((149 * matchId + 11) % 255));
                const cv::Point pointJCanvas(
                    static_cast<int>(std::lround(pointJ.x)) + imageI.cols,
                    static_cast<int>(std::lround(pointJ.y)));
                const cv::Point pointICanvas(
                    static_cast<int>(std::lround(pointI.x)),
                    static_cast<int>(std::lround(pointI.y)));
                cv::circle(canvas, pointICanvas, 3, color, 1, cv::LINE_AA);
                cv::circle(canvas, pointJCanvas, 3, color, 1, cv::LINE_AA);
                cv::line(canvas, pointICanvas, pointJCanvas, color, 1, cv::LINE_AA);
            }
            const std::string stem = "canny_matches_iter_" + std::to_string(iteration) +
                "_pair_" + std::to_string(pair.view_i) + "_" + std::to_string(pair.view_j);
            if (!cv::imwrite((output / (stem + ".png")).string(), canvas))
                return false;
        }
        return true;
    }

}

int cannyLineOptimization(const std::string &datasetPath,
                          const std::string &outputDirectory,
                          COMMON_LYJ::CameraType cameraType,
                          const CannyLineOptimizationOptions &options)
{
    if (cameraType != COMMON_LYJ::PINHOLE)
    {
        std::cerr << "[canny-line] currently requires a pinhole camera\n";
        return 1;
    }
    const std::filesystem::path dataset(datasetPath);
    const std::filesystem::path output(outputDirectory);
    std::error_code outputError;
    std::filesystem::create_directories(output, outputError);
    if (outputError)
    {
        std::cerr << "[canny-line] failed to create output directory "
                  << output.string() << ": " << outputError.message() << "\n";
        return 1;
    }
    std::vector<SLAM_LYJ_Tex::FrameDataTex> frames;
    if (!loadSequentialFrames(
            dataset, options.maxImages, frames))
    {
        std::cerr << "[canny-line] failed to load frames from " << datasetPath << "\n";
        return 1;
    }

    const std::vector<std::pair<int, int>> viewPairs =
        collectSequentialViewPairs(frames.size(), options.sequentialPairWindow);
    if (viewPairs.empty())
    {
        std::cerr << "[canny-line] no sequential view pairs for window "
                  << options.sequentialPairWindow << "\n";
        return 1;
    }
    std::cout << "[canny-line] sequential view pairs=" << viewPairs.size()
              << " window=" << options.sequentialPairWindow << "\n";

    std::filesystem::path meshPath = dataset / "1_simplified_mt_opt.ply";
    if (!std::filesystem::exists(meshPath)) meshPath = dataset / "1_simplified.ply";
    if (!std::filesystem::exists(meshPath)) meshPath = dataset / "1.stl";
    COMMON_LYJ::BaseTriMesh mesh;
    if (!COMMON_LYJ::readMeshAuto(meshPath.string(), mesh))
        return 1;
    auto *camera = dynamic_cast<COMMON_LYJ::PinholeCamera *>(frames.front().cam.get());
    if (camera == nullptr)
        return 1;
    const int requestedProcessingThreads = boundedThreadCount(
        options.processingThreads, frames.size(), 4);
    COMMON_LYJ::ThreadPool processingPool(requestedProcessingThreads);
    const int processingThreads = std::max(1, processingPool.currentThreadNum());
    COMMON_LYJ::Projector projector(&mesh, camera, processingThreads);
    std::cout << "[canny-line] processing_threads=" << processingThreads
              << " requested=" << options.processingThreads << "\n";

    SLAM_LYJ_Tex::CannyExtractOptions cannyOptions;
    cannyOptions.low_threshold = options.lowThreshold;
    cannyOptions.high_threshold = options.highThreshold;
    cannyOptions.max_features = options.maxFeatures;
    std::vector<std::vector<SLAM_LYJ_Tex::CannyFeatureTex>> cannyFeatures(frames.size());
    std::vector<size_t> extractedCannyCounts(frames.size(), 0);
    std::vector<int> cannyOk(frames.size(), 0);
    processingPool.process(
        [&](uint64_t begin, uint64_t end)
        {
            for (uint64_t frameId = begin; frameId < end; ++frameId)
            {
                auto &frameFeatures = cannyFeatures[static_cast<size_t>(frameId)];
                if (!SLAM_LYJ_Tex::ExtractorTex::extractCanny(
                        &frames[static_cast<size_t>(frameId)], cannyOptions, frameFeatures))
                {
                    continue;
                }
                extractedCannyCounts[static_cast<size_t>(frameId)] = frameFeatures.size();
                sampleCannyFeatures(frameFeatures, options.edgeSampleStride);
                cannyOk[static_cast<size_t>(frameId)] = 1;
            }
        },
        0, static_cast<uint64_t>(frames.size()));

    size_t extractedCannyCount = 0;
    size_t cannyCount = 0;
    for (size_t frameId = 0; frameId < frames.size(); ++frameId)
    {
        if (cannyOk[frameId] == 0)
            return 1;
        extractedCannyCount += extractedCannyCounts[frameId];
        cannyCount += cannyFeatures[frameId].size();
    }
    std::cout << "[canny-line] edge_sample_stride="
              << std::max(1, options.edgeSampleStride)
              << " extracted_points=" << extractedCannyCount
              << " sampled_points=" << cannyCount << "\n";
    if (options.debugOutput &&
        !writeCannyFeatureText(output / "edge_features.txt", frames, cannyFeatures))
    {
        std::cerr << "[canny-line] failed to write edge_features.txt\n";
        return 1;
    }

    std::vector<SLAM_LYJ_Tex::FrameDataTex *> framePtrs(frames.size(), nullptr);
    for (size_t frameId = 0; frameId < frames.size(); ++frameId)
        framePtrs[frameId] = &frames[frameId];
    SLAM_LYJ_Tex::SurfaceLine3DMatchOptions matchOptions;
    matchOptions.max_distance = options.lineMaxDistance;
    matchOptions.max_direction_angle_deg = options.lineMaxAngleDeg;
    matchOptions.max_gradient_angle_deg = options.gradientMaxAngleDeg;
    SLAM_LYJ_Tex::OptimizerTex::SurfacePointLineOptions optimizeOptions;
    optimizeOptions.robust_scale = options.robustScale;
    SLAM_LYJ_Tex::OptimizerTex::SurfacePointLineResult result;
    const std::filesystem::path initialPointCloudPath =
        output / "canny_point_cloud_initial.ply";
    const std::filesystem::path finalPointCloudPath =
        output / "canny_point_cloud_final.ply";
    bool wroteInitialPointCloud = false;

    for (int iteration = 0; iteration < std::max(1, options.maxIterations); ++iteration)
    {
        matchOptions.max_distance =
            surfaceLineMatchDistance(
                options.lineMaxDistance, iteration,
                std::max(1, options.maxIterations));
        std::vector<std::vector<EdgeFeature>> surfaceFeatures(frames.size());
        std::vector<std::vector<SLAM_LYJ_Tex::SurfaceLine3DFeatureTex>> worldFeatures(frames.size());
        size_t projectedCount = 0;
        if (!buildAllSurfaceFeatures(
                mesh, projector, frames, cannyFeatures,
                cannyOptions.min_gradient_norm, processingPool,
                surfaceFeatures, worldFeatures, projectedCount))
        {
            return 1;
        }
        if (!wroteInitialPointCloud)
        {
            size_t initialPointCount = 0;
            if (!writeGlobalSurfacePointCloudPly(
                    initialPointCloudPath, frames, surfaceFeatures, initialPointCount))
            {
                std::cerr << "[canny-line] failed to write "
                          << initialPointCloudPath.string() << "\n";
                return 1;
            }
            wroteInitialPointCloud = true;
            std::cout << "[canny-line-point-cloud] stage=initial points="
                      << initialPointCount
                      << " path=" << initialPointCloudPath.string() << "\n";
        }
        optimizeOptions.point_cloud_centers_camera.assign(
            frames.size(), Eigen::Vector3d::Zero());
        processingPool.process(
            [&](uint64_t begin, uint64_t end)
            {
                for (uint64_t frameId = begin; frameId < end; ++frameId)
                {
                    Eigen::Vector3d center = Eigen::Vector3d::Zero();
                    size_t validPointCount = 0;
                    for (const EdgeFeature &feature :
                         surfaceFeatures[static_cast<size_t>(frameId)])
                    {
                        if (!feature.point_valid || !feature.point_camera.allFinite())
                            continue;
                        center += feature.point_camera;
                        ++validPointCount;
                    }
                    if (validPointCount > 0)
                    {
                        optimizeOptions.point_cloud_centers_camera[static_cast<size_t>(frameId)] =
                            center / static_cast<double>(validPointCount);
                    }
                }
            },
            0, static_cast<uint64_t>(surfaceFeatures.size()));
        if (options.debugOutput)
        {
            for (size_t frameId = 0; frameId < worldFeatures.size(); ++frameId)
            {
                const std::filesystem::path plyPath = output /
                    ("canny_surface_lines_iter_" + std::to_string(iteration) +
                     "_frame_" + std::to_string(frameId) + ".ply");
                if (!writeSurfaceLinePly(plyPath, worldFeatures[frameId]))
                {
                    std::cerr << "[canny-line] failed to write " << plyPath.string() << "\n";
                    return 1;
                }
            }
        }
        std::vector<SLAM_LYJ_Tex::SurfaceLine3DMatchPairTex> matchedPairs;
        int usedMatchThreads = 1;
        if (!matchSurfaceLines3DParallel(
                worldFeatures, viewPairs, matchOptions, options.matchThreads,
                matchedPairs, usedMatchThreads))
            return 1;
        if (options.debugOutput && iteration == 0 && !writeSurfaceMatchVisualization(
                output, frames, surfaceFeatures, matchedPairs, iteration))
        {
            std::cerr << "[canny-line] failed to write first-iteration match visualization\n";
            return 1;
        }

        using SurfaceConstraint =
            SLAM_LYJ_Tex::OptimizerTex::SurfacePointLineConstraint;
        std::vector<std::vector<SurfaceConstraint>> threadConstraints(
            static_cast<size_t>(processingThreads));
        processingPool.processWithId(
            [&](uint64_t begin, uint64_t end, uint32_t threadId)
            {
                auto &localConstraints = threadConstraints[static_cast<size_t>(threadId)];
                for (uint64_t pairId = begin; pairId < end; ++pairId)
                {
                    const auto &pair = matchedPairs[static_cast<size_t>(pairId)];
                    for (const cv::DMatch &match : pair.matches)
                    {
                        localConstraints.push_back({
                            pair.view_i, pair.view_j,
                            &surfaceFeatures[static_cast<size_t>(pair.view_i)][static_cast<size_t>(match.queryIdx)],
                            &surfaceFeatures[static_cast<size_t>(pair.view_j)][static_cast<size_t>(match.trainIdx)]});
                    }
                }
            },
            0, static_cast<uint64_t>(matchedPairs.size()));
        size_t constraintCount = 0;
        for (const auto &localConstraints : threadConstraints)
            constraintCount += localConstraints.size();
        std::vector<SurfaceConstraint> constraints;
        constraints.reserve(constraintCount);
        for (auto &localConstraints : threadConstraints)
        {
            constraints.insert(
                constraints.end(),
                std::make_move_iterator(localConstraints.begin()),
                std::make_move_iterator(localConstraints.end()));
        }
        if (options.debugOutput)
        {
            size_t pointCount = 0;
            const std::filesystem::path pointCloudPath =
                iterationPointCloudPath(output, iteration, "before");
            if (!writeGlobalSurfacePointCloudPly(
                    pointCloudPath, frames, surfaceFeatures, pointCount))
            {
                std::cerr << "[canny-line] failed to write "
                          << pointCloudPath.string() << "\n";
                return 1;
            }
            std::cout << "[canny-line-point-cloud] iter=" << iteration
                      << " stage=before points=" << pointCount
                      << " path=" << pointCloudPath.string() << "\n";
        }
        if (!SLAM_LYJ_Tex::OptimizerTex::optimizeSurfacePointLinePoses(
                framePtrs, constraints, optimizeOptions, &result))
            return 1;
        if (options.debugOutput)
        {
            size_t pointCount = 0;
            const std::filesystem::path pointCloudPath =
                iterationPointCloudPath(output, iteration, "after");
            if (!writeGlobalSurfacePointCloudPly(
                    pointCloudPath, frames, surfaceFeatures, pointCount))
            {
                std::cerr << "[canny-line] failed to write "
                          << pointCloudPath.string() << "\n";
                return 1;
            }
            std::cout << "[canny-line-point-cloud] iter=" << iteration
                      << " stage=after points=" << pointCount
                      << " path=" << pointCloudPath.string() << "\n";
        }
        std::cout << "[canny-line] iter=" << iteration
                  << " match_distance_threshold=" << matchOptions.max_distance
                  << " projected_lines=" << projectedCount
                  << " constraints=" << constraints.size()
                  << " pairs=" << result.contributing_pairs
                  << " match_threads=" << usedMatchThreads
                  << " final_error=" << result.final_error << "\n";
    }

    std::vector<std::vector<EdgeFeature>> finalSurfaceFeatures(frames.size());
    std::vector<std::vector<SLAM_LYJ_Tex::SurfaceLine3DFeatureTex>> finalWorldFeatures(frames.size());
    size_t finalProjectedCount = 0;
    if (!buildAllSurfaceFeatures(
            mesh, projector, frames, cannyFeatures,
            cannyOptions.min_gradient_norm, processingPool,
            finalSurfaceFeatures, finalWorldFeatures, finalProjectedCount))
    {
        return 1;
    }
    size_t finalPointCount = 0;
    if (!writeGlobalSurfacePointCloudPly(
            finalPointCloudPath, frames, finalSurfaceFeatures, finalPointCount))
    {
        std::cerr << "[canny-line] failed to write "
                  << finalPointCloudPath.string() << "\n";
        return 1;
    }
    std::cout << "[canny-line-point-cloud] stage=final points="
              << finalPointCount
              << " path=" << finalPointCloudPath.string() << "\n";

    const std::string globalPosePath = (output / "globalPoses_canny_line.txt").string();
    const std::filesystem::path rtFolder = output / "cannyLineOptimization_rt";
    if (!SLAM_LYJ_Tex::TexDataIo::writeGlobalPoses(
            globalPosePath, frames, "[canny-line]") ||
        !writePoseFolder(rtFolder, frames))
        return 1;
    std::cout << "[canny-line] frames=" << frames.size()
              << " input_pairs=" << viewPairs.size()
              << " canny_points=" << cannyCount
              << " iterations=" << std::max(1, options.maxIterations)
              << " wrote " << globalPosePath << " and " << rtFolder.string() << "\n";
    return 0;
}

int orbPlaneCannyLineOptimization(
    const std::string &datasetPath,
    const std::string &outputDirectory,
    COMMON_LYJ::CameraType cameraType,
    const OrbPlaneCannyLineOptimizationOptions &options)
{
    if (cameraType != COMMON_LYJ::PINHOLE)
    {
        std::cerr << "[orb-plane-canny-line] currently requires a pinhole camera\n";
        return 1;
    }

    const std::filesystem::path dataset(datasetPath);
    const std::filesystem::path output(outputDirectory);
    const std::string epipolarPath = (output / "epipolar.txt").string();
    std::vector<SLAM_LYJ_Tex::FrameDataTex> frames;
    std::vector<SLAM_LYJ_Tex::MatchDataTex> matches;
    if (!loadFramesWithMatches(
            dataset, epipolarPath, cameraType, options.maxImages, frames, matches))
    {
        std::cerr << "[orb-plane-canny-line] failed to load frames from "
                  << datasetPath << "\n";
        return 1;
    }
    const std::vector<std::pair<int, int>> viewPairs =
        collectViewPairs(matches, frames.size());
    if (viewPairs.empty())
        return 1;

    std::filesystem::path meshPath = dataset / "1_simplified_mt_opt.ply";
    if (!std::filesystem::exists(meshPath)) meshPath = dataset / "1_simplified.ply";
    if (!std::filesystem::exists(meshPath)) meshPath = dataset / "1.stl";
    COMMON_LYJ::BaseTriMesh mesh;
    if (!COMMON_LYJ::readMeshAuto(meshPath.string(), mesh))
        return 1;
    mesh.enableFNormals();
    mesh.calculateFNormals();

    auto *camera = dynamic_cast<COMMON_LYJ::PinholeCamera *>(frames.front().cam.get());
    if (camera == nullptr)
        return 1;
    COMMON_LYJ::Projector projector(&mesh, camera, 1);

    SLAM_LYJ_Tex::CannyExtractOptions cannyOptions;
    cannyOptions.low_threshold = options.lowThreshold;
    cannyOptions.high_threshold = options.highThreshold;
    cannyOptions.max_features = options.maxFeatures;
    std::vector<std::vector<SLAM_LYJ_Tex::CannyFeatureTex>> cannyFeatures(frames.size());
    size_t cannyCount = 0;
    for (size_t frameId = 0; frameId < frames.size(); ++frameId)
    {
        if (!SLAM_LYJ_Tex::ExtractorTex::extractCanny(
                &frames[frameId], cannyOptions, cannyFeatures[frameId]))
            return 1;
        cannyCount += cannyFeatures[frameId].size();
    }

    std::vector<SLAM_LYJ_Tex::FrameDataTex *> framePtrs(frames.size(), nullptr);
    for (size_t frameId = 0; frameId < frames.size(); ++frameId)
        framePtrs[frameId] = &frames[frameId];
    std::vector<SLAM_LYJ_Tex::MatchDataTex *> matchPtrs(matches.size(), nullptr);
    for (size_t matchId = 0; matchId < matches.size(); ++matchId)
        matchPtrs[matchId] = &matches[matchId];

    SLAM_LYJ_Tex::SurfaceLine3DMatchOptions matchOptions;
    matchOptions.max_distance = options.lineMaxDistance;
    matchOptions.max_direction_angle_deg = options.lineMaxAngleDeg;
    matchOptions.max_gradient_angle_deg = options.gradientMaxAngleDeg;
    SLAM_LYJ_Tex::OptimizerTex::TextureMeshSurfaceLineJointOptions jointOptions;
    jointOptions.texture_mesh.max_iter = 1;
    jointOptions.texture_mesh.reprojection_weight = 1.0;
    jointOptions.texture_mesh.plane_weight = 1.0;
    jointOptions.texture_mesh.robust_scale = 1.0;
    jointOptions.texture_mesh.update_depth_from_mesh_each_iteration = true;
    jointOptions.texture_mesh.bidirectional_matches = false;
    jointOptions.surface_line.weight = 1.0;
    jointOptions.surface_line.robust_scale = options.robustScale;

    SLAM_LYJ_Tex::OptimizerTex::TextureMeshSurfaceLineJointResult result;
    for (int iteration = 0; iteration < std::max(1, options.maxIterations); ++iteration)
    {
        matchOptions.max_distance =
            surfaceLineMatchDistance(
                options.lineMaxDistance, iteration,
                std::max(1, options.maxIterations));
        std::vector<std::vector<EdgeFeature>> surfaceFeatures(frames.size());
        std::vector<std::vector<SLAM_LYJ_Tex::SurfaceLine3DFeatureTex>> worldFeatures(frames.size());
        size_t projectedCount = 0;
        for (size_t frameId = 0; frameId < frames.size(); ++frameId)
        {
            if (!buildSurfaceFeatures(mesh, projector, frames[frameId], cannyFeatures[frameId],
                                      cannyOptions.min_gradient_norm,
                                      surfaceFeatures[frameId], worldFeatures[frameId]))
                return 1;
            projectedCount += worldFeatures[frameId].size();
        }

        std::vector<SLAM_LYJ_Tex::SurfaceLine3DMatchPairTex> matchedPairs;
        if (!SLAM_LYJ_Tex::MatcherTex::matchSurfaceLines3D(
                worldFeatures, viewPairs, matchOptions, matchedPairs))
            return 1;
        if (options.debugOutput && iteration == 0 && !writeSurfaceMatchVisualization(
                output, frames, surfaceFeatures, matchedPairs, iteration))
        {
            std::cerr << "[orb-plane-canny-line] failed to write first-iteration match visualization\n";
            return 1;
        }
        std::vector<SLAM_LYJ_Tex::OptimizerTex::SurfacePointLineConstraint> constraints;
        for (const auto &pair : matchedPairs)
        {
            for (const cv::DMatch &match : pair.matches)
            {
                constraints.push_back({
                    pair.view_i, pair.view_j,
                    &surfaceFeatures[static_cast<size_t>(pair.view_i)][static_cast<size_t>(match.queryIdx)],
                    &surfaceFeatures[static_cast<size_t>(pair.view_j)][static_cast<size_t>(match.trainIdx)]});
            }
        }
        if (constraints.empty() ||
            !SLAM_LYJ_Tex::OptimizerTex::optimizeTextureMeshSurfaceLineJoint(
                &mesh, framePtrs, matchPtrs, constraints, jointOptions, &result))
        {
            std::cerr << "[orb-plane-canny-line] joint optimizer failed at iter="
                      << iteration << "\n";
            return 1;
        }
        std::cout << "[orb-plane-canny-line] iter=" << iteration
                  << " match_distance_threshold=" << matchOptions.max_distance
                  << " projected_lines=" << projectedCount
                  << " orb_observations=" << result.texture_observation_count
                  << " line_constraints=" << result.line_constraint_count
                  << " final_error=" << result.final_error << "\n";
    }

    const std::string globalPosePath =
        (output / "globalPoses_orb_plane_canny_line.txt").string();
    const std::filesystem::path rtFolder = output / "orbPlaneCannyLineOptimization_rt";
    if (!SLAM_LYJ_Tex::TexDataIo::writeGlobalPoses(
            globalPosePath, frames, "[orb-plane-canny-line]") ||
        !writePoseFolder(rtFolder, frames))
        return 1;
    std::cout << "[orb-plane-canny-line] frames=" << frames.size()
              << " input_pairs=" << viewPairs.size()
              << " canny_points=" << cannyCount
              << " iterations=" << std::max(1, options.maxIterations)
              << " wrote " << globalPosePath << " and " << rtFolder.string() << "\n";
    return 0;
}
