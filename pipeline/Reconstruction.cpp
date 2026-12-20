#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <algorithm>
#include <cctype>
#include <string>
#include <sstream>
#include <memory>
#include <vector>
#include <utility>

#include "Reconstruction.h"
#include "FastSfmPipeline.h"
#include "ImageCommon/FrameInput.h"
#include "tex_data_io.h"
#include "base/CameraModule.h"
#include "PipelineTex/processorTex.h"
#include "IO/SimpleIO.h"
#include "common/PoseAlign.h"
#include "common/BaseTriMesh.h"
#include "IO/MeshIO.h"

#include "pipeline/globalOpt.h"

namespace fs = std::filesystem;

namespace
{

#ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
constexpr const char *kPoseBackendName = "poselib";
#else
constexpr const char *kPoseBackendName = "poseliblyj";
#endif

std::string outputFile(const std::string &outputDirectory, const std::string &filename)
{
    return (fs::path(outputDirectory) / filename).string();
}

bool readXYZPoints(const std::string &path, std::vector<Eigen::Vector3f> &points)
{
    points.clear();
    std::ifstream in(path);
    if (!in.is_open())
    {
        return false;
    }

    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    while (in >> x >> y >> z)
    {
        Eigen::Vector3f point(x, y, z);
        if (point.allFinite())
        {
            points.push_back(point);
        }
    }
    return !points.empty();
}

bool writeXYZPoints(const std::string &path, const std::vector<Eigen::Vector3f> &points)
{
    std::ofstream out(path);
    if (!out.is_open())
    {
        return false;
    }
    out << std::setprecision(9);
    for (const Eigen::Vector3f &point : points)
    {
        if (point.allFinite())
        {
            out << point(0) << " " << point(1) << " " << point(2) << "\n";
        }
    }
    return true;
}

bool writePointCloudPly(const std::string &path, const std::vector<Eigen::Vector3f> &points)
{
    COMMON_LYJ::BaseTriMesh cloud;
    std::vector<Eigen::Vector3f> finite_points;
    finite_points.reserve(points.size());
    for (const Eigen::Vector3f &point : points)
    {
        if (point.allFinite())
        {
            finite_points.push_back(point);
        }
    }
    cloud.setVertexs(finite_points);
    COMMON_LYJ::writePLY(path, cloud);
    return !finite_points.empty();
}

bool processDataset(const FASTSFM_LYJ::ReconstructionOptions& config, const std::string& outputDirectory)
{
    std::string error;
    std::vector<COMMON_LYJ::Pose3D> preTcws;
    if (!FASTSFM_LYJ::readPriorTrajectory(config.datasetDir, config.maxImages, preTcws, &error))
    {
        std::cerr << "[dataset] " << error << '\n';
        return false;
    }
    COMMON_LYJ::BaseTriMesh btm;
    if (!config.extractFeaturesOnly && config.useMesh)
    {
        const fs::path directory(config.datasetDir);
        const auto meshPath = (directory / (fs::exists(directory / "1.stl") ? "1.stl" : "1.obj")).string();
        if (!COMMON_LYJ::readMeshAuto(meshPath, btm) || btm.getFn() <= 0)
        {
            std::cerr << "[dataset] failed to load mesh: " << meshPath
                      << "; use --no-mesh for image-only processing\n";
            return false;
        }
    }
    const int count = static_cast<int>(preTcws.size());
    std::vector<COMMON_LYJ::CompressedImage> comImgs(count);
    std::vector<COMMON_LYJ::CompressedImage*> comImgsPtr(count);
    std::vector<std::shared_ptr<COMMON_LYJ::CameraModule>> cameras(count);
    const bool fullSize = SLAM_LYJ_Tex::isAliked(config.featureType);
    for (int i = 0; i < count; ++i)
    {
        if (!SLAM_LYJ_Tex::readFrame(config.datasetDir, i, fullSize, config.cameraType,
                                     comImgs[i], cameras[i], nullptr, &error))
        {
            std::cerr << "[dataset] " << error << '\n';
            return false;
        }
        comImgsPtr[i] = &comImgs[i];
    }

    SLAM_LYJ_Tex::ProcessorTex::Options processorOptions;
    processorOptions.dbow_vocabulary_path = config.dbowVocabularyPath;
    processorOptions.dbow_min_score = config.dbowMinScore;
    processorOptions.feature_type = config.featureType;
    processorOptions.aliked = config.aliked;
    processorOptions.descriptor_type = config.descriptorType;
    processorOptions.output_directory = outputDirectory;
    processorOptions.sequence_only = config.sequenceOnly;
    processorOptions.extract_features_only = config.extractFeaturesOnly;
    processorOptions.extract_point_features = config.extractPointFeatures;
    processorOptions.extract_edge_features = config.extractEdgeFeatures;
    processorOptions.canny_options = config.cannyOptions;
    processorOptions.mesh = config.useMesh && btm.getFn() > 0 ? &btm : nullptr;
    processorOptions.pre_tcws = std::move(preTcws);
    processorOptions.generate_pairs_only = config.generatePairs;
    SLAM_LYJ_Tex::ProcessorTex processor(nullptr, processorOptions);
    return processor.processCompressedImages(comImgsPtr, cameras);
}

void writeCameraAxes(std::string _name, std::vector<COMMON_LYJ::Pose3D> &_Tcws)
{
    std::ofstream f2(_name);
    Eigen::Vector3d X(10, 0, 0);
    Eigen::Vector3d Y(0, 10, 0);
    Eigen::Vector3d Z(0, 0, 10);
    for (int i = 0; i < _Tcws.size(); ++i)
    {
        COMMON_LYJ::Pose3D Twc = _Tcws[i].inversed();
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
}
bool alignStage(const std::string& dataset, const std::string& output, bool fastmap,
                const std::string& inputFile, const std::string& suffix, bool alignPoints = false)
{
    std::vector<SLAM_LYJ_Tex::FrameDataTex> frames;
    if (!SLAM_LYJ_Tex::TexDataIo::readGlobalPoses(outputFile(output, inputFile), frames))
        return false;

    std::vector<COMMON_LYJ::Pose3D> poses, priors(frames.size());
    poses.reserve(frames.size());
    for (size_t i = 0; i < frames.size(); ++i)
    {
        poses.push_back(frames[i].Tcw);
        if (!COMMON_LYJ::readT34(dataset + "rt_" + std::to_string(i) + ".txt", priors[i]))
            return false;
    }

    writeCameraAxes(outputFile(output, "globalLoc" + suffix + ".txt"), poses);
    std::vector<Eigen::Vector3f> points;
    const bool havePoints = alignPoints && readXYZPoints(outputFile(output, "pointsAfterOptimize.txt"), points);
    auto* cloud = havePoints ? &points : nullptr;
    if (!alignPoseRANSAC(priors, poses, cloud, fastmap) && fastmap)
        alignPose(priors, poses, cloud);
    if (havePoints)
    {
        writeXYZPoints(outputFile(output, "pointsAfterOptimize_pose_aligned.txt"), points);
        writePointCloudPly(outputFile(output, "pointsAfterOptimize_pose_aligned.ply"), points);
    }
    writeCameraAxes(outputFile(output, "globalLocPre" + suffix + ".txt"), priors);
    writeCameraAxes(outputFile(output, "globalLocAlg" + suffix + ".txt"), poses);

    // The next stage reads these aligned poses at codex7's six significant digits.
    std::ofstream out(outputFile(output, "globalPoses" + suffix + ".txt"));
    if (!out)
        return false;
    out << std::setprecision(6) << "FrameSize " << poses.size() << '\n';
    for (size_t i = 0; i < poses.size(); ++i)
    {
        out << "id " << i << "\nR \n" << poses[i].getR()
            << "\nt \n" << poses[i].gett() << '\n';
    }
    out.close();
    return out.good();
}
} // namespace

int FASTSFM_LYJ::runReconstruction(const ReconstructionOptions& config)
{
#ifndef SLAM_LYJ_WITH_SIFTGPU
    if (config.featureType == SLAM_LYJ_Tex::FeatureType::SiftGpu)
    {
        std::cerr << "[main] SiftGPU was not enabled in this build; configure with "
                     "-DSLAM_LYJ_WITH_SIFTGPU=ON\n";
        return 1;
    }
#endif
    if (static_cast<int>(config.textureOnly) + static_cast<int>(config.cannyLineOnly) +
            static_cast<int>(config.orbPlaneCannyLineOnly) >
        1)
    {
        std::cerr << "[main] --orb-plane-only/--texture-only, --canny-line-only, and "
                     "--orb-plane-canny-line-only are mutually exclusive\n";
        return 1;
    }
    if (!config.extractPointFeatures && !config.extractFeaturesOnly &&
        !config.textureOnly && !config.cannyLineOnly && !config.orbPlaneCannyLineOnly && !config.landmarkOnly)
    {
        std::cerr << "[main] point features are required for pairing and matching; "
                     "use --extract-features-only for edge-only extraction\n";
        return 1;
    }
    if (config.cannyLineOnly)
    {
        std::cout << "[main] feature backend: edge-only (no ORB input)"
                  << ", pose backend: " << kPoseBackendName << std::endl;
    }
    else
    {
        std::cout << "[main] feature backend: "
                  << (config.useLightGlueResults
                          ? "lightglue-text"
                          : config.featureType == SLAM_LYJ_Tex::FeatureType::AlikedT16 ? "aliked-t16-vulkan"
                          : config.featureType == SLAM_LYJ_Tex::FeatureType::AlikedN16 ? "aliked-n16-vulkan"
                          : (config.featureType == SLAM_LYJ_Tex::FeatureType::Sift
                                 ? "opencv-sift"
                                 : config.featureType == SLAM_LYJ_Tex::FeatureType::SiftGpu
                                       ? "siftgpu"
                          : "orb-slam3"))
                  << ", descriptor backend: "
                  << (config.descriptorType == SLAM_LYJ_Tex::DescriptorType::Orb
                          ? "orb"
                          : config.descriptorType == SLAM_LYJ_Tex::DescriptorType::Sift
                                ? "sift"
                                : "auto")
                  << ", pose backend: " << kPoseBackendName << std::endl;
    }
    std::cout << "[main] camera model: "
              << (config.cameraType == COMMON_LYJ::FISHEYE ? "fisheye" : config.cameraType == COMMON_LYJ::PINHOLE ? "pinhole"
                                                                                                    : "from stored metadata")
              << "\n";
    std::cout << "[main] pairing mode: " << (config.sequenceOnly ? "sequence-only" : "default") << "\n";
    std::cout << "[main] mesh input: " << (config.useMesh ? "enabled" : "disabled") << "\n";

    if (!config.useMesh && (config.textureOnly || config.cannyLineOnly || config.orbPlaneCannyLineOnly))
    {
        std::cerr << "[main] --no-mesh is incompatible with mesh-dependent optimization modes\n";
        return 1;
    }

    const std::string outputDirectory = fs::path(
        config.outputDirectory.empty() ? "tmp" : config.outputDirectory).lexically_normal().string();
    std::error_code outputError;
    fs::create_directories(outputDirectory, outputError);
    if (outputError)
    {
        std::cerr << "[main] failed to create output directory " << outputDirectory
                  << ": " << outputError.message() << "\n";
        return 1;
    }
    std::cout << "[main] output directory: " << outputDirectory << "\n";

    if (config.epipolarOnly)
        return testGlobal2(outputDirectory, config.cameraType, config.epipolarInitialPoses, config.fastmap);
    if (config.landmarkOnly)
    {
        return testGlobal3KeyDrive(false, outputDirectory, config.cameraType);
    }

    const std::string preTcwPath = (fs::path(config.datasetDir) / "").generic_string();
    if (config.textureOnly)
    {
        if (textureMeshJointOptimization(preTcwPath, outputDirectory, config.cameraType) != 0)
        {
            std::cerr << "[main] textureMeshJointOptimization failed\n";
            return 1;
        }
        return 0;
    }
    if (config.cannyLineOnly)
    {
        CannyLineOptimizationOptions options;
        options.maxImages = config.maxImages;
        options.maxIterations = config.cannyLineIterations;
        options.sequentialPairWindow = config.cannyLinePairWindow;
        options.lowThreshold = config.cannyOptions.low_threshold;
        options.highThreshold = config.cannyOptions.high_threshold;
        options.maxFeatures = config.cannyOptions.max_features;
        options.edgeSampleStride = config.cannyEdgeSampleStride;
        options.processingThreads = config.cannyLineProcessingThreads;
        options.matchThreads = config.cannyLineMatchThreads;
        options.lineMaxDistance = config.cannyLineMaxDistance;
        options.lineMaxAngleDeg = config.cannyLineMaxAngleDeg;
        options.gradientMaxAngleDeg = config.cannyLineMaxGradientAngleDeg;
        options.robustScale = config.cannyLineRobustScale;
        options.debugOutput = config.cannyLineDebugOutput;
        if (cannyLineOptimization(
                preTcwPath, outputDirectory, config.cameraType, options) != 0)
        {
            std::cerr << "[main] cannyLineOptimization failed\n";
            return 1;
        }
        return 0;
    }
    if (config.orbPlaneCannyLineOnly)
    {
        OrbPlaneCannyLineOptimizationOptions options;
        options.maxImages = config.maxImages;
        options.maxIterations = config.jointIterations;
        options.lowThreshold = config.cannyOptions.low_threshold;
        options.highThreshold = config.cannyOptions.high_threshold;
        options.maxFeatures = config.cannyOptions.max_features;
        options.lineMaxDistance = config.cannyLineMaxDistance;
        options.lineMaxAngleDeg = config.cannyLineMaxAngleDeg;
        options.gradientMaxAngleDeg = config.cannyLineMaxGradientAngleDeg;
        options.robustScale = config.cannyLineRobustScale;
        options.debugOutput = config.cannyLineDebugOutput;
        if (orbPlaneCannyLineOptimization(
                preTcwPath, outputDirectory, config.cameraType, options) != 0)
        {
            std::cerr << "[main] orbPlaneCannyLineOptimization failed\n";
            return 1;
        }
        return 0;
    }

    std::cout << "[C++ stage 3] step 1/6: read feature matches\n";
    if (config.useLightGlueResults)
    {
        const fs::path outputPath(outputDirectory);
        SLAM_LYJ_Tex::ProcessorTex processor;
        if (!processor.filterFeatureMatchesFromText(
                (outputPath / "features.txt").string(),
                (outputPath / "rawmatches.txt").string(),
                outputDirectory,
                config.cameraType))
        {
            std::cerr << "[main] failed to filter LightGlue feature matches\n";
            return 1;
        }
    }
    else if (!processDataset(config, outputDirectory))
    {
        return 1;
    }
    if (config.reconstructOnly || config.extractFeaturesOnly || (config.generatePairs && !config.useLightGlueResults))
    {
        return 0;
    }

    std::cout << "[C++ stage 3] step 2/6: initial global poses and alignment\n";
    if (testGlobal(preTcwPath, outputDirectory, config.fastmap, config.cameraType) != 0)
    {
        std::cerr << "[main] testGlobal failed\n";
        return 1;
    }
    if (!alignStage(preTcwPath, outputDirectory, config.fastmap, "globalPose.txt", ""))
    {
        std::cerr << "[main] checkPose failed\n";
        return 1;
    }
    std::cout << "[C++ stage 3] step 3/6: epipolar optimization and alignment\n";
    if (testGlobal2(outputDirectory, config.cameraType, config.epipolarInitialPoses, config.fastmap) != 0)
    {
        std::cerr << "[main] testGlobal2 failed\n";
        return 1;
    }
    if (!alignStage(preTcwPath, outputDirectory, config.fastmap, "globalPoses_epipolar_optimized.txt", "2"))
    {
        std::cerr << "[main] checkPose2 failed\n";
        return 1;
    }
    std::cout << "[C++ stage 3] step 4/6: joint pose and landmark optimization and alignment\n";
    if (testGlobal3KeyDrive(false, outputDirectory, config.cameraType) != 0)
    {
        std::cerr << "[main] testGlobal3KeyDrive failed\n";
        return 1;
    }
    if (!alignStage(preTcwPath, outputDirectory, config.fastmap, "globalPoses_triangle_optimized.txt", "3", true))
    {
        std::cerr << "[main] checkPose3 failed\n";
        return 1;
    }
    if (!config.useMesh)
    {
        std::cout << "[main] pure-texture no-mesh stage finished; skipping mesh alignment and texture-mesh optimization\n";
        return 0;
    }
    std::cout << "[C++ stage 3] step 5/6: map-to-mesh and pose alignment\n";
    if (pointValidation(preTcwPath, outputDirectory) != 0)
    {
        std::cerr << "[main] pointValidation failed\n";
        return 1;
    }
    std::cout << "[C++ stage 3] step 6/6: texture-mesh optimization\n";
    if (textureMeshJointOptimization(preTcwPath, outputDirectory, config.cameraType) != 0)
    {
        std::cerr << "[main] textureMeshJointOptimization failed\n";
        return 1;
    }

    return 0;
}
