#include "pipeline/Reconstruction.h"
#ifdef SLAM_LYJ_WITH_MATCH_VIEWER
#include "Windows/WindowsMatch2D.h"
#endif

#include <algorithm>
#include <iostream>
#include <string>

int main(int argc, char **argv)
{
    FASTSFM_LYJ::ReconstructionOptions config;
    bool viewOnly = false;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h")
        {
            std::cout << "Usage: sparse_reconstruction --dataset DIR [--output-dir DIR] [--max-images N]\n"
                         "  --feature sift|siftgpu|orb|aliked-t16|aliked-n16  --camera-model pinhole|fisheye|auto\n"
                         "  --no-mesh  --sequence-only  --generate-pairs  --extract-features-only\n"
                         "  --fastmap  Use spectral rotations, track-based directions and epipolar IRLS\n"
                         "  --epipolar-only [--epipolar-initial-poses FILE]\n"
                         "  --lightglue-results  --reconstruct-only  --landmark-only  --texture-only\n";
#ifdef SLAM_LYJ_WITH_MATCH_VIEWER
            std::cout << "  --view-matches\n";
#endif
            return 0;
        }
        if (arg == "--reconstruct-only")
            config.reconstructOnly = true;
        else if (arg == "--fastmap")
            config.fastmap = true;
        else if (arg == "--epipolar-only")
            config.epipolarOnly = true;
        else if (arg == "--epipolar-initial-poses" && i + 1 < argc)
            config.epipolarInitialPoses = argv[++i];
        else if (arg == "--landmark-only")
            config.landmarkOnly = true;
        else if (arg == "--texture-only")
            config.textureOnly = true;
        else if (arg == "--orb-plane-only")
            config.textureOnly = true;
        else if (arg == "--canny-line-only")
            config.cannyLineOnly = true;
        else if (arg == "--orb-plane-canny-line-only")
            config.orbPlaneCannyLineOnly = true;
        else if (arg == "--view" || arg == "--view-matches")
            viewOnly = true;
        else if (arg == "--lightglue-results")
            config.useLightGlueResults = true;
        else if (arg == "--generate-pairs")
            config.generatePairs = true;
        else if (arg == "--sequence-only" || arg == "--no-projection")
            config.sequenceOnly = true;
        else if (arg == "--no-mesh")
            config.useMesh = false;
        else if (arg == "--extract-features-only")
            config.extractFeaturesOnly = true;
        else if (arg == "--point-features")
            config.extractPointFeatures = true;
        else if (arg == "--no-point-features")
            config.extractPointFeatures = false;
        else if (arg == "--edge-features")
            config.extractEdgeFeatures = true;
        else if (arg == "--no-edge-features")
            config.extractEdgeFeatures = false;
        else if (arg == "--canny-low" && i + 1 < argc)
            config.cannyOptions.low_threshold = std::max(0.0, std::stod(argv[++i]));
        else if (arg == "--canny-high" && i + 1 < argc)
            config.cannyOptions.high_threshold = std::max(0.0, std::stod(argv[++i]));
        else if (arg == "--canny-max-features" && i + 1 < argc)
            config.cannyOptions.max_features = std::max(0, std::stoi(argv[++i]));
        else if (arg == "--canny-edge-sample-stride" && i + 1 < argc)
            config.cannyEdgeSampleStride = std::max(1, std::stoi(argv[++i]));
        else if (arg == "--canny-line-processing-threads" && i + 1 < argc)
            config.cannyLineProcessingThreads = std::max(0, std::stoi(argv[++i]));
        else if (arg == "--canny-line-match-threads" && i + 1 < argc)
            config.cannyLineMatchThreads = std::max(0, std::stoi(argv[++i]));
        else if (arg == "--canny-line-max-distance" && i + 1 < argc)
            config.cannyLineMaxDistance = std::max(0.0, std::stod(argv[++i]));
        else if (arg == "--canny-line-max-angle" && i + 1 < argc)
            config.cannyLineMaxAngleDeg = std::clamp(std::stod(argv[++i]), 0.0, 90.0);
        else if (arg == "--canny-line-max-gradient-angle" && i + 1 < argc)
            config.cannyLineMaxGradientAngleDeg = std::clamp(std::stod(argv[++i]), 0.0, 180.0);
        else if (arg == "--canny-line-robust-scale" && i + 1 < argc)
            config.cannyLineRobustScale = std::max(1e-9, std::stod(argv[++i]));
        else if (arg == "--canny-line-iterations" && i + 1 < argc)
            config.cannyLineIterations = std::max(1, std::stoi(argv[++i]));
        else if (arg == "--canny-line-pair-window" && i + 1 < argc)
            config.cannyLinePairWindow = std::max(1, std::stoi(argv[++i]));
        else if (arg == "--canny-line-debug-output")
            config.cannyLineDebugOutput = true;
        else if (arg == "--joint-iterations" && i + 1 < argc)
            config.jointIterations = std::max(1, std::stoi(argv[++i]));
        else if (arg == "--feature" && i + 1 < argc)
        {
            const std::string value = argv[++i];
            if (value == "sift")
                config.featureType = SLAM_LYJ_Tex::FeatureType::Sift;
            else if (value == "siftgpu")
                config.featureType = SLAM_LYJ_Tex::FeatureType::SiftGpu;
            else if (value == "orb")
                config.featureType = SLAM_LYJ_Tex::FeatureType::Orb;
            else if (value == "aliked" || value == "aliked-t16")
                config.featureType = SLAM_LYJ_Tex::FeatureType::AlikedT16;
            else if (value == "aliked-n16")
                config.featureType = SLAM_LYJ_Tex::FeatureType::AlikedN16;
            else
            {
                std::cerr << "[main] --feature expects sift, siftgpu, orb, aliked-t16 or aliked-n16\n";
                return 1;
            }
        }
        else if (arg == "--aliked-global")
            config.aliked.guided = false;
        else if (arg == "--aliked-max-points" && i + 1 < argc)
            config.aliked.max_points = std::stoi(argv[++i]);
        else if (arg == "--descriptor" && i + 1 < argc)
        {
            const std::string value = argv[++i];
            if (value == "auto")
                config.descriptorType = SLAM_LYJ_Tex::DescriptorType::Auto;
            else if (value == "sift")
                config.descriptorType = SLAM_LYJ_Tex::DescriptorType::Sift;
            else if (value == "orb")
                config.descriptorType = SLAM_LYJ_Tex::DescriptorType::Orb;
            else
            {
                std::cerr << "[main] --descriptor must be 'auto', 'sift', or 'orb'\n";
                return 1;
            }
        }
        else if (arg == "--sift-descriptor")
            config.descriptorType = SLAM_LYJ_Tex::DescriptorType::Sift;
        else if (arg == "--orb-descriptor")
            config.descriptorType = SLAM_LYJ_Tex::DescriptorType::Orb;
        else if (arg == "--sift")
            config.featureType = SLAM_LYJ_Tex::FeatureType::Sift;
        else if (arg == "--siftgpu")
            config.featureType = SLAM_LYJ_Tex::FeatureType::SiftGpu;
        else if (arg == "--orb")
            config.featureType = SLAM_LYJ_Tex::FeatureType::Orb;
        else if (arg == "--camera-model" && i + 1 < argc)
        {
            const std::string value = argv[++i];
            if (value == "pinhole")
                config.cameraType = COMMON_LYJ::PINHOLE;
            else if (value == "fisheye")
                config.cameraType = COMMON_LYJ::FISHEYE;
            else if (value == "auto" || value == "stored" || value == "mixed")
                config.cameraType = COMMON_LYJ::DEFAULT;
            else
            {
                std::cerr << "[main] --camera-model must be 'pinhole', 'fisheye', or 'auto'\n";
                return 1;
            }
        }
        else if (arg == "--dataset" && i + 1 < argc)
            config.datasetDir = argv[++i];
        else if (arg == "--output-dir" && i + 1 < argc)
            config.outputDirectory = argv[++i];
        else if (arg == "--max-images" && i + 1 < argc)
            config.maxImages = std::max(0, std::stoi(argv[++i]));
        else if (arg == "--dbow-vocabulary" && i + 1 < argc)
            config.dbowVocabularyPath = argv[++i];
        else if (arg == "--dbow-min-score" && i + 1 < argc)
            config.dbowMinScore = std::max(0.0f, std::stof(argv[++i]));
    }
    if (viewOnly)
    {
#ifdef SLAM_LYJ_WITH_MATCH_VIEWER
        QT_LYJ::WindowsMatch2D viewer;
        viewer.loadModel(config.outputDirectory);
        return 0;
#else
        std::cerr << "Enable SLAM_LYJ_BUILD_VIEWER to use --view-matches\n";
        return 1;
#endif
    }
    return FASTSFM_LYJ::runReconstruction(config);
}
