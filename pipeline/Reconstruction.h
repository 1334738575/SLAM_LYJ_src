#pragma once

#include "extractor/extractorTex.h"
#include "matcher/AlikedFeatureMatcher.h"
#include <string>

namespace FASTSFM_LYJ
{
    struct ReconstructionOptions
    {
        bool reconstructOnly = false;
        bool epipolarOnly = false;
        std::string epipolarInitialPoses;
        bool landmarkOnly = false;
        bool textureOnly = false;
        bool cannyLineOnly = false;
        bool orbPlaneCannyLineOnly = false;
        bool useLightGlueResults = false;
        bool generatePairs = false;
        bool sequenceOnly = false;
        bool extractFeaturesOnly = false;
        bool extractPointFeatures = true;
        bool extractEdgeFeatures = false;
        bool useMesh = true;
        SLAM_LYJ_Tex::AlikedFeatureMatcher::Options aliked;
        int cannyLineIterations = 10;
        int cannyLinePairWindow = 10;
        int cannyEdgeSampleStride = 2;
        int cannyLineProcessingThreads = 0;
        int cannyLineMatchThreads = 0;
        int jointIterations = 10;
        double cannyLineMaxDistance = 5.0;
        double cannyLineMaxAngleDeg = 35.0;
        double cannyLineMaxGradientAngleDeg = 35.0;
        double cannyLineRobustScale = 0.5;
        bool cannyLineDebugOutput = false;
        SLAM_LYJ_Tex::CannyExtractOptions cannyOptions;
        SLAM_LYJ_Tex::FeatureType featureType = SLAM_LYJ_Tex::defaultFeatureType;
        SLAM_LYJ_Tex::DescriptorType descriptorType = SLAM_LYJ_Tex::DescriptorType::Auto;
        COMMON_LYJ::CameraType cameraType = COMMON_LYJ::PINHOLE;
        int maxImages = 0;
        std::string datasetDir = ".";
        std::string dbowVocabularyPath;
        std::string outputDirectory = "tmp";
        float dbowMinScore = 0.02f;
        bool fastmap = false;
    };

    int runReconstruction(const ReconstructionOptions& config);
}
