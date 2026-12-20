#include <iostream>
#include <string>
#include "base/CameraModule.h"

int testGlobal(std::string _preTcwPath, const std::string &outputDirectory = "tmp",
               bool fastmap = false, COMMON_LYJ::CameraType cameraType = COMMON_LYJ::DEFAULT);
int testGlobal2(const std::string &outputDirectory,
                COMMON_LYJ::CameraType cameraType = COMMON_LYJ::DEFAULT,
                const std::string &initialPoses = {}, bool fastmap = false);
int testGlobal3KeyDrive(bool skipOptimization = false,
                        const std::string &outputDirectory = "tmp",
                        COMMON_LYJ::CameraType cameraType = COMMON_LYJ::DEFAULT);
int pointValidation(const std::string &preTcwPath, const std::string &outputDirectory = "tmp");
int textureMeshJointOptimization(const std::string &preTcwPath,
                                 const std::string &outputDirectory,
                                 COMMON_LYJ::CameraType cameraType);

struct CannyLineOptimizationOptions
{
    int maxImages = 0;
    int maxIterations = 2;
    int sequentialPairWindow = 10;
    double lowThreshold = 30.0;
    double highThreshold = 90.0;
    int maxFeatures = 0;
    int edgeSampleStride = 2;
    int processingThreads = 0;
    int matchThreads = 0;
    double lineMaxDistance = 5.0;
    double lineMaxAngleDeg = 35.0;
    double gradientMaxAngleDeg = 35.0;
    double robustScale = 0.5;
    bool debugOutput = false;
};

int cannyLineOptimization(const std::string &datasetPath,
                          const std::string &outputDirectory,
                          COMMON_LYJ::CameraType cameraType,
                          const CannyLineOptimizationOptions &options = {});

struct OrbPlaneCannyLineOptimizationOptions
{
    int maxImages = 0;
    int maxIterations = 2;
    double lowThreshold = 30.0;
    double highThreshold = 90.0;
    int maxFeatures = 0;
    double lineMaxDistance = 5.0;
    double lineMaxAngleDeg = 35.0;
    double gradientMaxAngleDeg = 35.0;
    double robustScale = 0.5;
    bool debugOutput = false;
};

int orbPlaneCannyLineOptimization(
    const std::string &datasetPath,
    const std::string &outputDirectory,
    COMMON_LYJ::CameraType cameraType,
    const OrbPlaneCannyLineOptimizationOptions &options = {});
