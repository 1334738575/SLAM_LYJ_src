#include "optimizerImp/optimizerTex.h"
#include "tex_data_io.h"
#include "globalOpt.h"
#include "PipelineTex/FastMapTracks.h"

#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace
{
    void decodeMatchIds(const SLAM_LYJ_Tex::MatchDataTex &match, int &id1, int &id2)
    {
        unsigned int first = 0;
        unsigned int second = 0;
        SLAM_LYJ_Abstract::MatchDataAbr::uint64toTwoUint32(match.id, first, second);
        id1 = static_cast<int>(first);
        id2 = static_cast<int>(second);
    }
}

int runEpipolarKeyDrive(const std::string &posePath,
                        const std::string &epipolarPath,
                        const std::string &outputPath,
                        COMMON_LYJ::CameraType cameraType,
                        int maxIterations,
                        int,
                        double weight,
                        double robustScale,
                        bool fastmap)
{
    std::vector<SLAM_LYJ_Tex::FrameDataTex> frameStorage;
    std::vector<SLAM_LYJ_Tex::MatchDataTex> matchStorage;
    if (!SLAM_LYJ_Tex::TexDataIo::readEpipolarFile(
            epipolarPath,
            frameStorage,
            matchStorage,
            cameraType,
            nullptr,
            "[epipolar-key-drive]"))
        return 1;

    if (!SLAM_LYJ_Tex::TexDataIo::readGlobalPoses(
            posePath,
            frameStorage,
            "[epipolar-key-drive]"))
        return 1;

    if (fastmap)
    {
        const auto added = SLAM_LYJ_Tex::completeTrackMatches(frameStorage, matchStorage);
        std::cout << "[fastmap] added_matches=" << added << "\n";
    }

    std::vector<SLAM_LYJ_Tex::FrameDataTex *> framePtrs =
        SLAM_LYJ_Tex::TexDataIo::makeFramePtrs(frameStorage);
    std::vector<SLAM_LYJ_Tex::MatchDataTex *> matchPtrs =
        SLAM_LYJ_Tex::TexDataIo::makeMatchPtrs(matchStorage);

    if (matchPtrs.empty())
    {
        std::cerr << "[epipolar-key-drive] no valid epipolar match pairs\n";
        return 1;
    }

    int seedViewA = 0;
    int seedViewB = frameStorage.size() > 1 ? 1 : 0;
    if (!matchStorage.empty())
    {
        decodeMatchIds(matchStorage.front(), seedViewA, seedViewB);
    }

    SLAM_LYJ_Tex::OptimizerTex::EpipolarPoseOptions options;
    options.fastmap = fastmap;
    options.max_iter = maxIterations;
    options.weight = weight;
    options.robust_scale = robustScale;
    SLAM_LYJ_Tex::OptimizerTex::EpipolarPoseResult result;

    std::cout << "[epipolar-key-drive] frames=" << frameStorage.size()
              << ", pairs=" << matchStorage.size()
              << ", max_iter=" << maxIterations << "\n";

    if (!SLAM_LYJ_Tex::OptimizerTex::optimizeEpipolarPoses(
            framePtrs,
            matchPtrs,
            seedViewA,
            seedViewB,
            options,
            &result))
    {
        return 1;
    }

    if (!SLAM_LYJ_Tex::TexDataIo::writeGlobalPoses(
            outputPath,
            frameStorage,
            "[epipolar-key-drive]"))
        return 1;

    std::cout << "[epipolar-key-drive] factors=" << result.constraint_count
              << ", contributing_pairs=" << result.contributing_edges
              << ", avg_error=" << result.average_residual
              << ", max_error=" << result.max_residual << "\n";
    std::cout << "[epipolar-key-drive] wrote " << outputPath << "\n";
    return 0;
}

int testGlobal2(const std::string &outputDirectory,
                COMMON_LYJ::CameraType cameraType,
                const std::string &initialPoses, bool fastmap)
{
    const std::filesystem::path outputDir(outputDirectory);
    return runEpipolarKeyDrive(
        initialPoses.empty() ? (outputDir / "globalPoses.txt").string() : initialPoses,
        (outputDir / "epipolar.txt").string(),
        (outputDir / "globalPoses_epipolar_optimized.txt").string(),
        cameraType,
        10,
        10000,
        1.0,
        1.0,
        fastmap);
}
