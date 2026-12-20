#pragma once

#include "ImageCommon/dataTex.h"

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace SLAM_LYJ_Tex::TexDataIo
{
    bool readGlobalPoses(const std::string &path,
                         std::vector<FrameDataTex> &frames,
                         const std::string &logPrefix = "");

    bool writeGlobalPoses(const std::string &path,
                          const std::vector<FrameDataTex> &frames,
                          const std::string &logPrefix = "");

    bool readEpipolarFile(const std::string &path,
                          std::vector<FrameDataTex> &frames,
                          std::vector<MatchDataTex> &matches,
                          COMMON_LYJ::CameraType cameraType = COMMON_LYJ::DEFAULT,
                          Eigen::Vector4d *camera = nullptr,
                          const std::string &logPrefix = "");

    std::vector<FrameDataTex *> makeFramePtrs(std::vector<FrameDataTex> &frames);
    std::vector<MatchDataTex *> makeMatchPtrs(std::vector<MatchDataTex> &matches);
}
