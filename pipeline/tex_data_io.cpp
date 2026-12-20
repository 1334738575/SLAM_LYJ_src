#include "tex_data_io.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

namespace SLAM_LYJ_Tex::TexDataIo
{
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
                if (cleaned.empty() || cleaned == "+" || cleaned == "-" ||
                    cleaned == "." || cleaned == "e" || cleaned == "E")
                {
                    continue;
                }
                try
                {
                    size_t consumed = 0;
                    value = std::stod(cleaned, &consumed);
                    if (consumed == cleaned.size())
                    {
                        return true;
                    }
                }
                catch (const std::exception &)
                {
                }
            }
            return false;
        }

        void logError(const std::string &prefix, const std::string &message)
        {
            if (prefix.empty())
            {
                std::cerr << message << "\n";
            }
            else
            {
                std::cerr << prefix << " " << message << "\n";
            }
        }
    }

    bool readGlobalPoses(const std::string &path,
                         std::vector<FrameDataTex> &frames,
                         const std::string &logPrefix)
    {
        std::ifstream in(path);
        if (!in)
        {
            logError(logPrefix, "failed to open pose file " + path);
            return false;
        }

        std::string tag;
        int frameCount = 0;
        in >> tag >> frameCount;
        if (tag != "FrameSize" || frameCount <= 0)
        {
            logError(logPrefix, "invalid pose header: " + path);
            return false;
        }

        if (frames.empty())
        {
            frames.assign(static_cast<size_t>(frameCount), FrameDataTex{});
            for (int i = 0; i < frameCount; ++i)
            {
                frames[static_cast<size_t>(i)].id = static_cast<unsigned int>(i);
            }
        }
        else if (frames.size() != static_cast<size_t>(frameCount))
        {
            logError(logPrefix, "pose/frame count mismatch: poses=" + std::to_string(frameCount) +
                                    " frames=" + std::to_string(frames.size()));
            return false;
        }

        for (int i = 0; i < frameCount; ++i)
        {
            int id = -1;
            std::string idTag;
            std::string rTag;
            std::string tTag;
            if (!(in >> idTag >> id >> rTag) || idTag != "id" || rTag != "R" ||
                id < 0 || id >= frameCount)
            {
                logError(logPrefix, "invalid pose record near index " + std::to_string(i));
                return false;
            }

            Eigen::Matrix3d Rcw = Eigen::Matrix3d::Identity();
            Eigen::Vector3d tcw = Eigen::Vector3d::Zero();
            for (int r = 0; r < 3; ++r)
            {
                for (int c = 0; c < 3; ++c)
                {
                    if (!readNumber(in, Rcw(r, c)))
                    {
                        return false;
                    }
                }
            }
            if (!(in >> tTag) || tTag != "t")
            {
                return false;
            }
            for (int r = 0; r < 3; ++r)
            {
                if (!readNumber(in, tcw(r)))
                {
                    return false;
                }
            }

            FrameDataTex &frame = frames[static_cast<size_t>(id)];
            frame.id = static_cast<unsigned int>(id);
            frame.registered = true;
            frame.Tcw = COMMON_LYJ::Pose3D(Rcw, tcw);
        }
        return true;
    }

    bool writeGlobalPoses(const std::string &path,
                          const std::vector<FrameDataTex> &frames,
                          const std::string &logPrefix)
    {
        std::ofstream out(path);
        if (!out)
        {
            logError(logPrefix, "failed to open output " + path);
            return false;
        }

        out << std::setprecision(17);
        out << "FrameSize " << frames.size() << "\n";
        for (int i = 0; i < static_cast<int>(frames.size()); ++i)
        {
            const COMMON_LYJ::Pose3D &pose = frames[static_cast<size_t>(i)].Tcw;
            out << "id " << i << "\n";
            out << "R\n";
            out << pose.getR() << "\n";
            out << "t\n";
            out << pose.gett() << "\n";
        }
        return true;
    }

    bool readEpipolarFile(const std::string &path,
                          std::vector<FrameDataTex> &frames,
                          std::vector<MatchDataTex> &matches,
                          COMMON_LYJ::CameraType cameraType,
                          Eigen::Vector4d *camera,
                          const std::string &logPrefix)
    {
        std::ifstream in(path);
        if (!in)
        {
            logError(logPrefix, "failed to open " + path);
            return false;
        }

        std::string tag;
        int frameCount = 0;
        in >> tag >> frameCount;
        if (tag != "FrameSize" || frameCount <= 0)
        {
            logError(logPrefix, "invalid epipolar header: " + path);
            return false;
        }

        Eigen::Vector4d localCamera = Eigen::Vector4d::Zero();
        std::string cameraTag;
        std::string cameraModelOrFx;
        if (!(in >> cameraTag >> cameraModelOrFx) || cameraTag != "camera")
        {
            logError(logPrefix, "invalid camera line: " + path);
            return false;
        }
        const bool perFrameCamera = cameraModelOrFx == "per_frame";
        std::string globalCameraModel;
        std::vector<double> globalCameraParameters;
        auto readCameraRecord = [&in](const std::string &modelToken,
                                      std::string &model,
                                      std::vector<double> &parameters) -> bool
        {
            model = modelToken;
            if (model == "pinhole" || model == "fisheye")
            {
                int parameterCount = 0;
                if (!(in >> parameterCount) || parameterCount <= 0 || parameterCount > 16)
                    return false;
                parameters.resize(static_cast<size_t>(parameterCount));
                for (double &value : parameters)
                    if (!(in >> value) || !std::isfinite(value)) return false;
                return true;
            }
            // Legacy epipolar files wrote four numeric values without a model.
            try
            {
                size_t consumed = 0;
                parameters = {std::stod(model, &consumed), 0.0, 0.0, 0.0};
                if (consumed != model.size() || !(in >> parameters[1] >> parameters[2] >> parameters[3]))
                    return false;
            }
            catch (const std::exception &)
            {
                return false;
            }
            model = "pinhole";
            return true;
        };
        if (!perFrameCamera && !readCameraRecord(cameraModelOrFx, globalCameraModel, globalCameraParameters))
            return false;

        frames.assign(static_cast<size_t>(frameCount), FrameDataTex{});
        for (int i = 0; i < frameCount; ++i)
        {
            int fid = -1;
            int keypointCount = 0;
            int frameImageWidth = 0;
            int frameImageHeight = 0;
            std::string fidTag;
            std::string frameDataTag;
            std::string keypointTag;
            if (!(in >> fidTag >> fid) ||
                fidTag != "fid" || fid < 0 || fid >= frameCount)
            {
                logError(logPrefix, "invalid frame id near index " + std::to_string(i));
                return false;
            }
            std::string frameCameraModel = globalCameraModel;
            std::vector<double> frameCameraParameters = globalCameraParameters;
            if (perFrameCamera)
            {
                std::string frameCameraTag;
                std::string frameCameraModelToken;
                if (!(in >> frameCameraTag >> frameCameraModelToken) || frameCameraTag != "camera" ||
                    !readCameraRecord(frameCameraModelToken, frameCameraModel, frameCameraParameters))
                    return false;
            }
            COMMON_LYJ::CameraType resolvedCameraType = cameraType;
            if (resolvedCameraType == COMMON_LYJ::DEFAULT)
                resolvedCameraType = frameCameraModel == "fisheye" ? COMMON_LYJ::FISHEYE : COMMON_LYJ::PINHOLE;
            const std::string cameraModel =
                resolvedCameraType == COMMON_LYJ::FISHEYE ? "fisheye" : "pinhole";
            if (frameCameraModel != cameraModel ||
                (cameraModel == "fisheye" && frameCameraParameters.size() != 8) ||
                (cameraModel == "pinhole" && frameCameraParameters.size() != 4))
            {
                logError(logPrefix, "camera model/parameter mismatch for frame " + std::to_string(fid));
                return false;
            }
            if (!(in >> frameDataTag))
                return false;
            const bool hasExplicitImageSize = frameDataTag == "imageSize";
            if (hasExplicitImageSize)
            {
                if (!(in >> frameImageWidth >> frameImageHeight) ||
                    frameImageWidth <= 0 || frameImageHeight <= 0 ||
                    !(in >> keypointTag >> keypointCount) || keypointTag != "kpSize")
                {
                    logError(logPrefix, "missing or invalid imageSize for frame " + std::to_string(fid));
                    return false;
                }
            }
            else if (frameDataTag == "kpSize")
            {
                if (!(in >> keypointCount))
                    return false;
            }
            else
            {
                logError(logPrefix, "invalid frame data tag for frame " + std::to_string(fid));
                return false;
            }
            if (keypointCount < 0)
            {
                logError(logPrefix, "invalid keypoint count for frame " + std::to_string(fid));
                return false;
            }

            FrameDataTex &frame = frames[static_cast<size_t>(fid)];
            frame.id = static_cast<unsigned int>(fid);
            frame.orbKeypoints.resize(static_cast<size_t>(keypointCount));
            double maxKeypointX = 0.0;
            double maxKeypointY = 0.0;
            for (int k = 0; k < keypointCount; ++k)
            {
                double x = 0.0;
                double y = 0.0;
                if (!(in >> x >> y))
                {
                    return false;
                }
                frame.orbKeypoints[static_cast<size_t>(k)].pt = cv::Point2f(
                    static_cast<float>(x),
                    static_cast<float>(y));
                maxKeypointX = std::max(maxKeypointX, x);
                maxKeypointY = std::max(maxKeypointY, y);
            }
            if (!hasExplicitImageSize)
            {
                frameImageWidth = std::max(1, static_cast<int>(std::ceil(
                    std::max(maxKeypointX, 2.0 * frameCameraParameters[2]))) + 1);
                frameImageHeight = std::max(1, static_cast<int>(std::ceil(
                    std::max(maxKeypointY, 2.0 * frameCameraParameters[3]))) + 1);
            }
            if (resolvedCameraType == COMMON_LYJ::FISHEYE)
                frame.cam = std::make_shared<COMMON_LYJ::FisheyeCamera>(
                    frameImageWidth, frameImageHeight, frameCameraParameters);
            else
                frame.cam = std::make_shared<COMMON_LYJ::PinholeCamera>(
                    frameImageWidth, frameImageHeight, frameCameraParameters);
            if (fid == 0)
                for (int parameterIndex = 0; parameterIndex < 4; ++parameterIndex)
                    localCamera(parameterIndex) = frameCameraParameters[static_cast<size_t>(parameterIndex)];
        }

        int pairCount = 0;
        std::string pairSizeTag;
        if (!(in >> pairSizeTag >> pairCount) || pairSizeTag != "MatchPairSize" || pairCount < 0)
        {
            return false;
        }

        matches.clear();
        matches.reserve(static_cast<size_t>(pairCount));
        for (int pairIndex = 0; pairIndex < pairCount; ++pairIndex)
        {
            int id1 = -1;
            int id2 = -1;
            int matchCount = 0;
            int modelType = 1;
            std::string id1Tag;
            std::string id2Tag;
            std::string nextTag;
            if (!(in >> id1Tag >> id1 >> id2Tag >> id2 >> nextTag) ||
                id1Tag != "id1" || id2Tag != "id2" ||
                id1 < 0 || id1 >= frameCount ||
                id2 < 0 || id2 >= frameCount)
            {
                return false;
            }
            if (nextTag == "model")
            {
                std::string modelName;
                if (!(in >> modelName >> nextTag))
                    return false;
                modelType = (modelName == "homography" || modelName == "2") ? 2 : 1;
            }
            if (nextTag != "matchSize" || !(in >> matchCount) || matchCount < 0)
                return false;

            MatchDataTex matchData;
            SLAM_LYJ_Abstract::MatchDataAbr::twoUint32toUint64(
                static_cast<unsigned int>(id1),
                static_cast<unsigned int>(id2),
                matchData.id);
            matchData.orbInitialCandidate.model_type = modelType;
            matchData.orbMatches.reserve(static_cast<size_t>(matchCount));
            for (int matchIndex = 0; matchIndex < matchCount; ++matchIndex)
            {
                int keypointA = -1;
                int keypointB = -1;
                if (!(in >> keypointA >> keypointB))
                {
                    return false;
                }
                if (keypointA >= 0 &&
                    keypointA < static_cast<int>(frames[static_cast<size_t>(id1)].orbKeypoints.size()) &&
                    keypointB >= 0 &&
                    keypointB < static_cast<int>(frames[static_cast<size_t>(id2)].orbKeypoints.size()))
                {
                    matchData.orbMatches.emplace_back(keypointA, keypointB, 0.0f);
                }
            }
            if (!matchData.orbMatches.empty())
            {
                matchData.orbMatchInlierCount = static_cast<int>(matchData.orbMatches.size());
                matchData.orbMatchInliers.assign(matchData.orbMatches.size(), 1);
                matches.push_back(std::move(matchData));
            }
        }

        if (camera != nullptr)
        {
            *camera = localCamera;
        }
        return true;
    }

    std::vector<FrameDataTex *> makeFramePtrs(std::vector<FrameDataTex> &frames)
    {
        std::vector<FrameDataTex *> ptrs(frames.size(), nullptr);
        for (int i = 0; i < static_cast<int>(frames.size()); ++i)
        {
            ptrs[static_cast<size_t>(i)] = &frames[static_cast<size_t>(i)];
        }
        return ptrs;
    }

    std::vector<MatchDataTex *> makeMatchPtrs(std::vector<MatchDataTex> &matches)
    {
        std::vector<MatchDataTex *> ptrs(matches.size(), nullptr);
        for (int i = 0; i < static_cast<int>(matches.size()); ++i)
        {
            ptrs[static_cast<size_t>(i)] = &matches[static_cast<size_t>(i)];
        }
        return ptrs;
    }
}
