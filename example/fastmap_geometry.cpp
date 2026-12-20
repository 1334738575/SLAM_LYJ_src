#include "PipelineTex/FastMapTracks.h"
#include "optimizerImp/optimizerTex.h"
#include "pipeline/tex_data_io.h"

#include <Eigen/Geometry>
#include <iostream>
#include <stdexcept>

namespace
{
    using namespace SLAM_LYJ_Tex;
    using COMMON_LYJ::Pose3D;
    using Eigen::Matrix3d;
    using Eigen::Vector3d;

    void require(bool valid, const char* message)
    {
        if (!valid)
            throw std::runtime_error(message);
    }

    void checkComponentScales()
    {
        std::vector<FrameDataTex> storage(4);
        auto frames = TexDataIo::makeFramePtrs(storage);
        std::vector<MatchDataTex> matches(2);
        const Vector3d origins[] = {Vector3d(5, 2, -4), Vector3d(-24, 1, 3)};
        const double lengths[] = {0.001, 8.0};
        for (int group = 0; group < 2; ++group)
        {
            const int first = 2 * group;
            auto& match = matches[group];
            SLAM_LYJ_Abstract::MatchDataAbr::twoUint32toUint64(first, first + 1, match.id);
            for (int i = 0; i < 2; ++i)
            {
                auto* frame = frames[first + i];
                frame->cam = std::make_shared<COMMON_LYJ::PinholeCamera>(640, 480, 400, 400, 320, 240);
                frame->registered = true;
                const Vector3d center = origins[group] + i * lengths[group] * Vector3d::UnitX();
                frame->setTcw(Pose3D(Matrix3d::Identity(), -center));
                for (int k = 0; k < 30; ++k)
                    frame->orbKeypoints.emplace_back(float(140 + 70 * (k % 6) - 45 * i),
                                                     float(90 + 50 * (k / 6)) + 0.3f * i, 1.0f);
            }
            for (int k = 0; k < 30; ++k)
                match.orbMatches.emplace_back(k, k, 0.0f);
            match.orbMatchInlierCount = 30;
        }
        OptimizerTex::EpipolarPoseOptions options;
        options.fastmap = true;
        OptimizerTex::EpipolarPoseResult result;
        require(OptimizerTex::optimizeEpipolarPoses(
            frames, TexDataIo::makeMatchPtrs(matches), 0, 1, options, &result), "disconnected IRLS");
        require(result.contributing_edges == 2, "lost a component");
        for (int group = 0; group < 2; ++group)
        {
            const auto a = Pose3D::center3D(frames[2 * group]->getTcw());
            const auto b = Pose3D::center3D(frames[2 * group + 1]->getTcw());
            require(a.isApprox(origins[group], 1e-10), "component origin");
            require(std::abs((b - a).norm() - lengths[group]) < 1e-10, "component scale");
        }
    }

    void checkGeometry()
    {
        std::vector<FrameDataTex> storage(6);
        auto frames = TexDataIo::makeFramePtrs(storage);
        const Matrix3d identity = Matrix3d::Identity();
        const Matrix3d yaw = Eigen::AngleAxisd(0.2, Vector3d::UnitY()).toRotationMatrix();
        const Matrix3d roll = Eigen::AngleAxisd(-0.4, Vector3d::UnitZ()).toRotationMatrix();
        const Matrix3d rotations[] = {identity, yaw, roll, identity, roll};
        std::vector<RelativePoseEdge> edges;
        auto addEdge = [&](int a, int b) {
            RelativePoseEdge edge;
            edge.view_a = a;
            edge.view_b = b;
            edge.Tba = Pose3D(rotations[b] * rotations[a].transpose(), Vector3d(1, 0.1, 0));
            edges.push_back(edge);
        };
        addEdge(0, 1);
        addEdge(1, 2);
        addEdge(2, 0);
        addEdge(4, 3);
        OptimizerTex::RelativeRotationResult initial;
        require(OptimizerTex::initializeRelativeRotations(frames, edges, true, initial), "spectral init");
        require(initial.fixed_roots == std::vector<int>({0, 3}), "rotation roots");
        require(initial.registered_count == 5 && !frames[5]->registered, "isolated frame");
        for (int i = 0; i < 5; ++i)
            require(frames[i]->getTcw().getR().isApprox(rotations[i], 1e-9), "spectral rotation");

        const Vector3d centers[] = {Vector3d::Zero(), Vector3d(1, 0, 0), Vector3d(2, 0.1, 0)};
        for (int i = 0; i < 3; ++i)
        {
            frames[i]->cam = std::make_shared<COMMON_LYJ::PinholeCamera>(640, 480, 400, 400, 320, 240);
            for (int k = 0; k < 60; ++k)
            {
                const Vector3d point(0.4 * (k % 10), 0.4 * (k / 10 - 2), 5 + k % 3);
                Eigen::Vector2d uv;
                frames[i]->cam->world2Image(rotations[i] * (point - centers[i]), uv);
                frames[i]->orbKeypoints.emplace_back(float(uv.x()), float(uv.y()), 1.0f);
            }
        }
        std::vector<MatchDataTex> matches(3);
        for (int i = 0; i < 3; ++i)
        {
            auto& match = matches[i];
            SLAM_LYJ_Abstract::MatchDataAbr::twoUint32toUint64(i == 2 ? 0 : i, i == 0 ? 1 : 2, match.id);
            match.orbMatchInlierCount = i == 2 ? 10 : 60;
            for (int k = 0; k < match.orbMatchInlierCount; ++k)
                match.orbMatches.emplace_back(k, k, 0.0f);
        }
        require(completeTrackMatches(storage, matches) == 50, "track completion");
        require(completeTrackMatches(storage, matches) == 0, "duplicate tracks");
        auto pairs = TexDataIo::makeMatchPtrs(matches);
        require(OptimizerTex::refineRelativeDirections(frames, pairs, edges) == 3, "direction support");
        for (int i = 0; i < 3; ++i)
        {
            const auto& edge = edges[i];
            const Vector3d expected = (centers[edge.view_b] - centers[edge.view_a]).normalized();
            const Vector3d actual = -rotations[edge.view_b].transpose() * edge.Tba.gett();
            require(actual.isApprox(expected, 1e-5), "translation sign or rotation convention");
        }
        const Vector3d previous = edges[0].Tba.gett();
        matches[0].orbMatches.resize(4);
        matches[1].orbInitialCandidate.model_type = 2;
        matches[2].orbMatches.assign(60, cv::DMatch(0, 0, 0.0f));
        require(OptimizerTex::refineRelativeDirections(frames, pairs, edges) == 0, "degenerate edge");
        require(edges[0].Tba.gett() == previous, "fallback direction");
    }
}

int main()
{
    try
    {
        checkGeometry();
        checkComponentScales();
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
