#pragma once

#include "ImageCommon/TexCorrespondGraph.h"

namespace SLAM_LYJ_Tex
{
    struct FastMapTrackObservation
    {
        int view_id = -1;
        int keypoint_id = -1;
    };

    struct FastMapTrack
    {
        int id = -1;
        std::vector<FastMapTrackObservation> observations;
    };

    int buildFastMapTracks(const std::vector<FrameDataTex*>& frames,
                           const COMMON_LYJ::CorrespondGraph& graph,
                           std::vector<FastMapTrack>& tracks);

    // Extend the working set of pose constraints only on existing image pairs.
    size_t completeTrackMatches(const std::vector<FastMapTrack>& tracks,
                                std::vector<MatchDataTex>& matches);
    size_t completeTrackMatches(std::vector<FrameDataTex>& frames,
                                std::vector<MatchDataTex>& matches);
}
