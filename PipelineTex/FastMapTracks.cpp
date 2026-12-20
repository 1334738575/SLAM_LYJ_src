#include "FastMapTracks.h"
#include "pipeline/tex_data_io.h"

#include <algorithm>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace SLAM_LYJ_Tex
{
    int buildFastMapTracks(
        const std::vector<FrameDataTex*>& frames,
        const COMMON_LYJ::CorrespondGraph& correspond_graph,
        std::vector<FastMapTrack>& tracks)
    {
        tracks.clear();
        std::vector<std::vector<char>> visited(frames.size());
        for (int view_id = 0; view_id < static_cast<int>(frames.size()); ++view_id)
        {
            if (frames[view_id] != nullptr)
            {
                visited[view_id].assign(frames[view_id]->orbKeypoints.size(), 0);
            }
        }

        for (int view_id = 0; view_id < static_cast<int>(frames.size()); ++view_id)
        {
            if (frames[view_id] == nullptr)
            {
                continue;
            }
            for (int keypoint_id = 0; keypoint_id < static_cast<int>(frames[view_id]->orbKeypoints.size()); ++keypoint_id)
            {
                if (visited[view_id][keypoint_id] != 0)
                {
                    continue;
                }

                int corr_num = 0;
                const COMMON_LYJ::CorrespondPoint* corr_ptr =
                    correspond_graph.getCorrespondPoint(
                        static_cast<uint32_t>(view_id),
                        static_cast<uint32_t>(keypoint_id),
                        corr_num);
                if (corr_ptr == nullptr || corr_num <= 0)
                {
                    visited[view_id][keypoint_id] = 1;
                    continue;
                }

                std::queue<FastMapTrackObservation> queue;
                std::unordered_set<int> track_views;
                std::vector<FastMapTrackObservation> observations;
                bool valid_track = true;

                visited[view_id][keypoint_id] = 1;
                queue.push({ view_id, keypoint_id });
                while (!queue.empty())
                {
                    const FastMapTrackObservation current = queue.front();
                    queue.pop();
                    observations.push_back(current);
                    if (!track_views.insert(current.view_id).second)
                    {
                        valid_track = false;
                    }

                    int current_corr_num = 0;
                    const COMMON_LYJ::CorrespondPoint* current_corr_ptr =
                        correspond_graph.getCorrespondPoint(
                            static_cast<uint32_t>(current.view_id),
                            static_cast<uint32_t>(current.keypoint_id),
                            current_corr_num);
                    for (int corr_index = 0; corr_index < current_corr_num; ++corr_index)
                    {
                        const int other_view_id = static_cast<int>(current_corr_ptr[corr_index].imageId_);
                        const int other_keypoint_id = static_cast<int>(current_corr_ptr[corr_index].pointId_);
                        if (other_view_id < 0 ||
                            other_view_id >= static_cast<int>(frames.size()) ||
                            frames[other_view_id] == nullptr ||
                            other_keypoint_id < 0 ||
                            other_keypoint_id >= static_cast<int>(visited[other_view_id].size()) ||
                            visited[other_view_id][other_keypoint_id] != 0)
                        {
                            continue;
                        }
                        visited[other_view_id][other_keypoint_id] = 1;
                        queue.push({ other_view_id, other_keypoint_id });
                    }
                }

                if (!valid_track || observations.size() < 2)
                {
                    continue;
                }

                FastMapTrack track;
                track.id = static_cast<int>(tracks.size());
                track.observations.swap(observations);
                tracks.push_back(std::move(track));
            }
        }

        return static_cast<int>(tracks.size());
    }

    size_t completeTrackMatches(const std::vector<FastMapTrack>& tracks,
                                std::vector<MatchDataTex>& matches)
    {
        // Index each non-ambiguous track by image so long tracks never cause
        // construction of an all-pairs match graph.
        std::unordered_map<int, std::vector<std::pair<size_t, int>>> by_view;
        for (size_t index = 0; index < tracks.size(); ++index)
        {
            const auto& track = tracks[index];
            if (track.observations.size() < 3)
                continue;
            for (const auto& observation : track.observations)
                by_view[observation.view_id].emplace_back(index, observation.keypoint_id);
        }
        std::vector<int> destination(tracks.size(), -1);
        size_t added = 0;
        for (auto& match : matches)
        {
            if (match.orbMatchInlierCount <= 0 || match.orbInitialCandidate.model_type == 2)
                continue;
            uint32_t i = 0, j = 0;
            SLAM_LYJ_Abstract::MatchDataAbr::uint64toTwoUint32(match.id, i, j);
            if (i == j || !by_view.count(i) || !by_view.count(j))
                continue;
            auto& candidate = match.orbInitialCandidate;
            const bool use_candidate = candidate.valid && !candidate.usable_matches.empty();
            auto& observations = use_candidate ? candidate.usable_matches : match.orbMatches;
            std::unordered_set<int> used_first, used_second;
            for (const auto& item : observations)
            {
                used_first.insert(item.queryIdx);
                used_second.insert(item.trainIdx);
            }
            for (const auto& [track, keypoint] : by_view.at(j))
                destination[track] = keypoint;
            for (const auto& [track, first] : by_view.at(i))
            {
                const int second = destination[track];
                if (second < 0 || used_first.count(first) || used_second.count(second))
                    continue;
                observations.emplace_back(first, second, 0.0f);
                if (!use_candidate)
                {
                    ++match.orbMatchInlierCount;
                    if (!match.orbMatchInliers.empty())
                        match.orbMatchInliers.push_back(1);
                }
                ++added;
            }
            for (const auto& item : by_view.at(j))
                destination[item.first] = -1;
        }
        return added;
    }

    size_t completeTrackMatches(std::vector<FrameDataTex>& frames, std::vector<MatchDataTex>& matches)
    {
        COMMON_LYJ::CorrespondGraph graph;
        if (!graph.generate(frames, matches))
            return 0;
        std::vector<FastMapTrack> tracks;
        buildFastMapTracks(TexDataIo::makeFramePtrs(frames), graph, tracks);
        return completeTrackMatches(tracks, matches);
    }
}
