#pragma once

#include "ImageCommon/dataTex.h"
#include "AbstractTex/reconstructorTexAbr.h"
#include "common/BaseTriMesh.h"

#include <functional>
#include <string>


using namespace SLAM_LYJ_Abstract;
namespace SLAM_LYJ_Tex
{
	class ReconstructorTex : public ReconstructorTexAbr
	{
	public:
		ReconstructorTex(COMMON_LYJ::ThreadPool* _parallel = nullptr);
		~ReconstructorTex();


		const std::vector<std::shared_ptr<Landmark>>& getLandMarks() const { return landmarks_; };
		using StageCallback = std::function<void(int stage, const std::string& name)>;
		using ArtifactCallback = std::function<void(int completed_stage,
			const std::vector<FrameDataTex *>& frames,
			const std::vector<std::shared_ptr<Landmark>>& landmarks)>;
		void setStageCallback(StageCallback callback) { stage_callback_ = std::move(callback); }
		void setArtifactCallback(ArtifactCallback callback) { artifact_callback_ = std::move(callback); }
		void setStopCallback(std::function<bool()> callback) { stop_callback_ = std::move(callback); }
		void setFastMap(bool enabled) { fastmap_ = enabled; }
		void setOptimizeRigExtrinsics(bool enabled) { optimize_rig_extrinsics_ = enabled; }
		// Optional approximate triangulation for tracks with many observations.
		// Short tracks keep the exact exhaustive pair search.
		void setFastLongTrackTriangulation(bool enabled) { fast_long_track_triangulation_ = enabled; }
		bool globalOptimizeOnly(
			const std::vector<FrameDataTexAbr*>& _frameDatas,
			const std::vector<MatchDataTexAbr*>& _matchDatas);
		bool reconstructRelativePoseAlignedOnly(
			const std::vector<FrameDataTexAbr*>& _frameDatas,
			const std::vector<MatchDataTexAbr*>& _matchDatas);
		bool reconstructWithPriorPoses(
			const std::vector<FrameDataTexAbr*>& _frameDatas,
			const std::vector<MatchDataTexAbr*>& _matchDatas);
		bool optimizeWithLandMark(
			std::vector<FrameDataTex*>& _frameDatas,
			std::vector<MatchDataTex*>& _matchDatas,
			std::vector<Landmark*>& _landmarks
		);
		bool optimizeWithMeshDepthPoseOnly(COMMON_LYJ::BaseTriMesh* _btm,
			std::vector<FrameDataTexAbr*>& _frameDatas,
			std::vector<MatchDataTexAbr*>& _matchDatas,
			int max_iter = 5);

		// ReconstructorTexAbr interface.
		void reconstructTex(const std::vector<FrameDataTexAbr*>& _frameDatas, const std::vector<MatchDataTexAbr*>& _matchDatas) override;
	private:

	protected:
		bool reconstructRelativePoseAligned(
			const std::vector<FrameDataTexAbr*>& _frameDatas,
			const std::vector<MatchDataTexAbr*>& _matchDatas);
		bool globalOptimize(const std::vector<FrameDataTexAbr*>& _frameDatas, const std::vector<MatchDataTexAbr*>& _matchDatas);


	protected:
		std::vector<std::shared_ptr<Landmark>> landmarks_;
		StageCallback stage_callback_;
		ArtifactCallback artifact_callback_;
		bool fastmap_ = false;
		bool optimize_rig_extrinsics_ = false;
		bool fast_long_track_triangulation_ = false;
		std::function<bool()> stop_callback_;
		void notifyStage(int stage, const char* name)
		{
			if (stage_callback_)
				stage_callback_(stage, name);
		}
		bool stopRequested() const { return stop_callback_ && stop_callback_(); }
		void notifyArtifacts(int completed_stage,
			const std::vector<FrameDataTex *>& frames,
			const std::vector<std::shared_ptr<Landmark>>& landmarks)
		{
			if (artifact_callback_)
				artifact_callback_(completed_stage, frames, landmarks);
		}
	};
}
