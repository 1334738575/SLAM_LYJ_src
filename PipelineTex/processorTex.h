#pragma once

#include "ImageCommon/dataTex.h"
#include "extractor/extractorTex.h"
#include "matcher/AlikedFeatureMatcher.h"
#include "matcher/matcherTex.h"
#include "pairGenerator/pairGeneratorTex.h"
#include "ImageCommon/TexCorrespondGraph.h"
#include "AbstractTex/processorTexAbr.h"
#include <string>
#include "common/BaseTriMesh.h"

using namespace SLAM_LYJ_Abstract;
namespace SLAM_LYJ_Tex
{
	class ProcessorTex : public ProcessorTexAbr
	{
	public:
		struct Options
		{
			COMMON_LYJ::BaseTriMesh *mesh = nullptr;
			std::vector<COMMON_LYJ::Pose3D> pre_tcws;
			std::string dbow_vocabulary_path;
			float dbow_min_score = 0.02f;
			FeatureType feature_type = defaultFeatureType;
			DescriptorType descriptor_type = DescriptorType::Auto;
			std::string output_directory = "tmp";
			int sequence_window = 30;
			bool generate_pairs_only = false;
			bool sequence_only = false;
			bool extract_features_only = false;
			bool extract_point_features = true;
			bool extract_edge_features = false;
			// Looser geometric match-filter thresholds (texture-mesh alignment mode):
			// still filters obviously wrong matches, accepts noisier inliers.
			bool relaxed_match_filter = false;
			CannyExtractOptions canny_options;
			AlikedFeatureMatcher::Options aliked;
		};

		ProcessorTex(COMMON_LYJ::ThreadPool *_parallel = nullptr)
			: ProcessorTex(_parallel, Options{}) {}
		ProcessorTex(COMMON_LYJ::ThreadPool *_parallel, const Options &_options);
		~ProcessorTex();

		void setOptions(const Options &_options);
		const Options &getOptions() const { return options_; }

		bool processCompressedImages(const std::vector<COMMON_LYJ::CompressedImage *> &_comImgs,
			const std::vector<std::shared_ptr<COMMON_LYJ::CameraModule>>& _cams);

		// Stage-granular entry points used by the interactive pipeline. They
		// operate on the frames prepared by prepareFrames() and keep their
		// intermediate state between calls, so a UI can run extraction, pair
		// generation and matching as independent steps without re-extracting.
		bool prepareFrames(const std::vector<COMMON_LYJ::CompressedImage *> &_comImgs,
			const std::vector<std::shared_ptr<COMMON_LYJ::CameraModule>>& _cams);
		bool runFeatureExtraction();
		bool runPairGeneration();
		bool runMatchingAndDump();

		bool hasFrames() const { return !frameDatas_.empty(); }
		bool hasFeatures() const;
		// Load stage outputs saved by dumpTexToDirectory (features.bin /
		// pairs.bin / matches.bin) instead of re-running extraction/matching.
		bool loadFeaturesFromBin(const std::string &path, std::string *error = nullptr);
		bool loadPairsFromBin(const std::string &path, std::string *error = nullptr);
		bool loadMatchesFromBin(const std::string &path, std::string *error = nullptr);
		bool hasPairs() const { return !pairDatas_.empty(); }
		void setPairs(const std::vector<std::vector<bool>>& _pairs) { pairDatas_ = _pairs; }
		const std::vector<std::vector<bool>>& getPairs() const { return pairDatas_; }
		const std::vector<FrameDataTex>& getFrameDatas() const { return frameDatas_; }
		std::vector<FrameDataTex>& getFrameDatas() { return frameDatas_; }
		const std::vector<MatchDataTex>& getMatchDatas() const { return matchDatas_; }
		std::vector<MatchDataTex>& getMatchDatas() { return matchDatas_; }
		void resetPipelineState();

		bool filterFeatureMatchesFromText(
			const std::string &features_path = "tmp/features.txt",
			const std::string &rawmatches_path = "tmp/rawmatches.txt",
			const std::string &output_dir = "tmp/",
			COMMON_LYJ::CameraType camera_type = COMMON_LYJ::DEFAULT);
		// Inherited implementation from ProcessorTexAbr.
		bool extractFeaturesTex(std::vector<FrameDataTexAbr *> &_frameDatas) override;

		bool generatPairsTex(const std::vector<FrameDataTexAbr *> &_frameDatas, std::vector<std::vector<bool>> &_pairDatas) override;

		// Match preselected view IDs, keeping the caller's rig frames and pair storage.
		bool matchDescriptorPairs(const std::vector<FrameDataTexAbr *> &frames,
			std::vector<MatchDataTex> &pairs, bool verify, double center_fraction = 0.0,
			const std::function<bool()> &should_stop = {}, bool relaxed_filter = false);

		bool matchFeaturesTex(const std::vector<FrameDataTexAbr *> &_frameDatas, const std::vector<std::vector<bool>> &_pairDatas, std::vector<MatchDataTexAbr *> &_matchDatas) override;

		bool reconstructTex(std::vector<FrameDataTexAbr *> &_frameDatas, const std::vector<MatchDataTexAbr *> &_matchDatas) override;

		void dumpTex(const std::vector<FrameDataTexAbr *> &_frameDatas, const std::vector<MatchDataTexAbr *> &_matchDatas) override;

	private:
		void dumpTexToDirectory(
			const std::vector<FrameDataTexAbr *> &_frameDatas,
			const std::vector<MatchDataTexAbr *> &_matchDatas,
			const std::string &output_dir);

	protected:
		std::vector<FrameDataTex> frameDatas_;
		std::vector<MatchDataTex> matchDatas_;
		std::vector<std::vector<bool>> pairDatas_;
		COMMON_LYJ::CorrespondGraph correspondGraph_;

		Options options_;
	};

}
