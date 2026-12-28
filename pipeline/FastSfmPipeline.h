#pragma once

// Interactive, stage-granular sparse-reconstruction pipeline.
//
// The command line tools run the whole reconstruction in one call. The UI
// layer needs to execute, inspect and re-run each step independently. This
// module exposes the eight stages of the FastSFM pipeline:
//
//   1. feature extraction
//   2. match-pair generation
//   3. feature matching (filtering, relative poses, epipolar dump)
//   4. global pose initialisation
//   5. relative rotation -> global rotation optimisation
//   6. relative translation -> global translation optimisation
//   7. map-point triangulation
//   8. global bundle adjustment of map points and poses
//
// Every stage consumes and produces ordinary files in the output directory,
// so the CLI keeps its existing artifacts and the UI can visualise them even
// after the application is restarted.

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "base/CameraModule.h"
#include "base/Pose.h"

namespace FASTSFM_LYJ
{
    enum class PipelineStage
    {
        FeatureExtraction = 0,
        PairGeneration = 1,
        FeatureMatching = 2,
        GlobalPoseInit = 3,
        RotationOptimization = 4,
        TranslationOptimization = 5,
        Triangulation = 6,
        GlobalBundleAdjustment = 7,
    };

    enum class FeatureBackend
    {
        Sift = 0,
        SiftGpu = 1,
        Orb = 2,
        AlikedT16 = 3,
        AlikedN16 = 4,
    };

    enum class DescriptorBackend
    {
        Auto = 0,
        Sift = 1,
        Orb = 2,
    };

    int stageCount();
    int stageIndex(PipelineStage stage);
    const char *stageName(PipelineStage stage);
    bool stageFromIndex(int index, PipelineStage &stage);

    // Names of the intermediate artifacts. They can be overridden to keep the
    // legacy command line file names (for example globalPose.txt instead of
    // globalPoses.txt).
    struct StageArtifacts
    {
        std::string features = "features.txt";
        std::string edge_features = "edge_features.txt";
        std::string pairs = "pairs.txt";
        std::string raw_matches = "rawmatches.txt";
        std::string rel_poses = "relPose.txt";
        std::string epipolar = "epipolar.txt";

        std::string init_pose = "globalPoses_init.txt";
        std::string rotation_pose = "globalPoses_rotation.txt";
        std::string translation_pose = "globalPoses.txt";

        std::string ba_input_pose = "globalPoses.txt";
        std::string ba_output_pose = "globalPoses_triangle_optimized.txt";
        std::string landmark_dump = "triangle_landmarks_shared.txt";
        std::string points_before = "pointsBeforeOptimize.txt";
        std::string points_after = "pointsAfterOptimize.txt";
    };

    struct PipelineOptions
    {
        std::string dataset_dir;
        std::string output_dir = "tmp";

        int max_images = 0;
#ifdef SLAM_LYJ_WITH_SIFTGPU
        FeatureBackend feature_type = FeatureBackend::SiftGpu;
#else
        FeatureBackend feature_type = FeatureBackend::Sift;
#endif
        DescriptorBackend descriptor_type = DescriptorBackend::Auto;
        int aliked_max_points = 4096;
        bool aliked_guided = true;
        COMMON_LYJ::CameraType camera_type = COMMON_LYJ::DEFAULT;

        int sequence_window = 30;
        bool sequence_only = false;
        bool use_mesh = true;
        // Texture-mesh joint alignment (same flow as texture_mesh_joint.cpp):
        // requires a mesh and initial poses, skips match verification and the
        // relative-pose stages and stops after the joint optimisation.
        bool texture_mesh_align = false;
        // Keyframe strategy for texture_mesh_align: a capture is a keyframe when
        // its visible-face projection overlap with the last keyframe drops below
        // this threshold; non-keyframes use the top max_refs overlapping
        // keyframes as reference group for their PnP.
        double texture_mesh_keyframe_overlap = 0.88;
        int texture_mesh_keyframe_max_refs = 3;
        // Reuse the stage bins already present in output_dir (features.bin /
        // pairs.bin / matches.bin) instead of re-running feature extraction,
        // pair generation and matching.  Honoured in texture-mesh alignment
        // mode (the mode that loads these bins without needing descriptors).
        bool reuse_stage_cache = false;
        // When the dataset provides a multi-camera rig (multi_camera_rig.txt +
        // T_main_sub.txt), keep every sub-camera pose rigidly derived from its
        // main-camera pose after each optimisation stage.
        bool fix_multi_camera_rig = true;
        bool extract_point_features = true;
        bool extract_edge_features = false;
        std::string dbow_vocabulary_path;
        float dbow_min_score = 0.02f;

        int rotation_iterations = 30;
        int translation_iterations = 30;
        int ba_iterations = 10;
        double translation_prior_weight = 0.0;
        double direction_weight_scale = 1.0;
        bool skip_ba_optimization = false;

        StageArtifacts artifacts;
        bool fastmap = false;
        // Full CLI reconstruction performs this refinement after alignment.
        bool epipolar_after_translation = true;
    };

    struct StageMetrics
    {
        std::vector<std::pair<std::string, std::string>> items;

        void add(const std::string &key, long long value);
        void add(const std::string &key, double value, int precision = 3);
        void add(const std::string &key, const std::string &value);
        bool empty() const { return items.empty(); }
        std::string summary(const std::string &separator = "  ") const;
    };

    struct StageResult
    {
        PipelineStage stage = PipelineStage::FeatureExtraction;
        bool ok = false;
        std::string message;
        double elapsed_ms = 0.0;
        StageMetrics metrics;
        std::vector<std::string> outputs;
    };

    using PipelineLogCallback = std::function<void(const std::string &)>;
    using PipelineProgressCallback = std::function<void(int percent, const std::string &message)>;

    class Pipeline
    {
    public:
        Pipeline();
        explicit Pipeline(const PipelineOptions &options);
        ~Pipeline();

        Pipeline(const Pipeline &) = delete;
        Pipeline &operator=(const Pipeline &) = delete;

        void setOptions(const PipelineOptions &options);
        const PipelineOptions &options() const;

        void setLogCallback(PipelineLogCallback callback);
        void setProgressCallback(PipelineProgressCallback callback);
        void log(const std::string &message) const;

        // Dataset access. Image loading is lazy because the global-pose stages
        // only need the prior poses.
        bool loadPriors(std::string *error = nullptr);
        bool loadImages(std::string *error = nullptr);

        bool priorsLoaded() const;
        bool imagesLoaded() const;
        int frameCount() const;

        const std::vector<COMMON_LYJ::Pose3D> &priorPoses() const;
        const std::vector<cv::Mat> &halfResImages() const;
        const std::vector<std::shared_ptr<COMMON_LYJ::CameraModule>> &cameras() const;

        // Runs a single stage. Callers are expected to run the stages in order,
        // but inputs are re-read from the output directory when the in-memory
        // state is not available (for example after an application restart).
        StageResult runStage(PipelineStage stage);
        StageResult runStages(const std::vector<PipelineStage> &stages);

        std::string artifactPath(const std::string &file_name) const;

        // Releases all cached in-memory state; artifact files are untouched.
        void resetInMemoryState();

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };

    // ---------------------------------------------------------------------
    // Lightweight artifact readers used by the visualisation layer.
    // ---------------------------------------------------------------------

    struct PoseRecord
    {
        int id = 0;
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        Eigen::Vector3d t = Eigen::Vector3d::Zero();

        Eigen::Vector3d center() const { return -R.transpose() * t; }
    };

    struct FeatureFrameRecord
    {
        int id = 0;
        int width = 0;
        int height = 0;
        std::string camera_model = "pinhole";
        std::vector<double> camera_params;
        std::vector<cv::Point2f> keypoints;
        // Dataset-relative source image path (filled by the binary stage writer).
        std::string image_path;
    };

    struct PairRecord
    {
        int id1 = 0;
        int id2 = 0;
    };

    struct PairFileRecord
    {
        int frame_count = 0;
        std::vector<PairRecord> pairs;
        std::vector<std::vector<unsigned char>> matrix;

        void buildMatrix();
        int count() const { return static_cast<int>(pairs.size()); }
    };

    struct MatchPairRecord
    {
        int id1 = 0;
        int id2 = 0;
        std::string model = "essential";
        std::vector<std::pair<int, int>> matches;
    };

    struct MatchFileRecord
    {
        int frame_count = 0;
        std::vector<MatchPairRecord> pairs;
    };

    struct EpipolarFileRecord
    {
        int frame_count = 0;
        std::vector<FeatureFrameRecord> frames;
        std::vector<MatchPairRecord> pairs;
    };

    bool readPoseFile(const std::string &path,
                      std::vector<PoseRecord> &poses,
                      std::string *error = nullptr);
    bool readFeatureFile(const std::string &path,
                         std::vector<FeatureFrameRecord> &frames,
                         std::string *error = nullptr);
    bool readPairFile(const std::string &path,
                      PairFileRecord &pairs,
                      std::string *error = nullptr);
    bool readRawMatchFile(const std::string &path,
                          MatchFileRecord &matches,
                          std::string *error = nullptr);
    bool readEpipolarFile(const std::string &path,
                          EpipolarFileRecord &record,
                          std::string *error = nullptr);
    bool readPointFile(const std::string &path,
                       std::vector<Eigen::Vector3f> &points,
                       size_t max_points = 0,
                       std::string *error = nullptr);

    // ---------------------------------------------------------------------
    // Binary stage artifacts used by the UI. Each pipeline stage writes one
    // self-contained file (features.bin, pairs.bin, matches.bin, poses_*.bin,
    // points_*.bin) instead of the old text dumps.
    // ---------------------------------------------------------------------
    bool writeFeatureBin(const std::string &path,
                         const std::vector<FeatureFrameRecord> &frames,
                         std::string *error = nullptr);
    bool readFeatureBin(const std::string &path,
                        std::vector<FeatureFrameRecord> &frames,
                        std::string *error = nullptr);

    bool writePairBin(const std::string &path, int frame_count,
                      const std::vector<PairRecord> &pairs,
                      std::string *error = nullptr);
    bool readPairBin(const std::string &path, PairFileRecord &pairs,
                     std::string *error = nullptr);

    bool writeMatchBin(const std::string &path, int frame_count,
                       const std::vector<MatchPairRecord> &pairs,
                       std::string *error = nullptr);
    bool readMatchBin(const std::string &path, MatchFileRecord &matches,
                      std::string *error = nullptr);

    bool writePoseBin(const std::string &path,
                      const std::vector<PoseRecord> &poses,
                      std::string *error = nullptr);
    bool readPoseBin(const std::string &path,
                     std::vector<PoseRecord> &poses,
                     std::string *error = nullptr);

    bool writePointBin(const std::string &path,
                       const std::vector<Eigen::Vector3f> &points,
                       std::string *error = nullptr);
    bool readPointBin(const std::string &path,
                      std::vector<Eigen::Vector3f> &points,
                      size_t max_points = 0,
                      std::string *error = nullptr);

    // Reads rt_*.txt / 1.stl style datasets without running the pipeline.
    bool readPriorTrajectory(const std::string &dataset_dir,
                             int max_images,
                             std::vector<COMMON_LYJ::Pose3D> &poses,
                             std::string *error = nullptr);
}
