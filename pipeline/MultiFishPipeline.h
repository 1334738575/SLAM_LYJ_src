#pragma once

#include "extractor/extractorTex.h"
#include "matcher/AlikedFeatureMatcher.h"

#include <functional>
#include <string>
#include <memory>
#include <vector>

namespace SLAM_LYJ_Tex
{
    struct FrameDataTex;
    struct Landmark;
}

namespace FASTSFM_LYJ
{
    struct MultiFishOptions
    {
        std::string dataset_dir = ".";
        std::string output_dir = "tmp";
        int max_frames = 200;
        int sequence_window = 30;
        std::string camera = "both"; // cam0, cam1, both
        bool prior_pose_init = false;
        // Texture-mesh joint alignment: refine the initial (prior) poses on a
        // mesh instead of verifying matches and running the relative-pose
        // stages. Requires a mesh and initial poses (Tcws).
        bool texture_mesh_align = false;
        // Keyframe strategy for texture_mesh_align: a capture (stereo pair) is a
        // keyframe when the visible-face projection overlap with the last
        // keyframe drops below this threshold.  Every non-keyframe capture gets
        // up to texture_mesh_keyframe_max_refs reference keyframes (highest
        // overlap); its PnP uses all of them.
        double texture_mesh_keyframe_overlap = 0.88;
        int texture_mesh_keyframe_max_refs = 3;
        // Optional mesh override; otherwise <dataset>/1.stl (or 1.obj) is used.
        std::string mesh_path;
        bool prior_only = false;
        bool fast_long_track_triangulation = false; // approximate candidate pairs for long tracks
        bool optimize_rig_extrinsics = false;
        bool dump_pairs_only = false;
        bool undistort_only = false;
        bool subimage_match_only = false;
        bool pair_test_only = false;
        std::string colmap_matches_dir;
        std::string lightglue_dir;
        double max_prior_rotation_angle_deg = 15.0;
        double prior_epipolar_threshold = 0.0;
        double prior_perturb_rot_deg = 0.0;
        double prior_perturb_trans_m = 0.0;
        double center_match_fraction = 0.0;
        int test_frame_a = 20;
        int test_frame_b = 40;
        bool fastmap = false;
        SLAM_LYJ_Tex::FeatureType feature_type = SLAM_LYJ_Tex::defaultFeatureType;
        SLAM_LYJ_Tex::DescriptorType descriptor_type = SLAM_LYJ_Tex::DescriptorType::Auto;
        SLAM_LYJ_Tex::AlikedFeatureMatcher::Options aliked;
    };

    enum class MultiFishStage
    {
        LoadDataset = 0,
        FeatureExtraction = 1,
        PairGeneration = 2,
        Matching = 3,
        Reconstruction = 4,
    };

    struct MultiFishCallbacks
    {
        std::function<void(const std::string &)> log;
        std::function<void(MultiFishStage, const std::string &)> stage_started;
        std::function<void(MultiFishStage, bool, const std::string &)> stage_finished;
        // Finer-grained reconstruction sub-stages, using the UI stage indices
        // 3=init, 4=rotation, 5=translation, 6=triangulation, 7=BA.
        std::function<void(int, const std::string &)> reconstruction_stage;
        std::function<void(int)> reconstruction_stage_finished;
        std::function<bool()> should_stop;
        std::function<void(const std::vector<SLAM_LYJ_Tex::FrameDataTex*>&,
                           const std::vector<std::shared_ptr<SLAM_LYJ_Tex::Landmark>>&)> map_updated;
    };

    int runMultiFish(const MultiFishOptions &options, const MultiFishCallbacks &callbacks = {});
}
