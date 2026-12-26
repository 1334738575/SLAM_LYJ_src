#include "FeatureArguments.h"
#include "pipeline/MultiFishPipeline.h"

#include <algorithm>
#include <iostream>
#include <string>

int main(int argc, char** argv)
{
    FASTSFM_LYJ::MultiFishOptions options;
    for (int index = 1; index < argc; ++index)
    {
        const std::string argument = argv[index];
        if (argument == "--dataset" && index + 1 < argc) options.dataset_dir = argv[++index];
        else if (argument == "--output-dir" && index + 1 < argc) options.output_dir = argv[++index];
        else if (argument == "--max-frames" && index + 1 < argc) options.max_frames = std::max(1, std::stoi(argv[++index]));
        else if (argument == "--sequence-window" && index + 1 < argc) options.sequence_window = std::max(1, std::stoi(argv[++index]));
        else if (argument == "--feature")
        {
            if (++index >= argc || !FASTSFM_LYJ::parseFeatureType(argv[index], options.feature_type)) return 1;
        }
        else if (argument == "--descriptor")
        {
            if (++index >= argc || !FASTSFM_LYJ::parseDescriptorType(argv[index], options.descriptor_type)) return 1;
        }
        else if (argument == "--aliked-global") options.aliked.guided = false;
        else if (argument == "--aliked-max-points" && index + 1 < argc)
            options.aliked.max_points = std::stoi(argv[++index]);
        else if (argument == "--prior-only") options.prior_only = true;
        else if (argument == "--fast-long-track-triangulation") options.fast_long_track_triangulation = true;
        else if (argument == "--optimize-rig-extrinsics") options.optimize_rig_extrinsics = true;
        else if (argument == "--fastmap") options.fastmap = true;
        else if (argument == "--prior-pose-init") options.prior_pose_init = true;
        else if (argument == "--texture-mesh-align") options.texture_mesh_align = true;
        else if (argument == "--dump-pairs-only") options.dump_pairs_only = true;
        else if (argument == "--undistort-only") options.undistort_only = true;
        else if (argument == "--subimage-match-only") options.subimage_match_only = true;
        else if (argument == "--pair-test-only") options.pair_test_only = true;
        else if (argument == "--max-prior-rotation-deg" && index + 1 < argc)
            options.max_prior_rotation_angle_deg = std::max(0.0, std::stod(argv[++index]));
        else if (argument == "--center-match-fraction" && index + 1 < argc)
            options.center_match_fraction = std::clamp(std::stod(argv[++index]), 0.0, 1.0);
        else if (argument == "--prior-epipolar-threshold" && index + 1 < argc)
            options.prior_epipolar_threshold = std::max(0.0, std::stod(argv[++index]));
        else if (argument == "--prior-perturb-rot-deg" && index + 1 < argc)
            options.prior_perturb_rot_deg = std::max(0.0, std::stod(argv[++index]));
        else if (argument == "--prior-perturb-trans-m" && index + 1 < argc)
            options.prior_perturb_trans_m = std::max(0.0, std::stod(argv[++index]));
        else if (argument == "--colmap-matches" && index + 1 < argc)
            options.colmap_matches_dir = argv[++index];
        else if (argument == "--lightglue" && index + 1 < argc)
            options.lightglue_dir = argv[++index];
        else if (argument == "--camera" && index + 1 < argc)
            options.camera = argv[++index];
        else if (argument == "--test-frame-a" && index + 1 < argc) options.test_frame_a = std::stoi(argv[++index]);
        else if (argument == "--test-frame-b" && index + 1 < argc) options.test_frame_b = std::stoi(argv[++index]);
        else if (argument == "--help")
        {
            std::cout << "usage: sparse_reconstruction_multi_fish [--dataset DIR] [--output-dir DIR] [--max-frames N] [--sequence-window N]\n"
                         "  [--feature sift|siftgpu|orb|aliked-t16|aliked-n16] [--descriptor auto|sift|orb]\n"
                         "  [--aliked-max-points N] [--aliked-global] [--camera cam0|cam1|both] [--max-prior-rotation-deg DEG] [--center-match-fraction F] [--prior-epipolar-threshold T] [--colmap-matches DIR] [--lightglue DIR] [--prior-only] [--prior-pose-init | --fastmap] [--texture-mesh-align] [--undistort-only] [--subimage-match-only] [--pair-test-only --test-frame-a N --test-frame-b N]\n"
                         "  [--fast-long-track-triangulation] approximate candidate pairs for tracks with >32 observations\n";
            return 0;
        }
    }
    return FASTSFM_LYJ::runMultiFish(options);
}
