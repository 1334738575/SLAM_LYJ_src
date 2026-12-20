#include "globalOpt.h"
#include "pipeline/FastSfmPipeline.h"

#include <iostream>
#include <string>

// Command line entry point for triangulation + global bundle adjustment. The
// interactive UI exposes the two phases as independent stages; this wrapper
// keeps the legacy file names consumed by checkPose3 and main.cpp.
int testGlobal3KeyDrive(bool skipOptimization,
                        const std::string &outputDirectory,
                        COMMON_LYJ::CameraType cameraType)
{
    FASTSFM_LYJ::PipelineOptions options;
    options.output_dir = outputDirectory.empty() ? std::string("tmp") : outputDirectory;
    options.camera_type = cameraType;
    options.skip_ba_optimization = skipOptimization;
    options.ba_iterations = 10;
    options.artifacts.ba_input_pose = "globalPoses2.txt";
    options.artifacts.ba_output_pose = "globalPoses_triangle_optimized.txt";
    options.artifacts.landmark_dump = "triangle_landmarks_shared.txt";
    options.artifacts.points_before = "pointsBeforeOptimize_key_drive.txt";
    options.artifacts.points_after = "pointsAfterOptimize.txt";

    FASTSFM_LYJ::Pipeline pipeline(options);
    const FASTSFM_LYJ::StageResult triangulation =
        pipeline.runStage(FASTSFM_LYJ::PipelineStage::Triangulation);
    if (!triangulation.ok)
    {
        std::cerr << "[testGlobal3KeyDrive] triangulation failed: "
                  << triangulation.message << "\n";
        return 1;
    }
    const FASTSFM_LYJ::StageResult adjustment =
        pipeline.runStage(FASTSFM_LYJ::PipelineStage::GlobalBundleAdjustment);
    if (!adjustment.ok)
    {
        std::cerr << "[testGlobal3KeyDrive] bundle adjustment failed: "
                  << adjustment.message << "\n";
        return 1;
    }
    return 0;
}
