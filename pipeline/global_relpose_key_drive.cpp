#include "globalOpt.h"
#include "pipeline/FastSfmPipeline.h"

#include <filesystem>
#include <iostream>
#include <string>

// Command line entry point for the relative-pose stage. The interactive UI
// and the CLI share the same stage implementations in FastSfmPipeline; this
// wrapper only keeps the historical file names and iteration counts.
int testGlobal(std::string _preTcwPath, const std::string &outputDirectory,
               bool fastmap, COMMON_LYJ::CameraType cameraType)
{
    FASTSFM_LYJ::PipelineOptions options;
    options.dataset_dir = _preTcwPath;
    options.output_dir = outputDirectory.empty() ? std::string("tmp") : outputDirectory;
    options.fastmap = fastmap;
    options.epipolar_after_translation = false;
    options.camera_type = cameraType;
    options.rotation_iterations = 30;
    options.translation_iterations = 30;
    options.artifacts.rel_poses = "relPose.txt";
    options.artifacts.init_pose = "globalPose.txt";
    options.artifacts.rotation_pose = "globalPose.txt";
    options.artifacts.translation_pose = "globalPose.txt";

    FASTSFM_LYJ::Pipeline pipeline(options);
    const FASTSFM_LYJ::StageResult rotation =
        pipeline.runStage(FASTSFM_LYJ::PipelineStage::RotationOptimization);
    if (!rotation.ok)
    {
        std::cerr << "[testGlobal] rotation optimisation failed: " << rotation.message << "\n";
        return 1;
    }
    const FASTSFM_LYJ::StageResult translation =
        pipeline.runStage(FASTSFM_LYJ::PipelineStage::TranslationOptimization);
    if (!translation.ok)
    {
        std::cerr << "[testGlobal] translation optimisation failed: " << translation.message << "\n";
        return 1;
    }
    return 0;
}
