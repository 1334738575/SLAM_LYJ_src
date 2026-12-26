slam_shared_library(SLAM_LYJ_src
    PipelineTex/processorTex.cpp
    PipelineTex/reconstructorTex.cpp
    PipelineTex/FastMapTracks.cpp
    pipeline/FastSfmPipeline.cpp
    pipeline/Reconstruction.cpp
    pipeline/MultiFishPipeline.cpp
    pipeline/tex_data_io.cpp
    pipeline/global_relpose_key_drive.cpp
    pipeline/global_epipolar_key_drive.cpp
    pipeline/triangle_validation_key_drive.cpp
    pipeline/point_validation.cpp
    pipeline/canny_line_optimization.cpp
    pipeline/texture_mesh_joint.cpp
    pipeline/MeshKeypointDepth.cpp)
slam_headers(SLAM_LYJ_src Abstract AbstractTex AbstractTexSimple PipelineTex pipeline)
target_link_libraries(SLAM_LYJ_src PUBLIC ImageProcess_LYJ PRIVATE OPTIMIZE_LYJ)
