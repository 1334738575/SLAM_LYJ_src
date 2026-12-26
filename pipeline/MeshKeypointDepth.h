#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <vector>

namespace COMMON_LYJ
{
    class BaseTriMesh;
}

namespace SLAM_LYJ_Tex
{
    struct FrameDataTex;
}

namespace FASTSFM_LYJ
{
    // CPU fallback for the mesh depth lookup used by the texture-mesh joint
    // optimisation. The GPU projector only understands pinhole cameras and is
    // not available in every build, so this class casts the keypoint rays
    // through whichever CameraModule the frame carries (pinhole or fisheye)
    // against a BVH of the mesh triangles.
    //
    // fill() writes the camera-space z depth (positive only) into
    // frame.keypointDepths and the hit face index into frame.fIds, the same
    // convention ExtractorTex::generate3DInfo produces.
    class MeshKeypointDepth
    {
    public:
        MeshKeypointDepth() = default;
        explicit MeshKeypointDepth(const COMMON_LYJ::BaseTriMesh &mesh);

        bool valid() const { return !nodes_.empty(); }

        // Fills keypointDepths / fIds for every keypoint of the frame using
        // the frame's effective pose (getTcw()) and camera model.
        void fill(SLAM_LYJ_Tex::FrameDataTex &frame) const;

    private:
        struct Node
        {
            double bmin[3] = { 0.0, 0.0, 0.0 };
            double bmax[3] = { 0.0, 0.0, 0.0 };
            int left = -1;
            int right = -1;
            int start = 0;
            int count = 0;
        };

        int build(int begin, int end);
        bool intersect(const Eigen::Vector3d &origin,
                       const Eigen::Vector3d &direction,
                       double &hit_t,
                       int &hit_face) const;

        std::vector<Eigen::Vector3d> vertices_;
        std::vector<int> tri_vertex_;      // 3 entries per triangle
        std::vector<int> triangle_faces_;  // original face id per triangle
        std::vector<Eigen::Vector3d> centroid_;
        std::vector<int> order_;           // triangle indices, BVH leaf ranges
        std::vector<Node> nodes_;
    };
}
