#include "MeshKeypointDepth.h"

#include "ImageCommon/dataTex.h"
#include "common/BaseTriMesh.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace FASTSFM_LYJ
{
    namespace
    {
        bool rayTriangle(const Eigen::Vector3d &origin,
                         const Eigen::Vector3d &direction,
                         const Eigen::Vector3d &a,
                         const Eigen::Vector3d &b,
                         const Eigen::Vector3d &c,
                         double &t)
        {
            const Eigen::Vector3d e1 = b - a;
            const Eigen::Vector3d e2 = c - a;
            const Eigen::Vector3d p = direction.cross(e2);
            const double det = e1.dot(p);
            if (!std::isfinite(det) || std::abs(det) < 1e-15)
                return false;
            const double inv_det = 1.0 / det;
            const Eigen::Vector3d s = origin - a;
            const double u = s.dot(p) * inv_det;
            if (u < -1e-9 || u > 1.0 + 1e-9)
                return false;
            const Eigen::Vector3d q = s.cross(e1);
            const double v = direction.dot(q) * inv_det;
            if (v < -1e-9 || u + v > 1.0 + 1e-9)
                return false;
            const double hit = e2.dot(q) * inv_det;
            if (!std::isfinite(hit) || hit <= 1e-9)
                return false;
            t = hit;
            return true;
        }

        bool intersectBox(const double bmin[3], const double bmax[3],
                          const Eigen::Vector3d &origin,
                          const Eigen::Vector3d &direction,
                          double &near_t)
        {
            double t0 = -std::numeric_limits<double>::infinity();
            double t1 = std::numeric_limits<double>::infinity();
            for (int axis = 0; axis < 3; ++axis)
            {
                if (std::abs(direction[axis]) < 1e-15)
                {
                    if (origin[axis] < bmin[axis] || origin[axis] > bmax[axis])
                        return false;
                    continue;
                }
                const double inv = 1.0 / direction[axis];
                double a = (bmin[axis] - origin[axis]) * inv;
                double b = (bmax[axis] - origin[axis]) * inv;
                if (a > b) std::swap(a, b);
                t0 = std::max(t0, a);
                t1 = std::min(t1, b);
                if (t0 > t1) return false;
            }
            near_t = t0;
            return t1 > 0.0;
        }
    }

    MeshKeypointDepth::MeshKeypointDepth(const COMMON_LYJ::BaseTriMesh &mesh)
    {
        const auto &vertices = mesh.getVertexs();
        const auto &faces = mesh.getFaces();
        vertices_.resize(vertices.size());
        for (size_t i = 0; i < vertices.size(); ++i)
            vertices_[i] = vertices[i].cast<double>();
        const size_t face_count = faces.size();
        tri_vertex_.reserve(face_count * 3);
        triangle_faces_.reserve(face_count);
        for (size_t fi = 0; fi < face_count; ++fi)
        {
            const COMMON_LYJ::BaseTriFace &face = faces[fi];
            if (face.vId_[0] >= vertices_.size() || face.vId_[1] >= vertices_.size() ||
                face.vId_[2] >= vertices_.size())
                continue;
            tri_vertex_.push_back(static_cast<int>(face.vId_[0]));
            tri_vertex_.push_back(static_cast<int>(face.vId_[1]));
            tri_vertex_.push_back(static_cast<int>(face.vId_[2]));
            triangle_faces_.push_back(static_cast<int>(fi));
        }
        if (triangle_faces_.empty())
            return;
        const size_t triangle_count = triangle_faces_.size();
        centroid_.resize(triangle_count);
        for (size_t i = 0; i < triangle_count; ++i)
        {
            const Eigen::Vector3d &a = vertices_[static_cast<size_t>(tri_vertex_[3 * i])];
            const Eigen::Vector3d &b = vertices_[static_cast<size_t>(tri_vertex_[3 * i + 1])];
            const Eigen::Vector3d &c = vertices_[static_cast<size_t>(tri_vertex_[3 * i + 2])];
            centroid_[i] = (a + b + c) / 3.0;
        }
        order_.resize(triangle_count);
        for (size_t i = 0; i < triangle_count; ++i)
            order_[i] = static_cast<int>(i);
        nodes_.reserve(triangle_count * 2);
        build(0, static_cast<int>(triangle_count));
    }

    int MeshKeypointDepth::build(int begin, int end)
    {
        const int node_index = static_cast<int>(nodes_.size());
        nodes_.emplace_back();
        Node node;
        node.start = begin;
        node.count = end - begin;
        double bmin[3] = { std::numeric_limits<double>::max(),
                           std::numeric_limits<double>::max(),
                           std::numeric_limits<double>::max() };
        double bmax[3] = { -std::numeric_limits<double>::max(),
                           -std::numeric_limits<double>::max(),
                           -std::numeric_limits<double>::max() };
        double cmin[3] = { bmin[0], bmin[1], bmin[2] };
        double cmax[3] = { bmax[0], bmax[1], bmax[2] };
        for (int i = begin; i < end; ++i)
        {
            const int triangle = order_[static_cast<size_t>(i)];
            for (int corner = 0; corner < 3; ++corner)
            {
                const Eigen::Vector3d &v =
                    vertices_[static_cast<size_t>(tri_vertex_[3 * triangle + corner])];
                for (int axis = 0; axis < 3; ++axis)
                {
                    bmin[axis] = std::min(bmin[axis], v[axis]);
                    bmax[axis] = std::max(bmax[axis], v[axis]);
                }
            }
            const Eigen::Vector3d &c = centroid_[static_cast<size_t>(triangle)];
            for (int axis = 0; axis < 3; ++axis)
            {
                cmin[axis] = std::min(cmin[axis], c[axis]);
                cmax[axis] = std::max(cmax[axis], c[axis]);
            }
        }
        for (int axis = 0; axis < 3; ++axis)
        {
            node.bmin[axis] = bmin[axis];
            node.bmax[axis] = bmax[axis];
        }
        if (end - begin <= 8)
        {
            nodes_[static_cast<size_t>(node_index)] = node;
            return node_index;
        }
        int axis = 0;
        for (int a = 1; a < 3; ++a)
            if (cmax[a] - cmin[a] > cmax[axis] - cmin[axis])
                axis = a;
        const int mid = begin + (end - begin) / 2;
        std::nth_element(order_.begin() + begin, order_.begin() + mid, order_.begin() + end,
                         [&](int lhs, int rhs) {
                             return centroid_[static_cast<size_t>(lhs)][axis] <
                                    centroid_[static_cast<size_t>(rhs)][axis];
                         });
        const int left = build(begin, mid);
        const int right = build(mid, end);
        node.left = left;
        node.right = right;
        node.start = 0;
        node.count = 0;
        nodes_[static_cast<size_t>(node_index)] = node;
        return node_index;
    }

    bool MeshKeypointDepth::intersect(const Eigen::Vector3d &origin,
                                      const Eigen::Vector3d &direction,
                                      double &hit_t,
                                      int &hit_face) const
    {
        if (nodes_.empty())
            return false;
        double best = std::numeric_limits<double>::infinity();
        int best_face = -1;
        struct StackEntry { int index; double near_t; };
        StackEntry stack[128];
        int stack_size = 0;
        double root_near = 0.0;
        if (!intersectBox(nodes_[0].bmin, nodes_[0].bmax, origin, direction, root_near))
            return false;
        stack[stack_size++] = { 0, root_near };
        while (stack_size > 0)
        {
            const StackEntry entry = stack[--stack_size];
            if (entry.near_t > best)
                continue;
            const Node &node = nodes_[static_cast<size_t>(entry.index)];
            if (node.count > 0)
            {
                for (int i = node.start; i < node.start + node.count; ++i)
                {
                    const int triangle = order_[static_cast<size_t>(i)];
                    const Eigen::Vector3d &a = vertices_[static_cast<size_t>(tri_vertex_[3 * triangle])];
                    const Eigen::Vector3d &b = vertices_[static_cast<size_t>(tri_vertex_[3 * triangle + 1])];
                    const Eigen::Vector3d &c = vertices_[static_cast<size_t>(tri_vertex_[3 * triangle + 2])];
                    double t = 0.0;
                    if (rayTriangle(origin, direction, a, b, c, t) && t < best)
                    {
                        best = t;
                        best_face = triangle_faces_[static_cast<size_t>(triangle)];
                    }
                }
                continue;
            }
            double near_left = 0.0, near_right = 0.0;
            const bool left_hit = node.left >= 0 &&
                intersectBox(nodes_[static_cast<size_t>(node.left)].bmin,
                             nodes_[static_cast<size_t>(node.left)].bmax,
                             origin, direction, near_left);
            const bool right_hit = node.right >= 0 &&
                intersectBox(nodes_[static_cast<size_t>(node.right)].bmin,
                             nodes_[static_cast<size_t>(node.right)].bmax,
                             origin, direction, near_right);
            if (left_hit && right_hit)
            {
                if (near_left < near_right)
                {
                    stack[stack_size++] = { node.right, near_right };
                    stack[stack_size++] = { node.left, near_left };
                }
                else
                {
                    stack[stack_size++] = { node.left, near_left };
                    stack[stack_size++] = { node.right, near_right };
                }
            }
            else if (left_hit)
                stack[stack_size++] = { node.left, near_left };
            else if (right_hit)
                stack[stack_size++] = { node.right, near_right };
        }
        if (best_face < 0)
            return false;
        hit_t = best;
        hit_face = best_face;
        return true;
    }

    void MeshKeypointDepth::fill(SLAM_LYJ_Tex::FrameDataTex &frame) const
    {
        const size_t keypoint_count = frame.orbKeypoints.size();
        frame.keypointDepths.assign(keypoint_count, 0.0f);
        frame.fIds.assign(keypoint_count, -1);
        if (!valid() || frame.cam == nullptr || keypoint_count == 0)
            return;
        const COMMON_LYJ::Pose3D tcw = frame.getTcw();
        if (!tcw.getR().allFinite() || !tcw.gett().allFinite())
            return;
        const Eigen::Matrix3d &R = tcw.getR();
        const Eigen::Vector3d &t = tcw.gett();
        const Eigen::Vector3d origin = -R.transpose() * t;
        for (size_t i = 0; i < keypoint_count; ++i)
        {
            const cv::Point2f &pt = frame.orbKeypoints[i].pt;
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y))
                continue;
            Eigen::Vector3d ray;
            frame.cam->image2Ray(pt.x, pt.y, ray);
            if (!ray.allFinite())
                continue;
            Eigen::Vector3d direction = R.transpose() * ray;
            const double norm = direction.norm();
            if (!(norm > 1e-12))
                continue;
            direction /= norm;
            double hit_t = 0.0;
            int hit_face = -1;
            if (!intersect(origin, direction, hit_t, hit_face))
                continue;
            const Eigen::Vector3d point_world = origin + hit_t * direction;
            const Eigen::Vector3d point_camera = R * point_world + t;
            const double depth = point_camera.z();
            if (!std::isfinite(depth) || depth <= 1e-6)
                continue;
            frame.keypointDepths[i] = static_cast<float>(depth);
            frame.fIds[i] = hit_face;
        }
    }
}
