#include "pipeline/FastSfmPipeline.h"
#include "pipeline/FeatureConversion.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "optimizerImp/optimizerTex.h"
#include "PipelineTex/processorTex.h"
#include "PipelineTex/FastMapTracks.h"
#include "base/Triangler.h"
#include "common/BaseTriMesh.h"
#include "ImageCommon/TexCorrespondGraph.h"
#include "ImageCommon/FrameInput.h"
#include "IO/MeshIO.h"
#include "IO/SimpleIO.h"
#include "common/Timer.h"
#include "tex_data_io.h"

#include "pipeline/MeshKeypointDepth.h"
#include "pipeline/TextureMeshKeyframes.h"
#include "common/projector.h"

namespace fs = std::filesystem;

namespace FASTSFM_LYJ
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;

        std::string normalizeDir(std::string dir)
        {
            std::replace(dir.begin(), dir.end(), '\\', '/');
            if (!dir.empty() && dir.back() != '/')
                dir.push_back('/');
            return dir;
        }

        std::string joinPath(const std::string &dir, const std::string &name)
        {
            if (dir.empty())
                return name;
            return (fs::path(normalizeDir(dir)) / name).string();
        }

        bool ensureDirectory(const std::string &dir, std::string *error)
        {
            if (dir.empty())
                return true;
            std::error_code ec;
            fs::create_directories(dir, ec);
            if (ec)
            {
                if (error != nullptr)
                    *error = "failed to create output directory: " + dir + " (" + ec.message() + ")";
                return false;
            }
            return true;
        }

        std::string cleanNumberToken(const std::string &token)
        {
            std::string cleaned;
            cleaned.reserve(token.size());
            for (char ch : token)
            {
                if (std::isdigit(static_cast<unsigned char>(ch)) || ch == '+' || ch == '-' ||
                    ch == '.' || ch == 'e' || ch == 'E')
                {
                    cleaned.push_back(ch);
                }
            }
            return cleaned;
        }

        bool readRelPoseNumber(std::istream &in, double &value)
        {
            std::string token;
            while (in >> token)
            {
                const std::string cleaned = cleanNumberToken(token);
                if (cleaned.empty() || cleaned == "+" || cleaned == "-" ||
                    cleaned == "." || cleaned == "e" || cleaned == "E")
                {
                    continue;
                }
                try
                {
                    size_t consumed = 0;
                    value = std::stod(cleaned, &consumed);
                    if (consumed == cleaned.size())
                        return true;
                }
                catch (const std::exception &)
                {
                }
            }
            return false;
        }

        struct RawRelPose
        {
            int id1 = -1;
            int id2 = -1;
            int model_type = 1;
            Eigen::Vector4d plane = Eigen::Vector4d(0.0, 0.0, 1.0, 0.0);
            Eigen::Matrix3d R12 = Eigen::Matrix3d::Identity();
            Eigen::Vector3d t12 = Eigen::Vector3d::UnitX();
            int inliers = 0;
            int triangulated_points = 0;
            double median_parallax_deg = 0.0;
            double prior_distance = -1.0;
            bool has_prior_distance = false;
            Eigen::Vector3d prior_direction_in_camera2 = Eigen::Vector3d::Zero();
        };

        bool readRelPoseRecord(std::istream &in,
                               const std::string &id1_tag,
                               int frame_count,
                               size_t edge_index,
                               RawRelPose &edge)
        {
            std::string id2_tag;
            std::string next_tag;
            std::string t_tag;
            if (!(in >> edge.id1 >> id2_tag >> edge.id2 >> next_tag) ||
                id1_tag != "id1" || id2_tag != "id2")
            {
                std::cerr << "[rel-pose] invalid relative-pose record near edge " << edge_index << "\n";
                return false;
            }

            if (next_tag == "model")
            {
                std::string model_name;
                std::string plane_tag;
                if (!(in >> model_name >> plane_tag) || plane_tag != "plane")
                    return false;
                edge.model_type = (model_name == "homography" || model_name == "2") ? 2 : 1;
                for (int i = 0; i < 4; ++i)
                {
                    if (!readRelPoseNumber(in, edge.plane(i)))
                        return false;
                }
                if (!(in >> next_tag))
                    return false;
            }

            if (next_tag == "quality")
            {
                if (!(in >> edge.inliers >> edge.triangulated_points >> edge.median_parallax_deg) ||
                    edge.inliers < 0 || edge.triangulated_points < 0 ||
                    !std::isfinite(edge.median_parallax_deg) || edge.median_parallax_deg < 0.0 ||
                    !(in >> next_tag))
                {
                    return false;
                }
            }

            if (next_tag != "R")
                return false;
            for (int r = 0; r < 3; ++r)
            {
                for (int c = 0; c < 3; ++c)
                {
                    if (!readRelPoseNumber(in, edge.R12(r, c)))
                        return false;
                }
            }

            if (!(in >> t_tag) || t_tag != "t")
                return false;
            for (int r = 0; r < 3; ++r)
            {
                if (!readRelPoseNumber(in, edge.t12(r)))
                    return false;
            }

            if (edge.id1 < 0 || edge.id1 >= frame_count ||
                edge.id2 < 0 || edge.id2 >= frame_count)
            {
                return false;
            }
            const double norm = edge.t12.norm();
            if (norm > 1e-12)
                edge.t12 /= norm;
            return true;
        }

        bool readRelPoseFile(const std::string &path, int &frame_count, std::vector<RawRelPose> &edges)
        {
            std::ifstream in(path);
            if (!in)
            {
                std::cerr << "[rel-pose] failed to open " << path << "\n";
                return false;
            }

            std::string tag;
            in >> tag >> frame_count;
            if (tag != "FrameSize" || frame_count <= 0)
            {
                std::cerr << "[rel-pose] invalid header in " << path << "\n";
                return false;
            }

            edges.clear();
            std::string first_tag;
            if (!(in >> first_tag))
                return true;

            int pair_count = -1;
            if (first_tag == "PairSize" || first_tag == "RelPoseSize" || first_tag == "MatchPairSize")
            {
                if (!(in >> pair_count) || pair_count < 0)
                    return false;
                edges.reserve(static_cast<size_t>(pair_count));
                for (int i = 0; i < pair_count; ++i)
                {
                    if (!(in >> first_tag))
                        return false;
                    RawRelPose edge;
                    if (!readRelPoseRecord(in, first_tag, frame_count, edges.size(), edge))
                        return false;
                    edges.push_back(edge);
                }
                return true;
            }

            while (true)
            {
                RawRelPose edge;
                if (!readRelPoseRecord(in, first_tag, frame_count, edges.size(), edge))
                    return false;
                edges.push_back(edge);
                if (!(in >> first_tag))
                    break;
            }
            return true;
        }

        bool loadPriorDistances(const std::string &pre_tcw_path,
                                int frame_count,
                                std::vector<RawRelPose> &edges)
        {
            if (pre_tcw_path.empty())
                return false;

            const std::string dir = normalizeDir(pre_tcw_path);
            std::vector<COMMON_LYJ::Pose3D> poses(static_cast<size_t>(frame_count));
            for (int i = 0; i < frame_count; ++i)
            {
                if (!COMMON_LYJ::readT34(dir + "rt_" + std::to_string(i) + ".txt",
                                         poses[static_cast<size_t>(i)]))
                {
                    std::cerr << "[rel-pose] failed to read prior pose " << dir << "rt_"
                              << i << ".txt\n";
                    return false;
                }
            }

            double min_distance = std::numeric_limits<double>::max();
            double max_distance = 0.0;
            double sum_distance = 0.0;
            int valid_count = 0;
            for (RawRelPose &edge : edges)
            {
                const Eigen::Vector3d ci = COMMON_LYJ::Pose3D::center3D(poses[static_cast<size_t>(edge.id1)]);
                const Eigen::Vector3d cj = COMMON_LYJ::Pose3D::center3D(poses[static_cast<size_t>(edge.id2)]);
                const Eigen::Vector3d center_delta = cj - ci;
                const double distance = center_delta.norm();
                if (!std::isfinite(distance) || distance <= 1e-9)
                    continue;
                edge.prior_distance = distance;
                edge.prior_direction_in_camera2 =
                    (-poses[static_cast<size_t>(edge.id2)].getR() * center_delta).normalized();
                edge.has_prior_distance = edge.prior_direction_in_camera2.allFinite();
                min_distance = std::min(min_distance, distance);
                max_distance = std::max(max_distance, distance);
                sum_distance += distance;
                ++valid_count;
            }

            if (valid_count == 0)
            {
                std::cerr << "[rel-pose] no valid prior distances loaded from " << dir << "\n";
                return false;
            }
            std::cout << "[rel-pose] prior distances: " << valid_count << "/" << edges.size()
                      << ", min=" << min_distance
                      << ", mean=" << (sum_distance / valid_count)
                      << ", max=" << max_distance << "\n";
            return true;
        }

        bool writeBracketPoseFile(const std::string &path,
                                  const std::vector<COMMON_LYJ::Pose3D> &poses)
        {
            std::ofstream out(path);
            if (!out)
            {
                std::cerr << "[pipeline] failed to open pose output " << path << "\n";
                return false;
            }
            out << std::setprecision(17);
            out << "FrameSize " << poses.size() << "\n";
            for (int i = 0; i < static_cast<int>(poses.size()); ++i)
            {
                const Eigen::Matrix3d &R = poses[static_cast<size_t>(i)].getR();
                const Eigen::Vector3d &t = poses[static_cast<size_t>(i)].gett();
                out << "id " << i << "\n";
                out << "R\n";
                out << "[" << R(0, 0) << ", " << R(0, 1) << ", " << R(0, 2) << ";\n "
                    << R(1, 0) << ", " << R(1, 1) << ", " << R(1, 2) << ";\n "
                    << R(2, 0) << ", " << R(2, 1) << ", " << R(2, 2) << "]\n";
                out << "t\n";
                out << "[" << t(0) << ", " << t(1) << ", " << t(2) << "]\n";
            }
            return true;
        }

        bool readPriorPoses(const std::string &dataset_dir,
                            int max_images,
                            std::vector<COMMON_LYJ::Pose3D> &poses,
                            std::string *error)
        {
            const std::string dir = normalizeDir(dataset_dir);
            if (dir.empty())
            {
                if (error != nullptr)
                    *error = "dataset directory is empty";
                return false;
            }
            int image_count = 0;
            for (int i = 0; i < 2000; ++i)
            {
                if (fs::exists(dir + "rt_" + std::to_string(i) + ".txt"))
                    ++image_count;
            }
            if (max_images > 0)
                image_count = std::min(image_count, max_images);
            if (image_count <= 0)
            {
                if (error != nullptr)
                    *error = "no rt_*.txt poses found in " + dir;
                return false;
            }
            poses.assign(static_cast<size_t>(image_count), COMMON_LYJ::Pose3D());
            for (int i = 0; i < image_count; ++i)
            {
                const std::string pose_path = dir + "rt_" + std::to_string(i) + ".txt";
                if (!COMMON_LYJ::readT34(pose_path, poses[static_cast<size_t>(i)]))
                {
                    if (error != nullptr)
                        *error = "failed to read prior pose " + pose_path;
                    return false;
                }
            }
            return true;
        }

        std::string cameraModelName(const COMMON_LYJ::CameraModule &camera)
        {
            return camera.getType() == COMMON_LYJ::FISHEYE ? "fisheye" : "pinhole";
        }

        // Matches the BFS initialisation used by OptimizerTex so the explicit
        // initialisation stage produces exactly the state the rotation stage
        // would start from.
        bool readPairsTextFile(const std::string &path,
                               int expected_frame_count,
                               std::vector<std::vector<bool>> &matrix)
        {
            std::ifstream in(path);
            if (!in)
                return false;
            std::string version_tag;
            std::string frame_tag;
            std::string pair_tag;
            int version = 0;
            int frame_count = 0;
            int pair_count = 0;
            if (!(in >> version_tag >> version) || version_tag != "PairTextVersion")
                return false;
            if (!(in >> frame_tag >> frame_count) || frame_tag != "FrameSize" || frame_count <= 0)
                return false;
            if (expected_frame_count > 0 && frame_count != expected_frame_count)
                return false;
            if (!(in >> pair_tag >> pair_count) || pair_tag != "PairSize" || pair_count < 0)
                return false;
            matrix.assign(static_cast<size_t>(frame_count),
                          std::vector<bool>(static_cast<size_t>(frame_count), false));
            for (int i = 0; i < pair_count; ++i)
            {
                std::string id1_tag;
                std::string id2_tag;
                int id1 = -1;
                int id2 = -1;
                if (!(in >> id1_tag >> id1 >> id2_tag >> id2) ||
                    id1_tag != "id1" || id2_tag != "id2" ||
                    id1 < 0 || id2 < 0 || id1 >= frame_count || id2 >= frame_count)
                {
                    return false;
                }
                matrix[static_cast<size_t>(id1)][static_cast<size_t>(id2)] = true;
                matrix[static_cast<size_t>(id2)][static_cast<size_t>(id1)] = true;
            }
            return true;
        }

        bool readTriangulationInputs(const std::string &epipolar_path,
                                     const std::string &pose_path,
                                     COMMON_LYJ::CameraType camera_type,
                                     std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames,
                                     std::vector<SLAM_LYJ_Tex::MatchDataTex> &matches,
                                     std::string *error)
        {
            if (!SLAM_LYJ_Tex::TexDataIo::readEpipolarFile(
                    epipolar_path, frames, matches, camera_type, nullptr, "[pipeline]"))
            {
                if (error != nullptr)
                    *error = "failed to read epipolar file " + epipolar_path;
                return false;
            }
            if (!SLAM_LYJ_Tex::TexDataIo::readGlobalPoses(pose_path, frames, "[pipeline]"))
            {
                if (error != nullptr)
                    *error = "failed to read global poses " + pose_path;
                return false;
            }
            return true;
        }

        std::string formatValue(double value, int precision)
        {
            std::ostringstream os;
            os.setf(std::ios::fixed);
            os << std::setprecision(precision) << value;
            std::string text = os.str();
            if (text.find('.') != std::string::npos)
            {
                while (!text.empty() && text.back() == '0')
                    text.pop_back();
                if (!text.empty() && text.back() == '.')
                    text.pop_back();
            }
            return text;
        }
    } // namespace

    // ---------------------------------------------------------------------
    // Stage helpers
    // ---------------------------------------------------------------------

    int stageCount()
    {
        return 8;
    }

    int stageIndex(PipelineStage stage)
    {
        return static_cast<int>(stage);
    }

    const char *stageName(PipelineStage stage)
    {
        switch (stage)
        {
        case PipelineStage::FeatureExtraction:
            return "Feature extraction";
        case PipelineStage::PairGeneration:
            return "Match-pair generation";
        case PipelineStage::FeatureMatching:
            return "Feature matching";
        case PipelineStage::GlobalPoseInit:
            return "Global pose initialisation";
        case PipelineStage::RotationOptimization:
            return "Global rotation optimisation";
        case PipelineStage::TranslationOptimization:
            return "Global translation optimisation";
        case PipelineStage::Triangulation:
            return "Map-point triangulation";
        case PipelineStage::GlobalBundleAdjustment:
            return "Global bundle adjustment";
        default:
            return "Unknown stage";
        }
    }

    bool stageFromIndex(int index, PipelineStage &stage)
    {
        if (index < 0 || index >= stageCount())
            return false;
        stage = static_cast<PipelineStage>(index);
        return true;
    }

    void StageMetrics::add(const std::string &key, long long value)
    {
        items.emplace_back(key, std::to_string(value));
    }

    void StageMetrics::add(const std::string &key, double value, int precision)
    {
        items.emplace_back(key, formatValue(value, precision));
    }

    void StageMetrics::add(const std::string &key, const std::string &value)
    {
        items.emplace_back(key, value);
    }

    std::string StageMetrics::summary(const std::string &separator) const
    {
        std::ostringstream os;
        for (size_t i = 0; i < items.size(); ++i)
        {
            if (i != 0)
                os << separator;
            os << items[i].first << "=" << items[i].second;
        }
        return os.str();
    }

    // ---------------------------------------------------------------------
    // Pipeline::Impl
    // ---------------------------------------------------------------------

    struct Pipeline::Impl
    {
        struct RelEdge
        {
            int id1 = -1;
            int id2 = -1;
            int model_type = 1;
            Eigen::Vector4d plane = Eigen::Vector4d(0.0, 0.0, 1.0, 0.0);
            Eigen::Matrix3d R12 = Eigen::Matrix3d::Identity();
            Eigen::Vector3d t12 = Eigen::Vector3d::UnitX();
            int inliers = 0;
            int triangulated_points = 0;
            double median_parallax_deg = 0.0;
            double prior_distance = -1.0;
            bool has_prior_distance = false;
            Eigen::Vector3d prior_direction_in_camera2 = Eigen::Vector3d::Zero();
        };

        struct LocalFrame
        {
            int id = -1;
            std::shared_ptr<COMMON_LYJ::CameraModule> cam;
            COMMON_LYJ::Pose3D Tcw;
            std::vector<Eigen::Vector2d> keypoints;
            bool registered = true;
        };

        struct LocalLandmark
        {
            int id = -1;
            Eigen::Vector3d position =
                Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
            std::vector<std::pair<int, int>> observations;
        };

        PipelineOptions options;
        PipelineLogCallback log_callback;
        PipelineProgressCallback progress_callback;

        bool priors_loaded = false;
        bool images_loaded = false;
        std::vector<COMMON_LYJ::Pose3D> prior_tcws;
        std::vector<COMMON_LYJ::CompressedImage> compressed_images;
        std::vector<std::shared_ptr<COMMON_LYJ::CameraModule>> cameras;
        std::vector<cv::Mat> images;
        COMMON_LYJ::BaseTriMesh mesh;
        bool mesh_loaded = false;
        std::string mesh_path;

        SLAM_LYJ_Tex::ProcessorTex processor;
        bool processor_configured = false;

        bool rel_pose_loaded = false;
        int rel_frame_count = 0;
        std::vector<RelEdge> rel_edges;
        std::vector<SLAM_LYJ_Tex::RelativePoseEdge> optimizer_edges;
        std::vector<SLAM_LYJ_Tex::FrameDataTex> pose_frames;
        std::vector<int> fixed_roots;
        struct RigLink
        {
            int main_view = -1;
            int sub_view = -1;
            COMMON_LYJ::Pose3D main_from_sub;
        };
        std::vector<RigLink> rig_links;
        bool rig_loaded = false;
        bool rotation_done = false;
        bool translation_done = false;

        bool triangulated = false;
        std::vector<SLAM_LYJ_Tex::FrameDataTex> tex_frames;
        std::vector<SLAM_LYJ_Tex::MatchDataTex> tex_matches;
        std::vector<LocalFrame> local_frames;
        std::vector<LocalLandmark> landmarks;

        void log(const std::string &message) const
        {
            if (log_callback)
                log_callback(message);
            else
                std::cout << message << "\n";
        }

        void progress(int percent, const std::string &message) const
        {
            if (progress_callback)
                progress_callback(percent, message);
        }

        std::string artifact(const std::string &name) const
        {
            return (fs::path(options.output_dir.empty() ? std::string("tmp") : options.output_dir) /
                    name)
                .string();
        }

        std::string outputDir() const
        {
            return options.output_dir.empty() ? "tmp" : options.output_dir;
        }

        bool ensurePriors(std::string *error)
        {
            if (priors_loaded)
                return true;
            if (!readPriorPoses(options.dataset_dir, options.max_images, prior_tcws, error))
                return false;
            priors_loaded = true;
            log("[dataset] frames=" + std::to_string(prior_tcws.size()) +
                " from " + normalizeDir(options.dataset_dir));
            return true;
        }

        bool loadRigLinks(const std::string &dir, int frame_count)
        {
            rig_links.clear();
            rig_loaded = false;
            if (!options.fix_multi_camera_rig)
                return true;
            std::ifstream meta(dir + "multi_camera_rig.txt");
            if (!meta.is_open())
                return true;
            int main_id = 0;
            int sub_id = -1;
            int stride = 2;
            std::string line;
            while (std::getline(meta, line))
            {
                std::istringstream stream(line);
                std::string key;
                stream >> key;
                if (key == "main_camera_id")
                    stream >> main_id;
                else if (key == "sub_camera_id")
                    stream >> sub_id;
                else if (key == "frame_stride")
                    stream >> stride;
            }
            if (sub_id < 0 || stride <= 1 || main_id < 0 || sub_id >= stride)
                return true;
            COMMON_LYJ::Pose3D main_from_sub;
            if (!COMMON_LYJ::readT34(dir + "T_main_sub.txt", main_from_sub))
            {
                log("[rig] multi_camera_rig.txt found but T_main_sub.txt is unreadable");
                return true;
            }
            for (int base = 0; base + stride <= frame_count; base += stride)
            {
                RigLink link;
                link.main_view = base + main_id;
                link.sub_view = base + sub_id;
                link.main_from_sub = main_from_sub;
                if (link.main_view >= 0 && link.sub_view >= 0 &&
                    link.main_view < frame_count && link.sub_view < frame_count)
                    rig_links.push_back(link);
            }
            rig_loaded = !rig_links.empty();
            if (rig_loaded)
                log("[rig] fixed multi-camera rig links=" + std::to_string(rig_links.size()) +
                    " main=" + std::to_string(main_id) + " sub=" + std::to_string(sub_id));
            return true;
        }

        void applyRigConstraint(std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames)
        {
            if (!options.fix_multi_camera_rig || !rig_loaded)
                return;
            for (const RigLink &link : rig_links)
            {
                if (link.main_view < 0 || link.sub_view < 0 ||
                    link.main_view >= static_cast<int>(frames.size()) ||
                    link.sub_view >= static_cast<int>(frames.size()))
                    continue;
                frames[static_cast<size_t>(link.sub_view)].setTcw(
                    link.main_from_sub.inversed() *
                    frames[static_cast<size_t>(link.main_view)].getTcw());
                frames[static_cast<size_t>(link.sub_view)].registered =
                    frames[static_cast<size_t>(link.main_view)].registered;
            }
        }

        void configureProcessor()
        {
            SLAM_LYJ_Tex::ProcessorTex::Options processor_options;
            processor_options.output_directory = outputDir();
            processor_options.feature_type = toTexFeature(options.feature_type);
            processor_options.descriptor_type = toTexDescriptor(options.descriptor_type);
            processor_options.aliked.max_points = options.aliked_max_points;
            processor_options.aliked.guided = options.aliked_guided;
            processor_options.sequence_window = options.sequence_window;
            processor_options.sequence_only = options.sequence_only;
            processor_options.extract_point_features = options.extract_point_features;
            processor_options.extract_edge_features = options.extract_edge_features;
            processor_options.dbow_vocabulary_path = options.dbow_vocabulary_path;
            processor_options.dbow_min_score = options.dbow_min_score;
            processor_options.mesh = mesh_loaded ? &mesh : nullptr;
            processor_options.pre_tcws = prior_tcws;
            processor_options.relaxed_match_filter = options.texture_mesh_align;
            processor.setOptions(processor_options);
            processor_configured = true;
        }

        bool prepareProcessorFrames()
        {
            std::vector<COMMON_LYJ::CompressedImage *> image_ptrs;
            image_ptrs.reserve(compressed_images.size());
            for (COMMON_LYJ::CompressedImage &image : compressed_images)
                image_ptrs.push_back(&image);
            return processor.prepareFrames(image_ptrs, cameras);
        }

        bool ensureImages(std::string *error)
        {
            if (images_loaded)
            {
                if (!processor_configured)
                    configureProcessor();
                if (!processor.hasFrames() && !prepareProcessorFrames())
                {
                    if (error != nullptr)
                        *error = "failed to prepare image frames";
                    return false;
                }
                return true;
            }
            if (!ensurePriors(error))
                return false;

            const std::string dir = normalizeDir(options.dataset_dir);
            // Texture-mesh alignment always needs the mesh: require it even when
            // the separate "mesh projection / visible-face pairing" option is off.
            if (options.use_mesh || options.texture_mesh_align)
            {
                std::string candidate = dir + "1.stl";
                if (!fs::exists(candidate) && fs::exists(dir + "1.obj"))
                    candidate = dir + "1.obj";
                if (fs::exists(candidate) &&
                    COMMON_LYJ::readMeshAuto(candidate, mesh) && mesh.getFn() > 0)
                {
                    mesh_loaded = true;
                    mesh_path = candidate;
                    log("[dataset] mesh=" + candidate + " faces=" + std::to_string(mesh.getFn()));
                }
                else
                {
                    log("[dataset] no usable mesh found; running image-only pairing");
                }
            }

            const int frame_count = static_cast<int>(prior_tcws.size());
            images.resize(frame_count);
            compressed_images.resize(frame_count);
            cameras.resize(frame_count);
            const bool full_size = SLAM_LYJ_Tex::isAliked(toTexFeature(options.feature_type));
            for (int i = 0; i < frame_count; ++i)
            {
                // Full-size (ALIKED) frames are decoded on demand inside the
                // extractor from compressed_images. Keeping a decoded cv::Mat
                // per frame here costs 4096*3072*3 = 37.7 MB x 1000 = ~38 GB.
                cv::Mat *preview = full_size ? nullptr : &images[i];
                if (!SLAM_LYJ_Tex::readFrame(dir, i, full_size, options.camera_type,
                                             compressed_images[i], cameras[i], preview, error))
                    return false;
            }

            images_loaded = true;
            loadRigLinks(dir, frame_count);
            configureProcessor();
            if (!prepareProcessorFrames())
            {
                if (error != nullptr)
                    *error = "failed to prepare image frames";
                return false;
            }
            log("[dataset] images=" + std::to_string(frame_count) +
                (full_size ? " (full resolution)" : " (half resolution)"));
            return true;
        }

        bool ensureRelativePoses(std::string *error)
        {
            if (rel_pose_loaded)
                return true;
            const std::string rel_path = artifact(options.artifacts.rel_poses);
            std::vector<RawRelPose> raw_edges;
            int frame_count = 0;
            if (!readRelPoseFile(rel_path, frame_count, raw_edges))
            {
                if (error != nullptr)
                    *error = "failed to read relative poses: " + rel_path +
                             " (run feature matching first)";
                return false;
            }
            if (raw_edges.empty())
            {
                if (error != nullptr)
                    *error = "relative pose file contains no valid pair: " + rel_path;
                return false;
            }

            bool use_prior_distances = false;
            if (!options.dataset_dir.empty())
            {
                std::string prior_error;
                if (ensurePriors(&prior_error) &&
                    static_cast<int>(prior_tcws.size()) >= frame_count)
                {
                    use_prior_distances = loadPriorDistances(options.dataset_dir, frame_count, raw_edges);
                }
                if (!use_prior_distances)
                    log("[rel-pose] continuing without prior distance constraints");
            }

            rel_frame_count = frame_count;
            rel_edges.clear();
            rel_edges.reserve(raw_edges.size());
            optimizer_edges.clear();
            optimizer_edges.reserve(raw_edges.size());
            for (const RawRelPose &raw : raw_edges)
            {
                RelEdge edge;
                edge.id1 = raw.id1;
                edge.id2 = raw.id2;
                edge.model_type = raw.model_type;
                edge.plane = raw.plane;
                edge.R12 = raw.R12;
                edge.t12 = raw.t12;
                edge.inliers = raw.inliers;
                edge.triangulated_points = raw.triangulated_points;
                edge.median_parallax_deg = raw.median_parallax_deg;
                edge.prior_distance = raw.prior_distance;
                edge.has_prior_distance = raw.has_prior_distance;
                edge.prior_direction_in_camera2 = raw.prior_direction_in_camera2;
                rel_edges.push_back(edge);

                SLAM_LYJ_Tex::RelativePoseEdge optimizer_edge;
                optimizer_edge.view_a = raw.id1;
                optimizer_edge.view_b = raw.id2;
                optimizer_edge.Tba = COMMON_LYJ::Pose3D(raw.R12, raw.t12);
                optimizer_edge.inliers = raw.inliers;
                optimizer_edge.triangulated_points = raw.triangulated_points;
                optimizer_edge.median_parallax_deg = raw.median_parallax_deg;
                optimizer_edge.weight = 1.0;
                optimizer_edge.prior_distance = raw.prior_distance;
                optimizer_edge.has_projection_translation_prior = false;
                optimizer_edges.push_back(optimizer_edge);
            }

            pose_frames.assign(static_cast<size_t>(frame_count), SLAM_LYJ_Tex::FrameDataTex{});
            for (int i = 0; i < frame_count; ++i)
            {
                pose_frames[static_cast<size_t>(i)].id = static_cast<unsigned int>(i);
                pose_frames[static_cast<size_t>(i)].registered = false;
                pose_frames[static_cast<size_t>(i)].Tcw =
                    COMMON_LYJ::Pose3D(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
            }
            rel_pose_loaded = true;
            rotation_done = false;
            translation_done = false;
            log("[rel-pose] frames=" + std::to_string(frame_count) +
                " edges=" + std::to_string(rel_edges.size()) +
                (use_prior_distances ? " with prior distances" : " without prior distances"));
            return true;
        }

        void loadPoseRecordsIntoFrames(const std::vector<PoseRecord> &records)
        {
            pose_frames.assign(records.size(), SLAM_LYJ_Tex::FrameDataTex{});
            for (int i = 0; i < static_cast<int>(records.size()); ++i)
            {
                pose_frames[static_cast<size_t>(i)].id = static_cast<unsigned int>(records[static_cast<size_t>(i)].id);
                pose_frames[static_cast<size_t>(i)].registered = true;
                pose_frames[static_cast<size_t>(i)].Tcw =
                    COMMON_LYJ::Pose3D(records[static_cast<size_t>(i)].R, records[static_cast<size_t>(i)].t);
            }
        }

        std::vector<int> computeFixedRoots() const
        {
            std::vector<int> roots;
            std::vector<char> visited(static_cast<size_t>(rel_frame_count), 0);
            std::vector<std::vector<int>> adjacency(static_cast<size_t>(rel_frame_count));
            for (const auto &edge : optimizer_edges)
            {
                if (edge.view_a < 0 || edge.view_b < 0 ||
                    edge.view_a >= rel_frame_count || edge.view_b >= rel_frame_count)
                    continue;
                adjacency[static_cast<size_t>(edge.view_a)].push_back(edge.view_b);
                adjacency[static_cast<size_t>(edge.view_b)].push_back(edge.view_a);
            }
            for (int root = 0; root < rel_frame_count; ++root)
            {
                if (visited[static_cast<size_t>(root)] != 0 ||
                    adjacency[static_cast<size_t>(root)].empty())
                    continue;
                roots.push_back(root);
                visited[static_cast<size_t>(root)] = 1;
                std::queue<int> queue;
                queue.push(root);
                while (!queue.empty())
                {
                    const int current = queue.front();
                    queue.pop();
                    for (int next : adjacency[static_cast<size_t>(current)])
                    {
                        if (next < 0 || next >= rel_frame_count ||
                            visited[static_cast<size_t>(next)] != 0)
                            continue;
                        visited[static_cast<size_t>(next)] = 1;
                        queue.push(next);
                    }
                }
            }
            return roots;
        }

        bool writePoseRecordsFile(const std::string &path, const std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames)
        {
            std::vector<COMMON_LYJ::Pose3D> poses;
            poses.reserve(frames.size());
            for (const auto &frame : frames)
                poses.push_back(frame.Tcw);
            return writeBracketPoseFile(path, poses);
        }

        bool reuseStageCacheEnabled() const
        {
            return options.reuse_stage_cache && options.texture_mesh_align;
        }

        bool loadCachedFeatures()
        {
            const std::string cache_path = artifact("features.bin");
            if (!fs::exists(cache_path))
                return false;
            std::string cache_error;
            if (!processor.loadFeaturesFromBin(cache_path, &cache_error))
            {
                log("[cache] failed to load " + cache_path + ": " + cache_error);
                return false;
            }
            log("[cache] loaded features from " + cache_path);
            return true;
        }

        bool loadCachedPairs()
        {
            const std::string cache_path = artifact("pairs.bin");
            if (!fs::exists(cache_path))
                return false;
            std::string cache_error;
            if (!processor.loadPairsFromBin(cache_path, &cache_error))
            {
                log("[cache] failed to load " + cache_path + ": " + cache_error);
                return false;
            }
            log("[cache] loaded pairs from " + cache_path);
            return true;
        }

        bool loadCachedMatches()
        {
            const std::string cache_path = artifact("matches.bin");
            if (!fs::exists(cache_path))
                return false;
            std::string cache_error;
            if (!processor.loadMatchesFromBin(cache_path, &cache_error))
            {
                log("[cache] failed to load " + cache_path + ": " + cache_error);
                return false;
            }
            log("[cache] loaded matches from " + cache_path);
            return true;
        }

        // --- stage 1 -----------------------------------------------------
        StageResult stageFeatureExtraction()
        {
            StageResult result;
            std::string error;
            if (!ensureImages(&error))
            {
                result.message = error;
                return result;
            }
            const bool loaded_from_cache = reuseStageCacheEnabled() && loadCachedFeatures();
            if (!loaded_from_cache && !processor.runFeatureExtraction())
            {
                result.message = "feature extraction failed";
                return result;
            }
            int total = 0;
            int min_count = std::numeric_limits<int>::max();
            int max_count = 0;
            for (const auto &frame : processor.getFrameDatas())
            {
                const int count = static_cast<int>(frame.orbKeypoints.size());
                total += count;
                min_count = std::min(min_count, count);
                max_count = std::max(max_count, count);
            }
            if (processor.getFrameDatas().empty())
                min_count = 0;

            result.metrics.add("frames", static_cast<long long>(processor.getFrameDatas().size()));
            result.metrics.add("features", static_cast<long long>(total));
            result.metrics.add("per_frame_min", static_cast<long long>(min_count));
            result.metrics.add("per_frame_max", static_cast<long long>(max_count));
            if (!processor.getFrameDatas().empty())
                result.metrics.add("per_frame_avg",
                                   static_cast<double>(total) /
                                       static_cast<double>(processor.getFrameDatas().size()),
                                   1);
            result.outputs.push_back(artifact(options.artifacts.features));
            if (options.extract_edge_features)
                result.outputs.push_back(artifact(options.artifacts.edge_features));
            result.ok = true;
            result.message = "feature extraction finished";
            return result;
        }

        // --- stage 2 -----------------------------------------------------
        StageResult stagePairGeneration()
        {
            StageResult result;
            std::string error;
            if (!ensureImages(&error))
            {
                result.message = error;
                return result;
            }
            if (!processor.hasFeatures())
            {
                const bool loaded_features = reuseStageCacheEnabled() && loadCachedFeatures();
                if (!loaded_features && !processor.runFeatureExtraction())
                {
                    result.message = "feature extraction failed before pair generation";
                    return result;
                }
            }
            const bool loaded_pairs = reuseStageCacheEnabled() && loadCachedPairs();
            if (!loaded_pairs && !processor.runPairGeneration())
            {
                result.message = "match-pair generation failed";
                return result;
            }
            if (options.texture_mesh_align)
            {
                // Keyframe selection by visible-face projection overlap happens
                // BEFORE pair generation is consumed: pairs are filtered down to
                // keyframe-keyframe and non-keyframe -> reference-group pairs.
                auto& sf_frames = processor.getFrameDatas();
                std::vector<SLAM_LYJ_Tex::FrameDataTex*> sf_frame_ptrs;
                sf_frame_ptrs.reserve(sf_frames.size());
                for (auto& f : sf_frames) sf_frame_ptrs.push_back(&f);
                std::unique_ptr<COMMON_LYJ::Projector> projector;
                if (!sf_frame_ptrs.empty() && sf_frame_ptrs[0] != nullptr && sf_frame_ptrs[0]->cam != nullptr)
                    projector = std::make_unique<COMMON_LYJ::Projector>(&mesh, sf_frame_ptrs[0]->cam.get(), 1);
                if (projector && projector->valid())
                {
                    FASTSFM_LYJ::TextureMeshKeyframes::KeyframeSelectorOptions ko;
                    ko.overlap_threshold = FASTSFM_LYJ::TextureMeshKeyframes::configuredOverlap(
                        options.texture_mesh_keyframe_overlap);
                    ko.max_refs = options.texture_mesh_keyframe_max_refs;
                    FASTSFM_LYJ::TextureMeshKeyframes::KeyframeSelector selector(ko);
                    selector.selectFrames(sf_frame_ptrs, *projector);
                    std::vector<std::vector<bool>> filtered = processor.getPairs();
                    FASTSFM_LYJ::TextureMeshKeyframes::filterPairsForKeyframes(sf_frame_ptrs, filtered);
                    processor.setPairs(filtered);
                }
            }
            int count = 0;
            const auto &matrix = processor.getPairs();
            for (size_t i = 0; i < matrix.size(); ++i)
            {
                for (size_t j = i + 1; j < matrix[i].size(); ++j)
                {
                    if (matrix[i][j])
                        ++count;
                }
            }
            result.metrics.add("frames", static_cast<long long>(matrix.size()));
            result.metrics.add("pairs", static_cast<long long>(count));
            if (!matrix.empty())
                result.metrics.add("pairs_per_frame",
                                   static_cast<double>(count) / static_cast<double>(matrix.size()),
                                   2);
            result.outputs.push_back(artifact(options.artifacts.pairs));
            result.ok = true;
            result.message = "match-pair generation finished";
            return result;
        }

        // --- stage 3 -----------------------------------------------------
        StageResult stageFeatureMatching()
        {
            StageResult result;
            std::string error;
            if (!ensureImages(&error))
            {
                result.message = error;
                return result;
            }
            if (!processor.hasFeatures())
            {
                const bool loaded_features = reuseStageCacheEnabled() && loadCachedFeatures();
                if (!loaded_features && !processor.runFeatureExtraction())
                {
                    result.message = "feature extraction failed before matching";
                    return result;
                }
            }
            if (!processor.hasPairs() && reuseStageCacheEnabled())
                loadCachedPairs();
            if (!processor.hasPairs())
            {
                std::vector<std::vector<bool>> matrix;
                if (readPairsTextFile(artifact(options.artifacts.pairs),
                                      static_cast<int>(processor.getFrameDatas().size()),
                                      matrix))
                {
                    processor.setPairs(matrix);
                    log("[match] loaded pair matrix from " + artifact(options.artifacts.pairs));
                }
                else if (!processor.runPairGeneration())
                {
                    result.message = "match-pair generation failed before matching";
                    return result;
                }
            }
            const bool loaded_matches = reuseStageCacheEnabled() && loadCachedMatches();
            if (!loaded_matches && !processor.runMatchingAndDump())
            {
                result.message = "feature matching failed";
                return result;
            }

            long long raw_matches = 0;
            long long inlier_matches = 0;
            int rel_pose_edges = 0;
            for (const auto &match : processor.getMatchDatas())
            {
                raw_matches += static_cast<long long>(match.orbMatches.size());
                inlier_matches += static_cast<long long>(std::max(0, match.orbMatchInlierCount));
                if (match.orbMatches.size() >= 80 && match.orbInitialCandidate.valid)
                    ++rel_pose_edges;
            }
            result.metrics.add("frames", static_cast<long long>(processor.getFrameDatas().size()));
            result.metrics.add("matched_pairs", static_cast<long long>(processor.getMatchDatas().size()));
            result.metrics.add("raw_matches", raw_matches);
            result.metrics.add("inlier_matches", inlier_matches);
            result.metrics.add("relative_pose_edges", static_cast<long long>(rel_pose_edges));
            result.outputs.push_back(artifact(options.artifacts.features));
            result.outputs.push_back(artifact(options.artifacts.raw_matches));
            result.outputs.push_back(artifact(options.artifacts.pairs));
            result.outputs.push_back(artifact(options.artifacts.rel_poses));
            result.outputs.push_back(artifact(options.artifacts.epipolar));

            // Fresh matches invalidate every downstream global estimate.
            rel_pose_loaded = false;
            rotation_done = false;
            translation_done = false;
            pose_frames.clear();
            fixed_roots.clear();
            clearTriangulationState();

            result.ok = true;
            result.message = "feature matching finished";
            return result;
        }

        // --- stage 4 -----------------------------------------------------
        // --- stage 4 (texture-mesh alignment mode) --------------------------
        // Same flow as texture_mesh_joint.cpp: initial poses (priors) + mesh +
        // raw matches -> OptimizerTex::optimizeTextureMeshJoint, then stop
        // (no relative pose estimation, triangulation or BA).
        StageResult stageTextureMeshAlignment()
        {
            StageResult result;
            std::string error;
            if (!ensureImages(&error))
            {
                result.message = error;
                return result;
            }
            if (!mesh_loaded)
            {
                result.message = "texture-mesh alignment requires a mesh input (dataset 1.stl / 1.obj)";
                return result;
            }
            if (prior_tcws.empty())
            {
                result.message = "texture-mesh alignment requires initial poses (Tcws / rt_*.txt)";
                return result;
            }
            std::vector<SLAM_LYJ_Tex::FrameDataTex> &frames = processor.getFrameDatas();
            std::vector<SLAM_LYJ_Tex::MatchDataTex> &matches = processor.getMatchDatas();
            if (frames.empty() || matches.empty())
            {
                result.message = "texture-mesh alignment requires feature matches (run feature matching first)";
                return result;
            }
            if (frames.size() != prior_tcws.size())
            {
                result.message = "pose / frame count mismatch: frames=" + std::to_string(frames.size()) +
                                 " poses=" + std::to_string(prior_tcws.size());
                return result;
            }
            for (size_t i = 0; i < frames.size(); ++i)
            {
                frames[i].Tcw = prior_tcws[i];
                frames[i].registered = true;
            }
            // Keep the inlier masks produced by the (relaxed) geometric match
            // verification: only those matches go to the joint optimisation.
            const MeshKeypointDepth texture_depth_caster(mesh);
            std::vector<SLAM_LYJ_Tex::FrameDataTex *> frame_ptrs(frames.size(), nullptr);
            for (size_t i = 0; i < frames.size(); ++i)
                frame_ptrs[i] = &frames[i];
            std::vector<SLAM_LYJ_Tex::MatchDataTex *> match_ptrs(matches.size(), nullptr);
            for (size_t i = 0; i < matches.size(); ++i)
                match_ptrs[i] = &matches[i];

            SLAM_LYJ_Tex::OptimizerTex::TextureMeshJointOptions texture_options;
            texture_options.max_iter = 10;
            texture_options.reprojection_weight = 1.0;
            texture_options.plane_weight = 1.0;
            texture_options.robust_scale = 1.0;
            texture_options.bidirectional_matches = false;
            texture_options.update_depth_from_mesh_each_iteration = true;
            texture_options.remap_depth_from_mesh = [&texture_depth_caster, &frames]() {
                for (auto &frame : frames)
                    texture_depth_caster.fill(frame);
            };
            // Keyframe flags / reference groups were set by the KeyframeSelector
            // in stage 2 (before pair generation).
            FASTSFM_LYJ::TextureMeshKeyframes::Selection keyframe_selection =
                FASTSFM_LYJ::TextureMeshKeyframes::buildSelectionFromKeyframes(frame_ptrs, match_ptrs);
            if (keyframe_selection.key_frames.empty())
            {
                // Fallback when stage 2 did not run the selector (all keyframes).
                for (SLAM_LYJ_Tex::FrameDataTex* f : frame_ptrs)
                    if (f != nullptr) f->isKeyframe = true;
                keyframe_selection = FASTSFM_LYJ::TextureMeshKeyframes::buildSelectionFromKeyframes(
                    frame_ptrs, match_ptrs);
            }
            std::unique_ptr<COMMON_LYJ::Projector> keyframe_projector;
            if (!keyframe_selection.key_frames.empty() && keyframe_selection.key_frames[0]->cam != nullptr)
                keyframe_projector = std::make_unique<COMMON_LYJ::Projector>(
                    &mesh, keyframe_selection.key_frames[0]->cam.get(), 1);
            if (keyframe_projector && !keyframe_projector->valid())
                keyframe_projector.reset();
            SLAM_LYJ_Tex::OptimizerTex::TextureMeshJointResult texture_result;
            log("[texture-mesh-align] frames=" + std::to_string(frame_ptrs.size()) +
                " matches=" + std::to_string(match_ptrs.size()) +
                " keyframes=" + std::to_string(keyframe_selection.key_frames.size()) +
                " keymatches=" + std::to_string(keyframe_selection.key_matches.size()) +
                " mesh=" + mesh_path);
            if (!SLAM_LYJ_Tex::OptimizerTex::optimizeTextureMeshJoint(
                    &mesh, keyframe_selection.key_frames, keyframe_selection.key_matches,
                    texture_options, &texture_result))
            {
                result.message = "texture-mesh joint optimisation failed";
                return result;
            }
            log("[texture-mesh-align] iterations=" + std::to_string(texture_result.iterations) +
                " observations=" + std::to_string(texture_result.observation_count) +
                " final_error=" + formatValue(texture_result.final_error, 4));
            if (keyframe_selection.filtered)
            {
                // Re-generate the keyframe keypoint depth / face ids with the
                // GPU projector (same path as the optimiser iterations), then
                // the world-space face normals from the new face ids.
                if (keyframe_projector)
                {
                    const std::vector<std::vector<uint32_t>> no_face_subset;
                    SLAM_LYJ_Tex::ExtractorTex::generate3DInfoSparse(
                        keyframe_projector.get(), keyframe_selection.key_frames, 1, no_face_subset);
                }
                FASTSFM_LYJ::TextureMeshKeyframes::refreshKeyframeNormals(frame_ptrs, mesh);
                const FASTSFM_LYJ::TextureMeshKeyframes::PnpStats pnp =
                    FASTSFM_LYJ::TextureMeshKeyframes::refineNonKeyframesByPnp(
                        frame_ptrs, match_ptrs, 0);
                log("[texture-mesh-keyframes] keyframes=" +
                    std::to_string(keyframe_selection.key_frames.size()) + "/" +
                    std::to_string(frame_ptrs.size()) + " pnp_groups=" + std::to_string(pnp.groups) +
                    " pnp_solved=" + std::to_string(pnp.solved) +
                    " pnp_failed=" + std::to_string(pnp.failed) +
                    " pnp_correspondences=" + std::to_string(pnp.correspondences) +
                    " pnp_mean_reproj_px=" + formatValue(pnp.mean_reprojection_error, 4));
            }

            std::error_code ec;
            fs::create_directories(outputDir(), ec);
            const std::string global_path = artifact("globalPoses_texture_mesh_joint.txt");
            SLAM_LYJ_Tex::TexDataIo::writeGlobalPoses(global_path, frames, "[texture-mesh-align]");
            const fs::path rt_dir = fs::path(outputDir()) / "textureMeshJointOptimization_rt";
            fs::create_directories(rt_dir, ec);
            for (size_t i = 0; i < frames.size(); ++i)
            {
                std::ofstream out(rt_dir / ("rt_" + std::to_string(i) + ".txt"));
                const COMMON_LYJ::Pose3D &pose = frames[i].Tcw;
                const Eigen::Matrix3d Rcw = pose.getR();
                const Eigen::Vector3d tcw = pose.gett();
                out << std::setprecision(17);
                out << Rcw(0, 0) << " " << Rcw(0, 1) << " " << Rcw(0, 2) << " " << tcw(0) << "\n";
                out << Rcw(1, 0) << " " << Rcw(1, 1) << " " << Rcw(1, 2) << " " << tcw(1) << "\n";
                out << Rcw(2, 0) << " " << Rcw(2, 1) << " " << Rcw(2, 2) << " " << tcw(2) << "\n";
                out << "0 0 0 1\n";
            }
            std::vector<PoseRecord> records(frames.size());
            for (size_t i = 0; i < frames.size(); ++i)
            {
                records[i].id = static_cast<int>(i);
                records[i].R = frames[i].Tcw.getR();
                records[i].t = frames[i].Tcw.gett();
            }
            writePoseBin(artifact("poses_texture_mesh.bin"), records);
            pose_frames = frames;
            result.outputs.push_back(global_path);
            result.outputs.push_back((rt_dir.string()));
            result.metrics.add("frames", static_cast<long long>(frames.size()));
            result.metrics.add("matches", static_cast<long long>(matches.size()));
            result.metrics.add("iterations", static_cast<long long>(texture_result.iterations));
            result.metrics.add("observations", static_cast<long long>(texture_result.observation_count));
            result.metrics.add("final_error", texture_result.final_error);
            result.ok = true;
            result.message = "texture-mesh joint optimisation finished";
            return result;
        }

        StageResult stageGlobalPoseInit()
        {
            StageResult result;
            std::string error;
            if (options.texture_mesh_align)
                return stageTextureMeshAlignment();
            if (!ensureRelativePoses(&error))
            {
                result.message = error;
                return result;
            }
            auto init_ptrs = SLAM_LYJ_Tex::TexDataIo::makeFramePtrs(pose_frames);
            SLAM_LYJ_Tex::OptimizerTex::RelativeRotationResult initial;
            if (!SLAM_LYJ_Tex::OptimizerTex::initializeRelativeRotations(
                    init_ptrs, optimizer_edges, options.fastmap, initial))
            {
                result.message = "failed to initialise the global pose graph";
                return result;
            }
            fixed_roots = initial.fixed_roots;
            rotation_done = false;
            translation_done = false;
            clearTriangulationState();

            // Give the initial global poses a usable trajectory immediately:
            // a short translation pass turns the relative directions and prior
            // distances into camera centers instead of leaving all cameras at
            // the origin. Stage 6 restores the full configured optimisation.
            {
                SLAM_LYJ_Tex::OptimizerTex::RelativeTranslationOptions init_options;
                init_options.fastmap = options.fastmap;
                init_options.max_iter = 3;
                init_options.translation_prior_weight = 0.0;
                init_options.direction_weight_scale = 1.0;
                SLAM_LYJ_Tex::OptimizerTex::RelativeTranslationResult init_result;
                SLAM_LYJ_Tex::OptimizerTex::optimizeRelativeTranslations(
                    init_ptrs, optimizer_edges, fixed_roots, init_options, &init_result);
            }
            applyRigConstraint(pose_frames);

            std::error_code ec;
            fs::create_directories(outputDir(), ec);
            const std::string output_path = artifact(options.artifacts.init_pose);
            if (!writePoseRecordsFile(output_path, pose_frames))
            {
                result.message = "failed to write " + output_path;
                return result;
            }
            result.metrics.add("frames", static_cast<long long>(rel_frame_count));
            result.metrics.add("relative_edges", static_cast<long long>(optimizer_edges.size()));
            result.metrics.add("registered", static_cast<long long>(initial.registered_count));
            result.metrics.add("components", static_cast<long long>(fixed_roots.size()));
            result.outputs.push_back(output_path);
            result.ok = true;
            result.message = "global pose initialisation finished";
            return result;
        }

        // --- stage 5 -----------------------------------------------------
        StageResult stageRotationOptimization()
        {
            StageResult result;
            std::string error;
            if (options.texture_mesh_align)
            {
                result.ok = true;
                result.message = "skipped: texture-mesh alignment flow";
                return result;
            }
            if (!ensureRelativePoses(&error))
            {
                result.message = error;
                return result;
            }
            if (pose_frames.size() != static_cast<size_t>(rel_frame_count))
                pose_frames.assign(static_cast<size_t>(rel_frame_count), SLAM_LYJ_Tex::FrameDataTex{});
            std::vector<SLAM_LYJ_Tex::FrameDataTex *> frame_ptrs(static_cast<size_t>(rel_frame_count), nullptr);
            for (int i = 0; i < rel_frame_count; ++i)
            {
                pose_frames[static_cast<size_t>(i)].id = static_cast<unsigned int>(i);
                frame_ptrs[static_cast<size_t>(i)] = &pose_frames[static_cast<size_t>(i)];
            }

            SLAM_LYJ_Tex::OptimizerTex::RelativeRotationOptions rotation_options;
            rotation_options.fastmap = options.fastmap;
            rotation_options.max_iter = std::max(1, options.rotation_iterations);
            SLAM_LYJ_Tex::OptimizerTex::RelativeRotationResult rotation_result;
            if (!SLAM_LYJ_Tex::OptimizerTex::optimizeRelativeRotations(
                    frame_ptrs, optimizer_edges, rotation_options, &rotation_result))
            {
                result.message = "relative rotation optimisation failed";
                return result;
            }
            fixed_roots = rotation_result.fixed_roots;
            rotation_done = true;
            translation_done = false;
            clearTriangulationState();

            std::error_code ec;
            fs::create_directories(outputDir(), ec);
            const std::string output_path = artifact(options.artifacts.rotation_pose);
            if (!writePoseRecordsFile(output_path, pose_frames))
            {
                result.message = "failed to write " + output_path;
                return result;
            }
            result.metrics.add("frames", static_cast<long long>(rel_frame_count));
            result.metrics.add("registered", static_cast<long long>(rotation_result.registered_count));
            result.metrics.add("components", static_cast<long long>(rotation_result.fixed_roots.size()));
            result.metrics.add("iterations", static_cast<long long>(rotation_options.max_iter));
            result.outputs.push_back(output_path);
            result.ok = true;
            result.message = "global rotation optimisation finished";
            return result;
        }

        // --- stage 6 -----------------------------------------------------
        StageResult stageTranslationOptimization()
        {
            StageResult result;
            std::string error;
            if (options.texture_mesh_align)
            {
                result.ok = true;
                result.message = "skipped: texture-mesh alignment flow";
                return result;
            }
            if (!ensureRelativePoses(&error))
            {
                result.message = error;
                return result;
            }
            if (!rotation_done)
            {
                std::vector<PoseRecord> records;
                const std::string rotation_path = artifact(options.artifacts.rotation_pose);
                if (!readPoseFile(rotation_path, records, &error) ||
                    static_cast<int>(records.size()) != rel_frame_count)
                {
                    result.message = "global rotations are required before translation: " +
                                     rotation_path;
                    return result;
                }
                loadPoseRecordsIntoFrames(records);
                fixed_roots = computeFixedRoots();
            }
            if (pose_frames.size() != static_cast<size_t>(rel_frame_count))
            {
                result.message = "global pose state does not match the relative pose graph";
                return result;
            }

            using namespace SLAM_LYJ_Tex;
            // Keep input rotations and original relative edges intact for repeated stage runs.
            std::vector<FrameDataTex> observed_frames;
            std::vector<MatchDataTex> observations;
            std::vector<RelativePoseEdge> refined_edges;
            if (options.fastmap)
            {
                const auto path = artifact(options.artifacts.epipolar);
                if (fs::exists(path) && (!TexDataIo::readEpipolarFile(
                        path, observed_frames, observations, options.camera_type, nullptr, "[fastmap]") ||
                    observed_frames.size() != pose_frames.size()))
                {
                    result.message = "epipolar data does not match the rotation graph: " + path;
                    return result;
                }
                if (observed_frames.empty())
                    observed_frames = pose_frames;
                for (size_t i = 0; i < pose_frames.size(); ++i)
                {
                    observed_frames[i].setTcw(pose_frames[i].getTcw());
                    observed_frames[i].registered = pose_frames[i].registered;
                }
            }
            auto &working_frames = options.fastmap ? observed_frames : pose_frames;
            auto frame_ptrs = TexDataIo::makeFramePtrs(working_frames);
            auto match_ptrs = TexDataIo::makeMatchPtrs(observations);
            if (!observations.empty())
            {
                const auto added = completeTrackMatches(working_frames, observations);
                refined_edges = optimizer_edges;
                const int refined = OptimizerTex::refineRelativeDirections(frame_ptrs, match_ptrs, refined_edges);
                result.metrics.add("added_matches", static_cast<long long>(added));
                result.metrics.add("refined_directions", static_cast<long long>(refined));
                log("[fastmap] added_matches=" + std::to_string(added) +
                    " refined_directions=" + std::to_string(refined));
            }
            const auto &edges = refined_edges.empty() ? optimizer_edges : refined_edges;
            SLAM_LYJ_Tex::OptimizerTex::RelativeTranslationOptions translation_options;
            translation_options.fastmap = options.fastmap;
            translation_options.max_iter = std::max(1, options.translation_iterations);
            translation_options.translation_prior_weight = options.translation_prior_weight;
            translation_options.direction_weight_scale = options.direction_weight_scale;
            SLAM_LYJ_Tex::OptimizerTex::RelativeTranslationResult translation_result;
            if (!SLAM_LYJ_Tex::OptimizerTex::optimizeRelativeTranslations(
                    frame_ptrs, edges, fixed_roots, translation_options, &translation_result))
            {
                result.message = "relative translation optimisation failed";
                return result;
            }
            if (options.fastmap && options.epipolar_after_translation && !match_ptrs.empty())
            {
                const auto seed = std::find_if(edges.begin(), edges.end(), [&](const auto &edge) {
                    return edge.view_a >= 0 && edge.view_a < rel_frame_count &&
                           edge.view_b >= 0 && edge.view_b < rel_frame_count &&
                           frame_ptrs[edge.view_a]->registered && frame_ptrs[edge.view_b]->registered;
                });
                OptimizerTex::EpipolarPoseOptions refinement;
                refinement.fastmap = true;
                refinement.max_iter = 10;
                OptimizerTex::EpipolarPoseResult stats;
                if (seed != edges.end() && OptimizerTex::optimizeEpipolarPoses(
                        frame_ptrs, match_ptrs, seed->view_a, seed->view_b, refinement, &stats))
                    result.metrics.add("epipolar_inliers", static_cast<long long>(stats.constraint_count));
                else
                    log("[fastmap] epipolar refinement failed, using global translation solution");
            }
            if (options.fastmap)
                applyRigConstraint(working_frames);
            translation_done = true;
            clearTriangulationState();

            std::error_code ec;
            fs::create_directories(outputDir(), ec);
            const std::string output_path = artifact(options.artifacts.translation_pose);
            if (!writePoseRecordsFile(output_path, working_frames))
            {
                result.message = "failed to write " + output_path;
                return result;
            }
            double trajectory_length = 0.0;
            Eigen::Vector3d previous_center = Eigen::Vector3d::Zero();
            bool has_previous = false;
            for (const auto &frame : working_frames)
            {
                if (!frame.registered)
                    continue;
                const Eigen::Vector3d center = COMMON_LYJ::Pose3D::center3D(frame.Tcw);
                if (has_previous)
                    trajectory_length += (center - previous_center).norm();
                previous_center = center;
                has_previous = true;
            }

            result.metrics.add("frames", static_cast<long long>(rel_frame_count));
            result.metrics.add("translation_factors", static_cast<long long>(translation_result.optimized_edges));
            result.metrics.add("prior_factors", static_cast<long long>(translation_result.prior_edges));
            result.metrics.add("components", static_cast<long long>(fixed_roots.size()));
            result.metrics.add("trajectory_length", trajectory_length, 3);
            result.outputs.push_back(output_path);
            result.ok = true;
            result.message = "global translation optimisation finished";
            return result;
        }

        // --- stage 7 -----------------------------------------------------
        void clearReconstructionState()
        {
            rel_pose_loaded = false;
            rel_frame_count = 0;
            rel_edges.clear();
            optimizer_edges.clear();
            pose_frames.clear();
            fixed_roots.clear();
            rotation_done = false;
            translation_done = false;
            clearTriangulationState();
            ba_pose_count = 0;
            ba_point_count = 0;
            ba_observation_count = 0;
            ba_final_error = 0.0;
        }

        void clearTriangulationState()
        {
            triangulated = false;
            tex_frames.clear();
            tex_matches.clear();
            local_frames.clear();
            landmarks.clear();
        }

        bool loadTriangulationFrames(std::string *error)
        {
            const std::string epipolar_path = artifact(options.artifacts.epipolar);
            const std::string pose_path = artifact(options.artifacts.ba_input_pose);
            if (!readTriangulationInputs(epipolar_path, pose_path, options.camera_type,
                                         tex_frames, tex_matches, error))
                return false;
            local_frames.clear();
            local_frames.resize(tex_frames.size());
            for (int i = 0; i < static_cast<int>(tex_frames.size()); ++i)
            {
                const auto &src = tex_frames[static_cast<size_t>(i)];
                LocalFrame &frame = local_frames[static_cast<size_t>(i)];
                frame.id = static_cast<int>(src.id);
                frame.cam = src.cam;
                frame.Tcw = src.Tcw;
                frame.registered = src.registered;
                frame.keypoints.resize(src.orbKeypoints.size());
                for (int k = 0; k < static_cast<int>(src.orbKeypoints.size()); ++k)
                {
                    const cv::Point2f &pt = src.orbKeypoints[static_cast<size_t>(k)].pt;
                    frame.keypoints[static_cast<size_t>(k)] = Eigen::Vector2d(pt.x, pt.y);
                }
            }
            return true;
        }

        bool writeLandmarkDumpFile(const std::string &path)
        {
            std::ofstream out(path);
            if (!out)
                return false;
            out << std::setprecision(17);
            out << "LandmarkSize " << landmarks.size() << "\n";
            for (const LocalLandmark &landmark : landmarks)
            {
                out << "id " << landmark.id
                    << " xyz " << landmark.position(0)
                    << " " << landmark.position(1)
                    << " " << landmark.position(2)
                    << " obs " << landmark.observations.size() << "\n";
                for (const auto &observation : landmark.observations)
                    out << observation.first << " " << observation.second << " ";
                out << "\n";
            }
            return true;
        }

        bool generateLandmarksFromCorrespondences(std::string *error)
        {
            if (local_frames.empty())
            {
                if (error != nullptr)
                    *error = "no frames available for triangulation";
                return false;
            }
            COMMON_LYJ::CorrespondGraph correspond_graph;
            correspond_graph.generate(tex_frames, tex_matches);

            COMMON_LYJ::TrianglerPoint3DOption option;
            option.inlineErrTh = 10.0;
            option.ransacMinInlineNum = 2;
            option.minRatio = 0.2;
            COMMON_LYJ::TrianglerPoint3D triangler;

            constexpr int kMinOtherObservationCount = 1;
            landmarks.clear();
            int reserve_count = 0;
            for (int frame_id = 0; frame_id < static_cast<int>(local_frames.size()); ++frame_id)
                for (int keypoint_id = 0;
                     keypoint_id < static_cast<int>(local_frames[static_cast<size_t>(frame_id)].keypoints.size());
                     ++keypoint_id)
                {
                    int neighbor_count = 0;
                    correspond_graph.getCorrespondPoint(
                        static_cast<unsigned int>(frame_id),
                        static_cast<unsigned int>(keypoint_id),
                        neighbor_count);
                    if (neighbor_count >= kMinOtherObservationCount)
                        ++reserve_count;
                }
            landmarks.reserve(static_cast<size_t>(reserve_count));

            std::vector<Eigen::Vector2d> uvs;
            std::vector<COMMON_LYJ::Pose3D> poses;
            std::vector<const COMMON_LYJ::CameraModule *> cams;
            for (int frame_id = 0; frame_id < static_cast<int>(local_frames.size()); ++frame_id)
            {
                const LocalFrame &frame = local_frames[static_cast<size_t>(frame_id)];
                for (int keypoint_id = 0;
                     keypoint_id < static_cast<int>(frame.keypoints.size());
                     ++keypoint_id)
                {
                    int neighbor_count = 0;
                    const COMMON_LYJ::CorrespondPoint *neighbors =
                        correspond_graph.getCorrespondPoint(
                            static_cast<unsigned int>(frame_id),
                            static_cast<unsigned int>(keypoint_id),
                            neighbor_count);
                    if (neighbor_count < kMinOtherObservationCount)
                        continue;

                    LocalLandmark landmark;
                    landmark.id = static_cast<int>(landmarks.size());
                    landmark.observations.resize(static_cast<size_t>(neighbor_count) + 1);
                    landmark.observations[0] = std::make_pair(frame_id, keypoint_id);
                    uvs.clear();
                    poses.clear();
                    cams.clear();
                    uvs.push_back(frame.keypoints[static_cast<size_t>(keypoint_id)]);
                    poses.push_back(frame.Tcw);
                    cams.push_back(frame.cam.get());

                    bool valid = frame.cam != nullptr;
                    for (int i = 0; i < neighbor_count && valid; ++i)
                    {
                        const int other_frame_id = static_cast<int>(neighbors[i].imageId_);
                        const int other_keypoint_id = static_cast<int>(neighbors[i].pointId_);
                        if (other_frame_id < 0 ||
                            other_frame_id >= static_cast<int>(local_frames.size()) ||
                            !local_frames[static_cast<size_t>(other_frame_id)].cam)
                        {
                            valid = false;
                            break;
                        }
                        landmark.observations[static_cast<size_t>(i + 1)] =
                            std::make_pair(other_frame_id, other_keypoint_id);
                        const LocalFrame &other_frame = local_frames[static_cast<size_t>(other_frame_id)];
                        uvs.push_back(other_frame.keypoints[static_cast<size_t>(other_keypoint_id)]);
                        poses.push_back(other_frame.Tcw);
                        cams.push_back(other_frame.cam.get());
                    }
                    if (!valid)
                        continue;

                    Eigen::Vector3d point;
                    if (!triangler.runRANSAC(uvs, poses, cams, point, option))
                        continue;
                    landmark.position = point;
                    landmarks.push_back(std::move(landmark));
                }
            }
            if (landmarks.empty())
            {
                if (error != nullptr)
                    *error = "triangulation produced no valid map point";
                return false;
            }
            return true;
        }

        bool readLandmarkDumpFile(const std::string &path)
        {
            std::ifstream in(path);
            if (!in)
                return false;
            std::string tag;
            int landmark_count = 0;
            if (!(in >> tag >> landmark_count) || tag != "LandmarkSize" || landmark_count < 0)
                return false;
            landmarks.clear();
            landmarks.reserve(static_cast<size_t>(landmark_count));
            for (int i = 0; i < landmark_count; ++i)
            {
                std::string id_tag;
                std::string xyz_tag;
                std::string obs_tag;
                int obs_count = 0;
                LocalLandmark landmark;
                if (!(in >> id_tag >> landmark.id >> xyz_tag >>
                      landmark.position(0) >> landmark.position(1) >> landmark.position(2) >>
                      obs_tag >> obs_count) ||
                    id_tag != "id" || xyz_tag != "xyz" || obs_tag != "obs" || obs_count < 0)
                {
                    return false;
                }
                landmark.observations.reserve(static_cast<size_t>(obs_count));
                for (int j = 0; j < obs_count; ++j)
                {
                    int frame_id = -1;
                    int keypoint_id = -1;
                    if (!(in >> frame_id >> keypoint_id))
                        return false;
                    if (frame_id >= 0 && frame_id < static_cast<int>(local_frames.size()) &&
                        keypoint_id >= 0 &&
                        keypoint_id < static_cast<int>(local_frames[static_cast<size_t>(frame_id)].keypoints.size()))
                    {
                        landmark.observations.emplace_back(frame_id, keypoint_id);
                    }
                }
                landmarks.push_back(std::move(landmark));
            }
            return true;
        }

        bool writePointsFile(const std::string &path,
                             const std::vector<LocalLandmark *> &value)
        {
            std::ofstream out(path);
            if (!out)
                return false;
            out << std::setprecision(17);
            for (const LocalLandmark *landmark : value)
            {
                if (landmark != nullptr && landmark->position.allFinite())
                {
                    out << landmark->position(0) << " "
                        << landmark->position(1) << " "
                        << landmark->position(2) << "\n";
                }
            }
            return true;
        }

        StageResult stageTriangulation()
        {
            StageResult result;
            std::string error;
            if (options.texture_mesh_align)
            {
                result.ok = true;
                result.message = "skipped: texture-mesh alignment flow";
                return result;
            }
            clearTriangulationState();
            if (!loadTriangulationFrames(&error))
            {
                result.message = error;
                return result;
            }
            if (!generateLandmarksFromCorrespondences(&error))
            {
                result.message = error;
                return result;
            }
            triangulated = true;

            std::error_code ec;
            fs::create_directories(outputDir(), ec);
            std::vector<LocalLandmark *> landmark_ptrs;
            int total_observations = 0;
            for (LocalLandmark &landmark : landmarks)
            {
                landmark_ptrs.push_back(&landmark);
                total_observations += static_cast<int>(landmark.observations.size());
            }
            const std::string points_path = artifact(options.artifacts.points_before);
            const std::string dump_path = artifact(options.artifacts.landmark_dump);
            if (!writePointsFile(points_path, landmark_ptrs) || !writeLandmarkDumpFile(dump_path))
            {
                result.message = "failed to write triangulation artifacts";
                return result;
            }
            result.metrics.add("frames", static_cast<long long>(local_frames.size()));
            result.metrics.add("match_pairs", static_cast<long long>(tex_matches.size()));
            result.metrics.add("landmarks", static_cast<long long>(landmarks.size()));
            if (!landmarks.empty())
                result.metrics.add("observations_avg",
                                   static_cast<double>(total_observations) /
                                       static_cast<double>(landmarks.size()),
                                   2);
            result.outputs.push_back(points_path);
            result.outputs.push_back(dump_path);
            result.ok = true;
            result.message = "map-point triangulation finished";
            return result;
        }

        // --- stage 8 -----------------------------------------------------
        bool hasPositiveDepth(const COMMON_LYJ::CameraModule &camera,
                              const COMMON_LYJ::Pose3D &Tcw,
                              const Eigen::Vector3d &point) const
        {
            if (!point.allFinite())
                return false;
            const Eigen::Vector3d pc = Tcw * point;
            return pc.allFinite() &&
                   (camera.getType() == COMMON_LYJ::FISHEYE ? pc.norm() > 1e-6 : pc(2) > 1e-6);
        }

        double reprojectionSquaredError(const COMMON_LYJ::CameraModule &camera,
                                        const COMMON_LYJ::Pose3D &Tcw,
                                        const Eigen::Vector3d &point,
                                        const Eigen::Vector2d &observation) const
        {
            if (!hasPositiveDepth(camera, Tcw, point))
                return std::numeric_limits<double>::infinity();
            const Eigen::Vector3d pc = Tcw * point;
            Eigen::Vector2d projected;
            camera.world2Image(pc, projected);
            const double dx = projected(0) - observation(0);
            const double dy = projected(1) - observation(1);
            return dx * dx + dy * dy;
        }

        double triangulationParallaxCosine(const COMMON_LYJ::Pose3D &Tcw_a,
                                           const COMMON_LYJ::Pose3D &Tcw_b,
                                           const Eigen::Vector3d &point) const
        {
            const Eigen::Vector3d center_a = COMMON_LYJ::Pose3D::center3D(Tcw_a);
            const Eigen::Vector3d center_b = COMMON_LYJ::Pose3D::center3D(Tcw_b);
            const Eigen::Vector3d ray_a = point - center_a;
            const Eigen::Vector3d ray_b = point - center_b;
            const double denominator = ray_a.norm() * ray_b.norm();
            if (denominator < 1e-9)
                return 1.0;
            return ray_a.dot(ray_b) / denominator;
        }

        bool hasSufficientTriangulationAngle(const LocalLandmark &landmark,
                                             double min_angle_deg) const
        {
            if (!landmark.position.allFinite() || landmark.observations.size() < 2)
                return false;
            const double max_allowed_cos = std::cos(min_angle_deg * kPi / 180.0);
            double best_cos = 1.0;
            int valid_observations = 0;
            for (int i = 0; i < static_cast<int>(landmark.observations.size()); ++i)
            {
                const int view_i = landmark.observations[static_cast<size_t>(i)].first;
                if (view_i < 0 || view_i >= static_cast<int>(local_frames.size()) ||
                    !local_frames[static_cast<size_t>(view_i)].registered ||
                    !local_frames[static_cast<size_t>(view_i)].cam ||
                    !hasPositiveDepth(*local_frames[static_cast<size_t>(view_i)].cam,
                                      local_frames[static_cast<size_t>(view_i)].Tcw,
                                      landmark.position))
                {
                    continue;
                }
                ++valid_observations;
                for (int j = i + 1; j < static_cast<int>(landmark.observations.size()); ++j)
                {
                    const int view_j = landmark.observations[static_cast<size_t>(j)].first;
                    if (view_j < 0 || view_j >= static_cast<int>(local_frames.size()) ||
                        !local_frames[static_cast<size_t>(view_j)].registered ||
                        !local_frames[static_cast<size_t>(view_j)].cam ||
                        !hasPositiveDepth(*local_frames[static_cast<size_t>(view_j)].cam,
                                          local_frames[static_cast<size_t>(view_j)].Tcw,
                                          landmark.position))
                    {
                        continue;
                    }
                    best_cos = std::min(
                        best_cos,
                        triangulationParallaxCosine(local_frames[static_cast<size_t>(view_i)].Tcw,
                                                    local_frames[static_cast<size_t>(view_j)].Tcw,
                                                    landmark.position));
                }
            }
            return valid_observations >= 2 && best_cos <= max_allowed_cos;
        }

        int deleteLandmark(LocalLandmark &landmark) const
        {
            const int removed = static_cast<int>(landmark.observations.size());
            landmark.observations.clear();
            landmark.position =
                Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
            return removed;
        }

        int filterObservationsByReprojection(const std::vector<LocalLandmark *> &landmark_ptrs,
                                             double max_squared_error)
        {
            constexpr double kMinTriangulationAngleDeg = 1.5;
            int removed_count = 0;
            for (LocalLandmark *landmark : landmark_ptrs)
            {
                if (landmark == nullptr)
                    continue;
                if (!landmark->position.allFinite())
                {
                    removed_count += deleteLandmark(*landmark);
                    continue;
                }
                std::vector<std::pair<int, int>> kept;
                kept.reserve(landmark->observations.size());
                for (const auto &observation : landmark->observations)
                {
                    const int view_id = observation.first;
                    const int keypoint_id = observation.second;
                    bool keep = false;
                    if (view_id >= 0 && view_id < static_cast<int>(local_frames.size()) &&
                        local_frames[static_cast<size_t>(view_id)].registered &&
                        local_frames[static_cast<size_t>(view_id)].cam &&
                        keypoint_id >= 0 &&
                        keypoint_id < static_cast<int>(local_frames[static_cast<size_t>(view_id)].keypoints.size()))
                    {
                        const double error = reprojectionSquaredError(
                            *local_frames[static_cast<size_t>(view_id)].cam,
                            local_frames[static_cast<size_t>(view_id)].Tcw,
                            landmark->position,
                            local_frames[static_cast<size_t>(view_id)].keypoints[static_cast<size_t>(keypoint_id)]);
                        keep = std::isfinite(error) && error <= max_squared_error;
                    }
                    if (keep)
                        kept.push_back(observation);
                    else
                        ++removed_count;
                }
                landmark->observations.swap(kept);
                if (landmark->observations.size() < 2)
                    removed_count += deleteLandmark(*landmark);
                else if (!hasSufficientTriangulationAngle(*landmark, kMinTriangulationAngleDeg))
                    removed_count += deleteLandmark(*landmark);
            }
            return removed_count;
        }

        bool optimizeLandmarks()
        {
            constexpr int kMinObservationCount = 4;
            if (tex_frames.empty())
                return false;
            std::vector<SLAM_LYJ_Tex::FrameDataTex *> frame_ptrs;
            frame_ptrs.reserve(tex_frames.size());
            for (SLAM_LYJ_Tex::FrameDataTex &frame : tex_frames)
            {
                frame.keypoint_to_landmark.assign(frame.orbKeypoints.size(), -1);
                frame_ptrs.push_back(&frame);
            }

            std::vector<SLAM_LYJ_Tex::Landmark> tex_landmarks;
            std::vector<SLAM_LYJ_Tex::Landmark *> tex_landmark_ptrs;
            std::vector<int> tex_to_local;
            tex_landmarks.reserve(landmarks.size());
            tex_landmark_ptrs.reserve(landmarks.size());
            tex_to_local.reserve(landmarks.size());
            for (int index = 0; index < static_cast<int>(landmarks.size()); ++index)
            {
                LocalLandmark &src = landmarks[static_cast<size_t>(index)];
                if (!src.position.allFinite())
                    continue;
                SLAM_LYJ_Tex::Landmark dst;
                dst.id = static_cast<int64_t>(tex_landmarks.size());
                dst.position = cv::Point3d(src.position(0), src.position(1), src.position(2));
                for (const auto &observation : src.observations)
                {
                    const int frame_id = observation.first;
                    const int keypoint_id = observation.second;
                    if (frame_id < 0 || frame_id >= static_cast<int>(tex_frames.size()) ||
                        keypoint_id < 0 ||
                        keypoint_id >= static_cast<int>(tex_frames[static_cast<size_t>(frame_id)].orbKeypoints.size()))
                    {
                        continue;
                    }
                    dst.observations.emplace_back(frame_id, keypoint_id);
                    tex_frames[static_cast<size_t>(frame_id)]
                        .keypoint_to_landmark[static_cast<size_t>(keypoint_id)] =
                        static_cast<int>(dst.id);
                }
                if (static_cast<int>(dst.observations.size()) < kMinObservationCount)
                    continue;
                tex_to_local.push_back(index);
                tex_landmarks.push_back(std::move(dst));
            }
            log("[ba] active_landmarks=" + std::to_string(tex_landmarks.size()) +
                "/" + std::to_string(landmarks.size()));
            if (tex_landmarks.empty())
                return false;
            for (SLAM_LYJ_Tex::Landmark &landmark : tex_landmarks)
                tex_landmark_ptrs.push_back(&landmark);

            SLAM_LYJ_Tex::OptimizerTex::LandmarkOptimizeOptions optimize_options;
            optimize_options.max_iter = std::max(1, options.ba_iterations);
            optimize_options.min_observations_per_landmark = kMinObservationCount;
            optimize_options.robust_scale = 4.0;
            optimize_options.filter_observations = false;
            optimize_options.fixed_views.insert(0);
            SLAM_LYJ_Tex::OptimizerTex::LandmarkOptimizeResult optimize_result;
            if (!SLAM_LYJ_Tex::OptimizerTex::optimizeLandmarksKeyDrive(
                    frame_ptrs, tex_landmark_ptrs, optimize_options, &optimize_result))
            {
                return false;
            }
            for (int i = 0; i < static_cast<int>(tex_landmarks.size()); ++i)
            {
                const int local_index = tex_to_local[static_cast<size_t>(i)];
                if (local_index < 0 || local_index >= static_cast<int>(landmarks.size()))
                    continue;
                const cv::Point3d &point = tex_landmarks[static_cast<size_t>(i)].position;
                landmarks[static_cast<size_t>(local_index)].position =
                    Eigen::Vector3d(point.x, point.y, point.z);
            }
            ba_pose_count = optimize_result.optimized_pose_count;
            ba_point_count = optimize_result.optimized_point_count;
            ba_observation_count = optimize_result.observation_count;
            ba_final_error = optimize_result.final_error;
            return true;
        }

        StageResult stageGlobalBundleAdjustment()
        {
            StageResult result;
            std::string error;
            if (options.texture_mesh_align)
            {
                result.ok = true;
                result.message = "skipped: texture-mesh alignment flow";
                return result;
            }
            if (!triangulated)
            {
                clearTriangulationState();
                if (!loadTriangulationFrames(&error))
                {
                    result.message = error;
                    return result;
                }
                const std::string dump_path = artifact(options.artifacts.landmark_dump);
                if (!readLandmarkDumpFile(dump_path))
                {
                    result.message = "failed to read landmark dump " + dump_path +
                                     " (run map-point triangulation first)";
                    return result;
                }
                triangulated = true;
            }
            if (landmarks.empty())
            {
                result.message = "no landmarks available for bundle adjustment";
                return result;
            }

            ba_pose_count = 0;
            ba_point_count = 0;
            ba_observation_count = 0;
            ba_final_error = 0.0;

            bool optimization_ok = true;
            if (!options.skip_ba_optimization)
            {
                optimization_ok = optimizeLandmarks();
                if (!optimization_ok)
                {
                    result.message = "global bundle adjustment failed";
                    return result;
                }
            }
            else
            {
                log("[ba] optimization skipped by request");
            }

            for (int i = 0; i < static_cast<int>(local_frames.size()) &&
                            i < static_cast<int>(tex_frames.size());
                 ++i)
            {
                local_frames[static_cast<size_t>(i)].Tcw = tex_frames[static_cast<size_t>(i)].Tcw;
            }
            if (options.fix_multi_camera_rig && rig_loaded)
            {
                for (const RigLink &link : rig_links)
                {
                    if (link.main_view < 0 || link.sub_view < 0 ||
                        link.main_view >= static_cast<int>(tex_frames.size()) ||
                        link.sub_view >= static_cast<int>(tex_frames.size()))
                        continue;
                    tex_frames[static_cast<size_t>(link.sub_view)].setTcw(
                        link.main_from_sub.inversed() *
                        tex_frames[static_cast<size_t>(link.main_view)].getTcw());
                    if (link.sub_view < static_cast<int>(local_frames.size()))
                        local_frames[static_cast<size_t>(link.sub_view)].Tcw =
                            tex_frames[static_cast<size_t>(link.sub_view)].Tcw;
                }
            }

            std::vector<LocalLandmark *> landmark_ptrs;
            landmark_ptrs.reserve(landmarks.size());
            for (LocalLandmark &landmark : landmarks)
            {
                if (landmark.observations.size() >= 4)
                    landmark_ptrs.push_back(&landmark);
            }
            const int removed = filterObservationsByReprojection(landmark_ptrs, 4.0);
            log("[ba] removed_observations=" + std::to_string(removed));
            landmark_ptrs.erase(std::remove_if(landmark_ptrs.begin(), landmark_ptrs.end(),
                [](const LocalLandmark* point) { return !point->position.allFinite(); }),
                landmark_ptrs.end());
            if (landmark_ptrs.empty())
            {
                result.message = "no landmarks survived the reprojection and triangulation angle checks";
                return result;
            }
            result.metrics.add("output_points", static_cast<long long>(landmark_ptrs.size()));

            std::error_code ec;
            fs::create_directories(outputDir(), ec);
            const std::string points_path = artifact(options.artifacts.points_after);
            const std::string pose_path = artifact(options.artifacts.ba_output_pose);
            if (!writePointsFile(points_path, landmark_ptrs))
            {
                result.message = "failed to write " + points_path;
                return result;
            }
            if (!SLAM_LYJ_Tex::TexDataIo::writeGlobalPoses(pose_path, tex_frames, "[pipeline]"))
            {
                result.message = "failed to write " + pose_path;
                return result;
            }

            result.metrics.add("poses", static_cast<long long>(
                                              options.skip_ba_optimization
                                                  ? static_cast<int>(tex_frames.size())
                                                  : ba_pose_count));
            result.metrics.add("points", static_cast<long long>(
                                             options.skip_ba_optimization
                                                 ? static_cast<int>(landmark_ptrs.size())
                                                 : ba_point_count));
            result.metrics.add("observations", static_cast<long long>(
                                                   options.skip_ba_optimization
                                                       ? 0
                                                       : ba_observation_count));
            result.metrics.add("removed_observations", static_cast<long long>(removed));
            if (!options.skip_ba_optimization)
                result.metrics.add("final_error", ba_final_error, 6);
            result.outputs.push_back(points_path);
            result.outputs.push_back(pose_path);
            result.ok = true;
            result.message = "global bundle adjustment finished";
            return result;
        }

        int ba_pose_count = 0;
        int ba_point_count = 0;
        int ba_observation_count = 0;
        double ba_final_error = 0.0;
    };

    // ---------------------------------------------------------------------
    // Pipeline
    // ---------------------------------------------------------------------

    Pipeline::Pipeline() : impl_(std::make_unique<Impl>())
    {
    }

    Pipeline::Pipeline(const PipelineOptions &options) : impl_(std::make_unique<Impl>())
    {
        impl_->options = options;
    }

    Pipeline::~Pipeline() = default;

    void Pipeline::setOptions(const PipelineOptions &options)
    {
        const PipelineOptions previous = impl_->options;
        impl_->options = options;

        const bool dataset_changed =
            previous.dataset_dir != options.dataset_dir ||
            SLAM_LYJ_Tex::isAliked(toTexFeature(previous.feature_type)) !=
                SLAM_LYJ_Tex::isAliked(toTexFeature(options.feature_type)) ||
            previous.max_images != options.max_images ||
            previous.camera_type != options.camera_type ||
            previous.use_mesh != options.use_mesh;
        const bool features_changed =
            previous.feature_type != options.feature_type ||
            previous.descriptor_type != options.descriptor_type ||
            previous.aliked_max_points != options.aliked_max_points ||
            previous.aliked_guided != options.aliked_guided ||
            previous.extract_point_features != options.extract_point_features ||
            previous.extract_edge_features != options.extract_edge_features ||
            previous.sequence_window != options.sequence_window ||
            previous.sequence_only != options.sequence_only ||
            previous.dbow_vocabulary_path != options.dbow_vocabulary_path ||
            previous.dbow_min_score != options.dbow_min_score;
        if (dataset_changed)
        {
            resetInMemoryState();
            return;
        }

        const bool inputs_changed =
            previous.output_dir != options.output_dir ||
            previous.artifacts.pairs != options.artifacts.pairs ||
            previous.artifacts.rotation_pose != options.artifacts.rotation_pose ||
            previous.artifacts.rel_poses != options.artifacts.rel_poses ||
            previous.artifacts.epipolar != options.artifacts.epipolar ||
            previous.artifacts.ba_input_pose != options.artifacts.ba_input_pose ||
            previous.fastmap != options.fastmap ||
            previous.epipolar_after_translation != options.epipolar_after_translation ||
            previous.fix_multi_camera_rig != options.fix_multi_camera_rig;
        if (features_changed || inputs_changed)
        {
            impl_->processor.resetPipelineState();
            impl_->processor_configured = false;
            impl_->clearReconstructionState();
        }
    }

    const PipelineOptions &Pipeline::options() const
    {
        return impl_->options;
    }

    void Pipeline::setLogCallback(PipelineLogCallback callback)
    {
        impl_->log_callback = std::move(callback);
    }

    void Pipeline::setProgressCallback(PipelineProgressCallback callback)
    {
        impl_->progress_callback = std::move(callback);
    }

    void Pipeline::log(const std::string &message) const
    {
        impl_->log(message);
    }

    bool Pipeline::loadPriors(std::string *error)
    {
        return impl_->ensurePriors(error);
    }

    bool Pipeline::loadImages(std::string *error)
    {
        return impl_->ensureImages(error);
    }

    bool Pipeline::priorsLoaded() const
    {
        return impl_->priors_loaded;
    }

    bool Pipeline::imagesLoaded() const
    {
        return impl_->images_loaded;
    }

    int Pipeline::frameCount() const
    {
        return static_cast<int>(impl_->prior_tcws.size());
    }

    const std::vector<COMMON_LYJ::Pose3D> &Pipeline::priorPoses() const
    {
        return impl_->prior_tcws;
    }

    const std::vector<cv::Mat> &Pipeline::halfResImages() const
    {
        return impl_->images;
    }

    const std::vector<std::shared_ptr<COMMON_LYJ::CameraModule>> &Pipeline::cameras() const
    {
        return impl_->cameras;
    }

    std::string Pipeline::artifactPath(const std::string &file_name) const
    {
        return impl_->artifact(file_name);
    }

    void Pipeline::resetInMemoryState()
    {
        impl_->priors_loaded = false;
        impl_->images_loaded = false;
        impl_->prior_tcws.clear();
        impl_->compressed_images.clear();
        impl_->cameras.clear();
        impl_->images.clear();
        impl_->mesh.reset();
        impl_->mesh_loaded = false;
        impl_->mesh_path.clear();
        impl_->processor_configured = false;
        impl_->processor.resetPipelineState();
        impl_->clearReconstructionState();
    }

    StageResult Pipeline::runStage(PipelineStage stage)
    {
        StageResult result;
        result.stage = stage;
        if (impl_ == nullptr)
        {
            result.message = "pipeline is not initialised";
            return result;
        }
        std::string create_error;
        if (!ensureDirectory(impl_->outputDir(), &create_error))
        {
            result.message = create_error;
            return result;
        }

        impl_->log("------------------------------------------------------------");
        impl_->log(std::string("== stage ") + std::to_string(stageIndex(stage) + 1) +
                   "/" + std::to_string(stageCount()) + ": " + stageName(stage) + " ==");
        impl_->progress(0, stageName(stage));

        COMMON_LYJ::Timer<> timer;
        try
        {
            switch (stage)
            {
            case PipelineStage::FeatureExtraction:
                result = impl_->stageFeatureExtraction();
                break;
            case PipelineStage::PairGeneration:
                result = impl_->stagePairGeneration();
                break;
            case PipelineStage::FeatureMatching:
                result = impl_->stageFeatureMatching();
                break;
            case PipelineStage::GlobalPoseInit:
                result = impl_->stageGlobalPoseInit();
                break;
            case PipelineStage::RotationOptimization:
                result = impl_->stageRotationOptimization();
                break;
            case PipelineStage::TranslationOptimization:
                result = impl_->stageTranslationOptimization();
                break;
            case PipelineStage::Triangulation:
                result = impl_->stageTriangulation();
                break;
            case PipelineStage::GlobalBundleAdjustment:
                result = impl_->stageGlobalBundleAdjustment();
                break;
            default:
                result.message = "unknown pipeline stage";
                break;
            }
        }
        catch (const std::exception &exception)
        {
            result.ok = false;
            result.message = std::string("exception: ") + exception.what();
        }
        catch (...)
        {
            result.ok = false;
            result.message = "unknown exception while running the stage";
        }

        result.stage = stage;
        result.elapsed_ms = timer.elapsed();
        if (!result.metrics.empty())
            impl_->log("[metrics] " + result.metrics.summary());
        if (result.ok)
        {
            impl_->log(std::string("[stage ok] ") + stageName(stage) + " in " +
                       formatValue(result.elapsed_ms, 1) + " ms");
        }
        else
        {
            impl_->log(std::string("[stage failed] ") + stageName(stage) + ": " + result.message);
        }
        impl_->progress(100, result.message);
        return result;
    }

    StageResult Pipeline::runStages(const std::vector<PipelineStage> &stages)
    {
        StageResult last;
        for (PipelineStage stage : stages)
        {
            last = runStage(stage);
            if (!last.ok)
                return last;
        }
        return last;
    }

    // ---------------------------------------------------------------------
    // Artifact readers
    // ---------------------------------------------------------------------

    void PairFileRecord::buildMatrix()
    {
        matrix.assign(static_cast<size_t>(std::max(0, frame_count)),
                      std::vector<unsigned char>(static_cast<size_t>(std::max(0, frame_count)), 0));
        for (const PairRecord &pair : pairs)
        {
            if (pair.id1 < 0 || pair.id2 < 0 ||
                pair.id1 >= frame_count || pair.id2 >= frame_count)
                continue;
            matrix[static_cast<size_t>(pair.id1)][static_cast<size_t>(pair.id2)] = 1;
            matrix[static_cast<size_t>(pair.id2)][static_cast<size_t>(pair.id1)] = 1;
        }
    }

    bool readPoseFile(const std::string &path,
                      std::vector<PoseRecord> &poses,
                      std::string *error)
    {
        poses.clear();
        std::vector<SLAM_LYJ_Tex::FrameDataTex> frames;
        if (!SLAM_LYJ_Tex::TexDataIo::readGlobalPoses(path, frames, "[read-pose]"))
        {
            if (error != nullptr)
                *error = "failed to read pose file " + path;
            return false;
        }
        poses.reserve(frames.size());
        for (int i = 0; i < static_cast<int>(frames.size()); ++i)
        {
            PoseRecord record;
            record.id = i;
            record.R = frames[static_cast<size_t>(i)].Tcw.getR();
            record.t = frames[static_cast<size_t>(i)].Tcw.gett();
            poses.push_back(record);
        }
        return true;
    }

    bool readFeatureFile(const std::string &path,
                         std::vector<FeatureFrameRecord> &frames,
                         std::string *error)
    {
        frames.clear();
        std::ifstream in(path);
        if (!in)
        {
            if (error != nullptr)
                *error = "failed to open feature file " + path;
            return false;
        }
        std::string tag;
        int version = 0;
        int frame_count = 0;
        if (!(in >> tag >> version) || tag != "FeatureTextVersion")
        {
            if (error != nullptr)
                *error = "invalid feature file header: " + path;
            return false;
        }
        if (!(in >> tag >> frame_count) || tag != "FrameSize" || frame_count < 0)
        {
            if (error != nullptr)
                *error = "invalid feature frame count: " + path;
            return false;
        }
        frames.resize(static_cast<size_t>(frame_count));
        for (int i = 0; i < frame_count; ++i)
        {
            std::string fid_tag;
            int fid = -1;
            if (!(in >> fid_tag >> fid) || fid_tag != "fid" || fid < 0 || fid >= frame_count)
            {
                if (error != nullptr)
                    *error = "invalid fid in feature file " + path;
                return false;
            }
            std::string camera_tag;
            if (!(in >> camera_tag) || camera_tag != "camera")
            {
                if (error != nullptr)
                    *error = "missing camera record in feature file " + path;
                return false;
            }
            std::string first_token;
            if (!(in >> first_token))
                return false;
            FeatureFrameRecord &frame = frames[static_cast<size_t>(fid)];
            frame.id = fid;
            if (first_token == "pinhole" || first_token == "fisheye")
            {
                frame.camera_model = first_token;
                int parameter_count = 0;
                if (!(in >> frame.width >> frame.height >> parameter_count) || parameter_count < 0)
                    return false;
                frame.camera_params.resize(static_cast<size_t>(parameter_count));
                for (double &value : frame.camera_params)
                {
                    if (!(in >> value))
                        return false;
                }
            }
            else
            {
                // Legacy feature dumps wrote "camera <width> <height> <fx> <fy> <cx> <cy>"
                // (FeatureTextVersion 2) or "camera <fx> <fy> <cx> <cy>".
                std::string rest;
                std::getline(in, rest);
                std::istringstream values(first_token + " " + rest);
                std::vector<double> numbers;
                double value = 0.0;
                while (values >> value)
                    numbers.push_back(value);
                if (numbers.size() == 6)
                {
                    frame.width = static_cast<int>(std::lround(numbers[0]));
                    frame.height = static_cast<int>(std::lround(numbers[1]));
                    frame.camera_params = {numbers[2], numbers[3], numbers[4], numbers[5]};
                    frame.camera_model = "pinhole";
                }
                else if (numbers.size() == 4)
                {
                    frame.camera_params = numbers;
                    frame.width = static_cast<int>(std::ceil(std::max(1.0, 2.0 * numbers[2])));
                    frame.height = static_cast<int>(std::ceil(std::max(1.0, 2.0 * numbers[3])));
                    frame.camera_model = "pinhole";
                }
                else
                {
                    if (error != nullptr)
                        *error = "unsupported legacy camera record in " + path;
                    return false;
                }
            }
            std::string keypoint_tag;
            int keypoint_count = 0;
            if (!(in >> keypoint_tag >> keypoint_count) ||
                keypoint_tag != "kpSize" || keypoint_count < 0)
            {
                if (error != nullptr)
                    *error = "invalid keypoint record in " + path;
                return false;
            }
            frame.keypoints.resize(static_cast<size_t>(keypoint_count));
            for (cv::Point2f &keypoint : frame.keypoints)
            {
                float x = 0.0f;
                float y = 0.0f;
                if (!(in >> x >> y))
                {
                    if (error != nullptr)
                        *error = "truncated keypoint list in " + path;
                    return false;
                }
                keypoint = cv::Point2f(x, y);
            }
        }
        return true;
    }

    bool readPairFile(const std::string &path,
                      PairFileRecord &pairs,
                      std::string *error)
    {
        pairs = PairFileRecord{};
        std::ifstream in(path);
        if (!in)
        {
            if (error != nullptr)
                *error = "failed to open pair file " + path;
            return false;
        }
        std::string tag;
        int version = 0;
        if (!(in >> tag >> version) || tag != "PairTextVersion")
        {
            if (error != nullptr)
                *error = "invalid pair file header: " + path;
            return false;
        }
        int pair_count = 0;
        if (!(in >> tag >> pairs.frame_count) || tag != "FrameSize" || pairs.frame_count < 0)
            return false;
        if (!(in >> tag >> pair_count) || tag != "PairSize" || pair_count < 0)
            return false;
        pairs.pairs.reserve(static_cast<size_t>(pair_count));
        for (int i = 0; i < pair_count; ++i)
        {
            std::string id1_tag;
            std::string id2_tag;
            PairRecord pair;
            if (!(in >> id1_tag >> pair.id1 >> id2_tag >> pair.id2) ||
                id1_tag != "id1" || id2_tag != "id2")
            {
                return false;
            }
            pairs.pairs.push_back(pair);
        }
        pairs.buildMatrix();
        return true;
    }

    bool readRawMatchFile(const std::string &path,
                          MatchFileRecord &matches,
                          std::string *error)
    {
        matches = MatchFileRecord{};
        std::ifstream in(path);
        if (!in)
        {
            if (error != nullptr)
                *error = "failed to open raw match file " + path;
            return false;
        }
        std::string tag;
        int version = 0;
        if (!(in >> tag >> version) || tag != "RawMatchTextVersion")
        {
            if (error != nullptr)
                *error = "invalid raw match file header: " + path;
            return false;
        }
        int pair_count = 0;
        if (!(in >> tag >> pair_count) || tag != "PairSize" || pair_count < 0)
            return false;
        matches.pairs.reserve(static_cast<size_t>(pair_count));
        int max_frame = 0;
        for (int i = 0; i < pair_count; ++i)
        {
            std::string id1_tag;
            std::string id2_tag;
            MatchPairRecord pair;
            if (!(in >> id1_tag >> pair.id1 >> id2_tag >> pair.id2) ||
                id1_tag != "id1" || id2_tag != "id2")
            {
                return false;
            }
            std::string match_tag;
            int match_count = 0;
            if (!(in >> match_tag >> match_count) || match_tag != "matchSize" || match_count < 0)
                return false;
            pair.matches.reserve(static_cast<size_t>(match_count));
            for (int j = 0; j < match_count; ++j)
            {
                int query = -1;
                int train = -1;
                if (!(in >> query >> train))
                    return false;
                pair.matches.emplace_back(query, train);
            }
            max_frame = std::max(max_frame, std::max(pair.id1, pair.id2));
            matches.pairs.push_back(std::move(pair));
        }
        matches.frame_count = max_frame + 1;
        return true;
    }

    bool readEpipolarFile(const std::string &path,
                          EpipolarFileRecord &record,
                          std::string *error)
    {
        record = EpipolarFileRecord{};
        std::vector<SLAM_LYJ_Tex::FrameDataTex> frames;
        std::vector<SLAM_LYJ_Tex::MatchDataTex> matches;
        if (!SLAM_LYJ_Tex::TexDataIo::readEpipolarFile(
                path, frames, matches, COMMON_LYJ::DEFAULT, nullptr, "[read-epipolar]"))
        {
            if (error != nullptr)
                *error = "failed to read epipolar file " + path;
            return false;
        }
        record.frame_count = static_cast<int>(frames.size());
        record.frames.resize(frames.size());
        for (int i = 0; i < static_cast<int>(frames.size()); ++i)
        {
            const auto &src = frames[static_cast<size_t>(i)];
            FeatureFrameRecord &dst = record.frames[static_cast<size_t>(i)];
            dst.id = i;
            if (src.cam)
            {
                dst.width = src.cam->wide();
                dst.height = src.cam->height();
                dst.camera_model = cameraModelName(*src.cam);
                dst.camera_params = src.cam->parameters();
            }
            dst.keypoints.resize(src.orbKeypoints.size());
            for (int k = 0; k < static_cast<int>(src.orbKeypoints.size()); ++k)
                dst.keypoints[static_cast<size_t>(k)] = src.orbKeypoints[static_cast<size_t>(k)].pt;
        }
        record.pairs.reserve(matches.size());
        for (const auto &match : matches)
        {
            unsigned int id1 = 0;
            unsigned int id2 = 0;
            SLAM_LYJ_Abstract::MatchDataAbr::uint64toTwoUint32(match.id, id1, id2);
            MatchPairRecord pair;
            pair.id1 = static_cast<int>(id1);
            pair.id2 = static_cast<int>(id2);
            pair.model = match.orbInitialCandidate.model_type == 2 ? "homography" : "essential";
            pair.matches.reserve(match.orbMatches.size());
            for (const cv::DMatch &dmatch : match.orbMatches)
                pair.matches.emplace_back(dmatch.queryIdx, dmatch.trainIdx);
            record.pairs.push_back(std::move(pair));
        }
        return true;
    }

    bool readPointFile(const std::string &path,
                       std::vector<Eigen::Vector3f> &points,
                       size_t max_points,
                       std::string *error)
    {
        points.clear();
        std::ifstream in(path);
        if (!in)
        {
            if (error != nullptr)
                *error = "failed to open point file " + path;
            return false;
        }
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        while (in >> x >> y >> z)
        {
            Eigen::Vector3f point(x, y, z);
            if (!point.allFinite())
                continue;
            points.push_back(point);
            if (max_points > 0 && points.size() >= max_points)
                break;
        }
        return true;
    }


    namespace
    {
        constexpr char kStageFeatureMagic[8] = {'F','S','F','E','A','T','0','1'};
        constexpr char kStagePairMagic[8] = {'F','S','P','A','I','R','0','1'};
        constexpr char kStageMatchMagic[8] = {'F','S','M','A','T','C','H','1'};
        constexpr char kStagePoseMagic[8] = {'F','S','P','O','S','E','0','1'};
        constexpr char kStagePointMagic[8] = {'F','S','P','T','3','D','0','1'};
        constexpr std::uint32_t kStageBinVersion = 1;

        template <typename T>
        void writeStagePod(std::ofstream &out, const T &value)
        {
            out.write(reinterpret_cast<const char *>(&value), sizeof(T));
        }
        template <typename T>
        bool readStagePod(std::ifstream &in, T &value)
        {
            return static_cast<bool>(in.read(reinterpret_cast<char *>(&value), sizeof(T)));
        }
        bool writeStageHeader(std::ofstream &out, const char magic[8], const std::string &path,
                              std::string *error)
        {
            if (!out.is_open())
            {
                if (error != nullptr) *error = "failed to open binary artifact " + path;
                return false;
            }
            out.write(magic, 8);
            writeStagePod(out, kStageBinVersion);
            if (!out)
            {
                if (error != nullptr) *error = "failed to write binary artifact " + path;
                return false;
            }
            return true;
        }
        bool readStageHeader(std::ifstream &in, const char magic[8], const std::string &path,
                             std::string *error)
        {
            if (!in.is_open())
            {
                if (error != nullptr) *error = "failed to open binary artifact " + path;
                return false;
            }
            char got[8] = {};
            std::uint32_t version = 0;
            if (!in.read(got, 8) || std::memcmp(got, magic, 8) != 0 ||
                !readStagePod(in, version) || version != kStageBinVersion)
            {
                if (error != nullptr) *error = "invalid binary artifact " + path;
                return false;
            }
            return true;
        }
    } // namespace

    bool writeFeatureBin(const std::string &path,
                         const std::vector<FeatureFrameRecord> &frames,
                         std::string *error)
    {
        std::ofstream out(path, std::ios::binary);
        if (!writeStageHeader(out, kStageFeatureMagic, path, error)) return false;
        const std::uint32_t frame_count = static_cast<std::uint32_t>(frames.size());
        writeStagePod(out, frame_count);
        for (const FeatureFrameRecord &frame : frames)
        {
            const std::int32_t id = frame.id;
            const std::int32_t width = frame.width;
            const std::int32_t height = frame.height;
            const std::uint8_t model = frame.camera_model == "fisheye" ? 1 : 0;
            const std::uint32_t param_count = static_cast<std::uint32_t>(frame.camera_params.size());
            const std::uint32_t keypoint_count = static_cast<std::uint32_t>(frame.keypoints.size());
            writeStagePod(out, id);
            writeStagePod(out, width);
            writeStagePod(out, height);
            writeStagePod(out, model);
            writeStagePod(out, param_count);
            if (param_count > 0)
                out.write(reinterpret_cast<const char *>(frame.camera_params.data()),
                          static_cast<std::streamsize>(param_count * sizeof(double)));
            writeStagePod(out, keypoint_count);
            if (keypoint_count > 0)
                out.write(reinterpret_cast<const char *>(frame.keypoints.data()),
                          static_cast<std::streamsize>(keypoint_count * sizeof(cv::Point2f)));
            const std::uint32_t image_path_size = static_cast<std::uint32_t>(frame.image_path.size());
            writeStagePod(out, image_path_size);
            if (image_path_size > 0)
                out.write(frame.image_path.data(), static_cast<std::streamsize>(image_path_size));
            if (!out)
            {
                if (error != nullptr) *error = "failed to write binary artifact " + path;
                return false;
            }
        }
        return true;
    }

    bool readFeatureBin(const std::string &path,
                        std::vector<FeatureFrameRecord> &frames,
                        std::string *error)
    {
        frames.clear();
        std::ifstream in(path, std::ios::binary);
        if (!readStageHeader(in, kStageFeatureMagic, path, error)) return false;
        std::uint32_t frame_count = 0;
        if (!readStagePod(in, frame_count) || frame_count > 10000000u)
        {
            if (error != nullptr) *error = "invalid frame count in " + path;
            return false;
        }
        frames.resize(frame_count);
        for (std::uint32_t i = 0; i < frame_count; ++i)
        {
            FeatureFrameRecord &frame = frames[i];
            std::int32_t id = 0, width = 0, height = 0;
            std::uint8_t model = 0;
            std::uint32_t param_count = 0, keypoint_count = 0;
            if (!readStagePod(in, id) || !readStagePod(in, width) || !readStagePod(in, height) ||
                !readStagePod(in, model) || !readStagePod(in, param_count) || param_count > 1000u)
            {
                if (error != nullptr) *error = "truncated binary artifact " + path;
                return false;
            }
            frame.id = static_cast<int>(id);
            frame.width = static_cast<int>(width);
            frame.height = static_cast<int>(height);
            frame.camera_model = model == 1 ? "fisheye" : "pinhole";
            frame.camera_params.resize(param_count);
            if (param_count > 0)
                in.read(reinterpret_cast<char *>(frame.camera_params.data()),
                        static_cast<std::streamsize>(param_count * sizeof(double)));
            if (!readStagePod(in, keypoint_count) || keypoint_count > 100000000u)
            {
                if (error != nullptr) *error = "truncated binary artifact " + path;
                return false;
            }
            frame.keypoints.resize(keypoint_count);
            if (keypoint_count > 0)
                in.read(reinterpret_cast<char *>(frame.keypoints.data()),
                        static_cast<std::streamsize>(keypoint_count * sizeof(cv::Point2f)));
            std::uint32_t image_path_size = 0;
            if (!readStagePod(in, image_path_size) || image_path_size > 4096u)
            {
                if (error != nullptr) *error = "truncated binary artifact " + path;
                return false;
            }
            frame.image_path.resize(image_path_size);
            if (image_path_size > 0)
                in.read(frame.image_path.data(), static_cast<std::streamsize>(image_path_size));
            if (!in)
            {
                if (error != nullptr) *error = "truncated binary artifact " + path;
                return false;
            }
        }
        return true;
    }

    bool writePairBin(const std::string &path, int frame_count,
                      const std::vector<PairRecord> &pairs,
                      std::string *error)
    {
        std::ofstream out(path, std::ios::binary);
        if (!writeStageHeader(out, kStagePairMagic, path, error)) return false;
        const std::int32_t frames = frame_count;
        const std::int32_t count = static_cast<std::int32_t>(pairs.size());
        writeStagePod(out, frames);
        writeStagePod(out, count);
        for (const PairRecord &pair : pairs)
        {
            const std::int32_t id1 = pair.id1;
            const std::int32_t id2 = pair.id2;
            writeStagePod(out, id1);
            writeStagePod(out, id2);
        }
        if (!out)
        {
            if (error != nullptr) *error = "failed to write binary artifact " + path;
            return false;
        }
        return true;
    }

    bool readPairBin(const std::string &path, PairFileRecord &pairs, std::string *error)
    {
        pairs = PairFileRecord{};
        std::ifstream in(path, std::ios::binary);
        if (!readStageHeader(in, kStagePairMagic, path, error)) return false;
        std::int32_t frame_count = 0, pair_count = 0;
        if (!readStagePod(in, frame_count) || !readStagePod(in, pair_count) ||
            frame_count < 0 || pair_count < 0)
        {
            if (error != nullptr) *error = "invalid binary artifact " + path;
            return false;
        }
        pairs.frame_count = static_cast<int>(frame_count);
        pairs.pairs.resize(static_cast<size_t>(pair_count));
        for (PairRecord &pair : pairs.pairs)
        {
            std::int32_t id1 = 0, id2 = 0;
            if (!readStagePod(in, id1) || !readStagePod(in, id2))
            {
                if (error != nullptr) *error = "truncated binary artifact " + path;
                return false;
            }
            pair.id1 = static_cast<int>(id1);
            pair.id2 = static_cast<int>(id2);
        }
        pairs.buildMatrix();
        return true;
    }

    bool writeMatchBin(const std::string &path, int frame_count,
                       const std::vector<MatchPairRecord> &pairs,
                       std::string *error)
    {
        std::ofstream out(path, std::ios::binary);
        if (!writeStageHeader(out, kStageMatchMagic, path, error)) return false;
        const std::int32_t frames = frame_count;
        const std::int32_t count = static_cast<std::int32_t>(pairs.size());
        writeStagePod(out, frames);
        writeStagePod(out, count);
        for (const MatchPairRecord &pair : pairs)
        {
            const std::int32_t id1 = pair.id1;
            const std::int32_t id2 = pair.id2;
            const std::uint8_t model = pair.model == "homography" ? 1 : 0;
            const std::uint32_t match_count = static_cast<std::uint32_t>(pair.matches.size());
            writeStagePod(out, id1);
            writeStagePod(out, id2);
            writeStagePod(out, model);
            writeStagePod(out, match_count);
            for (const auto &match : pair.matches)
            {
                const std::int32_t query = match.first;
                const std::int32_t train = match.second;
                writeStagePod(out, query);
                writeStagePod(out, train);
            }
            if (!out)
            {
                if (error != nullptr) *error = "failed to write binary artifact " + path;
                return false;
            }
        }
        return true;
    }

    bool readMatchBin(const std::string &path, MatchFileRecord &matches, std::string *error)
    {
        matches = MatchFileRecord{};
        std::ifstream in(path, std::ios::binary);
        if (!readStageHeader(in, kStageMatchMagic, path, error)) return false;
        std::int32_t frame_count = 0, pair_count = 0;
        if (!readStagePod(in, frame_count) || !readStagePod(in, pair_count) ||
            frame_count < 0 || pair_count < 0)
        {
            if (error != nullptr) *error = "invalid binary artifact " + path;
            return false;
        }
        matches.frame_count = static_cast<int>(frame_count);
        matches.pairs.resize(static_cast<size_t>(pair_count));
        for (MatchPairRecord &pair : matches.pairs)
        {
            std::int32_t id1 = 0, id2 = 0;
            std::uint8_t model = 0;
            std::uint32_t match_count = 0;
            if (!readStagePod(in, id1) || !readStagePod(in, id2) || !readStagePod(in, model) ||
                !readStagePod(in, match_count) || match_count > 100000000u)
            {
                if (error != nullptr) *error = "truncated binary artifact " + path;
                return false;
            }
            pair.id1 = static_cast<int>(id1);
            pair.id2 = static_cast<int>(id2);
            pair.model = model == 1 ? "homography" : "essential";
            pair.matches.resize(match_count);
            for (auto &match : pair.matches)
            {
                std::int32_t query = 0, train = 0;
                if (!readStagePod(in, query) || !readStagePod(in, train))
                {
                    if (error != nullptr) *error = "truncated binary artifact " + path;
                    return false;
                }
                match = std::make_pair(static_cast<int>(query), static_cast<int>(train));
            }
        }
        return true;
    }

    bool writePoseBin(const std::string &path, const std::vector<PoseRecord> &poses,
                      std::string *error)
    {
        std::ofstream out(path, std::ios::binary);
        if (!writeStageHeader(out, kStagePoseMagic, path, error)) return false;
        const std::int32_t count = static_cast<std::int32_t>(poses.size());
        writeStagePod(out, count);
        for (const PoseRecord &pose : poses)
        {
            const std::int32_t id = pose.id;
            double r[9];
            for (int row = 0; row < 3; ++row)
                for (int col = 0; col < 3; ++col)
                    r[row * 3 + col] = pose.R(row, col);
            double t[3] = {pose.t.x(), pose.t.y(), pose.t.z()};
            writeStagePod(out, id);
            out.write(reinterpret_cast<const char *>(r), sizeof(r));
            out.write(reinterpret_cast<const char *>(t), sizeof(t));
        }
        if (!out)
        {
            if (error != nullptr) *error = "failed to write binary artifact " + path;
            return false;
        }
        return true;
    }

    bool readPoseBin(const std::string &path, std::vector<PoseRecord> &poses, std::string *error)
    {
        poses.clear();
        std::ifstream in(path, std::ios::binary);
        if (!readStageHeader(in, kStagePoseMagic, path, error)) return false;
        std::int32_t count = 0;
        if (!readStagePod(in, count) || count < 0)
        {
            if (error != nullptr) *error = "invalid binary artifact " + path;
            return false;
        }
        poses.resize(static_cast<size_t>(count));
        for (PoseRecord &pose : poses)
        {
            std::int32_t id = 0;
            double r[9] = {};
            double t[3] = {};
            if (!readStagePod(in, id) ||
                !in.read(reinterpret_cast<char *>(r), sizeof(r)) ||
                !in.read(reinterpret_cast<char *>(t), sizeof(t)))
            {
                if (error != nullptr) *error = "truncated binary artifact " + path;
                return false;
            }
            pose.id = static_cast<int>(id);
            for (int row = 0; row < 3; ++row)
                for (int col = 0; col < 3; ++col)
                    pose.R(row, col) = r[row * 3 + col];
            pose.t = Eigen::Vector3d(t[0], t[1], t[2]);
        }
        return true;
    }

    bool writePointBin(const std::string &path, const std::vector<Eigen::Vector3f> &points,
                       std::string *error)
    {
        std::ofstream out(path, std::ios::binary);
        if (!writeStageHeader(out, kStagePointMagic, path, error)) return false;
        const std::int32_t count = static_cast<std::int32_t>(points.size());
        writeStagePod(out, count);
        for (const Eigen::Vector3f &point : points)
        {
            const float xyz[3] = {point.x(), point.y(), point.z()};
            out.write(reinterpret_cast<const char *>(xyz), sizeof(xyz));
        }
        if (!out)
        {
            if (error != nullptr) *error = "failed to write binary artifact " + path;
            return false;
        }
        return true;
    }

    bool readPointBin(const std::string &path, std::vector<Eigen::Vector3f> &points,
                      size_t max_points, std::string *error)
    {
        points.clear();
        std::ifstream in(path, std::ios::binary);
        if (!readStageHeader(in, kStagePointMagic, path, error)) return false;
        std::int32_t count = 0;
        if (!readStagePod(in, count) || count < 0)
        {
            if (error != nullptr) *error = "invalid binary artifact " + path;
            return false;
        }
        points.reserve(max_points > 0 ? std::min<size_t>(static_cast<size_t>(count), max_points)
                                      : static_cast<size_t>(count));
        for (std::int32_t i = 0; i < count; ++i)
        {
            float xyz[3] = {};
            if (!in.read(reinterpret_cast<char *>(xyz), sizeof(xyz)))
            {
                if (error != nullptr) *error = "truncated binary artifact " + path;
                return false;
            }
            if (max_points > 0 && points.size() >= max_points)
            {
                in.seekg(0, std::ios::end);
                break;
            }
            const Eigen::Vector3f point(xyz[0], xyz[1], xyz[2]);
            if (point.allFinite())
                points.push_back(point);
        }
        return true;
    }

    bool readPriorTrajectory(const std::string &dataset_dir,
                             int max_images,
                             std::vector<COMMON_LYJ::Pose3D> &poses,
                             std::string *error)
    {
        return readPriorPoses(dataset_dir, max_images, poses, error);
    }
} // namespace FASTSFM_LYJ
