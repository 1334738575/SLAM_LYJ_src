#include "processorTex.h"
#include "pipeline/FastSfmPipeline.h"
#include "extractor/extractorTex.h"
#include "pairGenerator/pairGeneratorTex.h"
#include "matcher/matcherTex.h"

#include "IO/DataWin2D.h"
#include "common/projector.h"
#include "common/MeshSimplifier.h"
#include <common/Timer.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>

using namespace SLAM_LYJ_Abstract;
namespace SLAM_LYJ_Tex
{
	namespace
	{
		bool writeFeatureBinFromFrames(const std::vector<FrameDataTexAbr *> &_frameDatas, const std::string &path);
	}

	namespace
	{
		bool readToken(std::istream &is, const std::string &expected)
		{
			std::string token;
			if (!(is >> token))
			{
				std::cerr << "[feature-match-text] expected token '" << expected << "', got EOF\n";
				return false;
			}
			if (token != expected)
			{
				std::cerr << "[feature-match-text] expected token '" << expected << "', got '" << token << "'\n";
				return false;
			}
			return true;
		}

		bool writeFeatureText(const std::vector<FrameDataTexAbr *> &frame_data_abrs, const std::string &path)
		{
			namespace fs = std::filesystem;
			const fs::path output_path(path);
			if (output_path.has_parent_path())
			{
				std::error_code ec;
				fs::create_directories(output_path.parent_path(), ec);
			}

			std::ofstream file(path);
			if (!file.is_open())
			{
				std::cerr << "[feature-match-text] failed to open " << path << "\n";
				return false;
			}

			file << std::setprecision(9);
			file << "FeatureTextVersion 3\n";
			file << "FrameSize " << frame_data_abrs.size() << "\n";
			for (int frame_index = 0; frame_index < static_cast<int>(frame_data_abrs.size()); ++frame_index)
			{
				const FrameDataTex *frame = static_cast<const FrameDataTex *>(frame_data_abrs[frame_index]);
				if (frame == nullptr)
				{
					std::cerr << "[feature-match-text] null frame at " << frame_index << "\n";
					return false;
				}

				file << "fid " << frame_index << "\n";
				const bool fisheye = frame->cam->getType() == COMMON_LYJ::FISHEYE;
				const std::vector<double> &camera_params = frame->cam->parameters();
				file << "camera " << (fisheye ? "fisheye" : "pinhole") << " "
					 << frame->cam->wide() << " "
					 << frame->cam->height() << " "
					 << camera_params.size();
				for (double value : camera_params)
					file << " " << value;
				file << "\n";
				file << "kpSize " << frame->orbKeypoints.size() << "\n";
				for (const cv::KeyPoint &keypoint : frame->orbKeypoints)
				{
					file << keypoint.pt.x << " "
						 << keypoint.pt.y << "\n";
				}
			}
			return true;
		}

		bool writeEdgeFeatureText(
			const std::vector<FrameDataTexAbr *> &frame_data_abrs,
			const std::vector<std::vector<CannyFeatureTex>> &features_by_frame,
			const std::string &path)
		{
			namespace fs = std::filesystem;
			const fs::path output_path(path);
			if (output_path.has_parent_path())
			{
				std::error_code ec;
				fs::create_directories(output_path.parent_path(), ec);
			}
			std::ofstream file(path);
			if (!file.is_open() || features_by_frame.size() != frame_data_abrs.size())
				return false;

			file << std::setprecision(9);
			file << "EdgeFeatureTextVersion 1\n";
			file << "FrameSize " << frame_data_abrs.size() << "\n";
			for (size_t frame_index = 0; frame_index < frame_data_abrs.size(); ++frame_index)
			{
				const auto *frame = static_cast<const FrameDataTex *>(frame_data_abrs[frame_index]);
				if (frame == nullptr || !frame->cam)
					return false;
				file << "fid " << frame_index << "\n";
				file << "imageSize " << frame->cam->wide() << " " << frame->cam->height() << "\n";
				file << "edgeSize " << features_by_frame[frame_index].size() << "\n";
				for (const CannyFeatureTex &feature : features_by_frame[frame_index])
				{
					file << feature.x << " " << feature.y << " "
						 << feature.gradient.x() << " " << feature.gradient.y() << "\n";
				}
			}
			return true;
		}

		bool writeRawMatchText(const std::vector<MatchDataTexAbr *> &match_data_abrs, const std::string &path)
		{
			namespace fs = std::filesystem;
			const fs::path output_path(path);
			if (output_path.has_parent_path())
			{
				std::error_code ec;
				fs::create_directories(output_path.parent_path(), ec);
			}

			std::ofstream file(path);
			if (!file.is_open())
			{
				std::cerr << "[feature-match-text] failed to open " << path << "\n";
				return false;
			}

			file << std::setprecision(9);
			file << "RawMatchTextVersion 2\n";
			file << "PairSize " << match_data_abrs.size() << "\n";
			uint32_t id1 = 0;
			uint32_t id2 = 0;
			for (const MatchDataTexAbr *match_abr : match_data_abrs)
			{
				const MatchDataTex *match = static_cast<const MatchDataTex *>(match_abr);
				if (match == nullptr)
				{
					std::cerr << "[feature-match-text] null match while writing " << path << "\n";
					return false;
				}
				MatchDataAbr::uint64toTwoUint32(match->id, id1, id2);
				file << "id1 " << id1 << " id2 " << id2 << "\n";
				file << "matchSize " << match->orbMatches.size() << "\n";
				for (const cv::DMatch &dmatch : match->orbMatches)
				{
					file << dmatch.queryIdx << " "
						 << dmatch.trainIdx << "\n";
				}
			}
			return true;
		}

		bool writePairText(const std::vector<std::vector<bool>> &pair_datas, const std::string &path)
		{
			namespace fs = std::filesystem;
			const fs::path output_path(path);
			if (output_path.has_parent_path())
			{
				std::error_code ec;
				fs::create_directories(output_path.parent_path(), ec);
			}

			std::ofstream file(path);
			if (!file.is_open())
			{
				std::cerr << "[pair-text] failed to open " << path << "\n";
				return false;
			}

			const int frame_count = static_cast<int>(pair_datas.size());
			int pair_count = 0;
			for (int i = 0; i < frame_count; ++i)
			{
				for (int j = i + 1; j < static_cast<int>(pair_datas[static_cast<size_t>(i)].size()); ++j)
				{
					if (pair_datas[static_cast<size_t>(i)][static_cast<size_t>(j)])
					{
						++pair_count;
					}
				}
			}

			file << "PairTextVersion 1\n";
			file << "FrameSize " << frame_count << "\n";
			file << "PairSize " << pair_count << "\n";
			for (int i = 0; i < frame_count; ++i)
			{
				for (int j = i + 1; j < static_cast<int>(pair_datas[static_cast<size_t>(i)].size()); ++j)
				{
					if (pair_datas[static_cast<size_t>(i)][static_cast<size_t>(j)])
					{
						file << "id1 " << i << " id2 " << j << "\n";
					}
				}
			}
			return true;
		}

		bool readFeatureText(const std::string &path,
							 std::vector<FrameDataTex> &frames,
							 COMMON_LYJ::CameraType requested_camera_type)
		{
			if (requested_camera_type != COMMON_LYJ::DEFAULT &&
				requested_camera_type != COMMON_LYJ::PINHOLE &&
				requested_camera_type != COMMON_LYJ::FISHEYE)
			{
				std::cerr << "[feature-match-text] invalid requested camera model\n";
				return false;
			}
			std::ifstream file(path);
			if (!file.is_open())
			{
				std::cerr << "[feature-match-text] failed to open " << path << "\n";
				return false;
			}

			int version = 0;
			int frame_count = 0;
			if (!readToken(file, "FeatureTextVersion") || !(file >> version) || (version != 1 && version != 2 && version != 3) ||
				!readToken(file, "FrameSize") || !(file >> frame_count) || frame_count < 0)
			{
				std::cerr << "[feature-match-text] invalid features header: " << path << "\n";
				return false;
			}

			frames.assign(static_cast<size_t>(frame_count), FrameDataTex());
			std::vector<char> seen_frames(static_cast<size_t>(frame_count), 0);
			for (int record_index = 0; record_index < frame_count; ++record_index)
			{
				int fid = -1;
				int width = 0;
				int height = 0;
				std::string camera_model = "pinhole";
				std::vector<double> camera_params;
				int keypoint_count = 0;
				if (!readToken(file, "fid") || !(file >> fid) || !readToken(file, "camera"))
				{
					std::cerr << "[feature-match-text] invalid frame record near record " << record_index << "\n";
					return false;
				}
				if (version == 3)
				{
					int parameter_count = 0;
					if (!(file >> camera_model >> width >> height >> parameter_count) || parameter_count <= 0)
						return false;
					camera_params.resize(static_cast<size_t>(parameter_count));
					for (double &value : camera_params)
						if (!(file >> value))
							return false;
				}
				else
				{
					double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
					if (!(file >> width >> height >> fx >> fy >> cx >> cy))
						return false;
					camera_params = {fx, fy, cx, cy};
				}
				COMMON_LYJ::CameraType resolved_camera_type = requested_camera_type;
				if (version == 3)
				{
					COMMON_LYJ::CameraType stored_camera_type = COMMON_LYJ::DEFAULT;
					if (camera_model == "pinhole")
						stored_camera_type = COMMON_LYJ::PINHOLE;
					else if (camera_model == "fisheye")
						stored_camera_type = COMMON_LYJ::FISHEYE;
					else
					{
						std::cerr << "[feature-match-text] invalid stored camera model: " << camera_model << "\n";
						return false;
					}
					if (resolved_camera_type == COMMON_LYJ::DEFAULT)
						resolved_camera_type = stored_camera_type;
					else if (resolved_camera_type != stored_camera_type)
					{
						std::cerr << "[feature-match-text] camera model mismatch: file="
								  << camera_model << " requested="
								  << (resolved_camera_type == COMMON_LYJ::FISHEYE ? "fisheye" : "pinhole") << "\n";
						return false;
					}
				}
				else if (resolved_camera_type == COMMON_LYJ::DEFAULT)
				{
					std::cerr << "[feature-match-text] legacy feature data has no camera model; specify pinhole or fisheye\n";
					return false;
				}
				const std::string resolved_camera_model =
					resolved_camera_type == COMMON_LYJ::FISHEYE ? "fisheye" : "pinhole";
				const size_t expected_parameter_count =
					resolved_camera_type == COMMON_LYJ::FISHEYE ? 8U : 4U;
				if (camera_params.size() != expected_parameter_count)
				{
					std::cerr << "[feature-match-text] invalid " << resolved_camera_model
							  << " camera parameter count: " << camera_params.size() << "\n";
					return false;
				}
				if (!readToken(file, "kpSize") || !(file >> keypoint_count) || keypoint_count < 0)
					return false;
				if (fid < 0 || fid >= frame_count)
				{
					std::cerr << "[feature-match-text] frame fid out of range: fid="
							  << fid << " frame_count=" << frame_count << "\n";
					return false;
				}
				if (seen_frames[static_cast<size_t>(fid)] != 0)
				{
					std::cerr << "[feature-match-text] duplicate frame fid: " << fid << "\n";
					return false;
				}
				seen_frames[static_cast<size_t>(fid)] = 1;

				FrameDataTex &frame = frames[static_cast<size_t>(fid)];
				frame.id = static_cast<unsigned int>(fid);
				if (resolved_camera_type == COMMON_LYJ::FISHEYE)
					frame.cam = std::make_shared<COMMON_LYJ::FisheyeCamera>(width, height, camera_params);
				else
					frame.cam = std::make_shared<COMMON_LYJ::PinholeCamera>(width, height, camera_params);
				cv::Mat dummy_image = cv::Mat::zeros(std::max(1, height), std::max(1, width), CV_8UC1);
				frame.ownedComImg.compressCVMat(dummy_image);
				frame.comImg = &frame.ownedComImg;
				frame.registered = false;
				frame.orbKeypoints.resize(static_cast<size_t>(keypoint_count));
				for (int keypoint_index = 0; keypoint_index < keypoint_count; ++keypoint_index)
				{
					cv::KeyPoint &keypoint = frame.orbKeypoints[static_cast<size_t>(keypoint_index)];
					if (!(file >> keypoint.pt.x >> keypoint.pt.y))
					{
						std::cerr << "[feature-match-text] invalid keypoint record frame="
								  << fid << " keypoint=" << keypoint_index << "\n";
						return false;
					}
					if (version == 1 &&
						!(file >> keypoint.size >> keypoint.angle >> keypoint.response >> keypoint.octave >> keypoint.class_id))
					{
						std::cerr << "[feature-match-text] invalid extended keypoint record frame="
								  << fid << " keypoint=" << keypoint_index << "\n";
						return false;
					}
					if (version == 2)
					{
						keypoint.size = 1.0f;
						keypoint.angle = -1.0f;
						keypoint.response = 0.0f;
						keypoint.octave = 0;
						keypoint.class_id = -1;
					}
				}
				frame.keypoint_to_landmark.assign(frame.orbKeypoints.size(), -1);
			}
			for (int fid = 0; fid < frame_count; ++fid)
			{
				if (seen_frames[static_cast<size_t>(fid)] == 0)
				{
					std::cerr << "[feature-match-text] missing frame fid: " << fid << "\n";
					return false;
				}
			}
			return true;
		}

		bool readRawMatchText(
			const std::string &path,
			int frame_count,
			std::vector<MatchDataTex> &matches)
		{
			std::ifstream file(path);
			if (!file.is_open())
			{
				std::cerr << "[feature-match-text] failed to open " << path << "\n";
				return false;
			}

			int version = 0;
			int pair_count = 0;
			if (!readToken(file, "RawMatchTextVersion") || !(file >> version) || (version != 1 && version != 2) ||
				!readToken(file, "PairSize") || !(file >> pair_count) || pair_count < 0)
			{
				std::cerr << "[feature-match-text] invalid raw matches header: " << path << "\n";
				return false;
			}

			matches.clear();
			matches.reserve(static_cast<size_t>(pair_count));
			for (int pair_index = 0; pair_index < pair_count; ++pair_index)
			{
				int id1 = -1;
				int id2 = -1;
				int match_count = 0;
				if (!readToken(file, "id1") || !(file >> id1) ||
					!readToken(file, "id2") || !(file >> id2) ||
					!readToken(file, "matchSize") || !(file >> match_count) ||
					id1 < 0 || id2 < 0 || id1 >= frame_count || id2 >= frame_count || id1 == id2 ||
					match_count < 0)
				{
					std::cerr << "[feature-match-text] invalid pair record near pair " << pair_index << "\n";
					return false;
				}

				MatchDataTex match;
				MatchDataAbr::twoUint32toUint64(static_cast<uint32_t>(id1), static_cast<uint32_t>(id2), match.id);
				match.orbMatches.reserve(static_cast<size_t>(match_count));
				const bool swap_order = id1 > id2;
				for (int match_index = 0; match_index < match_count; ++match_index)
				{
					int query_idx = -1;
					int train_idx = -1;
					int img_idx = 0;
					float distance = 0.0f;
					if (!(file >> query_idx >> train_idx))
					{
						std::cerr << "[feature-match-text] invalid raw match pair="
								  << pair_index << " match=" << match_index << "\n";
						return false;
					}
					if (version == 1 && !(file >> img_idx >> distance))
					{
						std::cerr << "[feature-match-text] invalid extended raw match pair="
								  << pair_index << " match=" << match_index << "\n";
						return false;
					}
					if (!swap_order)
					{
						match.orbMatches.emplace_back(query_idx, train_idx, distance);
						match.orbMatches.back().imgIdx = img_idx;
					}
					else
					{
						match.orbMatches.emplace_back(train_idx, query_idx, distance);
						match.orbMatches.back().imgIdx = img_idx;
					}
				}
				matches.push_back(std::move(match));
			}
			return true;
		}

		void filterMatches(
			COMMON_LYJ::ThreadPool *parallel,
			const std::vector<FrameDataTexAbr *> &frame_data_abrs,
			const std::vector<MatchDataTexAbr *> &match_data_abrs,
			double center_fraction = 0.0, const std::function<bool()> &should_stop = {},
			const MatchFilterThresholds &thresholds = MatchFilterThresholds{})
		{
			auto func_filter = [&](uint64_t start, uint64_t end)
			{
				uint32_t local_id1 = 0;
				uint32_t local_id2 = 0;
				for (uint64_t i = start; i < end; ++i)
				{
					if (should_stop && should_stop()) return;
					MatchDataAbr::uint64toTwoUint32(match_data_abrs[static_cast<size_t>(i)]->id, local_id1, local_id2);
					if (local_id1 >= frame_data_abrs.size() || local_id2 >= frame_data_abrs.size())
					{
						continue;
					}
					MatcherTex::filerMatches(
						frame_data_abrs[static_cast<size_t>(local_id1)],
						frame_data_abrs[static_cast<size_t>(local_id2)],
						match_data_abrs[static_cast<size_t>(i)], center_fraction, thresholds);
				}
			};
			if (parallel)
			{
				parallel->process(func_filter, 0, match_data_abrs.size());
			}
			else
			{
				const unsigned int hw = std::thread::hardware_concurrency();
				COMMON_LYJ::ThreadPool thpl(static_cast<int>(std::max(1u, hw > 2 ? hw - 2 : 1u)));
				thpl.process(func_filter, 0, match_data_abrs.size());
			}
		}
	}

	ProcessorTex::ProcessorTex(COMMON_LYJ::ThreadPool *_parallel, const Options &_options)
		: ProcessorTexAbr(_parallel)
	{
		setOptions(_options);
	}
	ProcessorTex::~ProcessorTex()
	{
	}

	void ProcessorTex::setOptions(const Options &_options)
	{
		options_ = _options;
		if (isAliked(options_.feature_type))
			options_.aliked.dimensions = options_.feature_type == FeatureType::AlikedT16 ? 64 : 128;
		if (options_.output_directory.empty())
			options_.output_directory = "tmp";
	}

	bool ProcessorTex::processCompressedImages(
		const std::vector<COMMON_LYJ::CompressedImage *> &_comImgs,
		const std::vector<std::shared_ptr<COMMON_LYJ::CameraModule>> &_cams)
	{
		COMMON_LYJ::Timer t;
		if (_comImgs.empty() || _cams.size() != _comImgs.size())
		{
			std::cerr << "[process] image/camera count mismatch: images=" << _comImgs.size()
					  << " cameras=" << _cams.size() << "\n";
			return false;
		}
		int fSz = static_cast<int>(_comImgs.size());
		frameDatas_.resize(fSz);
		std::vector<FrameDataTexAbr *> frameDatas(fSz, nullptr);
		for (int i = 0; i < fSz; ++i)
		{
			if (!_cams[static_cast<size_t>(i)] || !_comImgs[static_cast<size_t>(i)])
				return false;
			frameDatas_[i].id = i;
			frameDatas_[i].cam = _cams[static_cast<size_t>(i)];
			frameDatas_[i].comImg = _comImgs[i];
			frameDatas_[i].registered = false;
			frameDatas[i] = &frameDatas_[i];
		}
		std::vector<MatchDataTexAbr *> matchDatas;
		if (options_.extract_features_only)
		{
			if (!extractFeaturesTex(frameDatas))
				return false;
			std::cout << "[feature-extract] extraction-only stage finished\n";
			return true;
		}
		if (options_.generate_pairs_only)
		{
			if (!extractFeaturesTex(frameDatas))
				return false;
			std::vector<std::vector<bool>> pairDatas;
			if (!generatPairsTex(frameDatas, pairDatas))
				return false;
			double tt = t.elapsed();
			std::cout << "[generate-pairs] done in " << tt << " ms" << std::endl;
			return true;
		}
		bool ret = ProcessorTexAbr::processTex(frameDatas, matchDatas);
		if (!ret)
			return ret;
		double tt = t.elapsed();
		std::cout << "process cost: " << tt << " ms" << std::endl;
		return true;
	}

	bool ProcessorTex::extractFeaturesTex(std::vector<FrameDataTexAbr *> &_frameDatas)
	{
		COMMON_LYJ::Timer t;
		if (!options_.extract_point_features && !options_.extract_edge_features)
		{
			std::cerr << "[feature-extract] point and edge extraction are both disabled\n";
			return false;
		}
		if (options_.extract_point_features)
		{
			if (isAliked(options_.feature_type))
			{
#ifdef SLAM_LYJ_WITH_VULKAN_ALIKED
				try
				{
					for (FrameDataTexAbr *frame : _frameDatas)
						if (!frame) return false;

					// Each ALIKED extractor owns a complete Vulkan context and
					// workspace, so independent frames can be extracted by
					// several matcher instances concurrently. The CPU-side
					// tile preprocessing and peak detection then overlap with
					// the GPU work of other workers instead of idling the GPU.
					int requestedWorkers = 4;
					if (const char *workers = std::getenv("FASTSFM_ALIKED_THREADS"))
					{
						const int parsed = std::atoi(workers);
						if (parsed > 0) requestedWorkers = parsed;
					}
					const int hardware = static_cast<int>(std::thread::hardware_concurrency());
					const int workerCount = std::max(1, std::min({
						requestedWorkers, hardware > 0 ? hardware : 1,
						static_cast<int>(_frameDatas.size())}));
					std::cout << "[ALIKED] extract workers=" << workerCount << std::endl;
					if (workerCount <= 1)
					{
						AlikedFeatureMatcher backend(options_.aliked);
						for (auto *frame : _frameDatas)
							backend.extract(*static_cast<FrameDataTex *>(frame));
					}
					else
					{
						std::atomic<size_t> nextFrame{0};
						std::atomic<bool> failed{false};
						std::exception_ptr firstError;
						std::mutex errorMutex;
						std::vector<std::thread> workers;
						workers.reserve(static_cast<size_t>(workerCount));
						for (int worker = 0; worker < workerCount; ++worker)
						{
							workers.emplace_back([&]() {
								try
								{
									// One context per thread: no shared Vulkan
									// command buffers or scratch memory.
									AlikedFeatureMatcher backend(options_.aliked);
									for (;;)
									{
										if (failed.load(std::memory_order_relaxed))
											break;
										const size_t index = nextFrame.fetch_add(
											1, std::memory_order_relaxed);
										if (index >= _frameDatas.size())
											break;
										backend.extract(*static_cast<FrameDataTex *>(
											_frameDatas[index]));
									}
								}
								catch (...)
								{
									failed.store(true, std::memory_order_relaxed);
									std::lock_guard<std::mutex> lock(errorMutex);
									if (!firstError)
										firstError = std::current_exception();
								}
							});
						}
						for (auto &worker : workers)
							worker.join();
						if (firstError)
							std::rethrow_exception(firstError);
					}
				}
				catch (const std::exception &e)
				{
					std::cerr << "[ALIKED] extraction failed: " << e.what() << "\n";
					return false;
				}
#else
				std::cerr << "[ALIKED] configure with -DSLAM_LYJ_WITH_VULKAN_ALIKED=ON\n";
				return false;
#endif
			}
			else
			{
				ExtractorTex exor(options_.feature_type, options_.descriptor_type);
				for (FrameDataTexAbr *frame : _frameDatas)
					exor.extractTex(frame);
			}
			if (options_.extract_features_only && !writeFeatureBinFromFrames(
											_frameDatas,
											(std::filesystem::path(options_.output_directory) / "features.bin").string()))
			{
				std::cerr << "[feature-extract] failed to write point features\n";
				return false;
			}
		}
		if (options_.extract_edge_features)
		{
			std::vector<std::vector<CannyFeatureTex>> edge_features(_frameDatas.size());
			for (size_t frame_index = 0; frame_index < _frameDatas.size(); ++frame_index)
			{
				const auto *frame = static_cast<const FrameDataTex *>(_frameDatas[frame_index]);
				if (!ExtractorTex::extractCanny(frame, options_.canny_options, edge_features[frame_index]))
				{
					std::cerr << "[feature-extract] Canny failed for frame " << frame_index << "\n";
					return false;
				}
			}
			if (!writeEdgeFeatureText(
					_frameDatas, edge_features,
					(std::filesystem::path(options_.output_directory) / "edge_features.txt").string()))
			{
				std::cerr << "[feature-extract] failed to write edge features\n";
				return false;
			}
		}
		double tt = t.elapsed();
		std::cout << "extract cost: " << tt << " ms" << std::endl;
		return true;
	}
	bool ProcessorTex::generatPairsTex(const std::vector<FrameDataTexAbr *> &_frameDatas, std::vector<std::vector<bool>> &_pairDatas)
	{
		COMMON_LYJ::Timer t;
		if (_frameDatas.empty())
		{
			_pairDatas.clear();
			return true;
		}

		PairGeneratorTex::Option opt;
		// Use the configured temporal window and keep appearance filtering disabled.
		opt.nnSeq = std::max(1, options_.sequence_window);		opt.nnOL = 30;
		opt.enableDbowFilter = false;
		// Visible-face pairing is what connects temporally distant frames that
		// observe the same mesh region; keep it enabled whenever a mesh exists.
		opt.useVisibleFacePairing = !options_.sequence_only &&
			options_.mesh != nullptr && options_.mesh->getFn() > 0;
		// Raise the visible-face overlap threshold above the old forced 0.2:
		// at 0.2 a 1000-frame room scan still produced ~3.4e5 of 5e5 pairs.
		// Use the Option default (0.5) unless the caller asked for more.
		if (opt.useVisibleFacePairing && opt.pairOverlapRatio < 0.5f)
			opt.pairOverlapRatio = 0.5f;
		// Cap the number of match pairs each image can have (otherwise the
		// visible-face pairing yields ~150 pairs/frame -> hours of matching).
		if (opt.useVisibleFacePairing)
			opt.maxPairsPerFrame = 60;
		if (options_.sequence_only)
		{
			opt.nnOL = 0;
			opt.olTh = 1.1f;
			opt.enableDbowFilter = false;
			std::cout << "[pair-gen] sequence-only mode enabled; skipping projection and overlap filtering\n";
		}

		// Populate the same projected world boxes used by the legacy overlap
		// candidate generation. The visible-face pairing policy is disabled below.
		if (!options_.sequence_only && options_.mesh != nullptr && options_.mesh->getFn() > 0 &&
			options_.pre_tcws.size() == frameDatas_.size() && !_frameDatas.empty())
		{
			// Use the camera-module projector so fisheye datasets get visible-face
			// data as well. (dynamic_cast<PinholeCamera*> used to return null for a
			// FisheyeCamera and silently left all visibleFaceIds empty, which made
			// visible-face pairing fall back to nearly all-pairs.)
			COMMON_LYJ::CameraModule *camera = nullptr;
			for (FrameDataTexAbr *frame_abr : _frameDatas)
			{
				if (frame_abr != nullptr)
				{
					camera = static_cast<FrameDataTex *>(frame_abr)->cam.get();
					break;
				}
			}
			if (camera != nullptr)
			{
				// Keep the original mesh so projected face IDs remain valid for
				// downstream texture-mesh optimization.
				COMMON_LYJ::Projector pro(options_.mesh, camera, 1);
				std::vector<FrameDataTex *> frame_ptrs(frameDatas_.size(), nullptr);
				for (int i = 0; i < static_cast<int>(frameDatas_.size()); ++i)
				{
					frameDatas_[i].setTcw(options_.pre_tcws[i]);
					frame_ptrs[static_cast<size_t>(i)] = &frameDatas_[i];
				}
				ExtractorTex::generate3DInfo(&pro, frame_ptrs, 1, opt.useVisibleFacePairing);
			}
		}

		_pairDatas.assign(_frameDatas.size(), std::vector<bool>(_frameDatas.size(), false));
		// Keep the legacy sequence/overlap candidate generation path.
		if (parallel_)
		{
			PairGeneratorTex pairGenor(opt, parallel_);
			pairGenor.generatePairsTex(_frameDatas, _pairDatas);
		}
		else
		{
			COMMON_LYJ::ThreadPool thpl(std::thread::hardware_concurrency() - 2);
			PairGeneratorTex pairGenor(opt, &thpl);
			pairGenor.generatePairsTex(_frameDatas, _pairDatas);
		}
		double tt = t.elapsed();
		std::cout << "generate pair cost: " << tt << " ms" << std::endl;
		std::vector<FASTSFM_LYJ::PairRecord> pair_records;
		for (size_t first = 0; first < _pairDatas.size(); ++first)
			for (size_t second = first + 1; second < _pairDatas[first].size(); ++second)
				if (_pairDatas[first][second])
					pair_records.push_back({static_cast<int>(first), static_cast<int>(second)});
		const std::string pair_path = (std::filesystem::path(options_.output_directory) / "pairs.bin").string();
		if (!FASTSFM_LYJ::writePairBin(pair_path, static_cast<int>(_pairDatas.size()), pair_records))
		{
			std::cerr << "[pair-bin] failed to write generated pair bin file\n";
		}
		return true;
	}
	bool ProcessorTex::matchDescriptorPairs(const std::vector<FrameDataTexAbr *> &frames,
		std::vector<MatchDataTex> &pairs, bool verify, double center_fraction,
		const std::function<bool()> &should_stop, bool relaxed_filter)
	{
		AlikedFeatureMatcher::Verify check;
		if (verify)
			check = [&](std::vector<MatchDataTexAbr *> &pending) {
				filterMatches(parallel_, frames, pending, center_fraction, should_stop,
					relaxed_filter ? MatchFilterThresholds::relaxed()
								   : MatchFilterThresholds{});
			};

		if (isAliked(options_.feature_type))
		{
#ifdef SLAM_LYJ_WITH_VULKAN_ALIKED
			try
			{
				AlikedFeatureMatcher backend(options_.aliked);
				backend.matchPairs(frames, options_.pre_tcws, pairs, check, should_stop);
			}
			catch (const std::exception &e)
			{
				std::cerr << "[ALIKED] matching failed: " << e.what() << "\n";
				return false;
			}
#else
			std::cerr << "[ALIKED] configure with -DSLAM_LYJ_WITH_VULKAN_ALIKED=ON\n";
			return false;
#endif
		}
		else
		{
			MatcherTex matcher;
			std::vector<MatchDataTexAbr *> pending;
			if (verify) pending.reserve(pairs.size());
			for (auto &pair : pairs)
			{
				if (should_stop && should_stop()) return false;
				uint32_t first, second;
				MatchDataAbr::uint64toTwoUint32(pair.id, first, second);
				matcher.matchTex(frames.at(first), frames.at(second), &pair);
				if (verify) pending.push_back(&pair);
			}
			if (check) check(pending);
		}
		return !should_stop || !should_stop();
	}

	bool ProcessorTex::matchFeaturesTex(const std::vector<FrameDataTexAbr *> &_frameDatas, const std::vector<std::vector<bool>> &_pairDatas, std::vector<MatchDataTexAbr *> &_matchDatas)
	{
		COMMON_LYJ::Timer t;
		int fSz = _frameDatas.size();
		int mSz = 0;
		for (int i = 0; i < fSz; ++i)
			for (int j = i + 1; j < fSz; ++j)
				if (_pairDatas[i][j])
					++mSz;

		matchDatas_.resize(mSz);
		_matchDatas.resize(mSz, nullptr);
		int cnt = 0;
		uint64_t mid;
		for (int i = 0; i < fSz; ++i)
			for (int j = i + 1; j < fSz; ++j)
				if (_pairDatas[i][j])
				{
					MatchDataAbr::twoUint32toUint64(static_cast<uint32_t>(i), static_cast<uint32_t>(j), mid);
					matchDatas_[cnt].id = mid;
					_matchDatas[cnt] = &matchDatas_[cnt];
					++cnt;
				}

		// Guided ALIKED retries need geometric verification while the GPU cache is live.
		if (!matchDescriptorPairs(_frameDatas, matchDatas_, isAliked(options_.feature_type),
		                          0.0, {}, options_.relaxed_match_filter))
			return false;
		if (!isAliked(options_.feature_type))
			std::cout << "init match cost: " << t.elapsed() << " ms" << std::endl;

		const std::filesystem::path output_path(options_.output_directory);
		if (!writeFeatureText(_frameDatas, (output_path / "features.txt").string()) ||
			!writeRawMatchText(_matchDatas, (output_path / "rawmatches.txt").string()))
		{
			std::cerr << "[feature-match-text] failed to write raw feature match text files\n";
		}

		if (!isAliked(options_.feature_type))
			filterMatches(parallel_, _frameDatas, _matchDatas, 0.0, {},
				options_.relaxed_match_filter ? MatchFilterThresholds::relaxed()
											  : MatchFilterThresholds{});
		double tt = t.elapsed();
		std::cout << "filter match cost: " << tt << " ms" << std::endl;
		correspondGraph_.generate(frameDatas_, matchDatas_);
		return true;
	}

	bool ProcessorTex::prepareFrames(
		const std::vector<COMMON_LYJ::CompressedImage *> &_comImgs,
		const std::vector<std::shared_ptr<COMMON_LYJ::CameraModule>> &_cams)
	{
		if (_comImgs.empty() || _cams.size() != _comImgs.size())
		{
			std::cerr << "[stage] image/camera count mismatch: images=" << _comImgs.size()
					  << " cameras=" << _cams.size() << "\n";
			return false;
		}
		frameDatas_.clear();
		matchDatas_.clear();
		pairDatas_.clear();
		correspondGraph_.clear();
		frameDatas_.resize(_comImgs.size());
		for (int i = 0; i < static_cast<int>(_comImgs.size()); ++i)
		{
			if (!_cams[static_cast<size_t>(i)] || !_comImgs[static_cast<size_t>(i)])
				return false;
			frameDatas_[i].id = static_cast<unsigned int>(i);
			frameDatas_[i].cam = _cams[static_cast<size_t>(i)];
			frameDatas_[i].comImg = _comImgs[static_cast<size_t>(i)];
			frameDatas_[i].registered = false;
		}
		return true;
	}

	bool ProcessorTex::hasFeatures() const
	{
		for (const FrameDataTex &frame : frameDatas_)
		{
			if (!frame.orbKeypoints.empty())
				return true;
		}
		return false;
	}

	bool ProcessorTex::loadFeaturesFromBin(const std::string &path, std::string *error)
	{
		if (frameDatas_.empty())
		{
			if (error) *error = "no frames prepared";
			return false;
		}
		std::vector<FASTSFM_LYJ::FeatureFrameRecord> records;
		if (!FASTSFM_LYJ::readFeatureBin(path, records, error))
			return false;
		if (records.size() != frameDatas_.size())
		{
			if (error) *error = "feature bin frame count mismatch: bin=" + std::to_string(records.size()) +
				" frames=" + std::to_string(frameDatas_.size());
			return false;
		}
		for (size_t i = 0; i < frameDatas_.size(); ++i)
		{
			FrameDataTex &frame = frameDatas_[i];
			const auto &record = records[i];
			frame.orbKeypoints.clear();
			frame.orbKeypoints.reserve(record.keypoints.size());
			for (const cv::Point2f &pt : record.keypoints)
				frame.orbKeypoints.emplace_back(pt, 1.0f);
			// The bin only stores keypoint positions (no descriptors): this
			// path is meant to be followed by loadMatchesFromBin / downstream
			// geometry, not by descriptor matching.
			frame.orbDescriptors.release();
			frame.keypointDepths.assign(frame.orbKeypoints.size(), 0.0f);
			frame.fIds.assign(frame.orbKeypoints.size(), -1);
			frame.keypoint_to_landmark.assign(frame.orbKeypoints.size(), -1);
			frame.visibleFaceIds.clear();
		}
		pairDatas_.clear();
		matchDatas_.clear();
		correspondGraph_.clear();
		return true;
	}

	bool ProcessorTex::loadPairsFromBin(const std::string &path, std::string *error)
	{
		FASTSFM_LYJ::PairFileRecord record;
		if (!FASTSFM_LYJ::readPairBin(path, record, error))
			return false;
		if (record.frame_count != static_cast<int>(frameDatas_.size()))
		{
			if (error) *error = "pair bin frame count mismatch: bin=" + std::to_string(record.frame_count) +
				" frames=" + std::to_string(frameDatas_.size());
			return false;
		}
		const size_t n = frameDatas_.size();
		std::vector<std::vector<bool>> matrix(n, std::vector<bool>(n, false));
		for (const auto &pair : record.pairs)
		{
			if (pair.id1 < 0 || pair.id2 < 0 || pair.id1 >= static_cast<int>(n) ||
				pair.id2 >= static_cast<int>(n) || pair.id1 == pair.id2)
				continue;
			matrix[static_cast<size_t>(pair.id1)][static_cast<size_t>(pair.id2)] = true;
			matrix[static_cast<size_t>(pair.id2)][static_cast<size_t>(pair.id1)] = true;
		}
		pairDatas_ = std::move(matrix);
		matchDatas_.clear();
		correspondGraph_.clear();
		return true;
	}

	bool ProcessorTex::loadMatchesFromBin(const std::string &path, std::string *error)
	{
		FASTSFM_LYJ::MatchFileRecord record;
		if (!FASTSFM_LYJ::readMatchBin(path, record, error))
			return false;
		if (record.frame_count != static_cast<int>(frameDatas_.size()))
		{
			if (error) *error = "match bin frame count mismatch: bin=" + std::to_string(record.frame_count) +
				" frames=" + std::to_string(frameDatas_.size());
			return false;
		}
		const int n = static_cast<int>(frameDatas_.size());
		std::vector<MatchDataTex> matches;
		matches.reserve(record.pairs.size());
		for (const auto &pair : record.pairs)
		{
			if (pair.id1 < 0 || pair.id2 < 0 || pair.id1 >= n || pair.id2 >= n)
				continue;
			MatchDataTex match;
			MatchDataAbr::twoUint32toUint64(static_cast<unsigned int>(pair.id1),
				static_cast<unsigned int>(pair.id2), match.id);
			match.orbMatches.reserve(pair.matches.size());
			for (const auto &m : pair.matches)
				match.orbMatches.emplace_back(m.first, m.second, 0.0f);
			// matches.bin stores the verified inliers only: mark them all as inliers.
			match.orbMatchInliers.assign(pair.matches.size(), 1);
			match.orbMatchInlierCount = static_cast<int>(pair.matches.size());
			if (pair.matches.size() >= 80)
			{
				match.orbInitialCandidate.valid = true;
				match.orbInitialCandidate.view_a = pair.id1;
				match.orbInitialCandidate.view_b = pair.id2;
				match.orbInitialCandidate.inliers = static_cast<int>(pair.matches.size());
				match.orbInitialCandidate.model_type = pair.model == "homography" ? 2 : 1;
			}
			matches.push_back(std::move(match));
		}
		matchDatas_ = std::move(matches);
		correspondGraph_.generate(frameDatas_, matchDatas_);
		return true;
	}

	void ProcessorTex::resetPipelineState()
	{
		frameDatas_.clear();
		matchDatas_.clear();
		pairDatas_.clear();
		correspondGraph_.clear();
	}

	bool ProcessorTex::runFeatureExtraction()
	{
		if (frameDatas_.empty())
		{
			std::cerr << "[stage:extract] no frames prepared\n";
			return false;
		}
		std::vector<FrameDataTexAbr *> frameDatas(frameDatas_.size(), nullptr);
		for (int i = 0; i < static_cast<int>(frameDatas_.size()); ++i)
			frameDatas[static_cast<size_t>(i)] = &frameDatas_[static_cast<size_t>(i)];

		// The interactive stage always publishes features.txt so that the UI can
		// visualise the extracted keypoints even when matching has not run yet.
		const bool previous = options_.extract_features_only;
		options_.extract_features_only = true;
		const bool ok = extractFeaturesTex(frameDatas);
		options_.extract_features_only = previous;
		if (ok)
		{
			pairDatas_.clear();
			matchDatas_.clear();
			correspondGraph_.clear();
		}
		return ok;
	}

	bool ProcessorTex::runPairGeneration()
	{
		if (frameDatas_.empty())
		{
			std::cerr << "[stage:pairs] no frames prepared\n";
			return false;
		}
		if (!hasFeatures())
		{
			std::cerr << "[stage:pairs] features are required before pair generation\n";
			return false;
		}
		std::vector<FrameDataTexAbr *> frameDatas(frameDatas_.size(), nullptr);
		for (int i = 0; i < static_cast<int>(frameDatas_.size()); ++i)
			frameDatas[static_cast<size_t>(i)] = &frameDatas_[static_cast<size_t>(i)];
		pairDatas_.clear();
		if (!generatPairsTex(frameDatas, pairDatas_))
			return false;
		return pairDatas_.size() == frameDatas_.size();
	}

	bool ProcessorTex::runMatchingAndDump()
	{
		if (frameDatas_.empty())
		{
			std::cerr << "[stage:match] no frames prepared\n";
			return false;
		}
		if (pairDatas_.size() != frameDatas_.size())
		{
			std::cerr << "[stage:match] pair matrix is required before matching\n";
			return false;
		}
		if (!hasFeatures())
		{
			std::cerr << "[stage:match] features are required before matching\n";
			return false;
		}
		std::vector<FrameDataTexAbr *> frameDatas(frameDatas_.size(), nullptr);
		for (int i = 0; i < static_cast<int>(frameDatas_.size()); ++i)
			frameDatas[static_cast<size_t>(i)] = &frameDatas_[static_cast<size_t>(i)];
		std::vector<MatchDataTexAbr *> matchDatas;
		if (!matchFeaturesTex(frameDatas, pairDatas_, matchDatas))
			return false;
		dumpTex(frameDatas, matchDatas);
		return true;
	}

	bool ProcessorTex::filterFeatureMatchesFromText(
		const std::string &features_path,
		const std::string &rawmatches_path,
		const std::string &output_dir,
		COMMON_LYJ::CameraType camera_type)
	{
		COMMON_LYJ::Timer t;
		frameDatas_.clear();
		matchDatas_.clear();
		correspondGraph_ = COMMON_LYJ::CorrespondGraph();
		correspondGraph_.clear();

		if (!readFeatureText(features_path, frameDatas_, camera_type))
		{
			return false;
		}
		if (!readRawMatchText(rawmatches_path, static_cast<int>(frameDatas_.size()), matchDatas_))
		{
			return false;
		}

		std::vector<FrameDataTexAbr *> frame_ptrs(frameDatas_.size(), nullptr);
		for (int i = 0; i < static_cast<int>(frameDatas_.size()); ++i)
		{
			frame_ptrs[static_cast<size_t>(i)] = &frameDatas_[static_cast<size_t>(i)];
		}
		std::vector<MatchDataTexAbr *> match_ptrs(matchDatas_.size(), nullptr);
		for (int i = 0; i < static_cast<int>(matchDatas_.size()); ++i)
		{
			match_ptrs[static_cast<size_t>(i)] = &matchDatas_[static_cast<size_t>(i)];
		}

		filterMatches(parallel_, frame_ptrs, match_ptrs);
		correspondGraph_.generate(frameDatas_, matchDatas_);

		dumpTexToDirectory(frame_ptrs, match_ptrs, output_dir);

		const double tt = t.elapsed();
		std::cout << "[feature-match-text] filtered "
				  << matchDatas_.size() << " pairs from "
				  << features_path << " and " << rawmatches_path
				  << " cost: " << tt << " ms\n";
		return true;
	}

	bool ProcessorTex::reconstructTex(std::vector<FrameDataTexAbr *> &_frameDatas, const std::vector<MatchDataTexAbr *> &_matchDatas)
	{
		(void)_frameDatas;
		(void)_matchDatas;
		std::cout << "[reconstruct] skipped: feature, match, and relative-pose dump only\n";
		return true;
	}

	void ProcessorTex::dumpTex(const std::vector<FrameDataTexAbr *> &_frameDatas, const std::vector<MatchDataTexAbr *> &_matchDatas)
	{
		dumpTexToDirectory(_frameDatas, _matchDatas, options_.output_directory);
	}

	namespace
	{
		bool writeFeatureBinFromFrames(const std::vector<FrameDataTexAbr *> &_frameDatas, const std::string &path)
		{
			std::vector<FASTSFM_LYJ::FeatureFrameRecord> records(_frameDatas.size());
			for (size_t i = 0; i < _frameDatas.size(); ++i)
			{
				const FrameDataTex *frame = static_cast<const FrameDataTex *>(_frameDatas[i]);
				FASTSFM_LYJ::FeatureFrameRecord &record = records[i];
				record.id = static_cast<int>(i);
				if (frame == nullptr)
					continue;
				if (frame->cam)
				{
					record.width = frame->cam->wide();
					record.height = frame->cam->height();
					record.camera_model = frame->cam->getType() == COMMON_LYJ::FISHEYE ? "fisheye" : "pinhole";
					record.camera_params = frame->cam->parameters();
				}
				record.keypoints.reserve(frame->orbKeypoints.size());
				for (const cv::KeyPoint &keypoint : frame->orbKeypoints)
					record.keypoints.push_back(keypoint.pt);
			}
			return FASTSFM_LYJ::writeFeatureBin(path, records);
		}
	}

	void ProcessorTex::dumpTexToDirectory(
		const std::vector<FrameDataTexAbr *> &_frameDatas,
		const std::vector<MatchDataTexAbr *> &_matchDatas,
		const std::string &output_dir)
	{
		COMMON_LYJ::Timer t;
		namespace fs = std::filesystem;
		const int frameSz = static_cast<int>(_frameDatas.size());
		const int matchSz = static_cast<int>(_matchDatas.size());
		const std::string dump_dir = output_dir.empty() ? "tmp/" : output_dir;
		const fs::path dump_path(dump_dir);
		std::error_code ec;
		fs::create_directories(dump_path, ec);

		std::vector<FASTSFM_LYJ::FeatureFrameRecord> features(frameSz);
		for (int i = 0; i < frameSz; ++i)
		{
			const FrameDataTex *frame = static_cast<const FrameDataTex *>(_frameDatas[i]);
			FASTSFM_LYJ::FeatureFrameRecord &record = features[static_cast<size_t>(i)];
			record.id = i;
			if (frame == nullptr)
				continue;
			if (frame->cam)
			{
				record.width = frame->cam->wide();
				record.height = frame->cam->height();
				record.camera_model = frame->cam->getType() == COMMON_LYJ::FISHEYE ? "fisheye" : "pinhole";
				record.camera_params = frame->cam->parameters();
			}
			record.keypoints.reserve(frame->orbKeypoints.size());
			for (const cv::KeyPoint &keypoint : frame->orbKeypoints)
				record.keypoints.push_back(keypoint.pt);
		}

		std::vector<FASTSFM_LYJ::PairRecord> pairs;
		pairs.reserve(static_cast<size_t>(matchSz));
		std::vector<FASTSFM_LYJ::MatchPairRecord> matched;
		matched.reserve(static_cast<size_t>(matchSz));
		for (int i = 0; i < matchSz; ++i)
		{
			const MatchDataTex *match = static_cast<const MatchDataTex *>(_matchDatas[i]);
			if (match == nullptr)
				continue;
			uint32_t id1 = 0, id2 = 0;
			MatchDataAbr::uint64toTwoUint32(match->id, id1, id2);
			pairs.push_back({static_cast<int>(id1), static_cast<int>(id2)});
			if (match->orbMatches.size() < 80 || !match->orbInitialCandidate.valid)
				continue;
			FASTSFM_LYJ::MatchPairRecord record;
			record.id1 = static_cast<int>(id1);
			record.id2 = static_cast<int>(id2);
			record.model = match->orbInitialCandidate.model_type == 2 ? "homography" : "essential";
			for (size_t k = 0; k < match->orbMatches.size(); ++k)
			{
				if (match->orbMatchInliers[k] == 0)
					continue;
				record.matches.emplace_back(match->orbMatches[k].queryIdx, match->orbMatches[k].trainIdx);
			}
			matched.push_back(std::move(record));
		}

		std::string error;
		if (!FASTSFM_LYJ::writeFeatureBin((dump_path / "features.bin").string(), features, &error) ||
			!FASTSFM_LYJ::writePairBin((dump_path / "pairs.bin").string(), frameSz, pairs, &error) ||
			!FASTSFM_LYJ::writeMatchBin((dump_path / "matches.bin").string(), frameSz, matched, &error))
		{
			std::cerr << "[dump] failed to write stage bins to " << dump_dir << ": " << error << "\n";
			return;
		}
		std::cout << "[dump] wrote stage bins (features/pairs/matches) to " << dump_dir << "\n";
		double tt = t.elapsed();
		std::cout << "dump cost: " << tt << " ms" << std::endl;
	}

}
