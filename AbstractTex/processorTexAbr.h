#pragma once

#include "AbstractTex/dataTexAbr.h"
#include "Abstract/processorAbr.h"

namespace SLAM_LYJ_Abstract
{

	class ProcessorTexAbr : public ProcessorAbr
	{
	public:
		ProcessorTexAbr(COMMON_LYJ::ThreadPool* _parallel = nullptr)
			:parallel_(_parallel)
		{};

		virtual bool extractFeaturesTex(std::vector<FrameDataTexAbr*>& _frameDatas) = 0;
		virtual bool generatPairsTex(const std::vector<FrameDataTexAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas) = 0;
		virtual bool matchFeaturesTex(const std::vector<FrameDataTexAbr*>& _frameDatas, const std::vector<std::vector<bool>>& _pairDatas, std::vector<MatchDataTexAbr*>& _matchDatas) = 0;
		virtual bool reconstructTex(std::vector<FrameDataTexAbr*>& _frameDatas, const std::vector<MatchDataTexAbr*>& _matchDatas) = 0;
		virtual void dumpTex(const std::vector<FrameDataTexAbr*>& _frameDatas, const std::vector<MatchDataTexAbr*>& _matchDatas) = 0;

		virtual bool processTex(std::vector<FrameDataTexAbr*>& _frameDatas, std::vector<MatchDataTexAbr*>& _matchDatas)
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataAbr*>(_frameDatas[i]);
			}
			int mSz = _matchDatas.size();
			std::vector<MatchDataAbr*> matchDatas(mSz, nullptr);
			for (int i = 0; i < mSz; ++i)
			{
				if (!_matchDatas[i]) continue;
				matchDatas[i] = static_cast<MatchDataAbr*>(_matchDatas[i]);
			}
			return process(frameDatas, matchDatas);
		}

	protected:
		COMMON_LYJ::ThreadPool* parallel_ = nullptr;

	private:
		bool extractFeatures(std::vector<FrameDataAbr*>& _frameDatas) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexAbr*>(_frameDatas[i]);
			}
			return extractFeaturesTex(frameDatas);
		}
		bool generatPairs(const std::vector<FrameDataAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexAbr*>(_frameDatas[i]);
			}
			return generatPairsTex(frameDatas, _pairDatas);
		}
		bool matchFeatures(const std::vector<FrameDataAbr*>& _frameDatas, const std::vector<std::vector<bool>>& _pairDatas, std::vector<MatchDataAbr*>& _matchDatas) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexAbr*>(_frameDatas[i]);
			}
			//int mSz = _matchDatas.size();
			//std::vector<MatchDataTexAbr*> matchDatas(mSz, nullptr);
			//for (int i = 0; i < mSz; ++i)
			//{
			//	if (!_matchDatas[i]) continue;
			//	matchDatas[i] = static_cast<MatchDataTexAbr*>(_matchDatas[i]);
			//}
			std::vector<MatchDataTexAbr*> matchDatas;
			bool ret = matchFeaturesTex(frameDatas, _pairDatas, matchDatas);
			if (!ret)
				return false;
			int mSz = matchDatas.size();
			_matchDatas.resize(mSz, nullptr);
			for (int i = 0; i < mSz; ++i)
			{
				if (!matchDatas[i]) continue;
				_matchDatas[i] = static_cast<MatchDataAbr*>(matchDatas[i]);
			}
			return true;
		}
		bool reconstruct(std::vector<FrameDataAbr*>& _frameDatas, const std::vector<MatchDataAbr*>& _matchDatas) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexAbr*>(_frameDatas[i]);
			}
			int mSz = _matchDatas.size();
			std::vector<MatchDataTexAbr*> matchDatas(mSz, nullptr);
			for (int i = 0; i < mSz; ++i)
			{
				if (!_matchDatas[i]) continue;
				matchDatas[i] = static_cast<MatchDataTexAbr*>(_matchDatas[i]);
			}
			return reconstructTex(frameDatas, matchDatas);
		}
		void dump(const std::vector<FrameDataAbr*>& _frameDatas, const std::vector<MatchDataAbr*>& _matchDatas) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexAbr*>(_frameDatas[i]);
			}
			int mSz = _matchDatas.size();
			std::vector<MatchDataTexAbr*> matchDatas(mSz, nullptr);
			for (int i = 0; i < mSz; ++i)
			{
				if (!_matchDatas[i]) continue;
				matchDatas[i] = static_cast<MatchDataTexAbr*>(_matchDatas[i]);
			}
			dumpTex(frameDatas, matchDatas);
		}

	};


}
