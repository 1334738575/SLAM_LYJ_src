#pragma once

#include "AbstractTexSimple/dataTexSmpAbr.h"
#include "Abstract/processorAbr.h"

namespace SLAM_LYJ_Abstract
{

	class ProcessorTexSmpAbr : public ProcessorAbr
	{
	public:
		ProcessorTexSmpAbr() {};

		virtual bool extractFeaturesTexSmp(std::vector<FrameDataTexSmpAbr*>& _frameDatas) = 0;
		virtual bool generatPairsTexSmp(const std::vector<FrameDataTexSmpAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas) = 0;
		virtual bool matchFeaturesTexSmp(const std::vector<FrameDataTexSmpAbr*>& _frameDatas, const std::vector<std::vector<bool>>& _pairDatas, std::vector<MatchDataTexSmpAbr*>& _matchDatas) = 0;
		virtual bool reconstructTexSmp(std::vector<FrameDataTexSmpAbr*>& _frameDatas, const std::vector<MatchDataTexSmpAbr*>& _matchDatas) = 0;
		virtual void dumpTexSmp(const std::vector<FrameDataTexSmpAbr*>& _frameDatas, const std::vector<MatchDataTexSmpAbr*>& _matchDatas) = 0;

		virtual bool processTexSmp(std::vector<FrameDataTexSmpAbr*>& _frameDatas, std::vector<MatchDataTexSmpAbr*>& _matchDatas)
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

	private:
		bool extractFeatures(std::vector<FrameDataAbr*>& _frameDatas) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexSmpAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexSmpAbr*>(_frameDatas[i]);
			}
			return extractFeaturesTexSmp(frameDatas);
		}
		bool generatPairs(const std::vector<FrameDataAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexSmpAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexSmpAbr*>(_frameDatas[i]);
			}
			return generatPairsTexSmp(frameDatas, _pairDatas);
		}
		bool matchFeatures(const std::vector<FrameDataAbr*>& _frameDatas, const std::vector<std::vector<bool>>& _pairDatas, std::vector<MatchDataAbr*>& _matchDatas) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexSmpAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexSmpAbr*>(_frameDatas[i]);
			}
			//int mSz = _matchDatas.size();
			//std::vector<MatchDataTexSmpAbr*> matchDatas(mSz, nullptr);
			//for (int i = 0; i < mSz; ++i)
			//{
			//	if (!_matchDatas[i]) continue;
			//	matchDatas[i] = static_cast<MatchDataTexSmpAbr*>(_matchDatas[i]);
			//}
			std::vector<MatchDataTexSmpAbr*> matchDatas;
			bool ret = matchFeaturesTexSmp(frameDatas, _pairDatas, matchDatas);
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
			std::vector<FrameDataTexSmpAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexSmpAbr*>(_frameDatas[i]);
			}
			int mSz = _matchDatas.size();
			std::vector<MatchDataTexSmpAbr*> matchDatas(mSz, nullptr);
			for (int i = 0; i < mSz; ++i)
			{
				if (!_matchDatas[i]) continue;
				matchDatas[i] = static_cast<MatchDataTexSmpAbr*>(_matchDatas[i]);
			}
			return reconstructTexSmp(frameDatas, matchDatas);
		}
		void dump(const std::vector<FrameDataAbr*>& _frameDatas, const std::vector<MatchDataAbr*>& _matchDatas) override
		{
			int fSz = _frameDatas.size();
			std::vector<FrameDataTexSmpAbr*> frameDatas(fSz, nullptr);
			for (int i = 0; i < fSz; ++i)
			{
				if (!_frameDatas[i]) continue;
				frameDatas[i] = static_cast<FrameDataTexSmpAbr*>(_frameDatas[i]);
			}
			int mSz = _matchDatas.size();
			std::vector<MatchDataTexSmpAbr*> matchDatas(mSz, nullptr);
			for (int i = 0; i < mSz; ++i)
			{
				if (!_matchDatas[i]) continue;
				matchDatas[i] = static_cast<MatchDataTexSmpAbr*>(_matchDatas[i]);
			}
			dumpTexSmp(frameDatas, matchDatas);
		}

	};


}
