#pragma once

#include "Abstract/dataAbr.h"

namespace SLAM_LYJ_Abstract
{

	class ProcessorAbr
	{
	public:
		ProcessorAbr() {};
		virtual ~ProcessorAbr() = default;

		virtual bool extractFeatures(std::vector<FrameDataAbr*>& _frameDatas) = 0;
		virtual bool generatPairs(const std::vector<FrameDataAbr*>& _frameDatas, std::vector<std::vector<bool>>& _pairDatas) = 0;
		virtual bool matchFeatures(const std::vector<FrameDataAbr*>& _frameDatas, const std::vector<std::vector<bool>>& _pairDatas, std::vector<MatchDataAbr*>& _matchDatas) = 0;
		virtual bool reconstruct(std::vector<FrameDataAbr*>& _frameDatas, const std::vector<MatchDataAbr*>& _matchDatas) = 0;
		virtual void dump(const std::vector<FrameDataAbr*>& _frameDatas, const std::vector<MatchDataAbr*>& _matchDatas) = 0;

		virtual bool process(std::vector<FrameDataAbr*>& _frameDatas, std::vector<MatchDataAbr*>& _matchDatas)
		{
			if (!extractFeatures(_frameDatas))
				return false;
			std::vector<std::vector<bool>> pairDatas;
			if (!generatPairs(_frameDatas, pairDatas))
				return false;
			if (!matchFeatures(_frameDatas, pairDatas, _matchDatas))
				return false;
			dump(_frameDatas, _matchDatas);
			if (!reconstruct(_frameDatas, _matchDatas))
				return false;
			return true;
		};

	protected:
	};


}
