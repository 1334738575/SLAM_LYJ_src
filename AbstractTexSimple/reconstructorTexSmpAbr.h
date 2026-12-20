#pragma once

#include "AbstractTexSimple/dataTexSmpAbr.h"
#include "Abstract/reconstructorAbr.h"

namespace SLAM_LYJ_Abstract
{

	class ReconstructorTexSmpAbr : public ReconstructorAbr
	{
	public:
		ReconstructorTexSmpAbr() {};

		virtual void reconstructTexSmp(const std::vector<FrameDataTexSmpAbr*>& _frameDatas, const std::vector<MatchDataTexSmpAbr*>& _matchDatas) = 0;

	protected:

	private:
		void reconstruct(const std::vector<FrameDataAbr*>& _frameDatas, const std::vector<MatchDataAbr*>& _matchDatas) override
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
			reconstructTexSmp(frameDatas, matchDatas);
		}
	};


}
