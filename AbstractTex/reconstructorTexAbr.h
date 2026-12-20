#pragma once

#include "AbstractTex/dataTexAbr.h"
#include "Abstract/reconstructorAbr.h"

namespace SLAM_LYJ_Abstract
{

	class ReconstructorTexAbr : public ReconstructorAbr
	{
	public:
		ReconstructorTexAbr(COMMON_LYJ::ThreadPool* _parallel = nullptr)
			:parallel_(_parallel)
		{};

		virtual void reconstructTex(const std::vector<FrameDataTexAbr*>& _frameDatas, const std::vector<MatchDataTexAbr*>& _matchDatas) = 0;

	protected:
		COMMON_LYJ::ThreadPool* parallel_ = nullptr;

	private:
		void reconstruct(const std::vector<FrameDataAbr*>& _frameDatas, const std::vector<MatchDataAbr*>& _matchDatas) override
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
			reconstructTex(frameDatas, matchDatas);
		}
	};


}
