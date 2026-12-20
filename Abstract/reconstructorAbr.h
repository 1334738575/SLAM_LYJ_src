#pragma once

#include "Abstract/dataAbr.h"

namespace SLAM_LYJ_Abstract
{

	class ReconstructorAbr
	{
	public:
		ReconstructorAbr() {};
		virtual ~ReconstructorAbr() = default;

		virtual void reconstruct(const std::vector<FrameDataAbr*>& _frameDatas, const std::vector<MatchDataAbr*>& _matchDatas) = 0;

	protected:
	};


}
