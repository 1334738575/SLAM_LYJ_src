#pragma once

#include "extractor/extractorTex.h"
#include <iostream>
#include <string>

namespace FASTSFM_LYJ
{
    inline bool parseFeatureType(const std::string& value, SLAM_LYJ_Tex::FeatureType& result)
    {
        if (value == "sift")
            result = SLAM_LYJ_Tex::FeatureType::Sift;
        else if (value == "siftgpu")
            result = SLAM_LYJ_Tex::FeatureType::SiftGpu;
        else if (value == "orb")
            result = SLAM_LYJ_Tex::FeatureType::Orb;
        else if (value == "aliked" || value == "aliked-t16")
            result = SLAM_LYJ_Tex::FeatureType::AlikedT16;
        else if (value == "aliked-n16")
            result = SLAM_LYJ_Tex::FeatureType::AlikedN16;
        else
        {
            std::cerr << "[main] --feature expects sift, siftgpu, orb, aliked-t16 or aliked-n16\n";
            return false;
        }
        return true;
    }

    inline bool parseDescriptorType(const std::string& value, SLAM_LYJ_Tex::DescriptorType& result)
    {
        if (value == "auto")
            result = SLAM_LYJ_Tex::DescriptorType::Auto;
        else if (value == "sift")
            result = SLAM_LYJ_Tex::DescriptorType::Sift;
        else if (value == "orb")
            result = SLAM_LYJ_Tex::DescriptorType::Orb;
        else
        {
            std::cerr << "[main] --descriptor must be 'auto', 'sift', or 'orb'\n";
            return false;
        }
        return true;
    }
}
