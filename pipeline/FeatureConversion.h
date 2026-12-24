#pragma once

#include "pipeline/FastSfmPipeline.h"
#include "extractor/extractorTex.h"

namespace FASTSFM_LYJ
{
    inline SLAM_LYJ_Tex::FeatureType toTexFeature(FeatureBackend backend)
    {
        switch (backend)
        {
        case FeatureBackend::AlikedT16:
            return SLAM_LYJ_Tex::FeatureType::AlikedT16;
        case FeatureBackend::AlikedN16:
            return SLAM_LYJ_Tex::FeatureType::AlikedN16;
        case FeatureBackend::Orb:
            return SLAM_LYJ_Tex::FeatureType::Orb;
        case FeatureBackend::SiftGpu:
            return SLAM_LYJ_Tex::FeatureType::SiftGpu;
        case FeatureBackend::Sift:
        default:
            return SLAM_LYJ_Tex::FeatureType::Sift;
        }
    }

    inline SLAM_LYJ_Tex::DescriptorType toTexDescriptor(DescriptorBackend backend)
    {
        switch (backend)
        {
        case DescriptorBackend::Sift:
            return SLAM_LYJ_Tex::DescriptorType::Sift;
        case DescriptorBackend::Orb:
            return SLAM_LYJ_Tex::DescriptorType::Orb;
        case DescriptorBackend::Auto:
        default:
            return SLAM_LYJ_Tex::DescriptorType::Auto;
        }
    }
}
