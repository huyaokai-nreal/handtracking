#pragma once

#include <cstdint>

#include "base_xgraph.h"

namespace aisdk::task {

class MonoDepthXGraph : public BaseXGraph {
   public:
    algorithm::Status PushRgbData(uint64_t timestamp, const cv::Mat input_image);
    algorithm::Status PushYuvData(uint64_t timestamp, const NRYuvCameraFrameData& input_image);
};

}  // namespace aisdk::task
