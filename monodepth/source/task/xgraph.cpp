#include "xgraph.h"

// c++ .h
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// other libs .h
#include <absl/strings/match.h>
#include <fmt/core.h>

// sort from a-z
#include <aibase/source/base/aibase_time.h>
#include <aibase/source/base/log.h>
#include <aibase/source/base/type.h>
#include <aibase/source/xengine/nrnet_define.h>
#include <aibase/source/xgraph/xgraph.h>

namespace aisdk::task {
aisdk::algorithm::Status MonoDepthXGraph::PushRgbData(uint64_t timestamp, const cv::Mat input_image) {
    // we use microseconds in xgraph pipeline
    int64_t timestamp_micro = static_cast<int64_t>(timestamp / 1000);

    std::vector<aisdk::algorithm::Image> images;
    images.emplace_back(input_image);
    auto image_packet = xgraph::MakePacket<std::vector<aisdk::algorithm::Image>>(std::move(images));

    // 先登记需要缓存的stream帧信息
    bool push_failure = false;
    auto status = SetInputStreamCache(timestamp, timestamp_micro);
    if (status == algorithm::Status::SUCCESS) {
        // 这里根据stream输入的返回值做
        AISDK_LOG_TRACE("PushData raw={} micro={} ", timestamp, timestamp_micro);
        auto _status =
            m_calculator_graph->AddPacketToInputStream("image", image_packet.At(xgraph::Timestamp(timestamp_micro)));

        if (!_status.ok()) {
            AISDK_LOG_ERROR("MonoDepthXGraph::PushData image {}", _status.message().data());
            push_failure = true;
        }

        // 若push失败，清除cahce
        if (push_failure) {
            ClearInputStreamCache(timestamp_micro);
        }
    } else {
        push_failure = true;
    }

    AISDK_LOG_TRACE("MonoDepthXGraph::PushData raw_timestamp={} graph_stream_stamp={} push_failure={} !!!!", timestamp,
                    timestamp_micro, push_failure);
    if (push_failure) {
        return aisdk::algorithm::Status::FAILURE;
    }

    return aisdk::algorithm::Status::SUCCESS;
}

aisdk::algorithm::Status MonoDepthXGraph::PushYuvData(uint64_t timestamp, const NRYuvCameraFrameData& input_image) {
    // we use microseconds in xgraph pipeline
    int64_t timestamp_micro = static_cast<int64_t>(timestamp / 1000);

    auto image_packet = xgraph::MakePacket<NRYuvCameraFrameData>(std::move(input_image));

    // 先登记需要缓存的stream帧信息
    bool push_failure = false;
    auto status = SetInputStreamCache(timestamp, timestamp_micro);
    if (status == algorithm::Status::SUCCESS) {
        // 这里根据stream输入的返回值做
        AISDK_LOG_TRACE("PushData raw={} micro={} ", timestamp, timestamp_micro);
        auto _status =
            m_calculator_graph->AddPacketToInputStream("image", image_packet.At(xgraph::Timestamp(timestamp_micro)));

        if (!_status.ok()) {
            AISDK_LOG_ERROR("MonoDepthXGraph::PushData image {}", _status.message().data());
            push_failure = true;
        }

        // 若push失败，清除cahce
        if (push_failure) {
            ClearInputStreamCache(timestamp_micro);
        }
    } else {
        push_failure = true;
    }

    AISDK_LOG_TRACE("MonoDepthXGraph::PushData raw_timestamp={} graph_stream_stamp={} push_failure={} !!!!", timestamp,
                    timestamp_micro, push_failure);
    if (push_failure) {
        return aisdk::algorithm::Status::FAILURE;
    }

    return aisdk::algorithm::Status::SUCCESS;
}
}  // namespace aisdk::task
