#pragma once

#include <aibase/source/base/log.h>
#include <aibase/source/xengine/nr_model_mgr.h>
#include <aibase/source/xengine/nrcore_define.h>
#include <aibase/source/xengine/nrhal_capi_symbol.h>

#include "handtracking/interface/nr_perception_hand_tracking.h"

namespace aisdk::task {

// 线程安全的队列
class ResultSchedule {
   public:
    void schedule();

    // 回调函数，返回结果
    int (*ResultCallback125Fps)(uint64_t hmd_time_nano, std::shared_ptr<std::vector<HandData>> out_hand_array,
                                uint32_t hand_num);
};
}  // namespace aisdk::task