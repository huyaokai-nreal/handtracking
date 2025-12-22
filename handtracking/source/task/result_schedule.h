#pragma once

#include <atomic>
#include <iostream>
#include <memory>
#include <vector>

#include "handtracking/interface/nr_perception_hand_tracking.h"

namespace aisdk::task {

// 线程安全的队列
class ResultSchedule {
   public:
    ResultSchedule();
    void schedule();

    void start_schedule();
    void stop_schedule();

    // 回调函数，返回结果
    int (*ResultCallback125Fps)(uint64_t hmd_time_nano, std::shared_ptr<std::vector<HandData>> out_hand_array,
                                uint32_t hand_num);

   private:
    std::atomic<bool> m_keep_running;  // 控制循环运行的标志
    int m_check_time_diff = 8;         // 检查时间差，单位为ms
};
}  // namespace aisdk::task