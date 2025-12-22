#include "result_schedule.h"

#include <aibase/source/base/log.h>

#include "handtracking/source/task/result_cache.h"

namespace aisdk::task {

ResultSchedule::ResultSchedule() { ResultCallback125Fps = nullptr; }

/// @brief 结果轮询线程
/// @note 轮询线程会一直调用，直到外部执行了stop_schedule()函数，才会退出
void ResultSchedule::schedule() {
    while (m_keep_running) {
        // 从result_cache_中获取最新结果，并直接回调出去
        HandResult result;
        ResultCache::GetInstance().front(result);

        // 如果查询到有结果，并且结果有效，直接将结果回调出去
        if ((ResultCallback125Fps) && (result.hand_data) && (result.hand_data->size() > 0)) {
            ResultCallback125Fps(result.time_stamp, result.hand_data, result.hand_num);
        }

        // 无论有无结果，始终等待m_check_time_diff ms再去查询result_cache_
        std::this_thread::sleep_for(std::chrono::milliseconds(m_check_time_diff));
    }
}

void ResultSchedule::start_schedule() { m_keep_running = true; }
void ResultSchedule::stop_schedule() { m_keep_running = false; }
}  // namespace aisdk::task