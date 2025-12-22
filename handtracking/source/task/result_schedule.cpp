#include "result_schedule.h"

#include "handtracking/source/task/result_cache.h"

namespace aisdk::task {

void ResultSchedule::schedule() {
    while (true) {
        // 从result_cache_中获取结果
        HandResult result;
        ResultCache::GetInstance().peek(result);
        if (result.hand_data->size() > 0) {
            // 直接将结果回调出去
            ResultCallback125Fps(result.time_stamp, result.hand_data, result.hand_num);
        }

        // 无论有无结果，始终等待8ms再去查询result_cache_
        std::this_thread::sleep_for(std::chrono::milliseconds(8));
    }
}
}  // namespace aisdk::task