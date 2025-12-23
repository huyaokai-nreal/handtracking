#include "result_cache.h"

#include <aibase/source/base/log.h>

namespace aisdk::task {

/// @brief 批量插入数据到队列
/// @param batch 数据
void ResultCache::push_batch(const std::vector<HandResult>& batch) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (m_keep_running) {
        // 有新的数据进来，则认定历史数据无效，直接清空队列
        if (batch.size() > 0) {
            AISDK_LOG_TRACE("result_cache, push_batch, clean old data, batch[0].time_stamp[{}]", batch[0].time_stamp);
            std::queue<HandResult> empty;
            queue_.swap(empty);

            // 将新的数据添加到队列
            for (const auto& item : batch) {
                queue_.push(item);
            }
        }
    }
}

/// @brief 获取队列头元素
/// @param out_result 输出结果
/// @return true/false
bool ResultCache::try_pop(HandResult& out_result) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.empty()) return false;

    out_result = queue_.front();
    queue_.pop();
    return true;
}

/// @brief 检查队列是否为空
/// @return true/false
bool ResultCache::empty() {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.empty();
}

/// @brief 每次逻辑开始前的一些状态设置和内容处理
void ResultCache::start() {
    std::lock_guard<std::mutex> lock(mutex_);

    // 每次start的时候，先清空一遍，保证干净
    std::queue<HandResult> empty;
    queue_.swap(empty);

    m_keep_running = true;
    AISDK_LOG_INFO("start_cache");
}

/// @brief 每次状态结束时候的一些状态设置和内容处理
void ResultCache::stop() {
    std::lock_guard<std::mutex> lock(mutex_);

    // 先关闭状态，不允许新的数据进来，在进行清理
    m_keep_running = false;

    std::queue<HandResult> empty;
    queue_.swap(empty);
    AISDK_LOG_INFO("stop_cache");
}
}  // namespace aisdk::task