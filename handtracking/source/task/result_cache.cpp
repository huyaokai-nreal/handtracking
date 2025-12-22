#include "result_cache.h"

#include <aibase/source/base/log.h>

namespace aisdk::task {

/// @brief 批量插入数据到队列
/// @param batch 数据
void ResultCache::push_batch(const std::vector<HandResult>& batch) {
    std::lock_guard<std::mutex> lock(mutex_);
    // 先清空队列，有新的数据进来，历史数据认为无效
    queue_ = std::queue<HandResult>();

    // 将新的数据添加到队列
    for (const auto& item : batch) {
        queue_.push(item);
    }
}

/// @brief 获取队列头元素
/// @param out_result 输出结果
/// @return true/false
bool ResultCache::front(HandResult& out_result) {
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
}  // namespace aisdk::task