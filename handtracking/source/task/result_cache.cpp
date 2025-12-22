#include "result_cache.h"

namespace aisdk::task {

void ResultCache::push_batch(const std::vector<HandResult>& batch) {
    std::lock_guard<std::mutex> lock(mutex_);
    // 清空队列
    queue_ = std::queue<HandResult>();

    // 将新的数据添加到队列
    for (const auto& item : batch) {
        queue_.push(item);
    }
}

// 查看队头（不删除）
bool ResultCache::peek(HandResult& out_result) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.empty()) return false;
    out_result = queue_.front();
    return true;
}

// 弹出队头
void ResultCache::pop() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!queue_.empty()) {
        queue_.pop();
    }
}

// 检查队列是否为空
bool ResultCache::empty() {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.empty();
}
}  // namespace aisdk::task