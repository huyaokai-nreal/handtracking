#pragma once

#include <iostream>
#include <memory>
#include <mutex>
#include <queue>

#include "handtracking/interface/nr_perception_hand_tracking.h"

namespace aisdk::task {

// 手势预测数据结构
struct HandResult {
    std::shared_ptr<std::vector<HandData>> hand_data = nullptr;
    int hand_num = -1;
    uint64_t time_stamp = 0;  // 这条结果对应的时间戳
    int result_index = -1;    // 属于第几帧的预测结果
};

// 线程安全的队列
class ResultCache {
   public:
    // 获取唯一实例的静态方法
    static ResultCache& GetInstance() {
        static ResultCache instance;
        return instance;
    }

    // 删除拷贝构造和赋值操作，防止意外复制
    ResultCache(const ResultCache&) = delete;
    ResultCache& operator=(const ResultCache&) = delete;

    void push_batch(const std::vector<HandResult>& batch);
    bool try_pop(HandResult& out_result);
    bool empty();

    void start();
    void stop();

   private:
    // 私有构造函数，禁止外部 new
    ResultCache() = default;

    std::queue<HandResult> queue_;
    bool m_keep_running;
    std::mutex mutex_;
};
}  // namespace aisdk::task