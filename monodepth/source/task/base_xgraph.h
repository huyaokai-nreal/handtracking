#pragma once
#include <aibase/source/xgraph/xgraph.h>

// c++ .h
#include <aibase/interface/channel/nr_plugin_yuv_camera_types.h>
#include <aibase/source/base/aibase_time.h>
#include <aibase/source/xengine/nrnet_define.h>

#include <cstdint>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "nrcore_pipeline.h"

namespace aisdk::task {

// 全局常量：全局缓存深度的最大和最小限制值
// 用于限制多输出分组的缓存数量，防止内存占用过多或过少
constexpr int BASEXGRAPH_MAX_GLOBALCACHEDEPTH = 900;  // 最大缓存深度
constexpr int BASEXGRAPH_MIN_GLOBALCACHEDEPTH = 30;   // 最小缓存深度

// 枚举：FIFO 缓存清理策略
// 描述在缓存已满时，如何处理新的数据
enum class FIFOStrategy {
    FIFO_FULL_LOOP_COVER = 0,  // 循环覆盖：丢掉最旧的数据，用新数据覆盖
    FIFO_FULL_DROP = 1,        // 丢弃新数据：缓存已满时直接舍弃新来的数据
    FIFO_FULL_BLOCK = 2,       // 阻塞等待：缓存已满时阻塞直到有空间
};

// 缓存清理策略结构体
// 绑定了具体的清理方式和最大缓存深度
struct StreamCacheCleanStrategy {
    FIFOStrategy clean_policy;  // 缓存清理策略
    uint32_t max_depth;         // 最大缓存深度限制
};

// 流缓存结构体
// 保存一帧（或一组帧）在推理过程中的数据和元信息
class StreamCache {
   public:
    std::mutex m_lock;                           // 线程锁，保护该缓存对象的并发访问
    uint64_t raw_timestamp;                      // 原始输入数据的时间戳
    uint32_t m_output_packs_sum;                 // 当前缓存中已收集到的输出包数量
    uint64_t sync_bitmap;                        // 同步标记位图，标记该缓存与其他输出的同步关系
    std::vector<xgraph::Packet> m_output_packs;  // 存储该帧对应的所有输出数据包
    std::shared_ptr<aisdk::base::NaiveTimer> m_stream_time;  // 流处理计时器，用于性能测量或超时控制
};

// 帧状态枚举
// 描述一帧在整个推理流程中的状态变化
enum class FrameState {
    INIT = 0,                                 // 初始状态
    MEM_FULL_DROP = 1,                        // 内存已满，丢弃该帧
    PUSH_XGRAPH_WAIT_RESULT = 2,              // 已推入Graph，等待推理结果
    PUSH_XGRAPH_FAILURE = 3,                  // 推入Graph失败
    XGRAPH_FLOWCTROL_DROP = 4,                // 因流控被Graph丢弃
    CALCULATOR_HADNTRACKING_DETECT_DROP = 5,  // 手部检测节点丢弃
    XGRAPH_RESULT_FINISH = 6,                 // 推理结果生成完成
    OUTPUT_CACHE_FULL_DROP = 7,               // 输出缓存已满，丢弃结果
    GET_RESULT_FINISH = 8,                    // 已被取出结果
};

// BaseXGraph 类
// 是推理pipeline（PipeGraphImpl）的一个具体实现，封装了多输出同步、缓存管理、推理结果回收等功能
class BaseXGraph : public PipeGraphImpl {
   public:
    BaseXGraph() : PipeGraphImpl() { ResultCallback = nullptr; }
    virtual ~BaseXGraph();

    virtual aisdk::algorithm::Status Init(aisdk::xengine::DlSymFuncs& funcs, aisdk::xengine::PipelineConfig& config,
                                          std::string mode) override;

    aisdk::algorithm::Status Start(std::string mode) override;
    aisdk::algorithm::Status Stop() override;

    // 设置多输出之间的同步策略和分组策略
    void SetMultipleOutputSync(std::vector<uint64_t>& order_sync_bitmaps, std::vector<uint64_t>& order_groud_index);

    // 设置多输出分组的缓存删除策略
    void SetMultipleOutputCleanStrategy(std::vector<StreamCacheCleanStrategy>& groud_clean_policy);

    // 登记已经push到grapgh中的输入流（记录时间戳）
    aisdk::algorithm::Status SetInputStreamCache(uint64_t raw_timestamp, int64_t graph_stream_stamp);

    // 当Graph推流失败时，删除之前登记的输入流
    aisdk::algorithm::Status ClearInputStreamCache(int64_t graph_stream_stamp);

    // 获取某个分组的最新输出缓存
    // reuse=true 表示取出后缓存不删除，可重复使用
    std::shared_ptr<StreamCache> GetOutputStreamCache(uint64_t groud_index, bool reuse = true);

    std::vector<std::string>& GetInputStreamName() { return m_input_stream_name; }
    std::vector<std::string>& GetOutputStreamName() { return m_output_stream_name; }
    std::unique_ptr<xgraph::CalculatorGraph> m_calculator_graph;

    // 回调函数，返回结果
    int (*ResultCallback)(const unsigned long& result, u_int64_t time_stamp);

   private:
    // 清理超出容量的缓存帧
    bool CleanupExcessInferenceCache(int64_t graph_stream_stamp);

    // 清理时间戳早于graph_stream_stamp推理缓存
    bool RemoveOldInferenceCache(int64_t graph_stream_stamp);

    // 将超过缓存限制的最旧StreamCache移除
    bool MoveOutputCache(std::shared_ptr<StreamCache>& stream, uint64_t groud_index, bool move, bool shared);

    // Graph内部回调：将多输出的Packet合并到对应的StreamCache中
    bool CallBackInferenceResult(const xgraph::Packet& packet, int64_t output_packs_order);

    // 标志Graph是否已启动
    std::atomic_bool graph_started = false;

    // 输入流和输出流名称列表
    std::vector<std::string> m_input_stream_name;
    std::vector<std::string> m_output_stream_name;

    // 推理缓存锁和映射表
    std::mutex m_inference_lock;
    std::map<int64_t, std::shared_ptr<StreamCache>> m_inference_stream_cache;

    // 输出缓存管理
    std::mutex m_output_lock;

    // 每个输出和其他输出的同步关系，bitmaps表示
    std::vector<uint64_t> m_output_order_sync_bitmaps;

    // 每个输出的分组编号
    std::vector<uint64_t> m_output_order_groud_index;

    // 输出缓存分组（list存储，保证按时间顺序管理）
    std::vector<std::list<std::shared_ptr<StreamCache>>> m_output_stream_groud_cache;

    // 每个输出分组的缓存清理策略
    std::vector<StreamCacheCleanStrategy> m_output_stream_groud_clean_policy;
};

}  // namespace aisdk::task
