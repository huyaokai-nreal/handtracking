#include "base_xgraph.h"

#include <absl/strings/str_split.h>
#include <absl/strings/string_view.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "handtracking/source/common/nrcore_define.h"
#include "handtracking/source/common/nrnet_define.h"
#include <aibase/source/base/camera_model.h>
#include <aibase/source/base/log.h>
#include <aibase/source/base/set_cpu_affinity.h>
#include <aibase/source/xgraph/xgraph.h>
#include "handtracking_calculators_register.h"

#define MP_RETURN_IF_ERROR_WITH_LOG(expr)              \
    do {                                               \
        const ::absl::Status _status = (expr);         \
        if (!_status.ok()) {                           \
            AISDK_LOG_ERROR(_status.message().data()); \
            return aisdk::algorithm::Status::FAILURE;  \
        }                                              \
    } while (0)

namespace aisdk::task {

aisdk::algorithm::CamInfo ConvertCameraInfo(aisdk::algorithm::CameraParams cam_info) {
    auto &cam_param = cam_info.m_params;
    aisdk::algorithm::CamInfo input_cam_info;
    // 1. cvL_T_cvR
    Eigen::Isometry3f glL_T_glR = Eigen::Isometry3f::Identity();
    // 2. 左目内参 lcam_intrinsics
    cv::Mat l_K = cv::Mat::eye(3, 3, CV_32FC1);
    l_K.at<float>(0, 0) = cam_param["cam_l_fc"][0];
    l_K.at<float>(1, 1) = cam_param["cam_l_fc"][1];
    l_K.at<float>(0, 2) = cam_param["cam_l_cc"][0];
    l_K.at<float>(1, 2) = cam_param["cam_l_cc"][1];
    input_cam_info.lcam_intrinsics = l_K;
    // 4. 全部按照最多的参数存储
    input_cam_info.lcam_dist_coeffs = cv::Mat::eye(1, 12, CV_32FC1);
    for (uint32_t k = 0; k < cam_param["cam_l_kc"].size(); k++) {
        input_cam_info.lcam_dist_coeffs.at<float>(0, k) = cam_param["cam_l_kc"][k];
    }
    input_cam_info.lcam_valid = true;
    if (cam_info.m_nr_cameras == 2) {
        input_cam_info.rcam_valid = true;
        glL_T_glR.rotate(Eigen::Quaternionf(cam_param["glL_R_glR"][0], cam_param["glL_R_glR"][1],
                                            cam_param["glL_R_glR"][2], cam_param["glL_R_glR"][3]));
        // TODO: 后面处理一下输入是cv系的问题
        glL_T_glR.pretranslate(
            Eigen::Vector3f(cam_param["glL_t_glR"][0], cam_param["glL_t_glR"][1], cam_param["glL_t_glR"][2]));
        // 输入是GL系
        input_cam_info.generate_method = (int)cam_param["generate_method"][0];
        Eigen::Matrix3f gl_R_cv;
        if (1 == input_cam_info.generate_method) {
            gl_R_cv << 1, 0, 0, 0, -1, 0, 0, 0, -1;
        } else {
            gl_R_cv << 1, 0, 0, 0, 1, 0, 0, 0, 1;
        }
        Eigen::Isometry3f gl_T_cv = Eigen::Isometry3f::Identity();
        gl_T_cv.rotate(gl_R_cv);
        input_cam_info.cvL_T_cvR = gl_T_cv * glL_T_glR * gl_T_cv;
        // 3. 右目内参 rcam_intrinsics
        cv::Mat r_K = cv::Mat::eye(3, 3, CV_32FC1);
        r_K.at<float>(0, 0) = cam_param["cam_r_fc"][0];
        r_K.at<float>(1, 1) = cam_param["cam_r_fc"][1];
        r_K.at<float>(0, 2) = cam_param["cam_r_cc"][0];
        r_K.at<float>(1, 2) = cam_param["cam_r_cc"][1];
        input_cam_info.rcam_intrinsics = r_K;
        input_cam_info.rcam_dist_coeffs = cv::Mat::eye(1, 12, CV_32FC1);
        for (uint32_t k = 0; k < cam_param["cam_r_kc"].size(); k++) {
            input_cam_info.rcam_dist_coeffs.at<float>(0, k) = cam_param["cam_r_kc"][k];
        }
    }
    input_cam_info.camera_type = (int)cam_param["camera_model"][0];
    input_cam_info.video_width = (uint32_t)cam_param["cam_resolution"][0];
    input_cam_info.video_height = (uint32_t)cam_param["cam_resolution"][1];
    return input_cam_info;
}

std::vector<std::shared_ptr<aisdk::base::BaseCameraModel>> format_pinhole_camera_model(
    const aisdk::algorithm::CamInfo &cam_info) {
    std::vector<std::shared_ptr<aisdk::base::BaseCameraModel>> cameras;
    if (cam_info.lcam_valid) {
        // lcam
        aisdk::base::CameraIntrinsics intrinsics_lcam{
            cam_info.lcam_intrinsics.at<float>(0, 0), cam_info.lcam_intrinsics.at<float>(1, 1),
            cam_info.lcam_intrinsics.at<float>(0, 2), cam_info.lcam_intrinsics.at<float>(1, 2)};
        aisdk::base::OpenCVPinholeCameraDistortion distortion_lcam{
            cam_info.lcam_dist_coeffs.at<float>(0, 0), cam_info.lcam_dist_coeffs.at<float>(0, 1),
            cam_info.lcam_dist_coeffs.at<float>(0, 2), cam_info.lcam_dist_coeffs.at<float>(0, 3),
            cam_info.lcam_dist_coeffs.at<float>(0, 4)};
        auto lcam_model = std::make_shared<aisdk::base::OpenCVPinholeCameraModel>(
            intrinsics_lcam, distortion_lcam, Eigen::Isometry3f::Identity(),
            static_cast<aisdk::base::CameraType>(cam_info.camera_type), cam_info.video_width, cam_info.video_height);
        cameras.push_back(lcam_model);
    }

    if (cam_info.rcam_valid) {
        // rcam
        aisdk::base::CameraIntrinsics intrinsics_rcam{
            cam_info.rcam_intrinsics.at<float>(0, 0), cam_info.rcam_intrinsics.at<float>(1, 1),
            cam_info.rcam_intrinsics.at<float>(0, 2), cam_info.rcam_intrinsics.at<float>(1, 2)};
        aisdk::base::OpenCVPinholeCameraDistortion distortion_rcam{
            cam_info.rcam_dist_coeffs.at<float>(0, 0), cam_info.rcam_dist_coeffs.at<float>(0, 1),
            cam_info.rcam_dist_coeffs.at<float>(0, 2), cam_info.rcam_dist_coeffs.at<float>(0, 3),
            cam_info.rcam_dist_coeffs.at<float>(0, 4)};
        auto rcam_model = std::make_shared<aisdk::base::OpenCVPinholeCameraModel>(
            intrinsics_rcam, distortion_rcam, cam_info.cvL_T_cvR,
            static_cast<aisdk::base::CameraType>(cam_info.camera_type), cam_info.video_width, cam_info.video_height);
        cameras.push_back(rcam_model);
    }

    return cameras;
}
std::vector<std::shared_ptr<aisdk::base::BaseCameraModel>> format_opencv_fisheye_camera_model(
    const aisdk::algorithm::CamInfo &cam_info) {
    // lcam
    aisdk::base::CameraIntrinsics intrinsics_lcam{
        cam_info.lcam_intrinsics.at<float>(0, 0), cam_info.lcam_intrinsics.at<float>(1, 1),
        cam_info.lcam_intrinsics.at<float>(0, 2), cam_info.lcam_intrinsics.at<float>(1, 2)};
    aisdk::base::OpenCVFisheyeCameraDistortion distortion_lcam{
        cam_info.lcam_dist_coeffs.at<float>(0, 0),
        cam_info.lcam_dist_coeffs.at<float>(0, 1),
        cam_info.lcam_dist_coeffs.at<float>(0, 2),
        cam_info.lcam_dist_coeffs.at<float>(0, 3),
    };
    auto lcam_model = std::make_shared<aisdk::base::OpenCVFisheyeCameraModel>(
        intrinsics_lcam, distortion_lcam, Eigen::Isometry3f::Identity(),
        static_cast<aisdk::base::CameraType>(cam_info.camera_type), cam_info.video_width, cam_info.video_height);

    // rcam
    aisdk::base::CameraIntrinsics intrinsics_rcam{
        cam_info.rcam_intrinsics.at<float>(0, 0), cam_info.rcam_intrinsics.at<float>(1, 1),
        cam_info.rcam_intrinsics.at<float>(0, 2), cam_info.rcam_intrinsics.at<float>(1, 2)};
    aisdk::base::OpenCVFisheyeCameraDistortion distortion_rcam{
        cam_info.rcam_dist_coeffs.at<float>(0, 0),
        cam_info.rcam_dist_coeffs.at<float>(0, 1),
        cam_info.rcam_dist_coeffs.at<float>(0, 2),
        cam_info.rcam_dist_coeffs.at<float>(0, 3),
    };
    auto rcam_model = std::make_shared<aisdk::base::OpenCVFisheyeCameraModel>(
        intrinsics_rcam, distortion_rcam, cam_info.cvL_T_cvR,
        static_cast<aisdk::base::CameraType>(cam_info.camera_type), cam_info.video_width, cam_info.video_height);

    return {lcam_model, rcam_model};
}

std::vector<std::shared_ptr<aisdk::base::BaseCameraModel>> format_fisheye624_camera_model(
    const aisdk::algorithm::CamInfo &cam_info) {
    // lcam
    aisdk::base::CameraIntrinsics intrinsics_lcam{
        cam_info.lcam_intrinsics.at<float>(0, 0), cam_info.lcam_intrinsics.at<float>(1, 1),
        cam_info.lcam_intrinsics.at<float>(0, 2), cam_info.lcam_intrinsics.at<float>(1, 2)};
    aisdk::base::Fisheye624CameraDistortion distortion_lcam{
        cam_info.lcam_dist_coeffs.at<float>(0, 0),  cam_info.lcam_dist_coeffs.at<float>(0, 1),
        cam_info.lcam_dist_coeffs.at<float>(0, 2),  cam_info.lcam_dist_coeffs.at<float>(0, 3),
        cam_info.lcam_dist_coeffs.at<float>(0, 4),  cam_info.lcam_dist_coeffs.at<float>(0, 5),
        cam_info.lcam_dist_coeffs.at<float>(0, 6),  cam_info.lcam_dist_coeffs.at<float>(0, 7),
        cam_info.lcam_dist_coeffs.at<float>(0, 8),  cam_info.lcam_dist_coeffs.at<float>(0, 9),
        cam_info.lcam_dist_coeffs.at<float>(0, 10), cam_info.lcam_dist_coeffs.at<float>(0, 11)};
    auto lcam_model = std::make_shared<aisdk::base::Fisheye624CameraModel>(
        intrinsics_lcam, distortion_lcam, Eigen::Isometry3f::Identity(),
        static_cast<aisdk::base::CameraType>(cam_info.camera_type), cam_info.video_width, cam_info.video_height);

    // rcam
    aisdk::base::CameraIntrinsics intrinsics_rcam{
        cam_info.rcam_intrinsics.at<float>(0, 0), cam_info.rcam_intrinsics.at<float>(1, 1),
        cam_info.rcam_intrinsics.at<float>(0, 2), cam_info.rcam_intrinsics.at<float>(1, 2)};
    aisdk::base::Fisheye624CameraDistortion distortion_rcam{
        cam_info.rcam_dist_coeffs.at<float>(0, 0),  cam_info.rcam_dist_coeffs.at<float>(0, 1),
        cam_info.rcam_dist_coeffs.at<float>(0, 2),  cam_info.rcam_dist_coeffs.at<float>(0, 3),
        cam_info.rcam_dist_coeffs.at<float>(0, 4),  cam_info.rcam_dist_coeffs.at<float>(0, 5),
        cam_info.rcam_dist_coeffs.at<float>(0, 6),  cam_info.rcam_dist_coeffs.at<float>(0, 7),
        cam_info.rcam_dist_coeffs.at<float>(0, 8),  cam_info.rcam_dist_coeffs.at<float>(0, 9),
        cam_info.rcam_dist_coeffs.at<float>(0, 10), cam_info.rcam_dist_coeffs.at<float>(0, 11)};
    auto rcam_model = std::make_shared<aisdk::base::Fisheye624CameraModel>(
        intrinsics_rcam, distortion_rcam, cam_info.cvL_T_cvR,
        static_cast<aisdk::base::CameraType>(cam_info.camera_type), cam_info.video_width, cam_info.video_height);

    return {lcam_model, rcam_model};
}

std::vector<std::shared_ptr<aisdk::base::BaseCameraModel>> ConvertCameraModel(
    const aisdk::algorithm::CamInfo &cam_info) {
    std::vector<std::shared_ptr<aisdk::base::BaseCameraModel>> camera_model;
    if (cam_info.camera_type == 1) {  // ella pinhole
        AISDK_LOG_TRACE("BaseXGraph::Init use pinhole camera model");
        camera_model = format_pinhole_camera_model(cam_info);
    } else if (cam_info.camera_type == 2) {
        AISDK_LOG_TRACE("BaseXGraph::Init use fisheye camera model");
        camera_model = format_opencv_fisheye_camera_model(cam_info);
    } else if (cam_info.camera_type == 3) {  // flora fisheye624
        AISDK_LOG_TRACE("BaseXGraph::Init use fisheye624 camera model");
        camera_model = format_fisheye624_camera_model(cam_info);
    } else {
        AISDK_LOG_WARN("Not Support camera_type = {}", cam_info.camera_type);
    }
    return camera_model;
}

// 析构函数
BaseXGraph::~BaseXGraph() {
    std::lock_guard<std::mutex> guard(m_inference_lock);
    for (auto iter = m_inference_stream_cache.begin(); iter != m_inference_stream_cache.end(); iter++) {
#if defined(ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME)
        if (iter->second->m_stream_time) {
            iter->second->m_stream_time->valid = false;
        }
#endif
    }
}

/**
 * @brief 启动推理 Graph
 *        会依次执行 StartRun 和 WaitUntilIdle，确保 Graph 处于可接收输入的就绪状态
 * @return aisdk::algorithm::Status 返回推理状态（包含错误信息）
 */
aisdk::algorithm::Status BaseXGraph::Start() {
    if (m_calculator_graph) {
        MP_RETURN_IF_ERROR_WITH_LOG(m_calculator_graph->StartRun({}));
        MP_RETURN_IF_ERROR_WITH_LOG(m_calculator_graph->WaitUntilIdle());
        graph_started = true;
    }

    return aisdk::algorithm::Status::SUCCESS;
}

/**
 * @brief 停止推理 Graph
 *        会关闭所有输入流并等待 Graph 完成剩余任务，确保资源安全释放
 * @note 必须先设置 graph_started=false，避免在阻塞模式下导致 WaitUntilDone 无法退出
 * @return aisdk::algorithm::Status 返回停止状态（包含错误信息）
 */
aisdk::algorithm::Status BaseXGraph::Stop() {
    if (m_calculator_graph) {
        // graph_started 一定在WaitUntilDone之前，
        // 因为我们对xgraph的输出可以启动阻塞模式，并且在Stop之前已经陷入阻塞模式中，
        // 将导致WaitUntilDone无法完成
        graph_started = false;
        MP_RETURN_IF_ERROR_WITH_LOG(m_calculator_graph->CloseAllInputStreams());
        auto res_done = m_calculator_graph->WaitUntilDone();
    }

    return aisdk::algorithm::Status::SUCCESS;
}

/**
 * @brief 登记推入 Graph 的输入流缓存
 *        在将一帧数据推入 Graph 之前，先在 m_inference_stream_cache 中建立对应的 StreamCache，
 *        以便后续推理结果回调时能够找到并填充输出数据。
 *
 * @param raw_timestamp      原始输入数据的时间戳（通常来自采集设备）
 * @param graph_stream_stamp Graph 内部使用的唯一帧标识（与 raw_timestamp 对应）
 *
 * @return aisdk::algorithm::Status
 *         - SUCCESS  成功建立输入流缓存
 *         - FAILURE  Graph 未启动，或该 graph_stream_stamp 已存在（重复登记）
 *
 * @note
 * - 调用前必须确保 graph_started == true，否则会直接返回 FAILURE
 * - 会在缓存中预分配 m_output_packs 大小，防止后续回调时频繁扩容
 * - 若启用 ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME 宏，会为该帧启动推理计时器
 * - 每次登记时会调用 CleanupExcessInferenceCache 清理超过缓存容量的帧
 */
aisdk::algorithm::Status BaseXGraph::SetInputStreamCache(uint64_t raw_timestamp, int64_t graph_stream_stamp) {
    if (false == graph_started) {
        return aisdk::algorithm::Status::FAILURE;
    }

    // 创建新的流缓存对象
    std::shared_ptr<StreamCache> stream = std::make_shared<StreamCache>();
    stream->raw_timestamp = raw_timestamp;
    stream->m_output_packs_sum = 0;
    stream->sync_bitmap = 0;
    stream->m_output_packs.resize(m_output_stream_name.size());

    // 初始化计时器，用于推理耗时统计
#if defined(ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME)
    stream->m_stream_time =
        std::make_shared<aisdk::base::NaiveTimer>(__LINE__, "XGraph", std::string("XGraph::inference"));
    stream->m_stream_time->valid = true;
    stream->m_stream_time->id = graph_stream_stamp;
#endif

    // 如果该帧标识未被登记过，则插入缓存映射表，并清理无用缓存
    std::lock_guard<std::mutex> guard(m_inference_lock);
    if (m_inference_stream_cache.find(graph_stream_stamp) == m_inference_stream_cache.end()) {
        m_inference_stream_cache.insert(std::make_pair(graph_stream_stamp, stream));
        CleanupExcessInferenceCache(graph_stream_stamp);
    } else {
        AISDK_LOG_WARN("BaseXGraph::SetInputStreamCache stamp={} is repeated! ", graph_stream_stamp);
        return aisdk::algorithm::Status::FAILURE;
    }

    return aisdk::algorithm::Status::SUCCESS;
}

/**
 * @brief 从输入流缓存中移除指定帧
 *        当某帧推送到 Graph 失败，或者推理流程中不再需要该帧时调用。
 *
 * @param graph_stream_stamp Graph 内部的帧标识（唯一键）
 *
 * @return aisdk::algorithm::Status
 *         - SUCCESS 永远返回成功，表示已从缓存中移除该键（如果存在）
 *
 * @note
 * - 会直接在 m_inference_stream_cache 中删除对应条目
 * - 调用前需加锁保护，防止与其他线程的并发访问冲突
 * - 如果指定的 graph_stream_stamp 不存在，erase() 不会报错
 */
aisdk::algorithm::Status BaseXGraph::ClearInputStreamCache(int64_t graph_stream_stamp) {
    std::lock_guard<std::mutex> guard(m_inference_lock);
    m_inference_stream_cache.erase(graph_stream_stamp);
    return aisdk::algorithm::Status::SUCCESS;
}

/**
 * @brief 清理超过缓存容量限制的缓存推理。优先删除老的缓存推理
 *
 * @param graph_stream_stamp 当前正在处理的帧标识（函数内未直接使用，仅作为接口一致性参数）
 *
 * @return bool
 *         - true  已执行清理（或无需清理）
 *
 * @note
 * - 该函数主要处理 Graph 中老旧的缓存数据
 * - 当 m_inference_stream_cache 的大小超过 BASEXGRAPH_MAX_GLOBALCACHEDEPTH（900）时，
 *   会按顺序删除最旧的缓存条目，直到满足容量限制
 * - 清理过程是边遍历边删除（使用迭代器安全擦除）
 * - 若定义了 ENBALE_M2P_DELAYED_TIME_PROFILER 宏，会在删除时输出时间性能日志
 */
bool BaseXGraph::CleanupExcessInferenceCache(int64_t graph_stream_stamp) {
    for (auto iter = m_inference_stream_cache.begin(); iter != m_inference_stream_cache.end();) {
        if (m_inference_stream_cache.size() >= BASEXGRAPH_MAX_GLOBALCACHEDEPTH) {
#ifdef ENBALE_M2P_DELAYED_TIME_PROFILER
            AISDK_LOG_WARN("[HandTrackingProfiler], image_ts, {}, HandAlgoNoResultDroped, {}",
                           iter->second->raw_timestamp, aisdk::base::getTime2());
#endif
            iter = m_inference_stream_cache.erase(iter);
        } else {
            break;
        }
    }

    return true;
}

/**
 * @brief 删除比当前帧标识旧的所有缓存推理
 *
 * @param graph_stream_stamp Graph 内部当前处理的帧标识（删除阈值）
 *
 * @return bool
 *         - true 已执行清理
 *
 * @note
 * - 会删除所有缓存 key 小于 graph_stream_stamp 的条目
 * - 如果启用 ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME 宏，会将丢弃帧的计时器标记为无效
 * - 会输出日志，包括旧缓存数量、删除后新缓存数量，以及被删除帧的时间戳
 * - 遍历时使用迭代器安全删除，防止并发访问冲突（加锁 m_inference_lock）
 * - 与 PruneInferenceCacheByCapacity 不同，本函数按时间顺序清理，而不是按缓存容量裁剪
 */
bool BaseXGraph::RemoveOldInferenceCache(int64_t graph_stream_stamp) {
    std::lock_guard<std::mutex> guard(m_inference_lock);
    uint32_t old_depth = m_inference_stream_cache.size();

    for (auto iter = m_inference_stream_cache.begin(); iter != m_inference_stream_cache.end();) {
        if (iter->first < graph_stream_stamp) {
#if defined(ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME)
            if (iter->second->m_stream_time) {
                iter->second->m_stream_time->valid = false;
            }
#endif
#ifdef ENBALE_M2P_DELAYED_TIME_PROFILER
            AISDK_LOG_WARN("[HandTrackingProfiler], image_ts, {}, HandAlgoFlowCtrolDroped, {}",
                           iter->second->raw_timestamp, aisdk::base::getTime2());
#endif
            AISDK_LOG_TRACE("BaseXGraph::RemoveOldInferenceCache stream_stamp {} < {} is droped !!!!!", iter->first,
                            graph_stream_stamp)
            iter = m_inference_stream_cache.erase(iter);
        } else {
            iter++;
            break;
        }
    }

    uint32_t new_depth = m_inference_stream_cache.size();
    AISDK_LOG_WARN("RemoveOldInferenceCache stream_stamp={},old_depth={},new_depth={}", graph_stream_stamp, old_depth,
                   new_depth);
    return true;
}

/**
 * @brief 将 StreamCache 移动或插入到输出缓存队列中，并根据 FIFO 策略进行缓存管理
 *
 * @param stream       待移动或插入的 StreamCache 对象（智能指针）
 * @param groud_index  输出缓存分组索引，对应 m_output_stream_groud_cache 中的队列
 * @param move         是否是移动操作（true 表示转移所有权并销毁计时器）
 * @param shared
 *
 * @return bool
 *         - true 表示操作已完成
 *
 * @note
 * - 计时器管理：
 *   - ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME 宏启用时：
 *     - move 为 true：销毁计时器，表示该帧已经完成处理
 *     - shared 为 true：仅在当前断点打印计时，保持计时器有效
 * - HandTrackingProfiler 宏启用时，在 groud_index=0 时会输出帧完成处理时间日志
 * - 输出缓存管理策略根据 StreamCacheCleanStrategy::clean_policy 执行：
 *   1. FIFO_FULL_LOOP_COVER：队列满时删除最旧帧（尾部），再插入新帧到队首
 *   2. FIFO_FULL_BLOCK：队列满时阻塞等待，直到有空间再插入新帧
 *   3. FIFO_FULL_DROP：队列满时丢弃新帧，不插入
 * - 操作加锁 m_output_lock，保证多线程安全
 * - push_front 使用 std::move(stream) 转移智能指针所有权，避免拷贝开销
 * - graph_started 为 false 时，不会执行任何插入操作
 */
bool BaseXGraph::MoveOutputCache(std::shared_ptr<StreamCache> &stream, uint64_t groud_index, bool move, bool shared) {
#if defined(ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME)
    // 销毁计时器，打印耗时
    if (move) {
        stream->m_stream_time = nullptr;
    } else if (shared) {
        std::string tag2 = std::to_string(groud_index);
        stream->m_stream_time->BreakPoint(tag2);
    }
#endif

#ifdef ENBALE_M2P_DELAYED_TIME_PROFILER
    if (0 == groud_index) {
        AISDK_LOG_WARN("[HandTrackingProfiler], image_ts, {}, HandAlgoProcessComplete, {}", stream->raw_timestamp,
                       aisdk::base::getTime2());
    }
#endif

    if (graph_started) {
        std::lock_guard<std::mutex> guard(m_output_lock);
        auto &m_output_stream_cache = m_output_stream_groud_cache[groud_index];
        auto &clean_policy = m_output_stream_groud_clean_policy[groud_index];

        /**
         * xrlinux版本，得到结果，直接根据最新结果预测回调返回。同时也将结果保存下来，保留外部获取接口
         * android版本，得到结果，直接保存下来，等待外部获取。
         */
#if defined(AISDK_PLATFORM_XRLINUX)
        GetResultAndCallback(stream);
#endif  // #if defined(AISDK_PLATFORM_XRLINUX)

        if (clean_policy.clean_policy == FIFOStrategy::FIFO_FULL_LOOP_COVER) {
            // 队列满时删除尾部帧，再插入新帧到头部
            if (m_output_stream_cache.size() >= clean_policy.max_depth) {
                m_output_stream_cache.pop_back();
            }

            m_output_stream_cache.push_front(std::move(stream));
        } else if (clean_policy.clean_policy == FIFOStrategy::FIFO_FULL_BLOCK) {
            // 队列满时阻塞等待空间
            while (graph_started && m_output_stream_cache.size() >= clean_policy.max_depth) {
                AISDK_LOG_WARN("MoveOutputCache FIFO_FULL_BLOCK: groud_index={},max_depth={}", groud_index,
                               clean_policy.max_depth);
                std::this_thread::sleep_for(std::chrono::milliseconds(33));
            }

            if (graph_started) {
                m_output_stream_cache.push_front(std::move(stream));
            }
        } else if (clean_policy.clean_policy == FIFOStrategy::FIFO_FULL_DROP) {
            // 队列满则丢弃新帧
            if (m_output_stream_cache.size() < clean_policy.max_depth) {
                m_output_stream_cache.push_front(std::move(stream));
            } else {
                AISDK_LOG_WARN("MoveOutputCache FIFO_FULL_DROP: groud_index={}", groud_index);
            }
        }
    }

    return true;
}

/**
 * @brief 判断当前输出的同步位图是否满足目标同步要求
 *        该函数用于多输出流的同步管理，检查当前输出流集合是否包含
 *        目标同步集合所要求的所有输出流。
 *
 * @param target_sync_bitmaps  目标同步位图，每一位代表一个输出流需要同步的标志
 * @param current_bitmaps      当前输出流的位图，每一位表示对应输出流已完成输出
 *
 * @return bool
 *         - true  当前输出流已满足目标同步要求（即 target_sync_bitmaps 的所有位都在 current_bitmaps 中为 1）
 *         - false 当前输出流未完全满足目标同步要求
 *
 * @note
 * - 使用按位与运算 `(target_sync_bitmaps & current_bitmaps)` 检查目标位是否全部被满足
 * - 典型应用场景为多输出 Graph 中，需要判断某些输出是否都已经完成推理，才能进行下一步处理或输出合并
 */
bool SyncOrderBitmap(uint64_t target_sync_bitmaps, uint64_t current_bitmaps) {
    if (target_sync_bitmaps == (target_sync_bitmaps & current_bitmaps)) {
        return true;
    }

    return false;
}

/**
 * @brief 将 Graph 推理结果回调到对应的 StreamCache，并根据同步策略更新输出缓存
 *
 * @param packet              Graph 推理结果包（xgraph::Packet）
 * @param output_packs_order  当前输出在多输出队列中的索引
 *
 * @return bool
 *         - true  成功匹配到对应的 StreamCache 并处理
 *         - false 没有匹配到对应的 StreamCache（帧丢失或未登记）
 *
 * @note
 * - 核心逻辑：
 *   1. 根据 packet 的时间戳找到对应的 StreamCache（m_inference_stream_cache）
 *   2. 更新 StreamCache：
 *      - m_output_packs_sum 递增
 *      - sync_bitmap 更新对应输出位
 *      - 保存当前 packet 到 m_output_packs[output_packs_order]
 *   3. 根据分组缓存逻辑处理：
 *      - groud_size == 1（单输出）：
 *        - 当所有输出包都完成时，删除 m_inference_stream_cache 中的条目，并标记 is_move、is_finish
 *      - groud_size > 1（多输出分组）：
 *        - 调用 SyncOrderBitmap 判断局部同步是否完成，设置 is_parted_shared
 *        - 当所有输出包完成时，删除对应缓存，标记 is_finish
 *   4. 调用 MoveOutputCache：
 *      - is_move 或 is_parted_shared 为 true 时，将 StreamCache 移动或共享到输出缓存队列
 *   5. 当单输出且缓存数量超过 BASEXGRAPH_MIN_GLOBALCACHEDEPTH 时，调用 RemoveOldInferenceCache 清理历史缓存
 *
 * - 异常处理：
 *   - 如果找不到对应的 StreamCache，会输出错误日志，并返回 false
 *   - ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME 宏启用时，记录计时器状态（注意 else 分支 cache 始终为 nullptr）
 *
 * - 多线程安全：
 *   - m_inference_lock 用于保护 m_inference_stream_cache
 *   - m_output_lock 用于 MoveOutputCache 内部操作
 *
 * - 与其他函数关系：
 *   - MoveOutputCache 用于将缓存放入输出缓存队列，并处理 FIFO 策略
 *   - RemoveOldInferenceCache 用于按时间戳删除历史帧，防止缓存积压
 */
bool BaseXGraph::CallBackInferenceResult(const xgraph::Packet &packet, int64_t output_packs_order) {
    bool ret = false;
    std::shared_ptr<StreamCache> cache;
    int64_t graph_stream_stamp = packet.Timestamp().Value();
    bool is_move = false;
    bool is_parted_shared = false;
    bool is_finish = false;
    uint64_t groud_index = m_output_order_groud_index[output_packs_order];
    uint32_t groud_size = m_output_stream_groud_cache.size();
    uint64_t target_sync_bitmaps = m_output_order_sync_bitmaps[output_packs_order];

    {
        std::lock_guard<std::mutex> guard(m_inference_lock);
        auto iter = m_inference_stream_cache.find(graph_stream_stamp);
        if (iter != m_inference_stream_cache.end()) {
            cache = iter->second;
            cache->m_output_packs_sum++;
            cache->sync_bitmap |= (1ULL << output_packs_order);
            cache->m_output_packs[output_packs_order] = packet;

            // 单输出分组逻辑
            if (groud_size == 1 && cache->m_output_packs_sum == cache->m_output_packs.size()) {
                m_inference_stream_cache.erase(graph_stream_stamp);
                is_move = true;
                is_finish = true;
            } else if (groud_size > 1) {  // 多输出分组逻辑
                // 局部完成
                if (SyncOrderBitmap(target_sync_bitmaps, cache->sync_bitmap)) {
                    is_parted_shared = true;
                }

                //全部已经完成
                if (cache->m_output_packs_sum == cache->m_output_packs.size()) {
                    m_inference_stream_cache.erase(graph_stream_stamp);
                    is_finish = true;
                }
            }

            ret = true;
        } else {
#if defined(ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME)
            if (cache && (cache->m_stream_time)) {
                cache->m_stream_time->valid = false;
            }
#endif
            AISDK_LOG_ERROR("XGraph::CallBackInferenceResult graph_stream_stamp={} NOT MATCH !!!!!", graph_stream_stamp)
            ret = false;
        }
    }

    // 将这部分内容保存到结果缓存中
    if (cache && (is_move || is_parted_shared)) {
        MoveOutputCache(cache, groud_index, is_move, is_parted_shared);
    }

    // 单输出情况下，如果缓存超过最小深度，则删除历史无用缓存（缓存超过30帧，则删除这帧之前的所有帧内容）
    // 可以理解为如果一个帧推理的很慢，比他后面的帧都推理完成了，这是就不要这个旧帧的结果了。
    // 这里的意思就是，如果是单输出，我已经拿到一个帧的结果了，并且缓存也比较大了，那么比这个帧早的帧的推理结果全不要了
    if (groud_size == 1 && m_inference_stream_cache.size() >= BASEXGRAPH_MIN_GLOBALCACHEDEPTH) {
        RemoveOldInferenceCache(graph_stream_stamp);
    }

    return ret;
}

/**
 * @brief 获取指定输出分组最新的 StreamCache
 *
 * @param groud_index 指定的输出分组索引
 * @param reuse       是否复用缓存：
 *                    - true  返回缓存但不删除队列中的元素
 *                    - false 返回缓存并从队列中删除
 *
 * @return std::shared_ptr<StreamCache>
 *         - 如果存在有效缓存，则返回对应的 StreamCache 指针
 *         - 如果分组索引无效或队列为空，则返回 nullptr
 *
 * @note
 * - 多线程安全：
 *   - 使用 m_output_lock 保护对 m_output_stream_groud_cache[groud_index] 的访问
 * - 作用：
 *   - 为外部获取最新推理结果提供接口
 *   - 支持复用或取出并删除缓存
 */
std::shared_ptr<StreamCache> BaseXGraph::GetOutputStreamCache(uint64_t groud_index, bool reuse) {
    std::shared_ptr<StreamCache> ret;
    if (groud_index >= m_output_stream_groud_cache.size()) {
        return ret;
    }

    auto &m_output_stream_cache = m_output_stream_groud_cache[groud_index];
    if (m_output_stream_cache.size()) {
        std::lock_guard<std::mutex> guard(m_output_lock);
        ret = m_output_stream_cache.front();

        if (false == reuse) {
            m_output_stream_cache.pop_front();
        }
    }

    return ret;
}

/**
 * @brief 配置多输出流的同步位图和分组索引
 *
 * @param order_sync_bitmaps 输出流的同步位图数组，用于判断多输出是否局部同步
 * @param order_groud_index  每个输出流对应的分组索引数组
 *
 * @note
 * - 功能说明：
 *   1. 将传入的同步位图和分组索引保存到内部成员变量
 *   2. 根据最大分组索引调整 m_output_stream_groud_cache 的大小，确保每个分组都有对应的缓存队列
 * - 与其他函数关系：
 *   - MoveOutputCache 和 CallBackInferenceResult 依赖该配置来处理多输出流的缓存同步
 * - 调试信息：
 *   - 注释掉的 AISDK_LOG_TRACE 可以用于输出同步位图和分组索引，便于调试
 */
void BaseXGraph::SetMultipleOutputSync(std::vector<uint64_t> &order_sync_bitmaps,
                                       std::vector<uint64_t> &order_groud_index) {
    m_output_order_sync_bitmaps = order_sync_bitmaps;
    m_output_order_groud_index = order_groud_index;

    // 计算最大分组索引，确保 m_output_stream_groud_cache 容量足够
    uint64_t max_groud_id = 0;
    for (auto iter : order_groud_index) {
        if (iter > max_groud_id) {
            max_groud_id = iter;
        }
    }

    // 根据最大分组索引调整缓存队列数量
    m_output_stream_groud_cache.resize(max_groud_id + 1);
}

/**
 * @brief 设置多输出流分组缓存的删除策略
 *
 * @param groud_clean_policy 每个输出分组对应的缓存删除策略
 *
 * @note
 * - 功能说明：
 *   1. 将每个分组的缓存清理策略保存到内部成员变量
 *   2. 删除策略包括：
 *      - FIFO_FULL_LOOP_COVER：队列满时覆盖最旧帧
 *      - FIFO_FULL_DROP：队列满时丢弃新帧
 *      - FIFO_FULL_BLOCK：队列满时阻塞等待
 * - 与其他函数关系：
 *   - MoveOutputCache 会根据该策略决定如何处理输出缓存队列
 */
void BaseXGraph::SetMultipleOutputCleanStrategy(std::vector<StreamCacheCleanStrategy> &groud_clean_policy) {
    m_output_stream_groud_clean_policy = groud_clean_policy;
}

/**
 * @brief 初始化 BaseXGraph，包括图结构构建、输入输出流配置和多输出缓存策略设置
 *
 * @param funcs  动态库函数表，用于底层算子加载
 * @param config Graph 配置，包括算子图文本配置、执行器参数等
 * @param camera 相机参数，用于生成 camera_model 并作为 side_packet 输入图
 *
 * @return aisdk::algorithm::Status
 *         - SUCCESS 初始化成功
 *         - FAILURE 初始化失败或图构建异常
 *
 * @note
 * - 初始化流程：
 *   1. **相机信息转换**：
 *      - 将 CameraParams 转为 CameraInfo，再转为 CameraModel
 *      - 作为 side_packets["cam_info"] 输入 Graph
 *   2. **构建全局图算子**：
 *      - 调用 TriggerGloalGraphCalculatorsConstruct() 构建静态或全局算子
 *      - 调用 PipeGraphImpl::Init 进行基础 Graph 初始化
 *   3. **解析 Graph 配置**：
 *      - 从 config.graph_config 解析成 xgraph::CalculatorGraphConfig
 *      - 可选：如果 ENABLE_XGRAPH_PROFILER 宏启用，增加线程数（调试或性能分析用）
 *   4. **创建 CalculatorGraph 实例**：
 *      - 初始化 m_calculator_graph 并调用 Initialize(graph_config, side_packets)
 *   5. **输入输出流名称解析**：
 *      - 遍历 graph_config.input_stream 和 output_stream
 *      - 解析流名称并保存到 m_input_stream_name 和 m_output_stream_name
 *      - 输出流同时生成初始同步位图 sync_bitmaps
 *   6. **多输出同步和缓存策略设置**：
 *      - order_sync_bitmaps：每个输出分组的同步位图
 *      - order_groud_index：每个输出分组索引，默认全为 0（单组）
 *      - groud_output_cache_clean_policy：设置默认 FIFO_FULL_LOOP_COVER 策略，缓存深度 3
 *      - 调用 SetMultipleOutputSync 和 SetMultipleOutputCleanStrategy 设置策略
 *   7. **注册输出回调**：
 *      - 遍历输出流，为每个输出流注册回调函数
 *      - 回调函数内部调用 CallBackInferenceResult 将结果更新到对应 StreamCache
 *
 * - 多线程安全：
 *   - 输出回调中内部处理依赖 m_inference_lock 和 m_output_lock 来保证线程安全
 *
 * - 异常处理：
 *   - 所有 Graph 初始化、回调注册操作使用 MP_RETURN_IF_ERROR_WITH_LOG 捕获异常并输出日志
 *
 * - 与其他函数关系：
 *   - CallBackInferenceResult：回调函数核心逻辑
 *   - SetMultipleOutputSync / SetMultipleOutputCleanStrategy：配置多输出同步和缓存策略
 */
aisdk::algorithm::Status BaseXGraph::Init(aisdk::xengine::DlSymFuncs &funcs, aisdk::xengine::PipelineConfig &config,
                                          CameraParams &camera) {
    auto camera_info = ConvertCameraInfo(camera);
    auto camera_model = ConvertCameraModel(camera_info);
    std::map<std::string, xgraph::Packet> side_packets;
    side_packets["cam_info"] =
        xgraph::MakePacket<std::vector<std::shared_ptr<aisdk::base::BaseCameraModel>>>(camera_model);

    // 构建全局静态算子
    TriggerGloalGraphCalculatorsConstruct();

    // 基类初始化
    AISDK_LOG_TRACE("start graph  calculator construct");
    PipeGraphImpl::Init(funcs, config, camera);
    AISDK_LOG_TRACE("Finish graph calculator construct");

    auto &calculator_graph_config = config.graph_config;
    xgraph::CalculatorGraphConfig graph_config =
        xgraph::ParseTextProtoOrDie<xgraph::CalculatorGraphConfig>(calculator_graph_config);

    // 调试或性能分析时增加线程数
#ifdef ENABLE_XGRAPH_PROFILER
    auto ori_num_threads = graph_config.mutable_executor(0)
                               ->mutable_options()
                               ->MutableExtension(mediapipe::ThreadPoolExecutorOptions::ext)
                               ->num_threads();
    graph_config.mutable_executor(0)
        ->mutable_options()
        ->MutableExtension(mediapipe::ThreadPoolExecutorOptions::ext)
        ->set_num_threads(ori_num_threads + 1);
#endif

    // 创建graph实例，并进行初始化
    m_calculator_graph = std::make_unique<xgraph::CalculatorGraph>();
    MP_RETURN_IF_ERROR_WITH_LOG(m_calculator_graph->Initialize(graph_config, side_packets));

    // 解析输入流名称
    for (int i = 0; i < graph_config.input_stream_size(); i++) {
        std::vector<absl::string_view> names = absl::StrSplit(graph_config.input_stream(i), ':');
        m_input_stream_name.emplace_back(names[names.size() - 1]);
    }

    // 解析输出流名称并生成初始同步位图
    uint64_t sync_bitmaps = 0;
    for (int i = 0; i < graph_config.output_stream_size(); i++) {
        std::vector<absl::string_view> names = absl::StrSplit(graph_config.output_stream(i), ':');
        m_output_stream_name.emplace_back(names[names.size() - 1]);
        sync_bitmaps |= (1ULL << i);
    }

    // 配置多输出同步和缓存策略
    std::vector<uint64_t> order_sync_bitmaps(m_output_stream_name.size(), sync_bitmaps);
    std::vector<uint64_t> order_groud_index(m_output_stream_name.size(), 0);
    std::vector<StreamCacheCleanStrategy> groud_output_cache_clean_policy(1);
    groud_output_cache_clean_policy[0].clean_policy = FIFOStrategy::FIFO_FULL_LOOP_COVER;
    groud_output_cache_clean_policy[0].max_depth = 3;
    SetMultipleOutputSync(order_sync_bitmaps, order_groud_index);
    SetMultipleOutputCleanStrategy(groud_output_cache_clean_policy);

    // 注册输出回调函数
    for (uint32_t order = 0; order < m_output_stream_name.size(); order++) {
        auto callback = [this, order](const xgraph::Packet &packet) -> ::absl::Status {
            bool ok = this->CallBackInferenceResult(packet, order);  // 将输出结果写入缓存
            (void)ok;
            return absl::OkStatus();
        };

        MP_RETURN_IF_ERROR_WITH_LOG(m_calculator_graph->ObserveOutputStream(m_output_stream_name[order], callback));
    }

    return aisdk::algorithm::Status::SUCCESS;
}

}  // namespace aisdk::task
