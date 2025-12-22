#include "hand_tracking_xgraph.h"

// c++ .h
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// other libs .h
#include <Eigen/src/Core/Matrix.h>
#include <absl/strings/match.h>
#include <fmt/core.h>
#include <framework/util/os_time.h>

// sort from a-z
#include <aibase/source/base/aibase_time.h>
#include <aibase/source/base/log.h>
#include <aibase/source/base/profiling.h>
#include <aibase/source/base/type.h>
#include <aibase/source/xengine/nrcore_define.h>
#include <aibase/source/xengine/nrnet_define.h>

#include "handtracking/source/common/NR_GlobalPredictorService.h"
#include "handtracking/source/common/data_record_struct_internal.h"
#include "handtracking/source/common/hand_define.h"
#include "handtracking/source/common/headpose_struct_internal.h"
#include "handtracking/source/common/kpt3d_struct_internal.h"
#include "handtracking/source/func/hand_filters.h"
#include "handtracking/source/func/hand_rotation.h"
#include "handtracking/source/func/hand_rotation_v2.h"
#include "handtracking/source/func/netalgo_utils.h"
#include "handtracking/source/task/result_cache.h"
#include "handtracking/source/task/xgraph.h"
#include "thirdparty/MANO_IK-main/mano/AIK.h"

namespace aisdk::task {
#if defined(ENABLE_OPENXR_HANDJOINT_FORMAT)
#define JOINTS_COUNT 26
#define EZXR_DEFINED_JOINTS 26
static std::map<int, int> xreal_2_clay = {{0, 1},   {1, 2},   {2, 3},   {3, 4},   {4, 5},   {5, 7},   {6, 8},
                                          {7, 9},   {8, 10},  {9, 12},  {10, 13}, {11, 14}, {12, 15}, {13, 17},
                                          {14, 18}, {15, 19}, {16, 20}, {17, 22}, {18, 23}, {19, 24}, {20, 25},
                                          {21, 0},  {22, 21}, {23, 6},  {24, 11}, {25, 16}};
#else
#define JOINTS_COUNT 25
#define EZXR_DEFINED_JOINTS 23
static std::map<int, int> xreal_2_clay = {
    {0, 24},  {1, 0},   {2, 1},   {3, 2},   {4, 3},   {5, 4},   {6, 5},   {7, 6},
    {8, 7},   {9, 8},   {10, 9},  {11, 10}, {12, 11}, {13, 12}, {14, 13}, {15, 14},
    {16, 15}, {17, 17}, {18, 18}, {19, 19}, {20, 20}, {21, 21}, {22, 16},
};
#endif

using algorithm::HandGesture;

static std::map<HandGesture, int> GestureMap = {
    {HandGesture::OpenHand, GESTURE_TYPE_OPEN_HAND}, {HandGesture::Grab, GESTURE_TYPE_GRAB},
    {HandGesture::Pinch, GESTURE_TYPE_PINCH},        {HandGesture::Click, GESTURE_TYPE_POINT},
    {HandGesture::Victory, GESTURE_TYPE_VICTORY},    {HandGesture::Call, GESTURE_TYPE_CALL},
    {HandGesture::Home, GESTURE_TYPE_SYSTEM},        {HandGesture::ThumbUp, GESTURE_TYPE_THUMBS_UP},
    {HandGesture::Invalid, GESTURE_TYPE_UNKNOWN}};

HandTrackingXGraph::HandTrackingXGraph() { ResultCallback = nullptr; }

/// @brief 向mediapipe配置中添加数据记录计算器
///
/// 该函数根据输入配置的绑定类型（单目/双目）动态生成新的mediapipe图配置，
/// 用于添加手势数据记录功能。主要修改包括添加执行器和计算器节点配置。
/// 参考："aisdk/algorithm/calculator/hand_data_record_calculator.cpp"
/// 一定需要整体graph和calcutor的实现同时匹配
/// 数据录制单独走一个执行器
///
/// @param[in] config mediapipe配置引用，包含特征绑定信息
/// @param[out] new_graph_config 生成的新管道图配置字符串
/// @return bool 是否成功添加配置（true=已添加；false=未添加）
bool AddDataRecordCalculater(aisdk::xengine::PipelineConfig& config, std::string& new_graph_config) {
    // clang-format off

    // config.related_feature.bind_mono_bino = "mono";
    AISDK_LOG_TRACE("bind_mono_bino type[{}]", config.related_feature.bind_mono_bino);
    if ("bino" == config.related_feature.bind_mono_bino) {
        // 设定双目模式所需的数据录制的calculator

        /**
         * 执行器配置
         * 创建专用执行器配置（防止数据记录阻塞主线程）
        */
        std::string new_exector_config = 
        "\n"
        "output_stream: \"RECORD_RESULTS:record_result\"\n"        // 声明输出数据流
        "executor {\n"
        "  name: \"handtracking_data_exector\"\n"                  // 执行器名称
        "  type: \"ThreadPoolExecutor\"\n"                         // 使用线程池执行器
        "  options {\n"
        "    [mediapipe.ThreadPoolExecutorOptions.ext] {\n"
        "      num_threads: 1\n"                                   // 单线程处理避免并发问题
        "    }\n"
        "  }\n"
        "}\n";

        /**
         * 计算器节点配置
         * 构建bino手势数据记录计算器的节点配置
         * 3d模块输出kpt3d_bino
        */
        std::string new_bino_node_config2 =     
            "node {\n"
            "  name: \"HandDataRecord\"\n"                                // 节点名称
            "  executor: \"handtracking_data_exector\"\n"                 // 绑定专用执行器
            "  calculator: \"HandDataRecordCalculator\"\n"                // 指定calculator类型

            // 输入数据流配置（连接其他模块的输出）：
            "  input_stream: \"IMAGE_INPUT:image\"\n"                     // 原始图像
            "  input_stream: \"HEADPOSE_INPUT:head_pose\"\n"              // 头部姿态数据
            "  input_stream: \"DET_BBOX_OUTPUT:detection_output\"\n"      // 检测框
            "  input_stream: \"LANDMARK_OUTPUT:kpt2d\"\n"                 // 2D关键点
            "  input_stream: \"LIFT_OUTPUT:kpt3d_bino\"\n"                // 双目3D关键点
            "  input_stream: \"KPT3D_OUTPUT:kpt3d_mono\"\n"               // 单目3D关键点
            "  input_stream: \"BLOCK_OUT:kpt3d_blocked\"\n"               // 阻塞状态信息
            "  input_stream: \"CONVERTWORLD_OUT:kpt3d_world\"\n"          // 世界坐标系关键点
            "  input_stream: \"GR_OUTPUT:gesture\"\n"                     // 手势识别结果
            "  input_stream: \"ALL_RESULTS:hand_result\"\n"               // 汇总结果

            // 输入旁路包（非流式数据）：
            "  input_side_packet: \"CAM_INFO_INPUT:cam_info\"\n"

            // 输出数据流：
            "  output_stream: \"RECORD_RESULTS:record_result\"\n"

            // 输入流处理策略（立即处理模式）：
            "  input_stream_handler {\n"
            "    input_stream_handler: \"ImmediateInputStreamHandler\"\n"      // 实时处理到达数据
            "  }\n"
            "}\n";

        new_graph_config = config.graph_config + new_exector_config + new_bino_node_config2;
    } else if ("mono" == config.related_feature.bind_mono_bino) {
        // 设定单目模式所需的数据录制的calculator

        /**
         * 执行器配置
         * 创建专用执行器配置（防止数据记录阻塞主线程）
        */
        std::string new_exector_config = 
        "\n"
        "output_stream: \"RECORD_RESULTS:record_result\"\n"        // 声明输出数据流
        "executor {\n"
        "  name: \"handtracking_data_exector\"\n"                  // 执行器名称
        "  type: \"ThreadPoolExecutor\"\n"                         // 使用线程池执行器
        "  options {\n"
        "    [mediapipe.ThreadPoolExecutorOptions.ext] {\n"
        "      num_threads: 1\n"                                   // 单线程处理避免并发问题
        "    }\n"
        "  }\n"
        "}\n";

        /**
         * 计算器节点配置
         * 构建mono手势数据记录计算器的节点配置
         * 3d模块输出kpt3d_mono
        */
        std::string new_mono_node_config2 =     
            "node {\n"
            "  name: \"HandDataRecord\"\n"                                // 节点名称
            "  executor: \"handtracking_data_exector\"\n"                 // 绑定专用执行器
            "  calculator: \"HandDataRecordCalculator\"\n"                // 指定calculator类型

            // 输入数据流配置（连接其他模块的输出）：
            "  input_stream: \"IMAGE_INPUT:image\"\n"                     // 原始图像
            "  input_stream: \"HEADPOSE_INPUT:head_pose\"\n"              // 头部姿态数据
            "  input_stream: \"DET_BBOX_OUTPUT:detection_output\"\n"      // 检测框
            "  input_stream: \"LANDMARK_OUTPUT:kpt2d\"\n"                 // 2D关键点
            "  input_stream: \"LIFT_OUTPUT:kpt3d_mono\"\n"                // 单目3D关键点
            "  input_stream: \"KPT3D_OUTPUT:kpt3d_mono\"\n"               // 单目3D关键点(这里为了处理的calculator格式统一)
            "  input_stream: \"BLOCK_OUT:kpt3d_blocked\"\n"               // 阻塞状态信息
            "  input_stream: \"CONVERTWORLD_OUT:kpt3d_world\"\n"          // 世界坐标系关键点
            "  input_stream: \"GR_OUTPUT:gesture\"\n"                     // 手势识别结果
            "  input_stream: \"ALL_RESULTS:hand_result\"\n"               // 汇总结果

            // 输入旁路包（非流式数据）：
            "  input_side_packet: \"CAM_INFO_INPUT:cam_info\"\n"

            // 输出数据流：
            "  output_stream: \"RECORD_RESULTS:record_result\"\n"

            // 输入流处理策略（立即处理模式）：
            "  input_stream_handler {\n"
            "    input_stream_handler: \"ImmediateInputStreamHandler\"\n"      // 实时处理到达数据
            "  }\n"
            "}\n";

        new_graph_config = config.graph_config + new_exector_config + new_mono_node_config2;
    } else {
        // clang-format on
        return false;
    }

    // clang-format on
    return true;
}

aisdk::algorithm::Status HandTrackingXGraph::Init(aisdk::xengine::DlSymFuncs& funcs,
                                                  aisdk::xengine::PipelineConfig& config, CameraParams& camera) {
    if (absl::StrContains(config.pipeline_name, "flora") || absl::StrContains(config.pipeline_name, "gina")) {
        post_filter_ = std::make_unique<algorithm::HandFilters>("flora");
    } else {
        post_filter_ = std::make_unique<algorithm::HandFilters>("ella");
    }
    post_filter_->init();
    precorder_ = aisdk::algorithm::GetSharedDataDebugRecord(std::string("calculator+task"));
#if defined(ENABLE_ALGORITHM_DATA_RECORD)
    std::string new_graph_config;
    bool add_record = AddDataRecordCalculater(config, new_graph_config);
    if (add_record) {
        config.graph_config = new_graph_config;
    }
#endif
    aisdk::algorithm::Status ret = BaseXGraph::Init(funcs, config, camera);
    if (ret == aisdk::algorithm::Status::SUCCESS) {
#if defined(ENABLE_ALGORITHM_DATA_RECORD)
        if (add_record) {
            auto outnames = GetOutputStreamName();
            std::vector<uint64_t> order_sync_bitmaps(outnames.size());
            std::vector<uint64_t> order_groud_index(outnames.size());
            uint64_t default_sync_bitmaps = 0;
            for (uint32_t order = 0; order < outnames.size(); order++) {
                if (outnames[order] == "record_result") {
                    order_sync_bitmaps[order] = (1ULL << order);
                    order_groud_index[order] = recordresult_output_groud_index_;
                } else {
                    default_sync_bitmaps |= (1ULL << order);
                    order_groud_index[order] = handresult_output_groud_index_;
                }
            }

            for (uint32_t order = 0; order < outnames.size(); order++) {
                if (outnames[order] != "record_result") {
                    order_sync_bitmaps[order] = default_sync_bitmaps;
                }

                if (outnames[order] == "hand_result") {
                    handresult_output_packet_index_ = order;
                } else if (outnames[order] == "record_result") {
                    recordresult_output_packet_index_ = order;
                }
            }

            SetMultipleOutputSync(order_sync_bitmaps, order_groud_index);

            std::vector<StreamCacheCleanStrategy> groud_output_cache_clean_policy(2);
            groud_output_cache_clean_policy[handresult_output_groud_index_].clean_policy =
                FIFOStrategy::FIFO_FULL_LOOP_COVER;
            groud_output_cache_clean_policy[handresult_output_groud_index_].max_depth = 3;

            auto& prof = aisdk::base::DebugProfiling::Get().GetOpt();
            if (prof.export_pipeline_exec_info_jsonstring) {
                // 此情况是要求对导出的结果：保帧保序
                groud_output_cache_clean_policy[recordresult_output_groud_index_].clean_policy =
                    FIFOStrategy::FIFO_FULL_BLOCK;
                groud_output_cache_clean_policy[recordresult_output_groud_index_].max_depth =
                    BASEXGRAPH_MAX_GLOBALCACHEDEPTH;
            } else {
                // 其他录制模式，只关系录制存储，不关心导出结果给上层服务的情况。
                groud_output_cache_clean_policy[recordresult_output_groud_index_].clean_policy =
                    FIFOStrategy::FIFO_FULL_LOOP_COVER;
                groud_output_cache_clean_policy[recordresult_output_groud_index_].max_depth = 3;
            }
            SetMultipleOutputCleanStrategy(groud_output_cache_clean_policy);
        }
#endif
    }
    return ret;
}

aisdk::algorithm::Status HandTrackingXGraph::GetResultByTimeStamp(std::shared_ptr<StreamCache> outlist,
                                                                  uint64_t hmd_time_nano, HandData* out_hand_array,
                                                                  uint32_t* hand_num) {
    double query_time = static_cast<double>(hmd_time_nano) / 1e9;
    if (!outlist) {
        *hand_num = 0;
        return aisdk::algorithm::Status::FAILURE;
    }

    Json::Value export_root;
    auto& hand_data_packet = outlist->m_output_packs[handresult_output_packet_index_];
    auto& hand_data_internal = hand_data_packet.Get<algorithm::HandsData>();
    auto graph_timestamp = (uint64_t)hand_data_packet.Timestamp().Value();
    const auto& latest_timestamp = hand_data_packet.Timestamp().Seconds();

    AISDK_LOG_TRACE("[PopResult] lhand begin");
    if (hand_data_internal.lhand_valid) {
        for (int i = 0; i < aisdk::algorithm::k3DAlgoStdKeypointNum; i++) {
            AISDK_LOG_TRACE("{}, {}, {}", hand_data_internal.left_hand.kpt3d[i][0],
                            hand_data_internal.left_hand.kpt3d[i][1], hand_data_internal.left_hand.kpt3d[i][2]);
        }
    }
    AISDK_LOG_TRACE("[PopResult] lhand end");

    AISDK_LOG_TRACE("[PopResult] rhand begin");
    if (hand_data_internal.rhand_valid) {
        for (int i = 0; i < aisdk::algorithm::k3DAlgoStdKeypointNum; i++) {
            AISDK_LOG_TRACE("{}, {}, {}", hand_data_internal.right_hand.kpt3d[i][0],
                            hand_data_internal.right_hand.kpt3d[i][1], hand_data_internal.right_hand.kpt3d[i][2]);
        }
    }
    AISDK_LOG_TRACE("[PopResult] rhand end");

    *hand_num = 2;  // fixed.
    NRTransform _handjoint_pose_tmp;
    memset(&_handjoint_pose_tmp, 0, sizeof(_handjoint_pose_tmp));
    _handjoint_pose_tmp.rotation.qw = 1.0f;

    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < JOINTS_COUNT; j++) {
            out_hand_array[i].hand_joint_data[j].version = 0;
            out_hand_array[i].hand_joint_data[j].hand_joint_type = HandJointType(-1);
            out_hand_array[i].hand_joint_data[j].hand_joint_pose.position.x = 0;
            out_hand_array[i].hand_joint_data[j].hand_joint_pose.position.y = 0;
            out_hand_array[i].hand_joint_data[j].hand_joint_pose.position.z = 0;
            out_hand_array[i].hand_joint_data[j].hand_joint_pose.rotation.qw = 0;
            out_hand_array[i].hand_joint_data[j].hand_joint_pose.rotation.qx = 0;
            out_hand_array[i].hand_joint_data[j].hand_joint_pose.rotation.qy = 0;
            out_hand_array[i].hand_joint_data[j].hand_joint_pose.rotation.qz = 0;
        }
    }

    bool tracked_internal[2] = {false, false};
    std::vector<std::vector<Vec3f_t>> ontracked_points(2);
    std::vector<std::vector<Eigen::Matrix3f>> ontracked_rotations(2);
    auto& predictor_lhand = aisdk::algorithm::GlobalPredictorService::getInstance().get_predictor_lhand();
    auto& predictor_rhand = aisdk::algorithm::GlobalPredictorService::getInstance().get_predictor_rhand();
    for (int i = 0; i < 2; i++) {
        out_hand_array[i].version = 0;

        auto gesture_type_string =
            (i == 0) ? hand_data_internal.left_hand.gesture : hand_data_internal.right_hand.gesture;

        out_hand_array[i].gesture_type = GestureType(GestureMap[gesture_type_string]);

        out_hand_array[i].hand_type = HandType(i);
        out_hand_array[i].hand_joint_count = JOINTS_COUNT;

        if (i == 0) {
            tracked_internal[i] = hand_data_internal.lhand_valid && predictor_lhand.get_tracking_status();
            ontracked_points[i] = hand_data_internal.left_hand.kpt3d;
            ontracked_rotations[i] = hand_data_internal.left_hand.rotation;
        } else {
            tracked_internal[i] = hand_data_internal.rhand_valid && predictor_rhand.get_tracking_status();
            ontracked_points[i] = hand_data_internal.right_hand.kpt3d;
            ontracked_rotations[i] = hand_data_internal.right_hand.rotation;
        }

        out_hand_array[i].is_tracked = tracked_internal[i];
        out_hand_array[i].confidence = tracked_internal[i] ? 1.0 : 0.0;

        auto predicted_points = ontracked_points[i];

        if (tracked_internal[i] && query_time != 0) {
#if defined(ENABLE_OPENXR_HANDJOINT_FORMAT)
            // get pinch strength
            float pinch_stength = 0.f;
            float pinch_distance = (ontracked_points[i][4] - ontracked_points[i][8]).norm();
            pinch_stength = 1 - (std::min(std::max(pinch_distance, 0.01F), 0.1F) - 0.01) / (0.09);
            out_hand_array[i].pinch_strength = pinch_stength;
            AISDK_LOG_TRACE("PINCH STRENGTH is {}", pinch_stength)
#endif
            Vec3f_t root_meas = ontracked_points[i][algorithm::kKeypointRootId];
            Vec3f_t root_kf_predicted = ontracked_points[i][algorithm::kKeypointRootId];

            if (i == 0) {
                if (predictor_lhand.get_tracking_status()) {
                    if (hand_data_internal.left_hand.source == algorithm::CamType::MONO) {
                        query_time = latest_timestamp + (query_time - latest_timestamp) * 0.25;
                    }
                    root_kf_predicted = predictor_lhand.track_only_pred(query_time, true, true);
                } else {
                    post_filter_->reset(0);
                }
            } else {
                if (predictor_rhand.get_tracking_status()) {
                    if (hand_data_internal.right_hand.source == algorithm::CamType::MONO) {
                        query_time = latest_timestamp + (query_time - latest_timestamp) * 0.25;
                    }
                    root_kf_predicted = predictor_rhand.track_only_pred(query_time, true, true);
                } else {
                    post_filter_->reset(1);
                }
            }
            AISDK_LOG_TRACE("predict root is {}, {}, {}", root_kf_predicted[0], root_kf_predicted[1],
                            root_kf_predicted[2]);
            AISDK_LOG_TRACE("predict dist is {}, {}, {}", abs(root_kf_predicted[0] - root_meas[0]),
                            abs(root_kf_predicted[1] - root_meas[1]), abs(root_kf_predicted[2] - root_meas[2]));
            for (int k = 0; k < aisdk::algorithm::k3DAlgoStdKeypointNum; k++) {
                predicted_points[k] = ontracked_points[i][k] + root_kf_predicted - root_meas;
            }
            predicted_points = post_filter_->process(i, predicted_points);

            //对部分关键点进行约束（这里3D和非3D使用同一套逻辑）
            auto points_mano = constraint_hand_v2(predicted_points, (i == 0));
            predicted_points = points_mano;
            // if ((!hand_data_internal.left_hand.constrained && i == 0) ||
            //     (!hand_data_internal.right_hand.constrained && i == 1)) {
            //     auto points_mano = constraint_hand_v2(predicted_points, (i == 0));
            //     predicted_points = points_mano;
            // } else {
            //     constraint_hand_plane(predicted_points);
            //     constraint_thumb(predicted_points);
            // }

#if defined(ENABLE_OPENXR_HANDJOINT_FORMAT)
            algorithm::compute_xr_joint_rotation_v1(predicted_points, (i == 0), ontracked_rotations[i]);
#else
            algorithm::compute_joint_rotation(predicted_points, (i == 0), ontracked_rotations[i]);
#endif
            AISDK_LOG_TRACE("[PopResult Predict] {} hand begin", i);
            for (int j = 0; j < EZXR_DEFINED_JOINTS; j++) {
                out_hand_array[i].hand_joint_data[xreal_2_clay[j]].hand_joint_type =
                    static_cast<HandJointType>(xreal_2_clay[j]);

                _handjoint_pose_tmp.position.x = predicted_points[j][0];
                _handjoint_pose_tmp.position.y = predicted_points[j][1];
                _handjoint_pose_tmp.position.z = predicted_points[j][2];
                AISDK_LOG_TRACE("[PopResult Predict] position {}, {}, {} / {}, {}, {}", ontracked_points[i][j][0],
                                ontracked_points[i][j][1], ontracked_points[i][j][2], predicted_points[j][0],
                                predicted_points[j][1], predicted_points[j][2]);

                Eigen::Quaternionf q(ontracked_rotations[i][j]);

                _handjoint_pose_tmp.rotation = {(float)q.x(), (float)q.y(), (float)q.z(), (float)q.w()};

                AISDK_LOG_TRACE("[PopResult Result] rotation: {}, {}, {}, {}", _handjoint_pose_tmp.rotation.qw,
                                _handjoint_pose_tmp.rotation.qx, _handjoint_pose_tmp.rotation.qy,
                                _handjoint_pose_tmp.rotation.qz);
                out_hand_array[i].hand_joint_data[xreal_2_clay[j]].hand_joint_pose = _handjoint_pose_tmp;
            }
            AISDK_LOG_TRACE("[PopResult Predict] {} hand end", i);
            out_hand_array[i].image_timestamp_nanos = outlist->raw_timestamp;
        }
#if defined(ENABLE_ALGORITHM_DATA_RECORD)
        if (precorder_->CheckDeveloperDebug()) {
            precorder_->DebugPredicted(out_hand_array[i], outlist->raw_timestamp, graph_timestamp, hmd_time_nano,
                                       query_time, predicted_points, i, export_root, 0, gsequence_predict_id_);
        }
#endif  //#if defined(ENABLE_ALGORITHM_DATA_RECORD)
    }

    gsequence_predict_id_++;
    return aisdk::algorithm::Status::SUCCESS;
}

void HandTrackingXGraph::GetResultAndCallback(std::shared_ptr<StreamCache> stream) {
#if defined(ENABLE_OFFLINE_TEST)
    uint64_t cur_time = stream->raw_timestamp + 100 * 1000 * 1000;  // 这个时间是为了离线测试写定的时间
#else
    uint64_t cur_time = framework::util::FMonotonicGetNs();
#endif

#if defined(ENABLE_125FPS_RESULT_CALLBACK)
    // 为了满足125fps的要求，这里同时预测五组数据，每组间隔8ms，都发送出去，由外部进行缓存并控制最终输出
    std::vector<HandResult> result_batch;
    for (int i = 0; i < 5; i++) {
        auto hand_data = std::make_shared<std::vector<HandData>>(2);
        uint32_t hand_num = 0;
        GetResultByTimeStamp(stream, cur_time, hand_data->data(), &hand_num);

        // 封装结果
        HandResult result = {.hand_data = hand_data, .hand_num = hand_num, .time_stamp = cur_time, .result_index = i};

        result_batch.push_back(result);

        // 下一个预测结果和当前预测结果间隔8ms
        cur_time += 8 * 1000 * 1000;
    }

    // 将结果批量缓存到result_cache_中
    ResultCache::GetInstance().push_batch(result_batch);
#else
    // 单次预测结果直接回调
    if (ResultCallback) {
        auto hand_data = std::make_shared<std::vector<HandData>>(2);
        uint32_t hand_num = 0;
        GetResultByTimeStamp(stream, cur_time, hand_data->data(), &hand_num);
        ResultCallback(cur_time, hand_data, hand_num);
    }
#endif
}

aisdk::algorithm::Status HandTrackingXGraph::PushData(uint64_t timestamp,
                                                      std::vector<aisdk::algorithm::Image>& in_image,
                                                      NRTransform headpose) {
    // we use microseconds in xgraph pipeline
    int64_t timestamp_micro = static_cast<int64_t>(timestamp / 1000);

    auto image_packet = xgraph::MakePacket<std::vector<aisdk::algorithm::Image>>(std::move(in_image));
    auto headpose_packet = xgraph::MakePacket<algorithm::HeadPoseInternal>(headpose);

    // 先登记需要缓存的stream帧信息
    bool push_failure = false;
    auto status = SetInputStreamCache(timestamp, timestamp_micro);
    if (status == algorithm::Status::SUCCESS) {
        // 这里根据stream输入的返回值做
        auto _status =
            m_calculator_graph->AddPacketToInputStream("image", image_packet.At(xgraph::Timestamp(timestamp_micro)));
        auto _status1 = m_calculator_graph->AddPacketToInputStream(
            "head_pose", headpose_packet.At(xgraph::Timestamp(timestamp_micro)));
        if (!_status.ok() || !_status1.ok()) {
            AISDK_LOG_ERROR("HandTrackingXGraph::PushData image {}", _status.message().data());
            AISDK_LOG_ERROR("HandTrackingXGraph::PushData head_pose {}", _status1.message().data());
            push_failure = true;
        }
        // 若push失败，清除cahce
        if (push_failure) {
            ClearInputStreamCache(timestamp_micro);
        } else {
#ifdef ENBALE_M2P_DELAYED_TIME_PROFILER
            AISDK_LOG_WARN("[HandTrackingProfiler], image_ts, {}, HandAlgoStartProcess, {}", timestamp,
                           aisdk::base::getTime2());
#endif
        }
    } else {
        push_failure = true;
    }

    AISDK_LOG_TRACE("HandTrackingXGraph::PushData raw_timestamp={} graph_stream_stamp={} push_failure={} !!!!",
                    timestamp, timestamp_micro, push_failure);
    // m_increase_timestep++;
    if (push_failure) {
        return aisdk::algorithm::Status::FAILURE;
    }
    return aisdk::algorithm::Status::SUCCESS;
}

aisdk::algorithm::Status HandTrackingXGraph::PopResult(uint64_t hmd_time_nano, uint32_t* hand_num,
                                                       HandData* out_hand_array) {
    return GetResultByTimeStamp(GetOutputStreamCache(handresult_output_groud_index_), hmd_time_nano, out_hand_array,
                                hand_num);
}

algorithm::Status HandTrackingXGraph::PopExecInfo(uint64_t& timestamp, std::string& jsonstring) {
    auto& prof = aisdk::base::DebugProfiling::Get().GetOpt();
    if (false == prof.export_pipeline_exec_info_jsonstring) {
        return aisdk::algorithm::Status::FAILURE;
    }

    std::shared_ptr<StreamCache> outlist = GetOutputStreamCache(recordresult_output_groud_index_, true);
    if (outlist) {
        uint64_t target_frame = 0;
        {
            std::lock_guard<std::mutex> guard(m_track_frame_lock_);
            target_frame = m_debug_frame_infos_.begin()->first;
        }
        AISDK_LOG_ERROR("PopExecInfo target_frame={} get_raw_timestamp={}", target_frame, outlist->raw_timestamp);
        // PopExecInfo期望结果是保帧保序的。
        if (outlist->raw_timestamp < target_frame) {
            // 哪里出现问题了
            timestamp = target_frame;
            AISDK_LOG_ERROR("PopExecInfo raw_timestamp < target_frame segment11 !!!!!!!!!");
            return aisdk::algorithm::Status::FAILURE;
        } else if (outlist->raw_timestamp == target_frame) {
            auto& record_data_packet = outlist->m_output_packs[recordresult_output_packet_index_];
            auto& record_data_internal = record_data_packet.Get<algorithm::RecordExport>();
            auto graph_timestamp = (uint64_t)record_data_packet.Timestamp().Value();
            AISDK_LOG_TRACE("HandTrackingXGraph::PopExecInfo raw_timestamp={} graph_stream_stamp={} ok!!!!",
                            outlist->raw_timestamp, graph_timestamp);
            timestamp = target_frame;
            jsonstring = record_data_internal.export_jsonstring;

            // 使用完毕清除
            GetOutputStreamCache(recordresult_output_groud_index_, false);
            std::lock_guard<std::mutex> guard(m_track_frame_lock_);
            m_debug_frame_infos_.erase(target_frame);
        } else if (outlist->raw_timestamp > target_frame) {
            // 这里说明base_xgraph已经出现种种drop的行为。统一处理
            timestamp = target_frame;
            precorder_->MakeBusyPipelineNodeInfoToJsonString(jsonstring);
            // 使用完毕清除
            std::lock_guard<std::mutex> guard(m_track_frame_lock_);
            m_debug_frame_infos_.erase(target_frame);
        }
        AISDK_LOG_TRACE("PopExecInfo timestamp={} jsonstring={}", timestamp, jsonstring.c_str());
        return aisdk::algorithm::Status::SUCCESS;
    }

    return aisdk::algorithm::Status::FAILURE;
}

void HandTrackingXGraph::SetTrackFrameState(uint64_t timestamp, FrameState state) {
    auto& prof = aisdk::base::DebugProfiling::Get().GetOpt();
    if (false == prof.export_pipeline_exec_info_jsonstring) {
        return;
    }
    AISDK_LOG_TRACE("SetTrackFrameState timestamp={} ", timestamp);
    // 登记需要保帧保序的帧列表。
    std::lock_guard<std::mutex> guard(m_track_frame_lock_);
    auto iter = m_debug_frame_infos_.find(timestamp);
    if (iter == m_debug_frame_infos_.end()) {
        FrameTrackInfo info;
        info.frame_timestamp = timestamp;
        info.frame_state = state;
        m_debug_frame_infos_.insert(std::make_pair(timestamp, info));
    } else {
        iter->second.frame_state = state;
    }
}

}  // namespace aisdk::task
