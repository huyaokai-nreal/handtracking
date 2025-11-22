/*
 * @Author: Zhang Junsong
 * @Date: 2023-02-01 09:52:22
 * @Last Modified by: Zhang Junsong
 * @Last Modified time: 2023-02-02 01:49:25
 */

#pragma once

#include <aibase/source/base/types.h>

#include <memory>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <utility>

#include "handtracking/source/common/NR_Seq_Manager.h"
namespace aisdk::algorithm {

// state variable indices
#define S_X 0
#define S_Y 1
#define S_Z 2
#define S_VX 3
#define S_VY 4
#define S_VZ 5
#define S_AX 6
#define S_AY 7
#define S_AZ 8
// measurement variable indices
#define M_X 0
#define M_Y 1
#define M_Z 2
#define M_VX 3
#define M_VY 4
#define M_VZ 5

// #define BETA Vec3f_t(0.4, 0.4, 0.4)
#define ALPHA \
    Vec3f_t { 0.6, 0.6, 0.6 }
#define ONE \
    Vec3f_t { 1.0, 1.0, 1.0 }

struct PredictorState {
    Vec3f_t pos;
    Vec3f_t vec;
};

/**
 * @class KFPredictor
 * @brief 3D关键点运动轨迹预测器（基于卡尔曼滤波）
 *
 * 该类实现了一个高级的3D运动轨迹预测系统，主要用于：
 * 1. 稳定跟踪物体在3D空间中的运动轨迹
 * 2. 预测未来位置（基于历史运动模型）
 * 3. 平滑运动轨迹（减少噪声影响）
 * 4. 自适应不同设备类型（如不同AR眼镜）
 *
 * 核心算法：卡尔曼滤波器 + 一阶平滑器
 */
class KFPredictor {
   public:
    KFPredictor() {}
    int init();
    int start_tracking(double target_ts, PredictorState meas);
    void stop_tracking();

    Vec3f_t track_only_pred(double target_ts, bool with_smooth, bool update_state);
    Vec3f_t track_with_correct(double target_ts, PredictorState meas);

    bool get_tracking_status() const;
    void set_glasses_type(std::string glass_type) {
        glasses_type_ = std::move(glass_type);
        reset_predict_smoother();
    }
    void set_smooth_filter(const OneEuroParams& param) { predict_smoother_ = std::make_unique<SeqManager3D>(1, param); }

   private:
    PredictorState predict();
    PredictorState correct(PredictorState meas);
    void update_transition_matrix(double target_ts);
    void reset_predict_smoother();
    void reset_kalman_fileter();
    double get_valid_predict_time_length(double target_ts);

    // 卡尔曼滤波相关参数
    int m_state_size = 9;                         // 状态向量维度（位置 + 速度 + 加速度）
    int m_meas_size = 6;                          // 测量向量维度（位置 + 速度）
    int m_ctrl_size = 0;                          // 控制向量维度（无外部控制）
    double last_correct_time_ = 0;                // 上次矫正时间戳
    unsigned int m_type = CV_32F;                 // 数据类型
    std::unique_ptr<cv::KalmanFilter> m_kf_impl;  //卡尔曼滤波器对象

    bool is_tracked = false;    //是否被跟踪，true表示被追踪，false表示不被追踪
    PredictorState m_momentum;  //测量值信心
    mutable std::mutex m_mutex;
    double last_measure_time_ = 0;        //上次的测量时间戳
    float predict_length_ratio_ = 1.0;    //预测比例
    std::string glasses_type_ = "flora";  // flora or ella
    std::unique_ptr<SeqManager3D> predict_smoother_;
};

}  // namespace aisdk::algorithm