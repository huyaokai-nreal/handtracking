#pragma once
#include <mutex>
#include "handtracking/source/common/kpt2d_struct_internal.h"
#include "handtracking/source/common/kpt3d_struct_internal.h"
#include "NR_Predictor.h"
#include "NR_Predictor2d.h"

namespace aisdk::algorithm {

/**
 * @class GlobalPredictorService
 * @brief 全局预测服务类（单例模式），管理和提供手部追踪的预测功能
 *
 * 该类采用单例设计模式，为整个系统提供统一的预测服务接口。
 * 主要职责包括：
 * 1. 管理左右手在3D空间的关键点预测器
 * 2. 管理各个相机视角下左右手的2D边界框预测器
 * 3. 维护最近的关键点追踪数据
 * 4. 平滑处理手部尺寸变化
 */
class GlobalPredictorService {
public:
    // 获取全局预测服务实例（单例访问）
    static GlobalPredictorService& getInstance() {
        static GlobalPredictorService instance;
        return instance;
    }

    // 获取左右手3d关键点预测器
    KFPredictor& get_predictor_lhand() { return kfpredictor_lhand; }
    KFPredictor& get_predictor_rhand() { return kfpredictor_rhand; }
    
    // 获取左右相机左右手2d边界框预测器
    KFPredictor2d& get_predictor_lhand_lcam_bbox() { return bboxpredictor_lhand_lcam; }
    KFPredictor2d& get_predictor_rhand_lcam_bbox() { return bboxpredictor_rhand_lcam; }
    KFPredictor2d& get_predictor_lhand_rcam_bbox() { return bboxpredictor_lhand_rcam; }
    KFPredictor2d& get_predictor_rhand_rcam_bbox() { return bboxpredictor_rhand_rcam; }

    // 获取和设置最近一次的2d关键点坐标
    Kpt2dInternal get_last_kpt2d_pixel() { return last_kpt2d_pixel; }
    void set_last_kpt2d_pixel(const Kpt2dInternal& data) { last_kpt2d_pixel = data; }
    
    // 获取和设置最近一次的3d关键点坐标
    HandsData get_last_kpt3d_world() { return last_kpt3d_world; }
    void set_last_kpt3d_world(const HandsData& data) { last_kpt3d_world = data; }

    // 获取当前手部尺寸
    float get_hand_scale() const { return hand_scale_; }
    
    // 更新手部尺寸（使用一阶低通滤波器平滑手部尺寸变化：hand_scale_ = (1 - alpha) * old_scale + alpha * new_scale）
    void update_hand_scale(float hand_scale) {
        hand_scale_ = (1 - hand_scale_alpha_) * hand_scale_ + hand_scale_alpha_ * hand_scale;
    }

    // 禁止拷贝和赋值
    GlobalPredictorService(const GlobalPredictorService&) = delete;
    GlobalPredictorService& operator=(const GlobalPredictorService&) = delete;
    
private:
    // 3d关键点预测器
    KFPredictor kfpredictor_lhand;
    KFPredictor kfpredictor_rhand;

    // 2d边界框预测器
    KFPredictor2d bboxpredictor_lhand_lcam;
    KFPredictor2d bboxpredictor_rhand_lcam;
    KFPredictor2d bboxpredictor_lhand_rcam;
    KFPredictor2d bboxpredictor_rhand_rcam;

    // 手部尺寸平滑参数
    float hand_scale_{1.0};             // 当前平滑后的手部尺寸
    float hand_scale_alpha_ = 0.01;     // 平滑因子。参数α=0.01：表示新测量值权重1%，当前值权重99%

    // 最新追踪数据缓存
    Kpt2dInternal last_kpt2d_pixel;
    HandsData last_kpt3d_world;

    // 私有的构造和析构函数
    GlobalPredictorService() {
        kfpredictor_lhand.init();
        kfpredictor_rhand.init();
        bboxpredictor_lhand_lcam.init();
        bboxpredictor_rhand_lcam.init();
        bboxpredictor_lhand_rcam.init();
        bboxpredictor_rhand_rcam.init();
    }

    ~GlobalPredictorService() {}
};

}  // namespace aisdk::algorithm
