#pragma once

#include <absl/status/status.h>
#include <absl/status/statusor.h>
#include <vector>
#include "handtracking/source/common/kpt2d_struct_internal.h"
#include "handtracking/source/common/kpt3d_struct_internal.h"
#include "handtracking/source/common/nrnet_define.h"
#include "handtracking/source/common/NR_GlobalPredictorService.h"
#include "handtracking/source/common/hand_define.h"
#include "handtracking/source/func/hand_nimble.h"

#include "calculator_basenet.h"

namespace aisdk::algorithm {

/**
 * @class ArtosynRTMTinyNimbleDLT
 * @brief 单目手部3D关键点检测网络实现，用于实时手部姿态估计
 *
 * 本类继承自MonoNimbleDLTBaseNet，实现了特定于RTM-Tiny Nimble模型的
 * 预处理、推理和后处理逻辑。支持左右手区分和时间记忆机制，用于提高
 * 短时遮挡情况下的跟踪稳定性。
 */
class ArtosynRTMTinyNimbleDLT : public MonoNimbleDLTBaseNet {
public:
    ArtosynRTMTinyNimbleDLT()=default;
    // 初始化
    absl::Status Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                                aisdk::xengine::SessionConfig &session);
    
    // 模型推理
    absl::StatusOr<MonoHandNimbleOutputs> Inference(const MonoHandNimbleInputs &baseinput) override;

private:
    // 前后处理
    void PreProcess(const MonoHandNimbleInputs &baseinput);
    void PostProcess(MonoHandNimbleOutputs &result);

    void HandRtmtinyNimbleArtosynreset();

    Eigen::Matrix<float, 7, 3> m_svd_src_pt;         // SVD使用的固定源点集（7个参考点）
    Eigen::Matrix3f m_flip_x;                        // X轴翻转矩阵
    Eigen::Matrix3f m_intrix_matrix;                 // 虚拟相机内参矩阵
    std::vector<float> m_mul_coeff_;                 // 后处理阶段使用的乘法系数矩阵
    std::vector<float> m_mem_left_hand;
    std::vector<float> m_mem_right_hand;

    double m_reset_mem_time = 0.05;  // s
    double m_last_left_time = 0;
    double m_last_right_time = 0;
    double m_input_timestamp_;                       // 当前输入帧的时间戳，用于时序计算

    std::shared_ptr<base::PerspectiveCameraModel> m_virtual_camera_ = nullptr;   // 虚拟相机模型（用于3D投影）
    float m_standard_fscale_ = 200;                  // 标准焦距缩放因子  

    unsigned int m_input_image_shape_ = 128;         // 输入图像尺寸，正方形
    unsigned int m_output_feat_shape_ = 256;         // 输出特征图的维度
    unsigned int m_keypoint_num_ = 21;               // 每只手预测的关键点数量
    int m_mem_size = 384;

    bool m_is_left_ = false;                         // 是否左手
};

}  // namespace aisdk::algorithm
