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
 * @class RTMTinyNimbleDLT
 * @brief 单目手部3D关键点检测网络实现，用于实时手部姿态估计
 *
 * 本类继承自MonoNimbleDLTBaseNet，实现了特定于RTM-Tiny Nimble模型的
 * 预处理、推理和后处理逻辑。支持左右手区分和时间记忆机制，用于提高
 * 短时遮挡情况下的跟踪稳定性。
 */
class RTMTinyNimbleDLT : public MonoNimbleDLTBaseNet {
public:
    RTMTinyNimbleDLT()=default;
    // 初始化
    absl::Status Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                                aisdk::xengine::SessionConfig &session);
    
    // 模型推理
    absl::StatusOr<MonoHandNimbleOutputs> Inference(const MonoHandNimbleInputs &baseinput) override;

private:
    // 前后处理
    void PreProcess(const MonoHandNimbleInputs &baseinput);
    void PostProcess(MonoHandNimbleOutputs &result);
    
    aisdk::xengine::TensorFormat itensor_format_;  // input tensor的格式
    aisdk::xengine::TensorFormat otensor_format_;  // output tensor的格式

    unsigned int input_image_shape_ = 128;         // 输入图像尺寸，正方形
    float img_mean_ = 114.495;                     // 归一化使用的均值
    float img_std_ = 57.63;                        // 归一化使用的标准差
    unsigned int output_feat_shape_ = 256;         // 输出特征图的维度
    unsigned int keypoint_num_ = 21;               // 每只手预测的关键点数量
    std::vector<float> mul_coeff_;                 // 后处理阶段使用的乘法系数矩阵

    float standard_fscale_ = 200;                  // 标准焦距缩放因子
    std::vector<float> mem_left_hand;              // 左手关键点缓存
    std::vector<float> mem_right_hand;             // 右手关键点缓存
    
    double reset_mem_time = 0.05;                  // 记忆重置时间阈值, s
    double last_left_time = 0;                     // 最后一次检测到左手的时间戳
    double last_right_time = 0;                    // 最后一次检测到右手的时间戳
    
    bool is_left_ = false;                         // 是否左手
    std::shared_ptr<base::PerspectiveCameraModel> virtual_camera_ = nullptr;   // 虚拟相机模型（用于3D投影）
    double input_timestamp_;                       // 当前输入帧的时间戳，用于时序计算
    int mem_size = 384;
};

}  // namespace aisdk::algorithm