#pragma once

#include <aibase/source/xengine/nr_model_mgr.h>

#include "calculator_basenet.h"

namespace aisdk::algorithm {

class DepthNet : public DepthRgbBaseNet {
   public:
    DepthNet() : DepthRgbBaseNet(){};
    ~DepthNet(){};

    // 初始化
    absl::Status Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                      aisdk::xengine::SessionConfig &session);
    // 模型推理
    virtual absl::Status Inference(const std::vector<Image> &baseinput, unsigned long &baseresult) override;

   private:
    void PreProcess(const std::vector<Image> &net_input);  // 预处理
    void PostProcess(unsigned long &result);               // 后处理

    aisdk::xengine::TensorFormat m_itensor_format;
    aisdk::xengine::TensorFormat m_otensor_format;

    // 归一化参数，按照rgb顺序排列
    std::vector<double> m_mean_rgb = {123.675, 116.28, 103.53};
    std::vector<double> m_std_rgb = {58.395, 57.12, 57.375};
    float m_scale_r = 0.0;
    float m_scale_g = 0.0;
    float m_scale_b = 0.0;
    float m_bias_r = 0.0;
    float m_bias_g = 0.0;
    float m_bias_b = 0.0;

    int m_origin_img_width = 1920;   // 原始输入图像宽度（预处理前）
    int m_origin_img_height = 1080;  // 原始输入图像高度（预处理后）

    int m_itensor_width = 480;
    int m_itensor_height = 272;
    int m_itensor_channels = 3;
    int m_itensor_element_byte = sizeof(float);
    int m_otensor_width = 480;
    int m_otensor_height = 272;
    int m_otensor_channels = 1;
    int m_otensor_element_byte = sizeof(float);

    int top_border = 2;     // 2 像素黑边（上）
    int botton_border = 0;  // 0 像素黑边（下）
};
}  // namespace aisdk::algorithm
