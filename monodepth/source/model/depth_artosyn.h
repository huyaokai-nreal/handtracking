#pragma once

#include <aibase/interface/channel/nr_plugin_yuv_camera_types.h>
#include <aibase/source/xengine/nr_model_mgr.h>

#include "calculator_basenet.h"

namespace aisdk::algorithm {

class ArtosynDepthNet : public DepthYuvBaseNet {
   public:
    ArtosynDepthNet() : DepthYuvBaseNet(){};
    ~ArtosynDepthNet(){};

    // 初始化
    absl::Status Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                      aisdk::xengine::SessionConfig &session);
    // 模型推理
    virtual absl::Status Inference(const NRYuvCameraFrameData &baseinput, unsigned long &baseresult) override;

   private:
    void ArtosynDepthNetReset();
    void PreProcess(const NRYuvCameraFrameData &net_input);  // 预处理
    void PostProcess(unsigned long &result);                 // 后处理

    aisdk::xengine::TensorFormat m_itensor_format;
    aisdk::xengine::TensorFormat m_otensor_format;

    int m_origin_img_width = 480;   // 原始输入图像宽度（预处理前）
    int m_origin_img_height = 272;  // 原始输入图像高度（预处理前）

    // itensor和otensor的默认信息
    int m_itensor_width = 480;
    int m_itensor_height = 272;
    int m_itensor_channels = 3;
    int m_itensor_element_byte = sizeof(uint8_t);
    int m_otensor_width = 480;
    int m_otensor_height = 272;
    int m_otensor_channels = 1;
    int m_otensor_element_byte = sizeof(float);
};
}  // namespace aisdk::algorithm
