#include "depth_artosyn.h"

#include <aibase/source/base/aibase_time.h>
#include <aibase/source/base/image_process.h>
#include <aibase/source/base/profiling.h>
#include <aibase/source/xengine/nrnet_define.h>
#include <libyuv.h>

#include <cstdlib>
#include <fstream>

namespace aisdk::algorithm {

// 这里直接获取这些关键属性，写死。其他属性这里用不到
void ArtosynDepthNet::ArtosynDepthNetReset() {
    // artosyn平台的输入输出都是固定的nchw
    itensor.m_tensors[0].m_artosyn_dims.achName = "inputs";
    itensor.m_tensors[0].m_elementype = aisdk::xengine::ElementType::UINT8;
    itensor.m_tensors[0].m_elementbyte = 1;
    itensor.m_tensors[0].m_artosyn_dims.u32Height = 272;
    itensor.m_tensors[0].m_artosyn_dims.u32OriChannels = 3;
    itensor.m_tensors[0].m_artosyn_dims.u32Width = 480;

    otensor.m_tensors[0].m_artosyn_dims.achName = "outputs";
    otensor.m_tensors[0].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    otensor.m_tensors[0].m_elementbyte = 4;
    otensor.m_tensors[0].m_artosyn_dims.u32Height = 272;
    otensor.m_tensors[0].m_artosyn_dims.u32OriChannels = 1;
    otensor.m_tensors[0].m_artosyn_dims.u32Width = 480;
    return;
}

/// @brief 初始化深度网络
/// @param algo 算法配置参数（后处理参数等）
/// @param model 模型配置（模型路径、输入输出规格等）
/// @param session 会话配置（批量大小、设备选择等）
/// @return absl::Status 返回初始化状态
absl::Status ArtosynDepthNet::Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                                   aisdk::xengine::SessionConfig &session) {
    // step1: 调用基类初始化方法，完成网络加载等公共操作
    auto ret = CalculatorBaseNet::Init(algo, model, session);
    if (!ret.ok()) {
        return ret;
    }

    // 统一设置属性
    ArtosynDepthNetReset();

    // step2: 解析itensor和otensor的基础信息
    aisdk::xengine::ArtosynTensorDims &input_dims = itensor.m_tensors[0].m_artosyn_dims;
    int itensor_height = input_dims.u32Height;
    int itensor_width = input_dims.u32Width;
    int itensor_channels = input_dims.u32OriChannels;
    int itensor_elementbyte = itensor.m_tensors[0].m_elementbyte;
    aisdk::xengine::ArtosynTensorDims &output_dims = otensor.m_tensors[0].m_artosyn_dims;
    int otensor_height = output_dims.u32Height;
    int otensor_width = output_dims.u32Width;
    int otensor_channels = output_dims.u32OriChannels;
    int otensor_elementbyte = otensor.m_tensors[0].m_elementbyte;

    // clang-format off
    // step4: 判断模型属性是否正确
    if ((itensor_height != m_itensor_height) || (itensor_width != m_itensor_width) ||
        (itensor_channels != m_itensor_channels) ||
        (itensor_elementbyte != m_itensor_element_byte)) {
        AISDK_LOG_ERROR(
            "[ArtosynDepthNet] init failed. itensor_height[{}] should equal to {}, itensor_width[{}] should equal to {}, itensor_channels[{}] should equal to {}, itensor_elementbyte[{}] should equal to [{}]",
            itensor_height, m_itensor_height, itensor_width, m_itensor_width,
            itensor_channels, m_itensor_channels, itensor_elementbyte,
            m_itensor_element_byte);
    }

    if ((otensor_height != m_otensor_height) || (otensor_width != m_otensor_width) ||
        (otensor_channels != m_otensor_channels) ||
        (otensor_elementbyte != m_otensor_element_byte)) {
        AISDK_LOG_ERROR(
            "[ArtosynDepthNet] init failed. otensor_height[{}] should equal to {}, otensor_width[{}] should equal to {}, otensor_channels[{}] should equal to {}, otensor_elementbyte[{}] should equal to [{}]",
            otensor_height, m_otensor_height, otensor_width, m_otensor_width,
            otensor_channels, m_otensor_channels, otensor_elementbyte,
            m_otensor_element_byte);
    }

    AISDK_LOG_TRACE("[ArtosynDepthNet] input height[{}], width[{}], channels[{}], element_byte[{}]", m_itensor_height,
                    m_itensor_width, m_itensor_channels, m_itensor_element_byte);

    AISDK_LOG_TRACE("[ArtosynDepthNet] output height[{}], width[{}], channels[{}], element_byte[{}]", m_otensor_height,
                    m_otensor_width, m_otensor_channels, m_otensor_element_byte);
    // clang-format on

    return absl::OkStatus();
}

/// @brief 预处理输入图像，准备深度网络的输入数据
/// @param net_input 包含输入图像信息的向量
void ArtosynDepthNet::PreProcess(const NRYuvCameraFrameData &net_input) {
    // // debug
    // memset(&net_input, 0, sizeof(net_input));
    // base::readYuvToFrame("/usrdata/monodepth_offline_test_xrlinux/input.yuv", 480, 272, net_input);

    // step0: 计算对应输入图像的具体信息
    // 计算Y,U,V分别的size和stride
    int y_size = m_origin_img_width * m_origin_img_height;
    int uv_size = (m_origin_img_width / 2) * (m_origin_img_height / 2);  // u_size和v_size相同
    int src_stride_y = net_input.strides.stride_y;
    int src_stride_u = net_input.strides.stride_u;
    int src_stride_v = net_input.strides.stride_v;

    // 计算Y,U,V分量指针
    const uint8_t *src_y = (uint8_t *)net_input.data.src_y;
    const uint8_t *src_u = (uint8_t *)net_input.data.src_u;
    const uint8_t *src_v = (uint8_t *)net_input.data.src_v;

    // step1: 拷贝到 tensor 内存
    uint8_t *mem = (uint8_t *)itensor.m_tensors[0].m_viraddr;  // 当前输入的目标内存地址
    libyuv::CopyPlane(src_y, src_stride_y, mem, m_origin_img_width, m_origin_img_width, m_origin_img_height);
    libyuv::CopyPlane(src_u, src_stride_u, mem + y_size, m_origin_img_width / 2, m_origin_img_width / 2,
                      m_origin_img_height / 2);
    libyuv::CopyPlane(src_v, src_stride_v, mem + y_size + uv_size, m_origin_img_width / 2, m_origin_img_width / 2,
                      m_origin_img_height / 2);

    AISDK_LOG_TRACE("[ArtosynDepthNet] preprocess done. Final tensor size: {}x{}x{}", m_itensor_channels,
                    m_itensor_height, m_itensor_width);
}

/// @brief 深度模型后处理
/// @param result 结果信息
void ArtosynDepthNet::PostProcess(unsigned long &result) {
    // step0: 获取模型输出数据
    result = (unsigned long)otensor.m_tensors[0].m_viraddr;
    AISDK_LOG_TRACE("[ArtosynDepthNet] postprocess: original H={} W={} C={} elem_bytes={} result={}", m_otensor_height,
                    m_otensor_width, m_itensor_channels, m_otensor_element_byte, result);
}

/// @brief 执行深度网络推理
/// @param baseinput 输入图像向量
/// @param baseresult 输出深度模型结果
/// @return absl::Status 推理状态（成功或错误信息）
absl::Status ArtosynDepthNet::Inference(const NRYuvCameraFrameData &baseinput, unsigned long &baseresult) {
    {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG("depth_PreProcess");
#endif
        PreProcess(baseinput);
    }

    absl::Status ret;
    {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG("depth_RunNet");
#endif
        ret = m_net->RunNet();
    }

    if (ret.ok()) {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG("depth_PostProcess");
#endif
        PostProcess(baseresult);
    } else {
        AISDK_LOG_TRACE("[ArtosynDepthNet] Inference Error!");
    }

    return ret;
}

}  // namespace aisdk::algorithm
