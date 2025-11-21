#include "depth.h"

#include <aibase/source/base/aibase_time.h>
#include <aibase/source/base/profiling.h>
#include <aibase/source/xengine/cv/xr_cv.h>
#include <aibase/source/xengine/nrnet_define.h>

#include <cstdlib>
#include <fstream>

namespace aisdk::algorithm {

/// @brief 初始化深度网络
/// @param algo 算法配置参数（后处理参数等）
/// @param model 模型配置（模型路径、输入输出规格等）
/// @param session 会话配置（批量大小、设备选择等）
/// @return absl::Status 返回初始化状态
absl::Status DepthNet::Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                            aisdk::xengine::SessionConfig &session) {
    // step1: 调用基类初始化方法，完成网络加载等公共操作
    auto ret = CalculatorBaseNet::Init(algo, model, session);
    if (!ret.ok()) {
        return ret;
    }

    // step2: 解析输入张量格式(基于厂商类型和张量维度确定数据格式(CHW/HWC))
    m_itensor_format = checkshapeformat(model.vendor_type, itensor.m_tensors[0].m_rank);  // 跑在dsp上是固定的hwc
    m_otensor_format = checkshapeformat(model.vendor_type, otensor.m_tensors[0].m_rank);  // 跑在dsp上是固定的hwc

    // step3: 计算scale和bias的值
    m_scale_r = 1 / m_std_rgb[0];
    m_scale_g = 1 / m_std_rgb[1];
    m_scale_b = 1 / m_std_rgb[2];
    m_bias_r = -m_mean_rgb[0] / m_std_rgb[0];
    m_bias_g = -m_mean_rgb[1] / m_std_rgb[1];
    m_bias_b = -m_mean_rgb[2] / m_std_rgb[2];

    // clang-format off
    // step4: 判断模型属性是否正确
    if ((itensor.m_tensors[0].m_dims[0] != m_itensor_height) || (itensor.m_tensors[0].m_dims[1] != m_itensor_width) ||
        (itensor.m_tensors[0].m_dims[2] != m_itensor_channels) ||
        (itensor.m_tensors[0].m_elementbyte != m_itensor_element_byte)) {
        AISDK_LOG_ERROR(
            "[DepthNet] init failed. itensor.m_tensors[0].m_dims[0][{}] should equal to {}, itensor.m_tensors[0].m_dims[1][{}] should equal to {}, itensor.m_tensors[0].m_dims[2][{}] should equal to {}, itensor.m_tensors[0].m_elementbyte[{}] should equal to [{}]",
            itensor.m_tensors[0].m_dims[0], m_itensor_height, itensor.m_tensors[0].m_dims[1], m_itensor_width,
            itensor.m_tensors[0].m_dims[2], m_itensor_channels, itensor.m_tensors[0].m_elementbyte,
            m_itensor_element_byte);
    }

    if ((otensor.m_tensors[0].m_dims[0] != m_otensor_height) || (otensor.m_tensors[0].m_dims[1] != m_otensor_width) ||
        (otensor.m_tensors[0].m_dims[2] != m_otensor_channels) ||
        (otensor.m_tensors[0].m_elementbyte != m_otensor_element_byte)) {
        AISDK_LOG_ERROR(
            "[DepthNet] init failed. otensor.m_tensors[0].m_dims[0][{}] should equal to {}, otensor.m_tensors[0].m_dims[1][{}] should equal to {}, otensor.m_tensors[0].m_dims[2][{}] should equal to {}, otensor.m_tensors[0].m_elementbyte[{}] should equal to [{}]",
            otensor.m_tensors[0].m_dims[0], m_otensor_height, otensor.m_tensors[0].m_dims[1], m_otensor_width,
            otensor.m_tensors[0].m_dims[2], m_otensor_channels, otensor.m_tensors[0].m_elementbyte,
            m_otensor_element_byte);
    }

    AISDK_LOG_TRACE("[DepthNet] input height[{}], width[{}], channels[{}], element_byte[{}]", m_itensor_height,
                    m_itensor_width, m_itensor_channels, m_itensor_element_byte);

    AISDK_LOG_TRACE("[DepthNet] output height[{}], width[{}], channels[{}], element_byte[{}]", m_otensor_height,
                    m_otensor_width, m_otensor_channels, m_otensor_element_byte);
    // clang-format on

    return absl::OkStatus();
}

/// @brief 预处理输入图像，准备深度网络的输入数据
/// @param net_input 包含输入图像信息的向量
void DepthNet::PreProcess(const std::vector<Image> &net_input) {
    // step0: 参数检查
    if (1 != net_input.size()) {
        AISDK_LOG_ERROR("[DepthNet] preprocess failed. param is illegal. net_input.size[{}] is should be 1",
                        net_input.size());
        return;
    }

    // step1: 获取输入图像（cv::Mat 格式）
    auto &img = net_input[0].m_mat;
    if ((img.cols != m_origin_img_width) || (img.rows != m_origin_img_height)) {
        // clang-format off
        AISDK_LOG_ERROR(
            "[DepthNet] preprocess failed. img.cols[{}] should equal to m_origin_img_width[{}] and img.rows[{}] should equal to m_origin_img_height[{}]", img.cols, m_origin_img_width, img.rows, m_origin_img_height);
        // clang-format on

        return;
    }

    // step2: resize原图到 1/4 大小（1920*1080 -> 480*270）(opencv输入是nhwc格式)，上下再各补充黑边
    cv::Mat cropped;
    cv::Mat padded;

#if ((defined(ANDROID) || defined(__ANDROID__)) && defined(__aarch64__))
    uint8_t *pDataResize = img.data;
    int src_width = img.cols;
    int src_height = img.rows;
    int src_stride_rgb = src_width * 3;
    int dst_width = img.cols >> 2;
    int dst_height = img.rows >> 2;
    int dst_stride_rgb = dst_width * 3;

    uint8_t *pOutResize = nullptr;
    size_t resize_size = sizeof(uint8_t) * dst_stride_rgb * dst_height;
    if (posix_memalign((void **)&pOutResize, 16, resize_size) != 0) {
        AISDK_LOG_ERROR("[DepthNet] failed to allocate aligned memory for resize");
        return;
    }

    aisdk::xengine::RGBScaleDown4(pDataResize, src_stride_rgb, src_width, src_height, pOutResize, dst_stride_rgb,
                                  dst_width, dst_height);
    cropped = cv::Mat(dst_height, dst_width, CV_8UC3, pOutResize);
    cv::copyMakeBorder(cropped, padded, top_border, botton_border, 0, 0, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
    free(pOutResize);
#else
    cv::resize(img, cropped, cv::Size(480, 270), 0, 0, cv::INTER_AREA);
    cv::copyMakeBorder(cropped, padded, top_border, botton_border, 0, 0, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
#endif

    // padded = cv::imread("input.png", cv::IMREAD_COLOR);

    // step3: 归一化 + bgr->rgb
    cv::Mat normalized(padded.rows, padded.cols, CV_32FC3);
    for (int y = 0; y < m_itensor_height; y++) {
        const uint8_t *row_ptr = padded.ptr<uint8_t>(y);
        float *dst_ptr = normalized.ptr<float>(y);
        for (int x = 0; x < m_itensor_width; x++) {
            uint8_t b = row_ptr[3 * x + 0];
            uint8_t g = row_ptr[3 * x + 1];
            uint8_t r = row_ptr[3 * x + 2];

            dst_ptr[3 * x + 0] = (float)r * m_scale_r + m_bias_r;
            dst_ptr[3 * x + 1] = (float)g * m_scale_g + m_bias_g;
            dst_ptr[3 * x + 2] = (float)b * m_scale_b + m_bias_b;
        }
    }

    // step4: 拷贝到 tensor 内存
    char *mem = (char *)itensor.m_tensors[0].m_viraddr;  // 当前输入的目标内存地址
    memcpy(mem, normalized.data, m_itensor_width * m_itensor_height * m_itensor_channels * sizeof(float));

    AISDK_LOG_TRACE("[DepthNet] preprocess done. Final tensor size: {}x{}x{}", m_itensor_channels, m_itensor_height,
                    m_itensor_width);
}

/// @brief 深度模型后处理
/// @param result 结果信息
void DepthNet::PostProcess(unsigned long &result) {
    // step0: 获取模型输出数据
    result = (unsigned long)otensor.m_tensors[0].m_viraddr;
    AISDK_LOG_TRACE("[DepthNet] postprocess: original H={} W={} C={} elem_bytes={} result={}", m_otensor_height,
                    m_otensor_width, m_itensor_channels, m_otensor_element_byte, result);
}

/// @brief 执行深度网络推理
/// @param baseinput 输入图像向量
/// @param baseresult 输出深度模型结果
/// @return absl::Status 推理状态（成功或错误信息）
absl::Status DepthNet::Inference(const std::vector<Image> &baseinput, unsigned long &baseresult) {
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
        AISDK_LOG_TRACE("[DepthNet] Inference Error!");
    }

    return ret;
}

}  // namespace aisdk::algorithm
