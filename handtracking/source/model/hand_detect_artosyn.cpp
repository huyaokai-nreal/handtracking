#include "hand_detect_artosyn.h"

#include <aibase/source/base/aibase_time.h>
#include <aibase/source/base/profiling.h>
#include <aibase/source/xengine/cv/xr_cv.h>
#include <aibase/source/xengine/nrhal_common.h>
#include <aibase/source/xengine/nrhal_define.h>

#include "handtracking/source/common/nrnet_define.h"
#include "handtracking/source/func/netalgo_utils.h"

namespace aisdk::algorithm {

// 调用获取接口会崩溃，暂时这么写
void ArtosynHandDetectNetv2::ArtosynHandDetectNetV2reset() {
    itensor.m_tensors[0].m_name = "images";
    // itensor.m_tensors[0].m_dimtype = TensorFormat::NCHW;
    itensor.m_tensors[0].m_elementype = aisdk::xengine::ElementType::UINT8;
    itensor.m_tensors[0].m_elementbyte = 1;
    itensor.m_tensors[0].m_artosyn_dims.achName = "images";
    itensor.m_tensors[0].m_artosyn_dims.achType = "uint8";
    itensor.m_tensors[0].m_artosyn_dims.u32Height = 192;
    itensor.m_tensors[0].m_artosyn_dims.u32OriChannels = 1;
    itensor.m_tensors[0].m_artosyn_dims.u32Width = 256;

    otensor.m_tensors[0].m_name = "output_box";
    // otensor.m_tensors[0].m_dimtype = TensorFormat::NCHW;
    otensor.m_tensors[0].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    otensor.m_tensors[0].m_elementbyte = 4;
    otensor.m_tensors[0].m_artosyn_dims.achName = "output_box";
    otensor.m_tensors[0].m_artosyn_dims.achType = "float";
    otensor.m_tensors[0].m_artosyn_dims.u32Height = 12;
    otensor.m_tensors[0].m_artosyn_dims.u32OriChannels = 4;
    otensor.m_tensors[0].m_artosyn_dims.u32Width = 16;

    otensor.m_tensors[1].m_name = "output_cls";
    // otensor.m_tensors[1].m_dimtype = TensorFormat::NCHW;
    otensor.m_tensors[1].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    otensor.m_tensors[1].m_elementbyte = 4;
    otensor.m_tensors[1].m_artosyn_dims.achName = "output_cls";
    otensor.m_tensors[1].m_artosyn_dims.u32Height = 12;
    otensor.m_tensors[1].m_artosyn_dims.u32OriChannels = 3;
    otensor.m_tensors[1].m_artosyn_dims.u32Width = 16;
    return;
}

/// @brief 优化的CHW到HWC转换函数
/// @param src 原始数据指针
/// @param dest 目标向量
/// @param channels 通道数
/// @param height 高度
/// @param width 宽度
/// @return 成功返回true，失败返回false
bool ArtosynHandDetectNetv2::ConvertCHWToHWC(float *src, float *dest, int channels, int height, int width) {
    // 验证输入参数有效性
    if (!src || !dest || channels <= 0 || height <= 0 || width <= 0) {
        AISDK_LOG_ERROR("[ArtosynHandDetectV2] Invalid input params: src[{}], channels[{}], height[{}], width[{}]",
                        static_cast<void *>(src), channels, height, width);
        return false;
    }

    const int spatial_size = height * width;
    const int row_stride = width * channels;
    for (int h = 0; h < height; h++) {
        const int height_offset = h * width;

        for (int c = 0; c < channels; c++) {
            const float *src_channel = src + c * spatial_size + height_offset;
            float *dst_row = dest + h * row_stride + c;

            for (int w = 0; w < width; w++) {
                dst_row[w * channels] = src_channel[w];
            }
        }
    }

    return true;
}

/// @brief 初始化手势检测网络
/// @param algo 算法配置参数（后处理参数等）
/// @param model 模型配置（模型路径，输入输出规格等）
/// @param session 会话配置（批量大小，设备选择等）
/// @return absl::Status 返回初始化状态
absl::Status ArtosynHandDetectNetv2::Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                                          aisdk::xengine::SessionConfig &session) {
    // step1: 批量处理策略配置
    if (model.dont_batch && session.batch > 1) {
        m_session_batch = session.batch;
        m_net_batch1 = true;
        session.batch = 1;
    }

    // step2: 调用基类初始化方法，完成公共网络参数设置
    auto ret = CalculatorBaseNet::Init(algo, model, session);
    if (!ret.ok()) {
        AISDK_LOG_ERROR("[ArtosynHandDetectV2] calculatorbasenet init failed");
        return ret;
    }

    ArtosynHandDetectNetV2reset();

    // step3：获取输入层索引并解析输入尺寸
    const int index_images = 0;  // m_net->GetInputTensorIndex("images");
    aisdk::xengine::ArtosynTensorDims &input_dims = itensor.m_tensors[index_images].m_artosyn_dims;
    AISDK_LOG_TRACE("[ArtosynHandDetectV2] artosyn detect input height[{}], width[{}]", input_dims.u32Height,
                    input_dims.u32Width);

    // step4: 计算特征网格尺寸（输入尺寸/网格步长）
    m_grid_h = input_dims.u32Height / m_grid_stride;
    m_grid_w = input_dims.u32Width / m_grid_stride;

    // step5: 预分配锚点容器空间（网格总数 = 行数×列数）
    m_grid_anchor.resize(m_grid_h * m_grid_w);

    // step6: 生成网格锚点系统
    const float base_anchor_width = 33.0f;   // 参考宽度（像素）
    const float base_anchor_height = 30.0f;  // 参考宽度（像素）
    for (auto i = 0; i < m_grid_h; i++) {
        for (auto j = 0; j < m_grid_w; j++) {
            const int index = i * m_grid_w + j;

            // 计算网格中心坐标（原点在图像中心）
            m_grid_anchor[index].grid_x = j - 0.5f;  // X轴中心位置
            m_grid_anchor[index].grid_y = i - 0.5f;  // Y轴中心位置

            // 设置锚点基准尺寸（基于典型手部尺寸）
            m_grid_anchor[index].anchor_rw = base_anchor_width;
            m_grid_anchor[index].anchor_rh = base_anchor_height;
        }
    }

    return ret;
}

/**
 * @brief 执行批量输入预处理
 * @param net_input 输入图像集合（多批次/多路输入）
 */
void ArtosynHandDetectNetv2::PreProcess(const std::vector<Image> &net_input) {
    AISDK_LOG_TRACE("[ArtosynHandDetectV2] PreProcess");

    // step1: 检查输入数量与模型配置是否匹配（输入数量必须匹配且模型已配置批处理模式）
    int ai = itensor.m_batch * itensor.m_multishape_num;  // 模型预期输入数量 = 批次大小 × 多形状数
    int bi = net_input.size();                            // 实际输入图像数量
    if (ai != bi || itensor.m_packed_bybatch == false) {
        // clang-format off
        AISDK_LOG_ERROR(
            "[ArtosynHandDetectV2] PreProcess ai[{}] not equal to bi[{}] or m_apcked_bybatch[{}] is false, do not do preprocess. itensor.m_batch[{}], itensor.m_multishape_num[{}]",
            ai, bi, itensor.m_packed_bybatch, itensor.m_batch, itensor.m_multishape_num);
        // clang-format on
        return;
    }

    // step2: 遍历处理每张输入图像
    for (int i = 0; i < bi; i++) {
        auto &img = net_input[i].m_mat;
        m_origin_img_width = img.cols;   // 原始图像宽度
        m_origin_img_height = img.rows;  // 原始图像高度

        // step3: 计算张量索引位置
        int multi_i = i / itensor.m_batch;  // 多形状索引（支持多种输入形状）
        int batch_i = i % itensor.m_batch;  // 批次索引（当前批次中的位置）

        // step4: 解析输入尺寸
        const auto &itensor_i = itensor.m_tensors[multi_i];
        int channels = itensor_i.m_artosyn_dims.u32OriChannels;
        int height = itensor_i.m_artosyn_dims.u32Height;
        int width = itensor_i.m_artosyn_dims.u32Width;

        // step5: 准备张量内存信息
        int element_byte = itensor_i.m_elementbyte;                    // 张量元素字节大小
        int mem_size = height * width * channels * element_byte;       // 单张输入所需内存大小
        char *mem = (char *)itensor_i.m_viraddr + batch_i * mem_size;  // 当前输入的目标内存地址

        // step6: resize. 这里使用优化过后的版本进行resize，性能更好(opencv::resize 离线测试10ms， 优化版本1ms)
        cv::Mat image_resized(cv::Size(width, height), CV_8UC1, mem);  // 创建目标内存包装矩阵
        aisdk::xengine::resize_fixed_ratio_63to32(img, image_resized);

        // // 使用opencv::resize的逻辑，性能不好，已不再使用
        // {
        //     // step7: 计算宽高缩放比例
        //     float wratio = float(width) / float(m_origin_img_width);    // 宽度缩放比例
        //     float hratio = float(height) / float(m_origin_img_height);  // 高度缩放比例

        //     // step8: 计算最佳缩放比例并选择插值方法
        //     float ratio = std::min(wratio, hratio);                        // 取最小缩放比例（保持宽高比）
        //     int tmp = (ratio < 1.0f) ? cv::INTER_AREA : cv::INTER_LINEAR;  // 缩小用区域插值，放大用线性插值

        //     cv::Mat image_resized(cv::Size(width, height), CV_8UC1, mem);  // 创建目标内存包装矩阵
        //     cv::resize(img, image_resized, cv::Size(width, height), 0, 0, tmp);
        // }
    }
}

/**
 * @brief 执行检测结果后处理
 * @param result 输出结果容器（包含左右手检测框信息）
 */
void ArtosynHandDetectNetv2::PostProcess(DetOutputInternal &result) {
    AISDK_LOG_TRACE("[ArtosynHandDetectV2] PostProcess");

    // step1: 检查输出tensor支持批处理
    if (otensor.m_packed_bybatch == false) {
        AISDK_LOG_ERROR("[ArtosynHandDetectV2] postprocess otensor.m_packed_bybatch is not true");
        return;
    }

    // step2: 初始化结果容器
    result.images_lhand_rects.resize(otensor.m_batch);
    result.images_rhand_rects.resize(otensor.m_batch);

    // step3: 获取输出张量索引
    const int index_box = 0;  // m_net->GetOutputTensorIndex("output_box");
    const int index_cls = 1;  // m_net->GetOutputTensorIndex("output_cls");

    // step4: 批次循环处理，目前不支持多batch，batch始终为1
    for (int batch_i = 0; batch_i < otensor.m_batch; batch_i++) {
        const auto &box_tensor = otensor.m_tensors[index_box];
        const auto &cls_tensor = otensor.m_tensors[index_cls];

        const int box_c = box_tensor.m_artosyn_dims.u32OriChannels;
        const int box_h = box_tensor.m_artosyn_dims.u32Height;
        const int box_w = box_tensor.m_artosyn_dims.u32Width;
        const int box_size = box_h * box_w;

        const int cls_c = cls_tensor.m_artosyn_dims.u32OriChannels;
        const int cls_h = cls_tensor.m_artosyn_dims.u32Height;
        const int cls_w = cls_tensor.m_artosyn_dims.u32Width;
        const int cls_size = cls_h * cls_w;

        // 维度一致性检查
        if (box_h != cls_h || box_w != cls_w || box_h != m_grid_h || box_w != m_grid_w) {
            AISDK_LOG_WARN("[ArtosynHandDetectV2] Feature map dimensions mismatch: box({}x{}), cls({}x{}), grid({}x{})",
                           box_h, box_w, cls_h, cls_w, m_grid_h, m_grid_w);
            continue;
        }

        // step5: 计算当前输出尺度下的内存起始位置，并获取数据内容到box_data和cls_data中
        float *box_data_origin = reinterpret_cast<float *>(box_tensor.m_viraddr) +
                                 batch_i * box_h * box_w * box_c * box_tensor.m_elementbyte;
        float *cls_data_origin = reinterpret_cast<float *>(cls_tensor.m_viraddr) +
                                 batch_i * cls_h * cls_w * cls_c * cls_tensor.m_elementbyte;

        // 从CHW转换为HWC格式
        std::vector<float> box_data(box_size * box_c);
        std::vector<float> cls_data(cls_size * cls_c);
        ConvertCHWToHWC(box_data_origin, box_data.data(), box_c, box_h, box_w);
        ConvertCHWToHWC(cls_data_origin, cls_data.data(), cls_c, cls_h, cls_w);

        // for debug
        // int box_num = box_c * box_h * box_w;
        // AISDK_LOG_TRACE("[ArtosynHandDetectV2] PostProcess, begin to output box info, box_num[{}]", box_num);
        // for (int i = 0; i < box_num; i++) {
        //     AISDK_LOG_TRACE("[ArtosynHandDetectV2] PostProcess, i[{}], box_data[{}]", i, box_data[i]);
        // }

        // AISDK_LOG_TRACE("[ArtosynHandDetectV2] PostProcess, end to output box info");

        // int cls_num = cls_c * cls_h * cls_w;
        // AISDK_LOG_TRACE("[ArtosynHandDetectV2] PostProcess, begin to output cls info, cls_num[{}]", cls_num);
        // for (int i = 0; i < cls_num; i++) {
        //     AISDK_LOG_TRACE("[ArtosynHandDetectV2] PostProcess, i[{}], cls_data[{}]", i, cls_data[i]);
        // }

        // AISDK_LOG_TRACE("[ArtosynHandDetectV2] PostProcess, end to output cls info");

        AISDK_LOG_TRACE(
            "[ArtosynHandDetectV2] Get Results. cls_c[{}], cls_h[{}], cls_w[{}], box_c[{}], box_h[{}], bow_w[{}]",
            cls_c, cls_h, cls_w, box_c, box_h, box_w);

        // step6: 特征图遍历，遍历所有网格单元，获取合理结果并保存到tmp_result中
        std::vector<DetectRect> tmp_result;
        tmp_result.reserve(cls_h * cls_w);  // 预申请空间，最多会有cls_h * cls_w个结果。
        const float stride_x2 = m_grid_stride * 2.0f;

        // 预计算网格锚点索引
        const int grid_size = m_grid_h * m_grid_w;
        std::vector<uint32_t> grid_indices(grid_size);
        for (int i = 0; i < m_grid_h; i++) {
            for (int j = 0; j < m_grid_w; j++) {
                grid_indices[i * m_grid_w + j] = i * m_grid_w + j;
            }
        }

        // 主处理循环
        for (int idx = 0; idx < grid_size; idx++) {
            const int idx_i = idx / m_grid_w;
            const int idx_j = idx % m_grid_w;

            // 计算HWC格式下的索引
            const int cls_idx = (idx_i * cls_w + idx_j) * cls_c;
            const int box_idx = (idx_i * box_w + idx_j) * box_c;

            // 获取置信度分数
            const float obj_score = cls_data[cls_idx];

            /**
             * 初步过滤低置信度网格
             * 因为cls_data中的数据都是< 1的，所以，如果obj_score <=
             * m_score_threshold， 则left_score和right_score必定不满足 score >
             * m_score_threshold的要求，所以可以提前退出检查。
             */
            if (obj_score <= m_score_threshold) continue;

            // 计算左右手分数
            const float left_score = cls_data[cls_idx + 1] * obj_score;
            const float right_score = cls_data[cls_idx + 2] * obj_score;

            // 确定主导手和最终分数
            const bool is_left = left_score > right_score;
            const float score = is_left ? left_score : right_score;

            // 分数阈值检查
            if (score <= m_score_threshold) continue;

            // 获取坐标数据
            const float coord_x = box_data[box_idx];
            const float coord_y = box_data[box_idx + 1];
            const float coord_w = box_data[box_idx + 2];
            const float coord_h = box_data[box_idx + 3];

            // 计算当前网格在特征图中的索引
            const uint32_t grid_idx = grid_indices[idx];
            const auto &anchor = m_grid_anchor[grid_idx];

            // 创建检测结果
            DetectRect tmp;

            /**
             * 创建检测矩形对象并填充信息(xywh)
             * 计算宽度(w)：公式源于网络设计 (pow(coord[2]*2, 2) * 锚点基准宽)
             * 计算高度(h)：公式源于网络设计 (pow(coord[3]*2, 2) * 锚点基准高)
             * 计算中心点x坐标：(coord[0]*2 + 网格x位置) * 网格步长 - 宽度/2
             * 计算中心点y坐标：(coord[1]*2 + 网格y位置) * 网格步长 - 高度/2
             */
            tmp.w = 4.0f * coord_w * coord_w * anchor.anchor_rw;
            tmp.h = 4.0f * coord_h * coord_h * anchor.anchor_rh;
            tmp.x = (coord_x * stride_x2 + anchor.grid_x * m_grid_stride) - tmp.w * 0.5f;
            tmp.y = (coord_y * stride_x2 + anchor.grid_y * m_grid_stride) - tmp.h * 0.5f;

            // 填充其他信息
            tmp.confidence = score;
            tmp.left_confidence = cls_data[cls_idx + 1];
            tmp.right_confidence = cls_data[cls_idx + 2];
            tmp.is_left = is_left;
            tmp.nms_suppressed = false;

            tmp_result.emplace_back(tmp);
        }

        AISDK_LOG_TRACE("[ArtosynHandDetectV2] tmp_result size(before nms): {}", tmp_result.size());
        auto &lhand_rect = result.images_lhand_rects[batch_i];
        auto &rhand_rect = result.images_rhand_rects[batch_i];

        // step7: 对获取的临时结果，应用非极大值抑制(NMS)，消除重叠框
        nms(tmp_result, m_iou_threshold);
        AISDK_LOG_TRACE("[ArtosynHandDetectV2] tmp_result size(after nms): {}", tmp_result.size());

        // step8: 获取不同输入格式下的height和width，并进一步计算输入张量与原始图像的缩放比例和填充
        int height = itensor.m_tensors[0].m_artosyn_dims.u32Height;
        int width = itensor.m_tensors[0].m_artosyn_dims.u32Width;

        // 计算输入张量和原始图像的缩放比例和填充
        float min_ratio =
            std::min(float(width) / float(m_origin_img_width), float(height) / float(m_origin_img_height));
        const float inverse_min_ratio = 1.0f / min_ratio;
        float padx = (float(width) - float(m_origin_img_width) * min_ratio) / 2;
        float pady = (float(height) - float(m_origin_img_height) * min_ratio) / 2;

        // step9: 遍历经过NMS后的检测框，获取一组最终左右手的结果，填充到lhand_rect和rhand_rect中
        for (auto &iter : tmp_result) {
            if ((!lhand_rect.empty()) && (!rhand_rect.empty())) {
                break;
            }

            if (iter.nms_suppressed) {
                continue;
            }

            // 将框坐标从网络输入尺寸转换回原始图像尺寸
            iter.x = std::round((iter.x - padx) * inverse_min_ratio);
            iter.y = std::round((iter.y - pady) * inverse_min_ratio);
            iter.w = std::round(iter.w * inverse_min_ratio);
            iter.h = std::round(iter.h * inverse_min_ratio);

            if ((iter.is_left) && (lhand_rect.empty())) {
                AISDK_LOG_TRACE("[ArtosynHandDetectV2] push lhand rect: x:{}, y:{}, w:{}, h:{}", iter.x, iter.y, iter.w,
                                iter.h);
                lhand_rect.push_back(iter);
            } else if ((!iter.is_left) && (rhand_rect.empty())) {
                AISDK_LOG_TRACE("[ArtosynHandDetectV2] push rhand rect: x:{}, y:{}, w:{}, h:{}", iter.x, iter.y, iter.w,
                                iter.h);
                rhand_rect.push_back(iter);
            } else {
                // do nothing
            }
        }
    }
}

/**
 * @brief 执行手部检测推理流程
 * @param baseinput 输入图像集合（支持多批次输入）
 * @param baseresult 输出检测结果容器
 * @return absl::Status 返回推理状态（包含错误信息）
 */
absl::Status ArtosynHandDetectNetv2::Inference(const std::vector<Image> &baseinput, DetOutputInternal &baseresult) {
    if (m_net_batch1) {  // 不支持单批次处理，多张图统一进行一次处理
        // clang-format off
        AISDK_LOG_ERROR(
            "[ArtosynHandDetectV2] Inference failed, not support ArtosynHandDetectNetv2::Inference single batch branch");
        // clang-format on
        return absl::UnavailableError("failed to do inference in ArtosynHandDetectNetv2");
    }

    // step1: 预处理
    {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG("Artosyn_det_PreProcess");
#endif
        PreProcess(baseinput);
    }

    // step2: 模型推理
    absl::Status ret;
    {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG("Artosyn_det_RunNet");
#endif
        ret = m_net->RunNet();
    }

    // step3: 后处理
    if (ret.ok()) {
        {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
            TIMER_ONCE_WITH_TAG("Artosyn_det_PostProcess");
#endif
            PostProcess(baseresult);
        }

        AISDK_LOG_TRACE("[ArtosynHandDetectV2] Inference baseresult.images_lhand_rects[0].size(): {}",
                        baseresult.images_lhand_rects[0].size());
        AISDK_LOG_TRACE("[ArtosynHandDetectV2] Inference baseresult.images_lhand_rects[1].size(): {}",
                        baseresult.images_lhand_rects[1].size());
        AISDK_LOG_TRACE("[ArtosynHandDetectV2] Inference baseresult.images_rhand_rects[0].size(): {}",
                        baseresult.images_rhand_rects[0].size());
        AISDK_LOG_TRACE("[ArtosynHandDetectV2] Inference baseresult.images_rhand_rects[1].size(): {}",
                        baseresult.images_rhand_rects[1].size());
    } else {
        // 失败时清空容器（防止脏数据）
        baseresult.images_lhand_rects.resize(otensor.m_batch);
        baseresult.images_rhand_rects.resize(otensor.m_batch);
        AISDK_LOG_TRACE("[ArtosynHandDetectV2] Inference  Error!");
    }

    return ret;
}

}  // namespace aisdk::algorithm
