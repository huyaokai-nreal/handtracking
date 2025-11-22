#include "hand_rtmtiny_nimble_artosyn.h"

#include <absl/status/status.h>
#include <absl/status/statusor.h>
#include <aibase/source/base/aibase_time.h>
#include <aibase/source/base/log.h>
#include <aibase/source/xengine/nrhal_define.h>

#include <numeric>

#include "handtracking/source/common/common_math.h"
#include "handtracking/source/func/pose_solver.h"
#include "handtracking/source/func/softmax.h"

namespace aisdk::algorithm {

/**
 * @description:
 * @param {float* restrict} input_hm: input heatmap, 1x32x32x32
 * @param {float* restrict} kpt_x_out: output x coords, normalized to 0-1, 1x21
 * @param {float* restrict} kpt_y_out: output y coords, normalized to 0-1, 1x21
 * @return {*}
 */

// 调用获取接口会崩溃，暂时这么写
void ArtosynRTMTinyNimbleDLT::HandRtmtinyNimbleArtosynreset() {
    // itensor部分
    itensor.m_multishape_num = 3;  // 有三个tensor输入
    itensor.m_tensors[0].m_name = "f_scale";
    itensor.m_tensors[0].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    itensor.m_tensors[0].m_elementbyte = 4;
    itensor.m_tensors[0].m_artosyn_dims.achName = "f_scale";
    itensor.m_tensors[0].m_artosyn_dims.achType = "float";
    itensor.m_tensors[0].m_artosyn_dims.achStepType = "";
    itensor.m_tensors[0].m_artosyn_dims.achLayoutType = "";
    itensor.m_tensors[0].m_artosyn_dims.u32Height = 1;
    itensor.m_tensors[0].m_artosyn_dims.u32OriChannels = 1;
    itensor.m_tensors[0].m_artosyn_dims.u32Width = 1;

    itensor.m_tensors[1].m_name = "input";
    itensor.m_tensors[1].m_elementype = aisdk::xengine::ElementType::UINT8;
    itensor.m_tensors[1].m_elementbyte = 1;
    itensor.m_tensors[1].m_artosyn_dims.achName = "input";
    itensor.m_tensors[1].m_artosyn_dims.achType = "uint8";
    itensor.m_tensors[1].m_artosyn_dims.achStepType = "";
    itensor.m_tensors[1].m_artosyn_dims.achLayoutType = "";
    itensor.m_tensors[1].m_artosyn_dims.u32Height = 128;
    itensor.m_tensors[1].m_artosyn_dims.u32OriChannels = 1;
    itensor.m_tensors[1].m_artosyn_dims.u32Width = 128;

    itensor.m_tensors[2].m_name = "mem_in";
    itensor.m_tensors[2].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    itensor.m_tensors[2].m_elementbyte = 4;
    itensor.m_tensors[2].m_artosyn_dims.achName = "mem_in";
    itensor.m_tensors[2].m_artosyn_dims.achType = "float";
    itensor.m_tensors[2].m_artosyn_dims.achStepType = "";
    itensor.m_tensors[2].m_artosyn_dims.achLayoutType = "";
    itensor.m_tensors[2].m_artosyn_dims.u32Height = 1;
    itensor.m_tensors[2].m_artosyn_dims.u32OriChannels = 384;
    itensor.m_tensors[2].m_artosyn_dims.u32Width = 1;

    // otensor部分
    otensor.m_multishape_num = 7;
    otensor.m_tensors[0].m_name = "sigma";
    otensor.m_tensors[0].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    otensor.m_tensors[0].m_elementbyte = 4;
    otensor.m_tensors[0].m_artosyn_dims.achName = "sigma";
    otensor.m_tensors[0].m_artosyn_dims.achType = "float";
    otensor.m_tensors[0].m_artosyn_dims.achStepType = "normal";
    otensor.m_tensors[0].m_artosyn_dims.achLayoutType = "float";
    otensor.m_tensors[0].m_artosyn_dims.u32Height = 21;
    otensor.m_tensors[0].m_artosyn_dims.u32OriChannels = 1;
    otensor.m_tensors[0].m_artosyn_dims.u32Width = 3;

    otensor.m_tensors[1].m_name = "score";
    otensor.m_tensors[1].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    otensor.m_tensors[1].m_elementbyte = 4;
    otensor.m_tensors[1].m_artosyn_dims.achName = "score";
    otensor.m_tensors[1].m_artosyn_dims.achType = "float";
    otensor.m_tensors[1].m_artosyn_dims.achStepType = "normal";
    otensor.m_tensors[1].m_artosyn_dims.achLayoutType = "float";
    otensor.m_tensors[1].m_artosyn_dims.u32Height = 1;
    otensor.m_tensors[1].m_artosyn_dims.u32OriChannels = 1;
    otensor.m_tensors[1].m_artosyn_dims.u32Width = 1;

    otensor.m_tensors[2].m_name = "feat_x";
    otensor.m_tensors[2].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    otensor.m_tensors[2].m_elementbyte = 4;
    otensor.m_tensors[2].m_artosyn_dims.achName = "feat_x";
    otensor.m_tensors[2].m_artosyn_dims.achType = "float";
    otensor.m_tensors[2].m_artosyn_dims.achStepType = "normal";
    otensor.m_tensors[2].m_artosyn_dims.achLayoutType = "float";
    otensor.m_tensors[2].m_artosyn_dims.u32Height = 21;
    otensor.m_tensors[2].m_artosyn_dims.u32OriChannels = 1;
    otensor.m_tensors[2].m_artosyn_dims.u32Width = 256;

    otensor.m_tensors[3].m_name = "feat_y";
    otensor.m_tensors[3].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    otensor.m_tensors[3].m_elementbyte = 4;
    otensor.m_tensors[3].m_artosyn_dims.achName = "feat_y";
    otensor.m_tensors[3].m_artosyn_dims.achType = "float";
    otensor.m_tensors[3].m_artosyn_dims.achStepType = "normal";
    otensor.m_tensors[3].m_artosyn_dims.achLayoutType = "float";
    otensor.m_tensors[3].m_artosyn_dims.u32Height = 21;
    otensor.m_tensors[3].m_artosyn_dims.u32OriChannels = 1;
    otensor.m_tensors[3].m_artosyn_dims.u32Width = 256;

    otensor.m_tensors[4].m_name = "mem_out";
    otensor.m_tensors[4].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    otensor.m_tensors[4].m_elementbyte = 4;
    otensor.m_tensors[4].m_artosyn_dims.achName = "mem_out";
    otensor.m_tensors[4].m_artosyn_dims.achType = "float";
    otensor.m_tensors[4].m_artosyn_dims.achStepType = "normal";
    otensor.m_tensors[4].m_artosyn_dims.achLayoutType = "float";
    otensor.m_tensors[4].m_artosyn_dims.u32Height = 1;
    otensor.m_tensors[4].m_artosyn_dims.u32OriChannels = 384;
    otensor.m_tensors[4].m_artosyn_dims.u32Width = 1;

    otensor.m_tensors[5].m_name = "angle";
    otensor.m_tensors[5].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    otensor.m_tensors[5].m_elementbyte = 4;
    otensor.m_tensors[5].m_artosyn_dims.achName = "angle";
    otensor.m_tensors[5].m_artosyn_dims.achType = "float";
    otensor.m_tensors[5].m_artosyn_dims.achStepType = "normal";
    otensor.m_tensors[5].m_artosyn_dims.achLayoutType = "float";
    otensor.m_tensors[5].m_artosyn_dims.u32Height = 19;
    otensor.m_tensors[5].m_artosyn_dims.u32OriChannels = 1;
    otensor.m_tensors[5].m_artosyn_dims.u32Width = 9;

    otensor.m_tensors[6].m_name = "svd_pt";
    otensor.m_tensors[6].m_elementype = aisdk::xengine::ElementType::FLOAT32;
    otensor.m_tensors[6].m_elementbyte = 4;
    otensor.m_tensors[6].m_artosyn_dims.achName = "svd_pt";
    otensor.m_tensors[6].m_artosyn_dims.achType = "float";
    otensor.m_tensors[6].m_artosyn_dims.achStepType = "normal";
    otensor.m_tensors[6].m_artosyn_dims.achLayoutType = "float";
    otensor.m_tensors[6].m_artosyn_dims.u32Height = 1;
    otensor.m_tensors[6].m_artosyn_dims.u32OriChannels = 1;
    otensor.m_tensors[6].m_artosyn_dims.u32Width = 21;
    return;
}

/**
 * @brief 初始化RTM-Tiny Nimble模型并配置运行时参数
 *
 * 该函数执行核心初始化流程：首先调用基类初始化方法构建网络计算图，
 * 然后设置模型特有的数据格式和运行时参数，包括：
 *  1. 记录输入/输出张量的内存布局格式
 *  2. 初始化后处理使用的线性空间插值系数
 *  3. 预分配左右手关键点记忆缓存区
 *
 * @param algo 网络算法配置（包含引擎类型、精度设置等）
 * @param model 模型结构配置（包含模型路径、输入输出名等）
 * @param session 会话配置（包含线程数、设备ID等运行时参数）
 * @return absl::Status 成功返回OkStatus()，失败返回错误状态（含基类初始化错误）
 */
absl::Status ArtosynRTMTinyNimbleDLT::Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                                           aisdk::xengine::SessionConfig &session) {
    // step1：调用基类初始化方法，完成公共网络参数设置
    auto ret = CalculatorBaseNet::Init(algo, model, session);
    if (!ret.ok()) {
        return ret;
    }

    // 暂时这么写，后续修改
    HandRtmtinyNimbleArtosynreset();

    // step2: 初始化坐标变换系数（创建线性映射序列： 热图坐标 -> 原始图像坐标）
    m_mul_coeff_ = linspace<float>(0, 1, m_output_feat_shape_, false);
    m_mem_left_hand.resize(m_mem_size);
    m_mem_right_hand.resize(m_mem_size);

    // 定义SVD使用的固定源点集（7个参考点）
    m_svd_src_pt << 0., 0., 0.,        // 手腕点
        0.1, 0., 0.,                   // 向量点1
        0., 0.1, 0.,                   // 向量点2
        0., 0., 0.1,                   // 向量点3
        -0.07071068, -0.07071068, 0.,  // 对角点1
        -0.07071068, 0., -0.07071068,  // 对角点2
        0., -0.07071068, -0.07071068;  // 对角点3

    // 构建X轴翻转矩阵并应用于全局旋转
    m_flip_x << -1, 0, 0, 0, 1, 0, 0, 0, 1;
    AISDK_LOG_TRACE("[ArtosynRTMTinyNimbleDLTNet] init m_keypoint_num_ {}", m_keypoint_num_);
    return ret;
}

/**
 * @brief 对单帧输入图像执行模型前处理操作（Mono 模式）
 *
 * 本函数执行模型推理前的关键预处理步骤，主要包括：
 *
 * 1. 图像数据拷贝：
 *    - 将 OpenCV 灰度图（CV_8UC1）直接复制到模型输入 tensor 的虚拟地址空间；
 *    - 若输入图像类型不为 CV_8UC1，则进行类型转换；
 *    - 注意：图像无需额外归一化或减均值，因相关操作已封装于 NPU 模型内部。
 *
 * 2. 相机尺度参数设置：
 *    - 读取虚拟相机内参（fx, fy 等）；
 *    - 计算 f_scale 并写入对应 tensor；
 *    - 更新内参矩阵（m_intrix_matrix）用于后续推理使用。
 *
 * 3. 手部记忆状态输入：
 *    - 根据左右手和时间戳差，决定是否复用上一帧的 memory；
 *    - 若时间间隔过长则清空（复位）memory；
 *    - 将选定的 memory 写入对应输入 tensor。
 *
 * 同时，本函数也缓存当前帧的相机指针、左右手标志位以及时间戳，供后续使用。
 *
 * @param baseinput 包含输入图像（灰度图）、虚拟相机参数和时间戳上下文的结构体
 */
void ArtosynRTMTinyNimbleDLT::PreProcess(const MonoHandNimbleInputs &baseinput) {
    // 获取tensor对应的index
    constexpr int index_input = 1;  // this->m_net->GetInputTensorIndex("input");
    constexpr int index_scale = 0;  // this->m_net->GetInputTensorIndex("f_scale");
    constexpr int index_mem = 2;    // this->m_net->GetInputTensorIndex("mem_in");

    auto &tensors = itensor.m_tensors;
    const auto &tensor_input = tensors[index_input];
    const auto &tensor_scale = tensors[index_scale];
    const auto &tensor_mem_in = tensors[index_mem];

    if ((!tensor_input.m_viraddr) || (!tensor_scale.m_viraddr) || (!tensor_mem_in.m_viraddr)) {
        AISDK_LOG_ERROR("[ArtosynRTMTinyNimbleDLT] preprocess failed. otensor addr is nullptr");
        return;
    }

    // step1: input参数设置
    // 将OpenCV图像数据复制到模型输入缓冲区(npu的模型不需要均值和归一化处理，在生成模型的时候，将这部分功能放到了模型内部)
    auto &img = baseinput.img_input.m_mat;

    // // debug
    // cv::Mat img = cv::imread("/usrdata/128_128.png", cv::IMREAD_GRAYSCALE);
    // if (img.empty()) {
    //     AISDK_LOG_ERROR("nimble_artosyn_debug, read 128_128.png failed");
    // }

    char *mem = (char *)tensor_input.m_viraddr;
    cv::Mat image(img.size(), CV_8UC1, mem);
    if (img.type() == CV_8UC1) {
        std::memcpy(mem, img.data, img.total());  // 直接拷贝，避免 convertTo 的开销
    } else {
        img.convertTo(image, CV_8UC1);  // 类型不一致时转换
    }

    // step2: f_scale参数设置
    float *scale_value = (float *)tensor_scale.m_viraddr;
    auto l_K = baseinput.virtual_camera->get_camera_intrinsics();
    scale_value[0] = l_K.fx_ / m_standard_fscale_;
    m_intrix_matrix << l_K.fx_, 0, l_K.cx_, 0, l_K.fy_, l_K.cy_, 0, 0, 1;

    // // debug scale_value
    // AISDK_LOG_TRACE("nimble_artosyn_debug_output scale_value: scale_value {}", scale_value[0]);

    // step3: mem_in参数设置
    float *mem_hand = (float *)tensor_mem_in.m_viraddr;
    const float timestamp_diff = baseinput.timestamp - (baseinput.is_left != 0. ? m_last_left_time : m_last_right_time);
    if ((baseinput.is_left != 0. && timestamp_diff < m_reset_mem_time) ||
        (baseinput.is_left == 0. && timestamp_diff < m_reset_mem_time)) {
        const float *source_mem = (baseinput.is_left != 0.) ? m_mem_left_hand.data() : m_mem_right_hand.data();
        std::copy(source_mem, source_mem + m_mem_size, mem_hand);

        for (int i = 0; i < std::min(10, m_mem_size); i++) {
            AISDK_LOG_TRACE("[ArtosynRTMTinyNimbleDLTNet], use prev {} hand mem {}",
                            baseinput.is_left != 0. ? "left" : "right", mem_hand[i]);
        }
    } else {
        AISDK_LOG_TRACE("[ArtosynRTMTinyNimbleDLTNet] reset mem");
        std::fill(mem_hand, mem_hand + m_mem_size, 0);
    }

    // // debug mem_hand
    // AISDK_LOG_TRACE("nimble_artosyn_debug_output mem_hand: count[{}]", m_mem_size);
    // for (int i = 0; i < m_mem_size; i++) {
    //     AISDK_LOG_TRACE("nimble_artosyn_debug_output mem_hand: index_{} {}", i, mem_hand[i]);
    // }

    m_virtual_camera_ = baseinput.virtual_camera;
    m_is_left_ = baseinput.is_left;
    m_input_timestamp_ = baseinput.timestamp;
    AISDK_LOG_TRACE("[ArtosynRTMTinyNimbleDLTNet] PreProcess success, mem_size: {}", m_mem_size);
}

/**
 * @brief 执行模型输出的后处理流程，生成26个手部3D关键点（21主关节点 + 5辅助点）
 *
 * 后处理主要包括以下步骤：
 * 1. 2D关键点解码：从模型输出的热力图（feat_x, feat_y）中解码二维坐标；
 * 2. 姿态恢复：基于SVD拟合，解算全局手部旋转；
 * 3. 翻转逻辑：处理左/右手坐标系统的镜像映射；
 * 4. 关节角度解码：将角度参数还原为骨骼结构下的旋转；
 * 5. 3D关键点融合：将局部关键点旋转并融合为全局三维坐标；
 * 6. 坐标系转换：从相机坐标系转换到世界坐标系；
 * 7. 置信度计算：基于输出不确定性估计（sigma）计算每个关键点的置信度；
 * 8. 状态缓存更新：保存当前帧的记忆状态（mem_out）用于下一帧推理。
 *
 * @param result 输出结构体，将填充3D关键点、置信度以及中间结果。
 */
void ArtosynRTMTinyNimbleDLT::PostProcess(MonoHandNimbleOutputs &result) {
    // 检查输出张量是否按批次打包（非批次模式直接返回）
    if (!otensor.m_packed_bybatch) {
        AISDK_LOG_ERROR("[ArtosynRTMTinyNimbleDLT] postprocess failed. otensor.m_packed_bybatch is false");
        return;
    }

    constexpr int index_feat_x = 2;  // this->m_net->GetOutputTensorIndex("feat_x");
    constexpr int index_feat_y = 3;  // this->m_net->GetOutputTensorIndex("feat_y");
    constexpr int index_svd_pt = 6;  // this->m_net->GetOutputTensorIndex("svd_pt");
    constexpr int index_angle = 5;   // this->m_net->GetOutputTensorIndex("angle");
    constexpr int index_sigma = 0;   // this->m_net->GetOutputTensorIndex("sigma");
    constexpr int index_mem = 4;     // this->m_net->GetOutputTensorIndex("mem_out");

    auto &tensors = otensor.m_tensors;
    const auto &tensor_x = tensors[index_feat_x];
    const auto &tensor_y = tensors[index_feat_y];
    const auto &tensor_svd = tensors[index_svd_pt];
    const auto &tensor_angle = tensors[index_angle];
    const auto &tensor_sigma = tensors[index_sigma];
    const auto &tensor_mem = tensors[index_mem];

    if ((!tensor_x.m_viraddr) || (!tensor_y.m_viraddr) || (!tensor_svd.m_viraddr) || (!tensor_angle.m_viraddr) ||
        (!tensor_sigma.m_viraddr) || (!tensor_mem.m_viraddr)) {
        AISDK_LOG_ERROR("[ArtosynRTMTinyNimbleDLT] postprocess failed. otensor addr is nullptr");
        return;
    }

    // step1: 解码热力图输出，获取2D关键点坐标（X/Y分别独立解码）
    const int feat_x_h = tensor_x.m_artosyn_dims.u32Height;
    const int feat_x_w = tensor_x.m_artosyn_dims.u32Width;
    const int feat_y_h = tensor_y.m_artosyn_dims.u32Height;
    const int feat_y_w = tensor_y.m_artosyn_dims.u32Width;

    // Softmax处理
    std::vector<float> feat_x_softmax_data(feat_x_w * m_keypoint_num_);
    std::vector<float> feat_y_softmax_data(feat_y_w * m_keypoint_num_);
    softmax_last_dim(static_cast<float *>(tensor_x.m_viraddr), feat_x_softmax_data.data(), {1, feat_x_h, feat_x_w});
    softmax_last_dim(static_cast<float *>(tensor_y.m_viraddr), feat_y_softmax_data.data(), {1, feat_y_h, feat_y_w});

    // 向量化坐标计算
    // 定义行优先布局的矩阵类型
    typedef Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> RowMajorMatrix;
    Eigen::Map<const RowMajorMatrix> softmax_x(feat_x_softmax_data.data(), m_keypoint_num_, feat_x_w);
    Eigen::Map<const RowMajorMatrix> softmax_y(feat_y_softmax_data.data(), m_keypoint_num_, feat_y_w);
    Eigen::Map<const Eigen::VectorXf> coeff_vec(m_mul_coeff_.data(), feat_x_w);

    const float img_size = static_cast<float>(m_input_image_shape_);
    Eigen::VectorXf kpts_x = (softmax_x * coeff_vec) * img_size;
    Eigen::VectorXf kpts_y = (softmax_y * coeff_vec) * img_size;

    // 关键点结果
    result.kpts.resize(m_keypoint_num_);
    if (m_is_left_) {
        kpts_x = Eigen::VectorXf::Constant(m_keypoint_num_, img_size) - kpts_x;
    }

    for (int i = 0; i < m_keypoint_num_; ++i) {
        result.kpts[i] = {kpts_x[i], kpts_y[i]};
    }

    // // debug result_kpts
    // AISDK_LOG_TRACE("nimble_artosyn_debug_output result_kpts: count[{}]", m_keypoint_num_);
    // for (int i = 0; i < m_keypoint_num_; ++i) {
    //     AISDK_LOG_TRACE("nimble_artosyn_debug_output result_kpts: index_{} {} {}", i, result.kpts[i][0],
    //                     result.kpts[i][1]);
    // }

    // step2: 解码svd姿态点，进行全局姿态恢复（返回旋转矩阵）
    float *svd_pt_ptr = (float *)tensor_svd.m_viraddr;
    Eigen::Map<Eigen::Matrix<float, 7, 3, Eigen::RowMajor>> svd_pt(svd_pt_ptr);

    // // debug svd_pt
    // int svd_pt_output_num = tensor_svd.m_artosyn_dims.u32Height * tensor_svd.m_artosyn_dims.u32Width *
    //                         tensor_svd.m_artosyn_dims.u32OriChannels;
    // AISDK_LOG_TRACE("nimble_artosyn_debug_output svd_pt: count[{}]", svd_pt_output_num);
    // for (int i = 0; i < svd_pt_output_num; i++) {
    //     AISDK_LOG_TRACE("nimble_artosyn_debug_output svd_pt: index_{} {}", i, svd_pt_ptr[i]);
    // }

    // step3: 若为左手，应用翻转矩阵进行坐标变换（镜像处理）
    Eigen::Isometry3f global_hand_pose = get_transform_with_svd(m_svd_src_pt, svd_pt);
    Eigen::Matrix3f global_rotation = global_hand_pose.rotation();
    AISDK_LOG_TRACE("is_left {} ", m_is_left_);
    if (m_is_left_) {
        global_rotation.noalias() = m_flip_x * global_rotation;
    }

    // step4: 解码模型输出的角度参数为关节角度（单位：弧度）
    float *angle_ptr = (float *)tensor_angle.m_viraddr;
    std::vector<float> local_angles(angle_ptr, angle_ptr + 171);

    // // debug angle
    // int angle_output_num = tensor_angle.m_artosyn_dims.u32Height * tensor_angle.m_artosyn_dims.u32Width *
    //                        tensor_angle.m_artosyn_dims.u32OriChannels;
    // AISDK_LOG_TRACE("nimble_artosyn_debug_output angle: count[{}]", angle_output_num);
    // for (int i = 0; i < angle_output_num; i++) {
    //     AISDK_LOG_TRACE("nimble_artosyn_debug_output angle: index_{} {}", i, angle_ptr[i]);
    // }

    // 解码关节角度为有效弧度值
    local_angles = decode_hand_angle(local_angles);

    // step5: 解码局部3D关节点（26个：21主 + 5辅助）
    float shape_param = 0.0;
    // GlobalPredictorService::getInstance().update_hand_scale(shape_param + 1);
    // shape_param = GlobalPredictorService::getInstance().get_hand_scale() - 1;
    auto local_kpt = decode_hand_joints(shape_param, local_angles);

    // step6: 应用全局旋转矩阵，将局部坐标变换为全局3D关键点坐标
    Eigen::Matrix<float, 26, 3> rel_kpt_26 = (global_rotation * local_kpt.transpose()).transpose();
    Eigen::Matrix<float, 21, 3> rel_kpt = rel_kpt_26.topRows<21>();        // 分割21个主要关键点
    Eigen::Matrix<float, 5, 3> rel_kpt_else = rel_kpt_26.bottomRows<5>();  // 分割5个辅助关键点

    // // debug m_intrix_matrix
    // AISDK_LOG_TRACE("nimble_artosyn_debug_output m_intrix_matrix: count[{}]",
    //                 m_intrix_matrix.rows() * m_intrix_matrix.cols());
    // for (int i = 0; i < m_intrix_matrix.rows(); ++i) {
    //     for (int j = 0; j < m_intrix_matrix.cols(); ++j) {
    //         AISDK_LOG_TRACE("nimble_artosyn_debug_output m_intrix_matrix: index_[{}][{}] {}", i, j,
    //                         m_intrix_matrix(i, j));
    //     }
    // }

    // step7: 解码sigma参数，计算每个3D关键点的权重（基于不确定性）
    float *sigma_ptr = (float *)tensor_sigma.m_viraddr;
    std::vector<float> sigma(sigma_ptr, sigma_ptr + 63);  // 21关键点 * 3个sigma

    // // debug sigma
    // int sigma_output_num = tensor_sigma.m_artosyn_dims.u32Height * tensor_sigma.m_artosyn_dims.u32Width *
    //                        tensor_sigma.m_artosyn_dims.u32OriChannels;
    // AISDK_LOG_TRACE("nimble_artosyn_debug_output sigma: count[{}]", sigma_output_num);
    // for (int i = 0; i < sigma_output_num; i++) {
    //     AISDK_LOG_TRACE("nimble_artosyn_debug_output sigma: index_{} {}", i, sigma_ptr[i]);
    // }

    // 计算关键点权重（基于不确定性估计）
    Eigen::MatrixXf kpt_weight = cal_kpt_weight(sigma);

    // step8: 融合2D/3D信息，根据投影几何生成最终21个主关键点的3D坐标
    Eigen::Matrix<float, 21, 3> global_kpt = get_3d_kpt(rel_kpt,          // 21个关键点的相对3D坐标
                                                        result.kpts,      // 2D检测关键点
                                                        m_intrix_matrix,  // 相机内参
                                                        kpt_weight        // 关键点置信权重
    );

    // // debug global_kpt
    // AISDK_LOG_TRACE("nimble_artosyn_debug_output global_kpt: count[{}]", global_kpt.rows() * global_kpt.cols());
    // for (int i = 0; i < global_kpt.rows(); ++i) {
    //     for (int j = 0; j < global_kpt.cols(); ++j) {
    //         AISDK_LOG_TRACE("nimble_artosyn_debug_output global_kpt: index_[{}][{}] {}", i, j, global_kpt(i, j));
    //     }
    // }

    // step9: 合并主关键点与辅助关键点，并从相机坐标系转换到世界坐标系
    std::vector<Eigen::Vector3f> glbal_kpt_v3f;
    glbal_kpt_v3f.reserve(26);
    const Eigen::Vector3f root_3d = global_kpt.row(0);
    rel_kpt_else.rowwise() += root_3d.transpose();

    for (int i = 0; i < 21; ++i) {
        glbal_kpt_v3f.emplace_back(global_kpt(i, 0), global_kpt(i, 1), global_kpt(i, 2));
    }

    for (int i = 0; i < 5; ++i) {
        glbal_kpt_v3f.emplace_back(rel_kpt_else(i, 0), rel_kpt_else(i, 1), rel_kpt_else(i, 2));
    }

    glbal_kpt_v3f = m_virtual_camera_->eye_to_world(glbal_kpt_v3f);

    AISDK_LOG_TRACE("global_kpt in cam coordinate");
    result.res3d.resize(26);
    for (int i = 0; i < 26; i++) {
        AISDK_LOG_TRACE("{}, {}, {},", glbal_kpt_v3f[i][0], glbal_kpt_v3f[i][1], glbal_kpt_v3f[i][2]);
        result.res3d[i] = Vec3f_t{glbal_kpt_v3f[i][0], glbal_kpt_v3f[i][1], glbal_kpt_v3f[i][2]};
    }
    AISDK_LOG_TRACE("[ArtosynRTMTinyNimbleDLTNet] infer kpt success");

    // step10: 保存当前帧的记忆状态（mem_out）以供后续帧使用
    float *mem_hand = (float *)tensor_mem.m_viraddr;
    if (m_mem_size > 0 && m_mem_size <= m_mem_right_hand.size()) {
        float *target = m_is_left_ ? m_mem_left_hand.data() : m_mem_right_hand.data();
        std::memcpy(target, mem_hand, m_mem_size * sizeof(float));

        // 更新时间戳
        (m_is_left_ ? m_last_left_time : m_last_right_time) = m_input_timestamp_;
    } else {
        AISDK_LOG_TRACE("[ArtosynRTMTinyNimbleDLTNet] PostProcess mem_size error, mem_size: {}", m_mem_size);
    }

    // step11: 基于sigma估计整体关键点置信度，作为该帧预测质量指标
    Eigen::Map<const Eigen::VectorXf> sigma_map(sigma.data(), sigma.size());
    const float score_sum = (1.0f / (1.0f + (-sigma_map.array()).exp())).sum();
    result.kpt3d_score = 1.0f - (score_sum / static_cast<float>(sigma.size()));  // 最终置信度

    // // debug kpt3d_score
    // AISDK_LOG_TRACE("nimble_artosyn_debug_output result.kpt3d_score[{}]", result.kpt3d_score);
}

/**
 * @brief 执行端到端的手部关键点检测推理流程
 *
 * 此函数实现完整推理流水线：输入预处理 → 模型执行 → 结果后处理。
 *
 * @param baseinput 输入数据结构（包含手部ROI图像、手性标记等）
 * @return absl::StatusOr<MonoHandNimbleOutputs> 成功返回手部3D关键点及置信度，
 *         失败返回UnavailableError
 */
absl::StatusOr<MonoHandNimbleOutputs> ArtosynRTMTinyNimbleDLT::Inference(const MonoHandNimbleInputs &baseinput) {
    // step1: 预处理
    {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG("Artosyn_3d_nimble_PreProcess");
#endif
        PreProcess(baseinput);
    }

    // step2: 模型推理
    MonoHandNimbleOutputs baseresult;
    absl::Status ret;
    {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG("Artosyn_3d_nimble_RunNet");
#endif
        ret = m_net->RunNet();
    }

    // step3: 后处理
    if (ret.ok()) {
        {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
            TIMER_ONCE_WITH_TAG("Artosyn_3d_nimble_PostProcess");
#endif
            PostProcess(baseresult);
        }
        return baseresult;
    }

    return absl::UnavailableError("failed to get 3d hand kpt result from ArtosynRTMTinyNimbleDLT");
}

}  // namespace aisdk::algorithm
