#include "hand_rtmtiny_nimble.h"

#include <absl/status/status.h>
#include <absl/status/statusor.h>
#include <aibase/source/base/aibase_time.h>
#include <aibase/source/base/log.h>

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
absl::Status RTMTinyNimbleDLT::Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                                    aisdk::xengine::SessionConfig &session) {
    // step1：调用基类初始化方法，完成公共网络参数设置
    auto ret = CalculatorBaseNet::Init(algo, model, session);
    if (!ret.ok()) {
        return ret;
    }

    // step2: 配置input, output tensor信息
    itensor_format_ = itensor.m_tensors[0].m_dimtype;
    otensor_format_ = otensor.m_tensors[0].m_dimtype;

    // step3: 初始化坐标变换系数（创建线性映射序列： 热图坐标 -> 原始图像坐标）
    mul_coeff_ = linspace<float>(0, 1, output_feat_shape_, false);
    mem_left_hand.resize(mem_size);
    mem_right_hand.resize(mem_size);

    AISDK_LOG_TRACE("[RTMTinyNimbleDLTNet] init keypoint_num_ {}", keypoint_num_);
    return ret;
}

/**
 * @brief 执行输入数据的预处理工作(single image input)
 *
 * 该函数负责3个核心预处理任务：
 * 1. 图像归一化：将输入图像转换为模型需要的格式（CHW/HWC）并应用标准化
 * 2. 尺度参数计算：根据虚拟相机内参计算特征缩放比例
 * 3. 状态信息传递：缓存当前帧的时空上下文信息（左右手/时间戳等）
 *
 * @param baseinput 包含输入图像、虚拟相机模型和时空上下文的结构体
 */
void RTMTinyNimbleDLT::PreProcess(const MonoHandNimbleInputs &baseinput) {
    int height = 0;
    int width = 0;
    int channels = 0;

    // step1: input参数设置
    int index_input = this->m_net->GetInputTensorIndex("input");
    if (itensor_format_ == aisdk::xengine::TensorFormat::CHW) {
        channels = itensor.m_tensors[index_input].m_dims[0];
        height = itensor.m_tensors[index_input].m_dims[1];
        width = itensor.m_tensors[index_input].m_dims[2];
    } else if (itensor_format_ == aisdk::xengine::TensorFormat::HWC) {
        height = itensor.m_tensors[index_input].m_dims[0];
        width = itensor.m_tensors[index_input].m_dims[1];
        channels = itensor.m_tensors[index_input].m_dims[2];
    }

    int element_byte = itensor.m_tensors[index_input].m_elementbyte;
    char *mem = (char *)itensor.m_tensors[index_input].m_viraddr;

    // 将OpenCV图像数据复制到模型输入缓冲区
    auto &img = baseinput.img_input.m_mat;

    // // debug
    // cv::Mat img = cv::imread("/sdcard/Android/data/com.xreal.evapro.nebula/files/128_128.png", cv::IMREAD_GRAYSCALE);
    // if (img.empty()) {
    //     AISDK_LOG_ERROR("nimble_debug, read 128_128.png failed");
    // }

    cv::Mat image_resized(img.size(), CV_32FC1, mem);
    img.convertTo(image_resized, CV_32FC1);

    // 图像归一化
    image_resized = (image_resized - img_mean_) / img_std_;

    // step2: f_scale参数设置
    int index_sacle = this->m_net->GetInputTensorIndex("f_scale");
    char *sacle = (char *)itensor.m_tensors[index_sacle].m_viraddr;
    float *sacle_value = (float *)sacle;
    auto l_K = baseinput.virtual_camera->get_camera_intrinsics();
    sacle_value[0] = l_K.fx_ / standard_fscale_;

    // // debug scale_value
    // AISDK_LOG_TRACE("nimble_debug_output sacle_value: sacle_value {}", sacle_value[0]);

    // step3: mem_in参数设置
    int index_mem = this->m_net->GetInputTensorIndex("mem_in");
    char *mem_hand_c = (char *)itensor.m_tensors[index_mem].m_viraddr;
    float *mem_hand = (float *)mem_hand_c;

    if (baseinput.is_left != 0. && baseinput.timestamp - last_left_time < reset_mem_time) {
        for (int i = 0; i < mem_size; i++) {
            mem_hand[i] = mem_left_hand[i];
        }
        for (int i = 0; i < 10; i++) {
            AISDK_LOG_TRACE("[RTMTinyNimbleDLTNet], use prev left hand mem {}", mem_hand[i]);
        }
    } else if (baseinput.is_left == 0. && baseinput.timestamp - last_right_time < reset_mem_time) {
        for (int i = 0; i < mem_size; i++) {
            mem_hand[i] = mem_right_hand[i];
        }
        for (int i = 0; i < 10; i++) {
            AISDK_LOG_TRACE("[RTMTinyNimbleDLTNet], use prev right hand mem {}", mem_hand[i]);
        }
    } else {
        AISDK_LOG_TRACE("[RTMTinyNimbleDLTNet] reset mem");
        for (int i = 0; i < mem_size; i++) {
            mem_hand[i] = 0;
        }
    }
    AISDK_LOG_TRACE("[RTMTinyNimbleDLTNet] PreProcess success, mem_size: {}", mem_size);

    // // debug mem_hand
    // AISDK_LOG_TRACE("nimble_debug_output mem_hand: count[{}]", mem_size);
    // for (int i = 0; i < mem_size; i++) {
    //     AISDK_LOG_TRACE("nimble_debug_output mem_hand: index_{} {}", i, mem_hand[i]);
    // }

    // virtual camera
    virtual_camera_ = baseinput.virtual_camera;

    // is_left
    is_left_ = baseinput.is_left;

    // input timestamp
    input_timestamp_ = baseinput.timestamp;
}

/**
 * @brief 执行模型输出的后处理，生成3D手部关键点
 *
 * 该函数执行核心后处理流程：
 * 1. 提取2D热力图特征并转换为图像坐标
 * 2. 求解全局手部姿态(SVD分解)
 * 3. 处理左右手翻转逻辑
 * 4. 解码局部关节角度和形状参数
 * 5. 融合全局姿态和局部关节生成3D关键点
 * 6. 坐标转换（相机坐标系→世界坐标系）
 * 7. 计算关键点置信度得分
 *
 * @param result 输出结果结构体，将被填充3D关键点和置信度
 */
void RTMTinyNimbleDLT::PostProcess(MonoHandNimbleOutputs &result) {
    // 检查输出张量是否按批次打包（非批次模式直接返回）
    if (!otensor.m_packed_bybatch) {
        return;
    }

    // std::vector<Vec2f_t> rsnkpt;
    result.kpts.resize(keypoint_num_);

    // step1: 处理feat_x模型输出（特征图X方向处理）
    int index_feat_x = this->m_net->GetOutputTensorIndex("feat_x");
    int _c = 1;
    int _h = otensor.m_tensors[index_feat_x].m_dims[0];
    int _w = otensor.m_tensors[index_feat_x].m_dims[1];
    int element_byte = otensor.m_tensors[index_feat_x].m_elementbyte;
    char *feat_x_mem = (char *)otensor.m_tensors[index_feat_x].m_viraddr;
    float *feat_x_data = (float *)feat_x_mem;

    // 对X方向热力图执行softmax（最后一维）
    std::vector<float> feat_x_softmax_data(_c * _h * _w);
    softmax_last_dim(feat_x_data, feat_x_softmax_data.data(), {1, _h, _w});

    // 计算X坐标：softmax概率分布 × 插值系数 × 图像尺寸
    for (size_t i = 0; i < keypoint_num_; i++) {
        result.kpts[i][0] =
            std::inner_product(mul_coeff_.begin(), mul_coeff_.end(), feat_x_softmax_data.begin() + i * _w, 0.0F) *
            static_cast<float>(input_image_shape_);
    }

    // step2: 处理feat_y模型输出（特征图Y方向处理）
    int index_feat_y = this->m_net->GetOutputTensorIndex("feat_y");
    _c = 1;
    _h = otensor.m_tensors[index_feat_y].m_dims[0];
    _w = otensor.m_tensors[index_feat_y].m_dims[1];
    element_byte = otensor.m_tensors[index_feat_y].m_elementbyte;
    char *feat_y_mem = (char *)otensor.m_tensors[index_feat_y].m_viraddr;
    float *feat_y_data = (float *)feat_y_mem;

    // 对Y方向热力图执行softmax（最后一维）
    std::vector<float> feat_y_softmax_data(_c * _h * _w);
    softmax_last_dim(feat_y_data, feat_y_softmax_data.data(), {1, _h, _w});

    // 计算Y坐标：softmax概率分布 × 插值系数 × 图像尺寸
    for (size_t i = 0; i < keypoint_num_; i++) {
        result.kpts[i][1] =
            std::inner_product(mul_coeff_.begin(), mul_coeff_.end(), feat_y_softmax_data.begin() + i * _w, 0.0F) *
            static_cast<float>(input_image_shape_);
    }

    // // debug result_kpts
    // AISDK_LOG_TRACE("nimble_debug_output result_kpts: count[{}]", keypoint_num_);
    // for (int i = 0; i < keypoint_num_; ++i) {
    //     AISDK_LOG_TRACE("nimble_debug_output result_kpts: index_{} {} {}", i, result.kpts[i][0], result.kpts[i][1]);
    // }

    // step3: 处理svd_pt模型输出（svd姿态求解）
    int index_svd_pt = this->m_net->GetOutputTensorIndex("svd_pt");
    float *svd_pt_ptr = (float *)otensor.m_tensors[index_svd_pt].m_viraddr;
    Eigen::Map<Eigen::Matrix<float, 7, 3, Eigen::RowMajor>> svd_pt(svd_pt_ptr);

    // // debug svd_pt
    // int svd_pt_output_num = otensor.m_tensors[index_svd_pt].m_dims[0] * otensor.m_tensors[index_svd_pt].m_dims[1];
    // AISDK_LOG_TRACE("nimble_debug_output svd_pt: count[{}]", svd_pt_output_num);
    // for (int i = 0; i < svd_pt_output_num; i++) {
    //     AISDK_LOG_TRACE("nimble_debug_output svd_pt: index_{} {}", i, svd_pt_ptr[i]);
    // }

    // 定义SVD使用的固定源点集（7个参考点）
    Eigen::Matrix<float, 7, 3> svd_src_pt;
    svd_src_pt << 0., 0., 0.,          // 手腕点
        0.1, 0., 0.,                   // 向量点1
        0., 0.1, 0.,                   // 向量点2
        0., 0., 0.1,                   // 向量点3
        -0.07071068, -0.07071068, 0.,  // 对角点1
        -0.07071068, 0., -0.07071068,  // 对角点2
        0., -0.07071068, -0.07071068;  // 对角点3

    // SVD求解全局手部变换矩阵
    Eigen::Isometry3f global_hand_pose = get_transform_with_svd(svd_src_pt, svd_pt);
    Eigen::Matrix3f global_rotation = global_hand_pose.rotation();

    // step4: 左右手翻转处理
    AISDK_LOG_TRACE("is_left {} ", is_left_);
    if (is_left_) {
        // // 水平翻转2D关键点（左手镜像处理）
        for (size_t i = 0; i < keypoint_num_; i++) {
            result.kpts[i][0] = input_image_shape_ - result.kpts[i][0];
        }

        // 构建X轴翻转矩阵并应用于全局旋转
        Eigen::Matrix3f flip_x;
        flip_x << -1, 0, 0, 0, 1, 0, 0, 0, 1;
        global_rotation.noalias() = flip_x * global_rotation;
    }

    // shape
    float shape_param = 0.0;
    // GlobalPredictorService::getInstance().update_hand_scale(shape_param + 1);
    // shape_param = GlobalPredictorService::getInstance().get_hand_scale() - 1;

    // step5: 处理svd_pt模型输出（局部关节解码）
    int index_angle = this->m_net->GetOutputTensorIndex("angle");
    float *angle_ptr = (float *)otensor.m_tensors[index_angle].m_viraddr;
    std::vector<float> local_angles(angle_ptr, angle_ptr + 171);

    // // debug angle
    // int index_angle_output_num = otensor.m_tensors[index_angle].m_dims[0] * otensor.m_tensors[index_angle].m_dims[1];
    // AISDK_LOG_TRACE("nimble_debug_output angle: count[{}]", index_angle_output_num);
    // for (int i = 0; i < index_angle_output_num; i++) {
    //     AISDK_LOG_TRACE("nimble_debug_output angle: index_{} {}", i, angle_ptr[i]);
    // }

    // 解码关节角度为有效弧度值
    local_angles = decode_hand_angle(local_angles);

    // 基于形状参数和关节角度解码局部关节点
    auto local_kpt = decode_hand_joints(shape_param, local_angles);

    // step6: 3D关键点融合
    // 将局部关节旋转到全局坐标系（26个关节点）
    Eigen::Matrix<float, 26, 3> rel_kpt_26 = (global_rotation * local_kpt.transpose()).transpose();

    // 分割主要关键点（21个）和辅助关键点（5个）
    Eigen::Matrix<float, 21, 3> rel_kpt = rel_kpt_26.block(0, 0, 21, 3);
    Eigen::Matrix<float, 5, 3> rel_kpt_else = rel_kpt_26.block(21, 0, 5, 3);

    // 获取虚拟相机内参矩阵
    Eigen::Matrix3f intrix_matrix;
    auto l_K = virtual_camera_->get_camera_intrinsics();
    intrix_matrix << l_K.fx_, 0, l_K.cx_, 0, l_K.fy_, l_K.cy_, 0, 0, 1;

    // // debug intrix_matrix
    // AISDK_LOG_TRACE("nimble_debug_output intrix_matrix: count[{}]", intrix_matrix.rows() * intrix_matrix.cols());
    // for (int i = 0; i < intrix_matrix.rows(); ++i) {
    //     for (int j = 0; j < intrix_matrix.cols(); ++j) {
    //         AISDK_LOG_TRACE("nimble_debug_output intrix_matrix: index_[{}][{}] {}", i, j, intrix_matrix(i, j));
    //     }
    // }

    // step7: 处理模型输出的sigma结果（不确定性加权）
    int index_sigma = this->m_net->GetOutputTensorIndex("sigma");
    float *sigma_ptr = (float *)otensor.m_tensors[index_sigma].m_viraddr;
    std::vector<float> sigma(sigma_ptr, sigma_ptr + 63);  // 21关键点 * 3个sigma

    // // debug sigma
    // int index_sigma_output_num = otensor.m_tensors[index_sigma].m_dims[0] * otensor.m_tensors[index_sigma].m_dims[1];
    // AISDK_LOG_TRACE("nimble_debug_output sigma: count[{}]", index_sigma_output_num);
    // for (int i = 0; i < index_sigma_output_num; i++) {
    //     AISDK_LOG_TRACE("nimble_debug_output sigma: index_{} {}", i, sigma_ptr[i]);
    // }

    // 计算关键点权重（基于不确定性估计）
    Eigen::MatrixXf kpt_weight = cal_kpt_weight(sigma);

    // step8: 最终3D关键点计算
    Eigen::Matrix<float, 21, 3> global_kpt = get_3d_kpt(rel_kpt,        // 21个关键点的相对3D坐标
                                                        result.kpts,    // 2D检测关键点
                                                        intrix_matrix,  // 相机内参
                                                        kpt_weight      // 关键点置信权重
    );

    // // debug global_kpt
    // AISDK_LOG_TRACE("nimble_debug_output global_kpt: count[{}]", global_kpt.rows() * global_kpt.cols());
    // for (int i = 0; i < global_kpt.rows(); ++i) {
    //     for (int j = 0; j < global_kpt.cols(); ++j) {
    //         AISDK_LOG_TRACE("nimble_debug_output global_kpt: index_[{}][{}] {}", i, j, global_kpt(i, j));
    //     }
    // }

    // 合并主关键点和辅助关键点
    std::vector<Eigen::Vector3f> glbal_kpt_v3f;
    glbal_kpt_v3f.reserve(26);
    for (int i = 0; i < 21; ++i) {
        glbal_kpt_v3f.emplace_back(global_kpt(i, 0), global_kpt(i, 1), global_kpt(i, 2));
    }

    // 以手腕为基准点计算辅助关键点（5个）
    Eigen::Matrix<float, 1, 3> root_3d = global_kpt.block(0, 0, 1, 3);
    for (int i = 0; i < 5; ++i) {
        rel_kpt_else.row(i) += root_3d;
        glbal_kpt_v3f.emplace_back(rel_kpt_else(i, 0), rel_kpt_else(i, 1), rel_kpt_else(i, 2));
    }

    // 相机坐标系→世界坐标系转换
    glbal_kpt_v3f = virtual_camera_->eye_to_world(glbal_kpt_v3f);

    AISDK_LOG_TRACE("global_kpt in cam coordinate");
    result.res3d.resize(26);
    for (int i = 0; i < 26; i++) {
        AISDK_LOG_TRACE("{}, {}, {},", glbal_kpt_v3f[i][0], glbal_kpt_v3f[i][1], glbal_kpt_v3f[i][2]);
        result.res3d[i] = Vec3f_t{glbal_kpt_v3f[i][0], glbal_kpt_v3f[i][1], glbal_kpt_v3f[i][2]};
    }
    AISDK_LOG_TRACE("[RTMTinyNimbleDLTNet] infer kpt success");

    // 置信度计算（基于不确定性参数计算整体置信度（sigmoid平均的补数））
    float score = 0.;
    for (float value : sigma) {
        score += 1. / (1. + std::exp(-1. * value));  // sigmoid函数
    }

    // step9: 处理模型输出的mem
    int index_mem = this->m_net->GetOutputTensorIndex("mem_out");
    float *mem_hand = (float *)otensor.m_tensors[index_mem].m_viraddr;

    if (mem_size > 0 && mem_size <= mem_right_hand.size()) {
        if (is_left_) {
            for (int i = 0; i < mem_size; i++) {
                // AISDK_LOG_INFO("mem_left_hand[{}]: {}, mem_size: {}, mem_hand: {}", i, mem_hand[i], mem_size,
                //               fmt::ptr(mem_hand));
                mem_left_hand[i] = mem_hand[i];
                AISDK_LOG_TRACE("[RTMTinyNimbleDLTNet] update left hand mem");
            }
            last_left_time = input_timestamp_;
        } else {
            for (int i = 0; i < mem_size; i++) {
                // AISDK_LOG_INFO("mem_right_hand[{}]: {}, mem_size: {}, mem_hand: {}", i, mem_hand[i], mem_size,
                //                fmt::ptr(mem_hand));
                mem_right_hand[i] = mem_hand[i];
            }
            last_right_time = input_timestamp_;
            AISDK_LOG_TRACE("[RTMTinyNimbleDLTNet] update right hand mem");
            for (int i = 0; i < 10; i++) {
                AISDK_LOG_TRACE("[RTMTinyNimbleDLTNet], right hand mem {}", mem_right_hand[i]);
            }
        }
    } else {
        AISDK_LOG_TRACE("[RTMTinyNimbleDLTNet] PostProcess mem_size error, mem_size: {}", mem_size);
    }

    result.kpt3d_score = 1 - (score / sigma.size());  // 最终置信度
}

/**
 * @brief 执行端到端的手部关键点检测推理流程
 *
 * 此函数实现完整推理流水线：输入预处理 → 模型执行 → 结果后处理。包含详细的
 *
 * @param baseinput 输入数据结构（包含手部ROI图像、手性标记等）
 * @return absl::StatusOr<MonoHandNimbleOutputs> 成功返回手部3D关键点及置信度，
 *         失败返回UnavailableError
 */
absl::StatusOr<MonoHandNimbleOutputs> RTMTinyNimbleDLT::Inference(const MonoHandNimbleInputs &baseinput) {
    // step1: 预处理
    {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG("3d_nimble_Preprocess");
#endif
        PreProcess(baseinput);
    }

    // step2: 模型推理
    MonoHandNimbleOutputs baseresult;
    absl::Status ret;
    {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG("3d_nimble_RunNet");
#endif
        ret = m_net->RunNet();
    }

    // step3: 后处理
    if (ret.ok()) {
        {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
            TIMER_ONCE_WITH_TAG("3d_nimble_PostProcess");
#endif
            PostProcess(baseresult);
        }
        return baseresult;
    }

    return absl::UnavailableError("failed to get 3d hand kpt result from RTMTinyNimbleDLT");
}

}  // namespace aisdk::algorithm
