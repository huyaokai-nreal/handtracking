#include "hand_lift.h"

#include <absl/status/status.h>
#include <absl/status/statusor.h>
#include <aibase/source/base/log.h>
#include <aibase/source/base/types.h>
#include <fmt/format.h>

#include <cstring>

#include "handtracking/source/common/hand_define.h"
#include "handtracking/source/func/netalgo_utils.h"

namespace aisdk::algorithm {

absl::Status GMLPLiftNet::Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                               aisdk::xengine::SessionConfig &session) {
    auto ret = CalculatorBaseNet::Init(algo, model, session);
    if (!ret.ok()) {
        return ret;
    }

    itensor_format = checkshapeformat(model.vendor_type, itensor.m_tensors[0].m_rank);
    otensor_format = checkshapeformat(model.vendor_type, otensor.m_tensors[0].m_rank);
    m_leftcam_x.resize(kAlgoKeypointNum);
    m_leftcam_y.resize(kAlgoKeypointNum);
    m_rightcam_x.resize(kAlgoKeypointNum);
    m_rightcam_y.resize(kAlgoKeypointNum);

    return ret;
}

absl::Status GMLPLiftNet::SetCameraInfo(const std::shared_ptr<BaseCameraModel> &left_camera,
                                        const std::shared_ptr<BaseCameraModel> &right_camera) {
    left_camera_ = left_camera;
    right_camera_ = right_camera;
    return absl::OkStatus();
}

void GMLPLiftNet::PreProcess(const LiftNetInputs &inputs) {
    int ai = itensor.m_batch * itensor.m_multishape_num;
    int bi = 1;
    if (ai != bi || itensor.m_packed_bybatch == false) {
        return;
    }

    int multi_i, batch_i, height, width, channels, element_byte;
    for (int i = 0; i < bi; i++) {
        multi_i = i / itensor.m_batch;
        batch_i = i % itensor.m_batch;
        if (itensor_format == aisdk::xengine::TensorFormat::CHW) {
            channels = itensor.m_tensors[multi_i].m_dims[0];
            height = itensor.m_tensors[multi_i].m_dims[1];
            width = itensor.m_tensors[multi_i].m_dims[2];
        } else if (itensor_format == aisdk::xengine::TensorFormat::HWC) {
            height = itensor.m_tensors[multi_i].m_dims[0];
            width = itensor.m_tensors[multi_i].m_dims[1];
            channels = itensor.m_tensors[multi_i].m_dims[2];
        }
        element_byte = itensor.m_tensors[multi_i].m_elementbyte;

        int mem_size = height * width * channels * element_byte;
        char *mem = (char *)itensor.m_tensors[multi_i].m_viraddr + batch_i * mem_size;
        // printf("PreProcess: {}, {}, {}, {}\n", height, width,
        // channels, element_byte);
        float *temp = (float *)mem;
        const auto l_K = left_camera_->get_camera_intrinsics();
        const auto r_K = right_camera_->get_camera_intrinsics();

        for (int idx = 0; idx < kAlgoKeypointNum; idx++) {
            m_leftcam_x[idx] = (inputs.input_kpt_lcam[idx][0] - l_K.cx_) / l_K.fx_;
            m_leftcam_y[idx] = (inputs.input_kpt_lcam[idx][1] - l_K.cy_) / l_K.fy_;
            m_rightcam_x[idx] = (inputs.input_kpt_rcam[idx][0] - r_K.cx_) / r_K.fx_;
            m_rightcam_y[idx] = (inputs.input_kpt_rcam[idx][1] - r_K.cy_) / r_K.fy_;
        }
        std::vector<float> Tmatrix_leftcam = {0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1};

        std::vector<float> joint_seq(kAlgoKeypointNum * 3, 0);
        const auto cvL_T_cvR = right_camera_->get_cam_to_world_transform();

        std::vector<float> Tmatrix_lr = {cvL_T_cvR(0, 3), cvL_T_cvR(1, 3), cvL_T_cvR(2, 3), cvL_T_cvR(0, 0),
                                         cvL_T_cvR(0, 1), cvL_T_cvR(0, 2), cvL_T_cvR(1, 0), cvL_T_cvR(1, 1),
                                         cvL_T_cvR(1, 2), cvL_T_cvR(2, 0), cvL_T_cvR(2, 1), cvL_T_cvR(2, 2)};

        auto buffer_x = temp;
        auto buffer_y = temp + 128;

        // leftcam uv (0-41)
        for (int i = 0; i < kAlgoKeypointNum; i++) {
            buffer_x[i * 2] = m_leftcam_x[i];
            buffer_x[i * 2 + 1] = m_leftcam_y[i];
        }
        // leftcam to leftcam T matrix (42-53)
        for (int i = 0; i < 12; i++) {
            buffer_x[i + 42] = Tmatrix_leftcam[i];
        }
        // lefthand (54)
        buffer_x[54] = inputs.is_left;

        // Sequence data from last timepoint (55-117)
        for (int i = 0; i < 63; i++) {
            buffer_x[i + 55] = joint_seq[i];
        }

        // Zero padding (118-127) do nothing

        // rightcam uv (0-41) + 128
        for (int i = 0; i < kAlgoKeypointNum; i++) {
            buffer_y[i * 2] = m_rightcam_x[i];
            buffer_y[i * 2 + 1] = m_rightcam_y[i];
        }

        // leftcam to rightcam T matrix (42-53) + 128
        for (int i = 0; i < 12; i++) {
            buffer_y[i + 42] = Tmatrix_lr[i];
        }

        // lefthand (54) + 128
        buffer_y[54] = inputs.is_left;

        // Sequence data from last timepoint (55-117) + 128
        for (int i = 0; i < 63; i++) {
            buffer_y[i + 55] = joint_seq[i];
        }
        // Zero padding (118-127) + 128 do nothing
    }
}

void GMLPLiftNet::PostProcess(LiftNetOutputs &outputs) {
    if (otensor.m_packed_bybatch == false) {
        return;
    }

    int _h, _w, _c, element_byte;
    for (int multi_i = 0; multi_i < otensor.m_multishape_num; multi_i++) {
        for (int batch_i = 0; batch_i < otensor.m_batch; batch_i++) {
            if (otensor_format == aisdk::xengine::TensorFormat::CHW) {
                _c = otensor.m_tensors[multi_i].m_dims[0];
                _h = otensor.m_tensors[multi_i].m_dims[1];
                _w = otensor.m_tensors[multi_i].m_dims[2];
            } else if (otensor_format == aisdk::xengine::TensorFormat::HWC) {
                _h = otensor.m_tensors[multi_i].m_dims[0];
                _w = otensor.m_tensors[multi_i].m_dims[1];
                _c = otensor.m_tensors[multi_i].m_dims[2];
            }
            element_byte = otensor.m_tensors[multi_i].m_elementbyte;
            char *mem = (char *)otensor.m_tensors[multi_i].m_viraddr + batch_i * _h * _w * _c * element_byte;
            float *_data = (float *)mem;

            outputs.res3d.resize(21);
            float corruption_cam = 0.5;

            for (int i = 0; i < kAlgoKeypointNum; i++) {
                auto leftZ = _data;
                auto rightZ = _data + 21;

                Vec3f_t leftcam_XYZ{leftZ[i] * m_leftcam_x[i], leftZ[i] * m_leftcam_y[i], leftZ[i]};
                Vec3f_t rightcam_XYZ{rightZ[i] * m_rightcam_x[i], rightZ[i] * m_rightcam_y[i], rightZ[i]};

                Vec3f_t rightcam_root_cv(rightcam_XYZ[0], rightcam_XYZ[1], rightcam_XYZ[2]);
                Vec3f_t rightcam_root_cv_to_left = right_camera_->get_cam_to_world_transform() * rightcam_root_cv;
                Vec3f_t rightcam_to_left_XYZ{rightcam_root_cv_to_left.x(), rightcam_root_cv_to_left.y(),
                                             rightcam_root_cv_to_left.z()};
                outputs.res3d[i] = corruption_cam * leftcam_XYZ + (1 - corruption_cam) * rightcam_to_left_XYZ;
            }
        }
    }
}

absl::StatusOr<LiftNetOutputs> GMLPLiftNet::Inference(const LiftNetInputs &inputs) {
    AISDK_LOG_TRACE("[GMLPLiftNet] Inference");
    PreProcess(inputs);
    auto ret = m_net->RunNet();
    if (ret.ok()) {
        LiftNetOutputs outputs;
        PostProcess(outputs);
        return outputs;
    }
    AISDK_LOG_WARN(ret.message());
    return absl::UnavailableError("failed to get resutl form gmlpliftnet v3");
}

absl::Status GMLPLiftNet3::Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                                aisdk::xengine::SessionConfig &session) {
    auto ret = CalculatorBaseNet::Init(algo, model, session);

    if (!ret.ok()) {
        return ret;
    }

    m_leftcam_x.resize(kAlgoKeypointNum);
    m_leftcam_y.resize(kAlgoKeypointNum);
    m_rightcam_x.resize(kAlgoKeypointNum);
    m_rightcam_y.resize(kAlgoKeypointNum);
    mem_left_hand.resize(86);
    mem_right_hand.resize(86);

    return ret;
}

void GMLPLiftNet3::transfer_to_standard_stereo_input() {
    using KptMatrix = Eigen::Matrix<float, 21, 3>;
    KptMatrix left_kpt_homo = KptMatrix::Ones();
    KptMatrix right_kpt_homo = KptMatrix::Ones();
    for (size_t i = 0; i < kAlgoKeypointNum; i++) {
        left_kpt_homo(i, 0) = m_leftcam_x[i];
        left_kpt_homo(i, 1) = m_leftcam_y[i];
        right_kpt_homo(i, 0) = m_rightcam_x[i];
        right_kpt_homo(i, 1) = m_rightcam_y[i];
    }
    left_kpt_homo.noalias() = (rot_left_ * left_kpt_homo.transpose()).transpose();
    right_kpt_homo.noalias() = (rot_right_ * right_kpt_homo.transpose()).transpose();
    left_kpt_homo = left_kpt_homo.array().colwise() / left_kpt_homo.array().col(2);
    right_kpt_homo = right_kpt_homo.array().colwise() / right_kpt_homo.array().col(2);
    for (size_t i = 0; i < kAlgoKeypointNum; i++) {
        m_leftcam_x[i] = left_kpt_homo(i, 0);
        m_leftcam_y[i] = left_kpt_homo(i, 1);
        m_rightcam_x[i] = right_kpt_homo(i, 0);
        m_rightcam_y[i] = right_kpt_homo(i, 1);
    }
}

absl::Status GMLPLiftNet3::SetCameraInfo(const std::shared_ptr<BaseCameraModel> &left_camera,
                                         const std::shared_ptr<BaseCameraModel> &right_camera) {
    left_camera_ = left_camera;
    right_camera_ = right_camera;
    auto [rot_left, rot_right, baseline] =
        get_rotations_for_standard_stereo(right_camera->get_cam_to_world_transform().matrix().cast<double>());
    rot_left_ = rot_left.cast<float>();
    rot_right_ = rot_right.cast<float>();
    baseline_ = baseline;
    return absl::OkStatus();
}

absl::StatusOr<LiftNetOutputs> GMLPLiftNet3::Inference(const LiftNetInputs &inputs) {
    AISDK_LOG_TRACE("[GMLPLiftNet3] Inference");
    PreProcess(inputs);
    auto ret = m_net->RunNet();
    if (ret.ok()) {
        LiftNetOutputs outputs;
        PostProcess(inputs, outputs);
        return outputs;
    }
    AISDK_LOG_WARN(ret.message());
    return absl::UnavailableError("failed to get resutl form gmlpliftnet v3");
}

void GMLPLiftNet3::PreProcess(const LiftNetInputs &inputs) {
    int index_input = this->m_net->GetInputTensorIndex("feat");
    int input_channels = itensor.m_tensors[index_input].m_dims[0];
    int input_height = itensor.m_tensors[index_input].m_dims[1];
    int input_width = itensor.m_tensors[index_input].m_dims[2];
    int element_byte = itensor.m_tensors[index_input].m_elementbyte;
    int mem_size = input_height * input_width * input_channels * element_byte;
    char *mem = (char *)itensor.m_tensors[index_input].m_viraddr;

    float *temp = (float *)mem;

    auto l_K = left_camera_->get_camera_intrinsics();
    AISDK_LOG_TRACE("[GMLPLiftNet3] lcam cx={}, cy={}, fx={}, fy={}", l_K.cx_, l_K.cy_, l_K.fx_, l_K.fy_);
    auto r_K = right_camera_->get_camera_intrinsics();
    AISDK_LOG_TRACE("[GMLPLiftNet3] rcam cx={}, cy={}, fx={}, fy={}", r_K.cx_, r_K.cy_, r_K.fx_, r_K.fy_);

    for (int idx = 0; idx < kAlgoKeypointNum; idx++) {
        // AISDK_LOG_TRACE("[GMLPLiftNet3] lkpt({}): 0={}, 1={}", idx, inputs.input_kpt_lcam[idx][0],
        //                 inputs.input_kpt_lcam[idx][1]);
        // AISDK_LOG_TRACE("[GMLPLiftNet3] rkpt({}): 0={}, 1={}", idx, inputs.input_kpt_rcam[idx][0],
        //                 inputs.input_kpt_rcam[idx][1]);

        m_leftcam_x[idx] = (inputs.input_kpt_lcam[idx][0] - l_K.cx_) / l_K.fx_;
        m_leftcam_y[idx] = (inputs.input_kpt_lcam[idx][1] - l_K.cy_) / l_K.fy_;
        m_rightcam_x[idx] = (inputs.input_kpt_rcam[idx][0] - r_K.cx_) / r_K.fx_;
        m_rightcam_y[idx] = (inputs.input_kpt_rcam[idx][1] - r_K.cy_) / r_K.fy_;
    }

    transfer_to_standard_stereo_input();

    auto buffer_x = temp;
    auto buffer_y = temp + 43;

    for (int i = 0; i < kAlgoKeypointNum; i++) {
        buffer_x[i * 2] = m_leftcam_x[i];
        buffer_x[i * 2 + 1] = m_leftcam_y[i];

        // AISDK_LOG_TRACE("[GMLPLiftNet3] buffer_x, {}: {}, {}: {}", i * 2, buffer_x[i * 2], i * 2 + 1,
        //                buffer_x[i * 2 + 1]);
    }
    buffer_x[42] = inputs.is_left;
    for (int i = 0; i < kAlgoKeypointNum; i++) {
        buffer_y[i * 2] = m_rightcam_x[i];
        buffer_y[i * 2 + 1] = m_rightcam_y[i];
        // AISDK_LOG_TRACE("[GMLPLiftNet3] buffer_y, {}: {}, {}: {}", i * 2, buffer_y[i * 2], i * 2 + 1,
        //                 buffer_y[i * 2 + 1]);
    }
    buffer_y[42] = inputs.is_left;

    AISDK_LOG_TRACE("[GMLPLiftNet3] buffer_x[42]={}, buffer_y[42]={}", buffer_x[42], buffer_y[42]);

    int index_mem = this->m_net->GetInputTensorIndex("mem_in");
    int mem_channels = itensor.m_tensors[index_mem].m_dims[0];
    int mem_height = itensor.m_tensors[index_mem].m_dims[1];
    int mem_width = itensor.m_tensors[index_mem].m_dims[2];
    element_byte = itensor.m_tensors[index_mem].m_elementbyte;
    mem_size = mem_height * mem_width * mem_channels;

    char *mem_hand_c = (char *)itensor.m_tensors[index_mem].m_viraddr;
    float *mem_hand = (float *)mem_hand_c;
    if (inputs.is_left != 0. && (inputs.timestamp - last_left_time) < reset_mem_time) {
        memcpy(mem_hand, mem_right_hand.data(), mem_size);
    } else if (inputs.is_left == 0. && (inputs.timestamp - last_right_time) < reset_mem_time) {
        memcpy(mem_hand, mem_right_hand.data(), mem_size);
    } else {
        memset(mem_hand, 0, mem_size);
    }
}

void GMLPLiftNet3::PostProcess(const LiftNetInputs &inputs, LiftNetOutputs &outputs) {
    int index_output = this->m_net->GetOutputTensorIndex("depth");
    char *mem = (char *)otensor.m_tensors[index_output].m_viraddr;
    float *_data = (float *)mem;

    outputs.res3d.resize(21);
    float corruption_cam = 0.5;

    for (int i = 0; i < kAlgoKeypointNum; i++) {
        auto leftZ = _data;
        auto rightZ = _data + 21;

        auto left_depth = leftZ[i] * baseline_;
        auto right_depth = rightZ[i] * baseline_;

        Eigen::Vector3f leftcam_XYZ;
        Eigen::Vector3f rightcam_XYZ;

        leftcam_XYZ << left_depth * m_leftcam_x[i], left_depth * m_leftcam_y[i], left_depth;
        rightcam_XYZ << right_depth * m_rightcam_x[i], right_depth * m_rightcam_y[i], right_depth;

        leftcam_XYZ.noalias() = rot_left_.transpose() * leftcam_XYZ;
        rightcam_XYZ.noalias() = rot_right_.transpose() * rightcam_XYZ;

        Eigen::Vector3f rightcam_to_left_XYZ = right_camera_->get_cam_to_world_transform() * rightcam_XYZ;
        Eigen::Vector3f final_kpt = corruption_cam * leftcam_XYZ + (1 - corruption_cam) * rightcam_to_left_XYZ;

        outputs.res3d[i] = Vec3f_t{final_kpt.x(), final_kpt.y(), final_kpt.z()};
    }

    int index_mem = this->m_net->GetOutputTensorIndex("mem_out");

    int mem_channels = otensor.m_tensors[index_mem].m_dims[0];
    int mem_height = otensor.m_tensors[index_mem].m_dims[1];
    int mem_width = otensor.m_tensors[index_mem].m_dims[2];

    int mem_size = mem_height * mem_width * mem_channels;
    float *mem_hand = (float *)otensor.m_tensors[index_mem].m_viraddr;

    if (inputs.is_left != 0.) {
        memcpy(mem_left_hand.data(), mem_hand, mem_size);
        last_left_time = inputs.timestamp;
    } else {
        memcpy(mem_right_hand.data(), mem_hand, mem_size);
        last_right_time = inputs.timestamp;
    }
}

}  // namespace aisdk::algorithm