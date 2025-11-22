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

class RTMTinyNimbleDLTFlora : public MonoNimbleDLTBaseNet {
   public:
   RTMTinyNimbleDLTFlora()=default;
    absl::Status Init(aisdk::xengine::NetAlgoConfig &algo, aisdk::xengine::ModelConfig &model,
                                aisdk::xengine::SessionConfig &session);
    void PreProcess(const MonoHandNimbleInputs &baseinput);
    void PostProcess(MonoHandNimbleOutputs &result);
    absl::StatusOr<MonoHandNimbleOutputs> Inference(const MonoHandNimbleInputs &baseinput) override;

   private:
    aisdk::xengine::TensorFormat itensor_format_;
    aisdk::xengine::TensorFormat otensor_format_;
    unsigned int input_image_shape_ = 128;
    unsigned int output_feat_shape_ = 256;
    unsigned int keypoint_num_ = 21;
    std::vector<float> mul_coeff_;

    float standard_fscale_ = 200;
    std::vector<float> mem_left_hand;
    std::vector<float> mem_right_hand;
    
    double reset_mem_time = 0.05;  // s
    double last_left_time = 0;
    double last_right_time = 0;
    
    bool is_left_ = false;
    std::shared_ptr<base::PerspectiveCameraModel> virtual_camera_ = nullptr; 
    double input_timestamp_;

    int m_itensor_index_feat;
    int m_itensor_index_sacle;
    int m_itensor_index_mem_in;
    int m_otensor_index_svd_pt;
    int m_otensor_index_angle;
    int m_otensor_index_sigma;
    int m_otensor_index_mem;
};

}  // namespace aisdk::algorithm