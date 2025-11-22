#include <absl/status/status.h>
#include <aibase/source/base/aibase_time.h>
#include <aibase/source/base/camera_model.h>
#include <aibase/source/base/log.h>
#include <aibase/source/base/types.h>
#include <aibase/source/xgraph/xgraph.h>

#include <memory>
#include <opencv2/core/matx.hpp>
#include <vector>

#include "handtracking/source/common/NR_GlobalPredictorService.h"
#include "handtracking/source/common/NR_Transfer.h"
#include "handtracking/source/common/hand_define.h"
#include "handtracking/source/common/headpose_struct_internal.h"
#include "handtracking/source/common/kpt2d_struct_internal.h"
#include "handtracking/source/common/kpt3d_struct_internal.h"
#include "handtracking/source/common/metrics.h"
#include "handtracking/source/common/nrcore_define.h"
#include "handtracking/source/func/keypoint3d_solver.h"
#include "handtracking/source/func/netalgo_utils.h"
namespace aisdk::algorithm {
class MonoHandKpt3D25DCalculator : public xgraph::CalculatorBase {
   private:
    std::unique_ptr<Keypoint3DSolver> solver_;
    std::shared_ptr<base::BaseCameraModel> lcam_model_ = nullptr;
    std::shared_ptr<base::BaseCameraModel> rcam_model_ = nullptr;
    float last_kpt3d_weight_ = 0.1;

   public:
    static absl::Status GetContract(xgraph::CalculatorContract* cc) {
        AISDK_LOG_TRACE("[MonoHandKpt3D25DCalculator] GetContract start");
        cc->InputSidePackets().Tag("CAM_INFO_INPUT").Set<std::vector<std::shared_ptr<aisdk::base::BaseCameraModel>>>();
        cc->Inputs().Tag("LANDMARK_INPUT").Set<Kpt2dInternal>();
        cc->Inputs().Tag("HEADPOSE").Set<HeadPoseInternal>();
        cc->Outputs().Tag("KPT3D_OUTPUT").Set<HandsData>();
        AISDK_LOG_TRACE("[MonoHandKpt3D25DCalculator] GetContract complete");
        return absl::OkStatus();
    }

    absl::Status Open(xgraph::CalculatorContext* cc) final {
        AISDK_LOG_TRACE("[MonoHandKpt3D25DCalculator] Open start");
        solver_ = std::make_unique<Keypoint3DSolver>();
        const auto& cam_info = cc->InputSidePackets()
                                   .Tag("CAM_INFO_INPUT")
                                   .Get<std::vector<std::shared_ptr<aisdk::base::BaseCameraModel>>>();
        lcam_model_ = cam_info.at(0);
        if (cam_info.size() == 2) {
            rcam_model_ = cam_info.at(1);
        }
        AISDK_LOG_TRACE("[MonoHandKpt3D25DCalculator] Open complete");
        return absl::OkStatus();
    }
    absl::Status ProcessSingleHand(const std::vector<Vec2f_t>& kpt2d, const std::vector<float>& rdepth,
                                   const std::vector<Vec3f_t>& last_kpt3d_, bool last_kpt3d_valid,
                                   const HeadPoseInternal& head_pose,
                                   const std::shared_ptr<base::PerspectiveCameraModel>& virtual_camera,
                                   bool right_image, bool source_change, std::vector<Vec3f_t>& kpt3d) {
        Eigen::Matrix<float, kAlgoKeypointNum, 3> kpt25d;
        for (int i = 0; i < kAlgoKeypointNum; i++) {
            kpt25d.block<1, 2>(i, 0) = kpt2d[i];
            kpt25d(i, 2) = rdepth[i];
        }
        Eigen::Matrix<float, 21, 3> last_kpt3d = Eigen::Matrix<float, 21, 3>::Zero();
        float last_kpt3d_weight = 0;
        if (last_kpt3d_valid) {
            auto kpt3d_cam_pre = recal_lcam_kpt3d_cv_with_new_headpose(head_pose.transform, last_kpt3d_);
            if (right_image) {
                kpt3d_cam_pre = lcam_cv_to_rcam_cv(kpt3d_cam_pre);
            }
            kpt3d_cam_pre = virtual_camera->world_to_eye(kpt3d_cam_pre);
            for (int i = 0; i < kAlgoKeypointNum; i++) {
                last_kpt3d.block<1, 3>(i, 0) = kpt3d_cam_pre[i];
            }
            last_kpt3d_weight = last_kpt3d_weight_;
        }
        float hand_scale = GlobalPredictorService::getInstance().get_hand_scale();
        AISDK_LOG_TRACE("[MonoHandKpt3D25DCalculator] get hand scale {}", hand_scale);
        auto virtual_kpt3d = solver_->SolveKeypoints(kpt25d, hand_scale, last_kpt3d, last_kpt3d_weight,
                                                     virtual_camera->get_camera_intrinsics(), false, source_change);
        if (virtual_kpt3d.ok()) {
            std::vector<Vec3f_t> virtual_kpt3d_vec;
            virtual_kpt3d_vec.resize(kAlgoKeypointNum);
            for (int i = 0; i < kAlgoKeypointNum; i++) {
                virtual_kpt3d_vec[i] = (virtual_kpt3d->row(i));
            }
            kpt3d = virtual_camera->eye_to_world(virtual_kpt3d_vec);
            if (right_image) {
                kpt3d = rcam_model_->eye_to_world(kpt3d);
            }
            kpt3d = interpolation_to_26points(kpt3d);
            return absl::OkStatus();
        }
        AISDK_LOG_TRACE("[MonoHandKpt3DSolver] Falied to solve left: {}", virtual_kpt3d.status().message());
        return virtual_kpt3d.status();
    }
    absl::Status Process(xgraph::CalculatorContext* cc) final {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG(MonoHandKpt3D25DCalculator::Process);
#endif
        AISDK_LOG_TRACE("[MonoHandKpt3D25DCalculator] Process start");
        const auto& kpt2d = cc->Inputs().Tag("LANDMARK_INPUT").Get<Kpt2dInternal>();
        const auto& headpose_data = cc->Inputs().Tag("HEADPOSE").Get<HeadPoseInternal>();
        std::unique_ptr<HandsData> output_buffer_ = absl::make_unique<HandsData>();
        const auto kpt3d_world_pre = GlobalPredictorService::getInstance().get_last_kpt3d_world();
        // left hand
        bool source_change = (kpt3d_world_pre.left_hand.source == CamType::BINO);
        if (kpt2d.lhand_lcam_valid && !kpt2d.lhand_rcam_valid && kpt2d.lhand_lcam_virtual_camera) {
            auto status =
                ProcessSingleHand(kpt2d.lhand_lcam_kpt, kpt2d.lhand_lcam_rdepth, kpt3d_world_pre.left_hand.kpt3d,
                                  kpt3d_world_pre.lhand_valid, headpose_data, kpt2d.lhand_lcam_virtual_camera, false,
                                  source_change, output_buffer_->left_hand.kpt3d);
            if (status.ok()) {
                output_buffer_->lhand_valid = true;
                output_buffer_->left_hand.source = CamType::MONO;
                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] left_hand root: {} {} {}", output_buffer_->left_hand.kpt3d[0][0],
                                output_buffer_->left_hand.kpt3d[0][1], output_buffer_->left_hand.kpt3d[0][2]);
                if (kpt3d_world_pre.left_hand.source == CamType::BINO) {
                    auto kpt3d_cam_pre =
                        recal_lcam_kpt3d_cv_with_new_headpose(headpose_data.transform, kpt3d_world_pre.left_hand.kpt3d);
                    AISDK_LOG_TRACE("[MonoHandKpt3DSolver]: left hand change from bino root depth {} to mono depth {}",
                                    kpt3d_cam_pre[0][2], output_buffer_->left_hand.kpt3d[0][2]);
                }
                // virtualcam 2d convert oricam 2d
                if (kpt2d.lhand_lcam_virtual_camera != nullptr) {
                    std::vector<Eigen::Vector3f> kpt_norm_eye =
                        kpt2d.lhand_lcam_virtual_camera->window_to_eye(kpt2d.lhand_lcam_kpt);
                    std::vector<Eigen::Vector3f> kpt_norm_world =
                        kpt2d.lhand_lcam_virtual_camera->eye_to_world(kpt_norm_eye);
                    output_buffer_->left_hand.kpt2d_lcam = lcam_model_->eye_to_window(kpt_norm_world);
                } else {
                    output_buffer_->left_hand.kpt2d_lcam = kpt2d.lhand_lcam_kpt;
                }
                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] left_hand pixel_x: {}",
                                output_buffer_->left_hand.kpt2d_lcam[0][0]);
                output_buffer_->left_hand.reproj_rmse = compute_mono_rmse_with_reprojection(
                    output_buffer_->left_hand.kpt3d, output_buffer_->left_hand.kpt2d_lcam, lcam_model_);
                output_buffer_->left_hand.score =
                    output_buffer_->left_hand.reproj_rmse;  // only for recording visualization
                // 如果手在中间且离眼镜较近，或者手在边缘且离眼镜特别近时，单目无效
                // if ((output_buffer_->left_hand.kpt3d[0][2] <= 0.2 &&
                //      output_buffer_->left_hand.kpt2d_lcam[0][0] >= 100) ||
                //     (output_buffer_->left_hand.kpt3d[0][2] <= 0.1 &&
                //      output_buffer_->left_hand.kpt2d_lcam[0][0] < 100)) {
                //     output_buffer_->left_hand.reproj_rmse = 10.;
                // }
                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] left_hand reproj_rmse: {}",
                                output_buffer_->left_hand.reproj_rmse);
            } else {
                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] Falied to solve left hand on left image: {}", status.message());
            }
        }
        if (kpt2d.lhand_rcam_valid && !kpt2d.lhand_lcam_valid && kpt2d.lhand_rcam_virtual_camera) {
            auto status =
                ProcessSingleHand(kpt2d.lhand_rcam_kpt, kpt2d.lhand_rcam_rdepth, kpt3d_world_pre.left_hand.kpt3d,
                                  kpt3d_world_pre.lhand_valid, headpose_data, kpt2d.lhand_rcam_virtual_camera, true,
                                  source_change, output_buffer_->left_hand.kpt3d);
            if (status.ok()) {
                output_buffer_->lhand_valid = true;
                output_buffer_->left_hand.source = CamType::MONO;
                output_buffer_->left_hand.reproj_rmse = 0;
            } else {
                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] Falied to solve left hand on right image: {}", status.message());
            }
        }
        // right hand
        source_change = (kpt3d_world_pre.right_hand.source == CamType::BINO);
        if (!kpt2d.rhand_lcam_valid && kpt2d.rhand_rcam_valid && kpt2d.rhand_rcam_virtual_camera) {
            auto status =
                ProcessSingleHand(kpt2d.rhand_rcam_kpt, kpt2d.rhand_rcam_rdepth, kpt3d_world_pre.right_hand.kpt3d,
                                  kpt3d_world_pre.rhand_valid, headpose_data, kpt2d.rhand_rcam_virtual_camera, true,
                                  source_change, output_buffer_->right_hand.kpt3d);
            if (status.ok()) {
                output_buffer_->rhand_valid = true;
                output_buffer_->right_hand.source = CamType::MONO;
                output_buffer_->right_hand.reproj_rmse = 0;

                // AISDK_LOG_TRACE("[MonoHandKpt3DSolver] right_hand root: {} {} {}",
                //                 output_buffer_->right_hand.kpt3d[0][0], output_buffer_->right_hand.kpt3d[0][1],
                //                 output_buffer_->right_hand.kpt3d[0][2]);
                // if (kpt3d_world_pre.right_hand.source == CamType::BINO) {
                //     auto kpt3d_cam_pre = recal_lcam_kpt3d_cv_with_new_headpose(headpose_data.transform,
                //                                                                kpt3d_world_pre.right_hand.kpt3d);
                //     AISDK_LOG_TRACE("[MonoHandKpt3DSolver]: right hand change from bino root depth {} to mono depth
                //     {}",
                //                     kpt3d_cam_pre[0][2], output_buffer_->right_hand.kpt3d[0][2]);
                // }
                // // virtualcam 2d convert oricam 2d
                // if (kpt2d.rhand_rcam_virtual_camera != nullptr) {
                //     std::vector<Eigen::Vector3f> kpt_norm_eye =
                //         kpt2d.rhand_rcam_virtual_camera->window_to_eye(kpt2d.rhand_rcam_kpt);
                //     std::vector<Eigen::Vector3f> kpt_norm_world =
                //         kpt2d.rhand_rcam_virtual_camera->eye_to_world(kpt_norm_eye);
                //     output_buffer_->right_hand.kpt2d_rcam = rcam_model_->eye_to_window(kpt_norm_world);
                // } else {
                //     output_buffer_->right_hand.kpt2d_rcam = kpt2d.rhand_rcam_kpt;
                // }
                // AISDK_LOG_TRACE("[MonoHandKpt3DSolver] right_hand pixel_x: {}",
                //                 output_buffer_->right_hand.kpt2d_rcam[0][0]);
                // output_buffer_->right_hand.reproj_rmse = compute_mono_rmse_with_reprojection(
                //     output_buffer_->right_hand.kpt3d, output_buffer_->right_hand.kpt2d_rcam, rcam_model_);
                // output_buffer_->right_hand.score =
                //     output_buffer_->right_hand.reproj_rmse;  // only for recording visualization

                // // 如果手在中间且离眼镜较近，或者手在边缘且离眼镜特别近时，单目无效
                // // if ((output_buffer_->right_hand.kpt3d[0][2] <= 0.2 &&
                // //      output_buffer_->right_hand.kpt2d_rcam[0][0] <= 400) ||
                // //     (output_buffer_->right_hand.kpt3d[0][2] <= 0.1 &&
                // //      output_buffer_->right_hand.kpt2d_rcam[0][0] > 400)) {
                // //     output_buffer_->right_hand.reproj_rmse = 10.;
                // // }
                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] right_hand reproj_rmse: {}",
                                output_buffer_->right_hand.reproj_rmse);
            } else {
                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] Falied to solve right  hand on right image: {}",
                                status.message());
            }
        }
        if (kpt2d.rhand_lcam_valid && !kpt2d.rhand_rcam_valid && kpt2d.rhand_lcam_virtual_camera) {
            auto status =
                ProcessSingleHand(kpt2d.rhand_lcam_kpt, kpt2d.rhand_lcam_rdepth, kpt3d_world_pre.right_hand.kpt3d,
                                  kpt3d_world_pre.rhand_valid, headpose_data, kpt2d.rhand_lcam_virtual_camera, false,
                                  source_change, output_buffer_->right_hand.kpt3d);
            if (status.ok()) {
                output_buffer_->rhand_valid = true;
                output_buffer_->right_hand.source = CamType::MONO;

                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] right_hand root: {} {} {}",
                                output_buffer_->right_hand.kpt3d[0][0], output_buffer_->right_hand.kpt3d[0][1],
                                output_buffer_->right_hand.kpt3d[0][2]);
                if (kpt3d_world_pre.right_hand.source == CamType::BINO) {
                    auto kpt3d_cam_pre = recal_lcam_kpt3d_cv_with_new_headpose(headpose_data.transform,
                                                                               kpt3d_world_pre.right_hand.kpt3d);
                    AISDK_LOG_TRACE("[MonoHandKpt3DSolver]: right hand change from bino root depth {} to mono depth {}",
                                    kpt3d_cam_pre[0][2], output_buffer_->right_hand.kpt3d[0][2]);
                }

                // virtualcam 2d convert oricam 2d
                if (kpt2d.rhand_lcam_virtual_camera != nullptr) {
                    std::vector<Eigen::Vector3f> kpt_norm_eye =
                        kpt2d.rhand_lcam_virtual_camera->window_to_eye(kpt2d.rhand_lcam_kpt);
                    std::vector<Eigen::Vector3f> kpt_norm_world =
                        kpt2d.rhand_lcam_virtual_camera->eye_to_world(kpt_norm_eye);
                    output_buffer_->right_hand.kpt2d_lcam = lcam_model_->eye_to_window(kpt_norm_world);
                } else {
                    output_buffer_->right_hand.kpt2d_lcam = kpt2d.rhand_lcam_kpt;
                }

                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] right_hand pixel_x: {}",
                                output_buffer_->right_hand.kpt2d_lcam[0][0]);
                output_buffer_->right_hand.reproj_rmse = compute_mono_rmse_with_reprojection(
                    output_buffer_->right_hand.kpt3d, output_buffer_->right_hand.kpt2d_lcam, lcam_model_);
                output_buffer_->right_hand.score =
                    output_buffer_->right_hand.reproj_rmse;  // only for recording visualization

                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] right_hand reproj_rmse: {}",
                                output_buffer_->right_hand.reproj_rmse);
            } else {
                AISDK_LOG_TRACE("[MonoHandKpt3DSolver] Falied to solve right  hand on left image: {}",
                                status.message());
            }
        }
        if (output_buffer_->lhand_valid || output_buffer_->rhand_valid) {
            cc->Outputs().Tag("KPT3D_OUTPUT").Add(output_buffer_.release(), cc->InputTimestamp());
        } else {
            cc->Outputs().Tag("KPT3D_OUTPUT").Add(output_buffer_.release(), cc->InputTimestamp());
            AISDK_LOG_TRACE("[MonoHandKpt3D25DCalculator] No valid hand, truncated here");
        }
        AISDK_LOG_TRACE("[MonoHandKpt3D25DCalculator] Process complete");
        return absl::OkStatus();
    }
};
}  // namespace aisdk::algorithm