#include <aibase/source/base/aibase_time.h>
#include <aibase/source/base/log.h>
#include <aibase/source/xengine/xgraph_service_utils.h>
#include <aibase/source/xgraph/xgraph.h>
#include <fmt/format.h>

#include <cstdint>
#include <memory>
#include <opencv2/core/types.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>

#include "depth_calculator.pb.h"
#include "monodepth/source/model/depth.h"
#include "monodepth/source/model/depth_artosyn.h"

namespace aisdk::algorithm {

/// @brief 深度检测的calculator类
class DepthCalculator : public xgraph::CalculatorBase {
   private:
    // 目前是android平台适配rgb模型输入；xrlinux平台适配yuv模型输入
    std::shared_ptr<DepthYuvBaseNet> yuv_netalgo;  //创建的模型对象
    std::shared_ptr<DepthRgbBaseNet> rgb_netalgo;  //创建的模型对象
    std::string model_name_;                       //模型名称，calculator配置中设置了此值

   public:
    /// @brief 设置深度检测calculator的输入输出关系和对应数据类型
    /// @param cc mediapipe计算图的上下文（提供输出输出流，SidePacket，选项参数等）
    /// @return 返回结果，成功返回absl::OkStatus()
    static absl::Status GetContract(xgraph::CalculatorContract *cc) {
        AISDK_LOG_TRACE("[DepthCalculator] GetContract start");

        cc->InputSidePackets().Tag("MODE").Set<std::string>();

#if defined(AISDK_PLATFORM_XRLINUX)
        cc->Inputs().Tag("IMAGE").Set<NRYuvCameraFrameData>();
#else
        cc->Inputs().Tag("IMAGE").Set<std::vector<Image> >();
#endif

        cc->Outputs().Tag("IMAGE").Set<unsigned long>();
        AISDK_LOG_TRACE("[DepthCalculator] GetContract complete");
        return absl::OkStatus();
    }

    /// @brief 加载模型，分配资源，初始化参数（计算节点启动时执行一次）
    /// @param cc mediapipe计算图的上下文（提供输入输出流，SidePacket，选项参数等）
    /// @return 返回结果，成功返回absl::OkStatus()
    absl::Status Open(xgraph::CalculatorContext *cc) final {
        AISDK_LOG_TRACE("[DepthCalculator] Open start");

        //根据模型名称，选择创建合适的模型
        const auto &options = cc->Options<aisdk::DepthCalculatorOptions>();
        model_name_ = options.model_name();

#if defined(AISDK_PLATFORM_XRLINUX)
        // 这里不使用从init时候设置的mode，直接获取外部的mode信息
        // std::string mode = cc->InputSidePackets().Tag("MODE").Get<std::string>();
        std::string mode = XGraphServiceUtils::GetModeStr();

        // 根据不同的mode格式，拼接生成不同的新的model_name
        model_name_ = model_name_ + "_" + mode;

        AISDK_LOG_INFO("[DepthCalculator] inner_mode[{}], final_model[{}]", mode, model_name_);
        if (("gina_ar9481npu_depth_light" == model_name_) || ("gina_ar9481npu_depth_middle" == model_name_) ||
            ("gina_ar9481npu_depth_heavy" == model_name_)) {
            AISDK_LOG_TRACE("[DepthCalculator] ArtosynDepthNet init {}", model_name_);
            yuv_netalgo = XGraphServiceUtils::CreateNetAlgoBase<ArtosynDepthNet>((void *)0x202310, model_name_);
        } else {
            AISDK_LOG_ERROR("DepthCalculator init failed. can not find model:{}", model_name_);
            return absl::AbortedError(fmt::format("can not init model with {}", model_name_));
        }

        if (!yuv_netalgo) {
            return {absl::StatusCode::kInvalidArgument, "{} CreateNetAlgoBase nodename error"};
        }
#else
        if ("flora_dsp_depth" == model_name_) {
            AISDK_LOG_TRACE("[DepthCalculator] DepthNet init {}", model_name_);
            rgb_netalgo = XGraphServiceUtils::CreateNetAlgoBase<DepthNet>((void *)0x202310, model_name_);
        } else {
            AISDK_LOG_ERROR("DepthCalculator init failed. can not find model:{}", model_name_);
            return absl::AbortedError(fmt::format("can not init model with {}", model_name_));
        }

        if (!rgb_netalgo) {
            return {absl::StatusCode::kInvalidArgument, "{} CreateNetAlgoBase nodename error"};
        }
#endif

        AISDK_LOG_TRACE("[DepthCalculator] Open complete.");
        return absl::OkStatus();
    }

    /// @brief 处理原始rgb图像，通过深度模型，获取处理过后的灰度深度信息
    /// @param cc mediapipe计算图的上下文（提供输出输出流，SidePacket，选项参数等）
    /// @return 返回结果，成功返回absl::OkStatus()
    absl::Status Process(xgraph::CalculatorContext *cc) final {
#if defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
        TIMER_ONCE_WITH_TAG(depth_total_Process);
#endif

        AISDK_LOG_TRACE("[DepthCalculator] Process start");
        unsigned long result = 0;

#if defined(AISDK_PLATFORM_XRLINUX)
        const auto &image_data = cc->Inputs().Tag("IMAGE").Value().Get<NRYuvCameraFrameData>();

        // detnet inference
        auto status = yuv_netalgo->Inference(image_data, result);
        if (!status.ok()) {
            AISDK_LOG_ERROR("[DepthCalculator] Process failed");
            return status;
        }
#else
        const auto &image_data = cc->Inputs().Tag("IMAGE").Value().Get<std::vector<Image> >();

        // detnet inference
        auto status = rgb_netalgo->Inference(image_data, result);
        if (!status.ok()) {
            AISDK_LOG_ERROR("[DepthCalculator] Process failed");
            return status;
        }
#endif

        //输出结果
        auto output_buffer_ = absl::make_unique<unsigned long>(result);
        if (0 != result) {
            AISDK_LOG_TRACE("[DepthCalculator] get depth result");
            cc->Outputs().Tag("IMAGE").Add(output_buffer_.release(), cc->InputTimestamp());
        } else {
            // clang-format off
            AISDK_LOG_ERROR(
                "[DepthCalculator] depth net interface failed. result is nullptr");
            // clang-format on
        }

        AISDK_LOG_TRACE("[DepthCalculator] Process complete");
        return absl::OkStatus();
    }
};

}  // namespace aisdk::algorithm
