#pragma once
#include <aibase/source/base/types.h>

#include <opencv2/opencv.hpp>
#include <vector>

#include "Eigen/Dense"
#include "handtracking/source/common/nrcore_define.h"
namespace aisdk::algorithm {

// 手部关键点数量
constexpr int kAlgoKeypointNum = 21;

// 手部3d关键点数量
#if defined(ENABLE_OPENXR_HANDJOINT_FORMAT)
constexpr int k3DAlgoStdKeypointNum = 26;
#else
constexpr int k3DAlgoStdKeypointNum = 23;
#endif

// 根关键点ID定义
constexpr int kKeypointRootId = 21;       // 3d关键点模型中的手腕根节点索引
constexpr int kKeypoint2dRootId = 9;      // 2d关键点模型中的手腕根节点索引
constexpr float SmoothTotalFrames = 30.;  // Flora单双目切换总时长（帧）

// 手掌区域的关键点索引
#if defined(ENABLE_OPENXR_HANDJOINT_FORMAT)
const std::set<int> kPalmKeypointIndexSet{0, 1, 5, 9, 13, 17, 22, 23, 24, 25};
#else
const std::set<int> kPalmKeypointIndexSet{0, 1, 5, 9, 13, 17, 22};
#endif

// 食指关键点索引
const std::set<int> kIndexFingerIndexSet{6, 7, 8};

// 手势类型枚举
enum class HandGesture {
    Invalid = 0,  // 无效手势
    Pinch,
    Click,
    Grab,
    ThumbUp,
    OpenHand,
    Victory,
    Call,
    Home,   // 返回主界面
    MaxNum  // enum的边界值，不是实际手势
};

// 手势枚举值对应的字符串名称
const std::vector<std::string> HandGestureNames{"Invalid",  "Pinch",   "Click", "Grab", "ThumbUp",
                                                "OpenHand", "Victory", "Call",  "Home"};

struct SingleHandData {
    std::vector<Vec3f_t> kpt3d;             //手的3d坐标点信息
    std::vector<Vec2f_t> kpt2d_lcam;        //左相机下的手的2d坐标
    std::vector<Vec2f_t> kpt2d_rcam;        //右相机下的手的2d坐标
    std::vector<Eigen::Matrix3f> rotation;  //手的各个坐标点的偏转角
    Vec3f_t root_v{0, 0, 0};
    float score = 0;                             // 手部检测置信度
    float reproj_rmse = 0;                       // 重投影均方根误差（评估3d精度）
    int smooth_frames = 0;                       // flora发生区域变化时，剩余smooth帧数
    bool need_smooth = false;                    // 当前帧需要smooth
    HandGesture gesture = HandGesture::Invalid;  //手势信息
    CamType source = CamType::UNKNOWN;           //摄像头类别
    bool constrained{false};
};

}  // namespace aisdk::algorithm