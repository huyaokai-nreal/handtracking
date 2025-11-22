#pragma once

#include <aibase/source/base/types.h>

#include <vector>

#include "handtracking/source/common/nrnet_define.h"

namespace aisdk::algorithm {

void nms(std::vector<DetectRect> &rect, float iou_threshold);

aisdk::xengine::TensorFormat checkshapeformat(aisdk::xengine::VendorType &vendor, uint32_t m_rank);
std::tuple<Eigen::Matrix3d, Eigen::Matrix3d, float> get_rotations_for_standard_stereo(const Eigen::Matrix4d &T);
std::vector<Vec3f_t> convert_to_26points(const std::vector<Vec3f_t> &input, const bool left_hand);
std::vector<Vec3f_t> interpolation_to_26points(const std::vector<Vec3f_t> &input);
}  // namespace aisdk::algorithm
