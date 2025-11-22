#pragma once
#include <aibase/source/base/types.h>

#include <opencv2/opencv.hpp>
namespace aisdk::algorithm {

cv::Mat generate_roi_image(const cv::Mat& input_img, const Vec4f_t& bbox_cs, int output_width, int output_height);
}
