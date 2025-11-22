#include "metrics.h"

#include <aibase/source/base/camera_model.h>
#include <aibase/source/base/types.h>

#include <algorithm>
#include <opencv2/core/matx.hpp>
#include <vector>
namespace aisdk::algorithm {

/**
 * @brief 计算两个关键点序列的归一化重投影均方根误差
 *
 * 该函数专注于评估手掌区域的匹配精度：
 * 1. 先计算13个核心关键点的原始RMSE
 * 2. 再通过手掌几何特征进行归一化
 *
 * @param lval 第一个关键点序列（如算法输出）
 * @param rval 第二个关键点序列（如真实标注）
 * @return float 归一化的误差指标（值越小精度越高）
 */
float compute_rmse(std::vector<Vec2f_t> lval, std::vector<Vec2f_t> rval) {
    // 初始化误差平方和
    float res = 0;

    // 仅计算前13个关键点的误差（13表示手掌区域和主要指根点）
    for (int i = 0; i < 13; i++) {
        res += (lval[i][0] - rval[i][0]) * (lval[i][0] - rval[i][0]) +
               (lval[i][1] - rval[i][1]) * (lval[i][1] - rval[i][1]);
    }

    // 计算原始均方根误差（RMSE）
    // 26 = 13个点 * 2个维度（x,y）
    float rmse = sqrt(res / 26);

    // 计算手掌尺寸特征（用于归一化）
    std::vector<float> dist_array = {
        // 手掌宽度特征（水平方向距离）
        std::abs(rval[1][0] - rval[17][0]), std::abs(rval[1][0] - rval[0][0]), std::abs(rval[5][0] - rval[0][0]),
        std::abs(rval[9][0] - rval[0][0]), std::abs(rval[13][0] - rval[0][0]), std::abs(rval[17][0] - rval[0][0]),

        // 手掌高度特征（垂直方向距离）
        std::abs(rval[1][1] - rval[17][1]), std::abs(rval[1][1] - rval[0][1]), std::abs(rval[5][1] - rval[0][1]),
        std::abs(rval[9][1] - rval[0][1]), std::abs(rval[13][1] - rval[0][1]), std::abs(rval[17][1] - rval[0][1])};

    // 取最大特征距离作为归一化基准
    float norm = *std::max_element(dist_array.begin(), dist_array.end());

    // 返回归一化误差：绝对误差 ÷ 手掌特征尺寸
    return rmse / norm;
}

/**
 * @brief 计算单目相机下3D关键点投影后的重投影均方根误差
 *
 * 该函数用于评估从世界坐标系转换到相机2D平面的投影精度
 * 核心逻辑: 将算法预测的3D点投影到2D平面, 与原始2D检测点计算加权RMSE
 *
 * @param pred_xyz    预测的3D关键点坐标 (世界坐标系)
 * @param uv_ori      原始的2D关键点坐标 (图像像素坐标系)
 * @param cam_model   相机模型指针 (内含内参和投影函数)
 *
 * @return float      返回重投影均方根误差(加权平均形式)
 */
float compute_mono_rmse_with_reprojection(const std::vector<Vec3f_t>& pred_xyz, const std::vector<Vec2f_t>& uv_ori,
                                          const std::shared_ptr<base::BaseCameraModel>& cam_model) {
    // 步骤1: 将3D关键点投影到2D图像平面
    // 使用相机模型的世界坐标到像素坐标转换
    auto reproj_kpt2d = cam_model->world_to_window(pred_xyz);

    float err = 0;

    // 步骤2: 仅计算前13个关键点(手掌核心区域)的误差
    for (int i = 0; i < 13; i++) {
        err += (reproj_kpt2d[i][0] - uv_ori[i][0]) * (reproj_kpt2d[i][0] - uv_ori[i][0]) / 13 +
               (reproj_kpt2d[i][1] - uv_ori[i][1]) * (reproj_kpt2d[i][1] - uv_ori[i][1]) / 13;
    }

    // 步骤3: 计算最终均方根误差
    // 公式: sqrt( ∑[(Δx²+Δy²)/13] )
    return sqrt(err);
}

/**
 * @brief 计算双目系统下的3D关键点置信度分数（基于重投影误差）
 *
 * 该函数评估3D关键点预测在双目相机系统中的可靠性：
 * 1. 将预测的3D点分别投影到左右相机
 * 2. 计算与原始2D检测点的重投影误差
 * 3. 取双眼中较大的误差值进行置信度转换
 *
 * @param pred_xyz         预测的3D关键点坐标（世界坐标系）
 * @param leftcam_uv_ori   左相机原始2D检测点（像素坐标）
 * @param rightcam_uv_ori  右相机原始2D检测点（像素坐标）
 * @param left_cam         左相机模型（包含内参和投影函数）
 * @param right_cam        右相机模型（包含内参和投影函数）
 *
 * @return float           置信度分数 [0,1]（1表示完美匹配，0表示严重错误）
 */
float compute_score_with_reprojection(const std::vector<Vec3f_t>& pred_xyz, const std::vector<Vec2f_t>& leftcam_uv_ori,
                                      const std::vector<Vec2f_t>& rightcam_uv_ori,
                                      const std::shared_ptr<base::BaseCameraModel>& left_cam,
                                      const std::shared_ptr<base::BaseCameraModel>& right_cam) {
    // 步骤1：计算左相机的重投影误差
    // a. 将3D点投影到左相机平面
    auto left_reproj_kpt2d = left_cam->world_to_window(pred_xyz);
    // b. 计算投影点与原始检测点的误差
    auto left_error = compute_rmse(left_reproj_kpt2d, leftcam_uv_ori);

    // 步骤2：计算右相机的重投影误差
    // a. 将3D点投影到右相机平面
    auto right_reproj_kpt2d = right_cam->world_to_window(pred_xyz);
    // b. 计算投影点与原始检测点的误差
    auto right_error = compute_rmse(right_reproj_kpt2d, rightcam_uv_ori);

    // 步骤3：置信度分数转换
    // 原理：取双眼中更差的投影结果作为评估基准
    // 公式：score = 1 - max(left_error, right_error)
    return 1 - std::max(left_error, right_error);
}

/**
 * @brief 计算两个矩形框之间的改进版 GIoU 距离（基于目标检测的框相似度度量）
 *
 * 该函数通过计算 GIoU (Generalized Intersection over Union) 指标，
 * 并将其转换为距离度量。GIoU 是对传统 IoU 的改进，能更好处理不相交矩形的情况。
 *
 * @param src 源矩形框 (cv::Rect 类型)
 * @param dst 目标矩形框 (cv::Rect 类型)
 *
 * @return float GIoU距离值，范围 [0, 2]:
 *              0: 完全重合
 *              1: 无交集但边界接触
 *              >1: 不相交且分离
 */
float get_bbox_distance(cv::Rect src, cv::Rect dst) {
    float dis = 0.0;

    // 步骤1: 计算最小包围矩形 (包含两个矩形的外接矩形)
    cv::Rect rec1 = src | dst;

    // 步骤2: 计算重叠区域 (交集矩形)
    cv::Rect rec2 = src & dst;

    // 步骤3: 计算标准并集面积
    // 公式: A∪B = A + B - A∩B
    auto a_b = (src.area() + dst.area() - rec2.area());

    // 步骤4: 计算标准 IoU (Intersection over Union)
    // 注意: 当无重叠时 rec2.area()=0，IoU=0
    float iou = rec2.area() * 1.0 / a_b;

    // 步骤5: 计算 GIoU (Generalized IoU)
    // 增加对包围框的惩罚项: (包围框面积 - 并集面积)/包围框面积
    float giou = iou - (rec1.area() - a_b) * 1.0 / rec1.area();

    // 步骤6: 转换为距离度量
    // GIoU 范围 [-1, 1]:
    //  完全重合: 1.0 -> 距离=0
    //  无交集: -1到0 -> 距离1到2
    dis = 1.0 - giou;
    return dis;
}

/**
 * @brief 综合验证检测矩形有效性的多条件检查函数
 *
 * 该函数执行三层有效性验证，专门设计用于手部/物体检测系统：
 * 1. 边界适应性：验证扩展后的正方形边界在图像范围内
 * 2. 面积有效性：确保有效区域占比满足要求
 * 3. 尺寸合理性：排除无效的微小检测结果
 *
 * @param rect 输入的检测矩形对象（需包含x,y坐标和w,h尺寸）
 * @param max_width 图像最大宽度（单位：像素）
 * @param max_height 图像最大高度（单位：像素）
 * @param bbox_in_image_ratio_th 有效区域占比阈值（0-1范围）
 * @param min_bbox_area 最小允许矩形面积（单位：像素²）
 *
 * @return bool 通过所有检查返回true，否则返回false
 */
bool check_if_rect_valid(const DetectRect& rect, float max_width, float max_height, float bbox_in_image_ratio_th,
                         float min_bbox_area) {
    // 步骤1：转换为正方形边界（手部检测常用技巧）
    // 取矩形的最大边长作为正方形边长
    float rect_size = std::max(rect.w, rect.h);
    float cx = rect.x + rect.w / 2;
    float cy = rect.y + rect.h / 2;
    float new_x = cx - rect_size / 2;
    float new_y = cy - rect_size / 2;

    // 步骤2：边界有效性检测
    // 计算正方形在图像内的实际有效区域
    float valid_x1 = std::max(0.0F, new_x);
    float valid_y1 = std::max(0.0F, new_y);
    float valid_x2 = std::min(max_width, new_x + rect_size);
    float valid_y2 = std::min(max_height, new_y + rect_size);

    // 步骤3：面积有效性检测
    // 计算有效区域面积占比 = 有效区域面积 / 理论正方形面积
    float valid_area_ratio = (valid_x2 - valid_x1) * (valid_y2 - valid_y1) / (rect_size * rect_size + 0.1);

    // 步骤4：三重联合验证
    // 条件1：有效区域面积占比 > 阈值（保证大部分在图像内）
    // 条件2：原始矩形面积 > 最小阈值（排除噪点级检测）
    return valid_area_ratio > bbox_in_image_ratio_th && rect.w * rect.h > min_bbox_area;
}

/**
 * @brief 检测3D关键点坐标中是否存在NaN（非数值）的检查函数
 *
 * 该函数用于验证关键点坐标数据的完整性，确保所有坐标点均为有效数值。
 *
 * @param kpts 待检测的关键点数组（每个元素是三维浮点向量）
 * @return bool 检测结果:
 *              true: 至少发现一个NaN值
 *              false: 所有坐标都是有效数值
 */
bool isNaN(const std::vector<Vec3f_t>& kpts) {
    for (int i = 0; i < kpts.size(); i++) {
        if (std::isnan(kpts[i][0]) || std::isnan(kpts[i][1]) || std::isnan(kpts[i][2])) {
            return true;
        }
    }

    return false;
}

/// @brief 检查头部姿态是否有效
/// @param headpose 头部姿态信息
/// @return true/false
bool isHeadPoseValid(const NRTransform& headpose) {
    Eigen::Quaternion<float> q(headpose.rotation.qw, headpose.rotation.qx, headpose.rotation.qy, headpose.rotation.qz);
    const float max_float = std::numeric_limits<float>::max();
    const float min_float = std::numeric_limits<float>::lowest();

    //每个四元数分量需要在有效范围内，即<= max_float && >= min_float
    if (q.w() < min_float || q.w() > max_float || q.x() < min_float || q.x() > max_float || q.y() < min_float ||
        q.y() > max_float || q.z() < min_float || q.z() > max_float) {
        AISDK_LOG_ERROR("isHeadPoseValid, {} {} {} {} {} {}", q.w(), q.x(), q.y(), q.z(), min_float, max_float)
        return false;
    }

    //检查四元数是否是单位四元数。（合法的旋转四元数应该是单位四元数，即w^2 + x^2 + y^2 + z^2 = 1;
    //这里因为是float，两个float值判断是否相等，允许存在1e-6f的误差。）
    float length_squared = q.squaredNorm();
    const float epsilon = 1e-6f;
    return std::abs(length_squared - 1.0f) <= epsilon;
}

}  // namespace aisdk::algorithm
