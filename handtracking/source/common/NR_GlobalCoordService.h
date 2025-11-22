#pragma once

#include <Eigen/Dense>
#include <opencv2/core/core.hpp>
#include <vector>

#include <aibase/source/base/coord_transform_service.h>
#include <aibase/source/base/types.h>
namespace aisdk::algorithm {

/**
 * @enum XrealCoordSystem
 * @brief 定义XREAL设备相关的坐标系类型（强类型枚举）
 *
 * 该枚举精确定义了在XREAL AR设备开发中涉及的多种关键坐标系，
 * 用于在计算机视觉(CV)和图形渲染(GL)系统间进行坐标转换。
 *
 * 设计说明：使用强类型枚举(class)防止隐式类型转换，提高代码安全性和可读性。
 */
enum class XrealCoordSystem { 
    CV_LEFT_CAM, 
    GL_LEFT_CAM, 
    GL_HEAD, 
    GL_RIGHT_CAM, 
    CV_RIGHT_CAM, 
    COORD_MAX_COUNT = 5   // enum大小限制，没有实际意义
};

// 坐标系枚举类型
using CoordinateSystemEnum = XrealCoordSystem;

// 支持的坐标系数量
constexpr std::size_t CoordSystemSize = static_cast<std::size_t>(XrealCoordSystem::COORD_MAX_COUNT);
using TransformDataType = float;

/**
 * @class GlobalCoordService
 * @brief 全局坐标系转换服务（单例模式实现）
 *
 * 这是一个高层次的坐标转换服务封装，用于在多个预设坐标系之间进行点坐标转换。
 * 采用单例模式确保全局唯一实例，通过统一的接口管理多种类型的坐标系转换关系。
 */
class GlobalCoordService {
public:
    // 禁止拷贝构造和赋值操作
    GlobalCoordService(const GlobalCoordService&) = delete;
    GlobalCoordService& operator=(const GlobalCoordService&) = delete;

    /**
     * @brief 获取服务唯一实例（单例访问点）
     * @return GlobalCoordService* 服务单例指针
     */
    static GlobalCoordService* getInstance() {
        static GlobalCoordService instance;
        return &instance;
    }

    /**
     * @brief 终止服务并释放资源
     */
    void finalize() { service.finalize(); }

    /**
     * @brief 设置坐标系转换关系（使用旋转矩阵）
     * 
     * @param from 源坐标系枚举值
     * @param to   目标坐标系枚举值
     * @param rotation 3x3旋转矩阵（变换关系的旋转分量）
     * @param translation 3x1平移向量（变换关系的平移分量）
     */
    void setTransform(const CoordinateSystemEnum& from, const CoordinateSystemEnum& to,
                      const Eigen::Matrix<TransformDataType, 3, 3>& rotation,
                      const Eigen::Matrix<TransformDataType, 3, 1>& translation) {
        service.setTransform(from, to, rotation, translation);
    }

    /**
     * @brief 设置坐标系转换关系（使用四元数）
     * 
     * @param from 源坐标系枚举值
     * @param to   目标坐标系枚举值
     * @param rotation 四元数表示的旋转（比矩阵更紧凑）
     * @param translation 3x1平移向量（变换关系的平移分量）
     */
    void setTransform(const CoordinateSystemEnum& from, const CoordinateSystemEnum& to,
                      const Eigen::Quaternion<TransformDataType>& rotation,
                      const Eigen::Matrix<TransformDataType, 3, 1>& translation) {
        service.setTransform(from, to, rotation, translation);
    }

    /**
     * @brief 转换单个点坐标
     * 
     * @param from 源坐标系
     * @param to   目标坐标系
     * @param point_cv 输入点坐标（Vec3f_t类型）
     * @return Vec3f_t 转换后的点坐标
     */
    Vec3f_t transform(const CoordinateSystemEnum& from, const CoordinateSystemEnum& to, const Vec3f_t& point_cv) {
        return  service.transform(from, to, point_cv);
    }

    /**
     * @brief 批量转换点集坐标
     * 
     * @param from 源坐标系
     * @param to   目标坐标系
     * @param point_cv 输入点坐标集合
     * @return std::vector<Vec3f_t> 转换后的点坐标集合
     */
    std::vector<Vec3f_t> transform(const CoordinateSystemEnum& from, const CoordinateSystemEnum& to,
                                   const std::vector<Vec3f_t>& point_cv) {
        std::vector<Vec3f_t> res(point_cv.size());
        for (size_t i = 0; i < point_cv.size(); i++) {
            res[i] = service.transform(from, to, point_cv[i]);
        }
        return res;
    }

private:
    /**
     * @brief 私有构造函数（单例模式要求）
     */
    GlobalCoordService() = default;

    // 核心服务实现（使用适配器模式封装）
    aisdk::base::CoordTransformService<CoordinateSystemEnum, CoordSystemSize, TransformDataType> service;
};

}  // namespace aisdk::algorithm