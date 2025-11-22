#pragma once
#include <algorithm>
#include <memory>
#include <vector>

namespace aisdk::algorithm {

/**
 * @brief 生成线性等间距数值序列
 *
 * 创建一个包含 `num_points` 个元素的数值序列，这些数值在 `start` 到 `stop` 之间均匀分布。
 * 该函数模拟了NumPy的linspace函数行为，提供终点控制功能。
 *
 * @tparam T      输出序列的元素数值类型（如 float, double）
 *
 * @param start      序列起始值
 * @param stop       序列结束值（当endpoint=true时包含此值）
 * @param num_points 生成的序列元素数量（必须 >=1）
 * @param endpoint   控制序列结束行为:
 *                   - true: 序列精确包含stop作为最后一个元素
 *                   - false: 序列不包含stop值
 *
 * @return std::vector<T> 包含线性等间距数值的向量
 *
 * @example
 * linspace<double>(0.0, 10.0, 5, true)   // 结果: [0.0, 2.5, 5.0, 7.5, 10.0]
 * linspace<double>(0.0, 10.0, 5, false)  // 结果: [0.0, 2.0, 4.0, 6.0, 8.0]
 */
template <typename T>
std::vector<T> linspace(double start, double stop, int num_points, bool endpoint) {
    std::vector<T> result(num_points);
    double step = (stop - start) / static_cast<T>(endpoint ? num_points - 1 : num_points);

    for (int i = 0; i < num_points; ++i) {
        result[i] = start + i * step;
    }

    if (endpoint && num_points > 1) {
        // If endpoint is false, adjust the last point to be exactly 'stop'
        result[num_points - 1] = stop;
    }

    return result;
}
}  // namespace aisdk::algorithm