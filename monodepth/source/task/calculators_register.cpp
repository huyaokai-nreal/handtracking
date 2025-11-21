#include "calculators_register.h"

#include <mediapipe/framework/calculator_registry.h>

#include "monodepth/source/calculator/depth_calculator.cpp"

namespace aisdk::task {

// 这里是要规避全局类不构造的问题, 以后找到原因解决
void TriggerGloalGraphCalculatorsConstructForHandTracking() {
    using namespace algorithm;
    REGISTER_CALCULATOR(DepthCalculator);  // ok!
}

// 这里是要规避全局类不构造的问题, 以后找到原因解决
void TriggerGloalGraphCalculatorsConstruct() {
    static std::once_flag oc;
    std::call_once(oc, [&]() { aisdk::task::TriggerGloalGraphCalculatorsConstructForHandTracking(); });
}

}  // namespace aisdk::task
