#pragma once
#include <aibase/interface/public/nr_plugin_interface.h>
#include <aibase/interface/public/nr_plugin_lifecycle.h>
#include <aibase/interface/public/nr_plugin_types.h>
#include <aibase/interface/channel/nr_plugin_rgb_camera_types.h>
#include <aibase/interface/channel/nr_plugin_grayscale_camera_types.h>
#include <aibase/interface/channel/nr_plugin_yuv_camera_types.h>
// clang-format off

#pragma pack(1)
typedef struct NRMonoDepthResult {
    union {
        struct {
            void* data;
            int size;
        };
        uint8_t padding[64];
    };

} NRMonoDepthResult;

#pragma pack()

// 提供给外部注册的 Provider
typedef struct MonoDepthProvider {
    // 外部调用的接口：把 YUV 图像数据送进来
    void (NR_INTERFACE_API *SendYuvData)(
        NRPluginHandle handle, 
        const NRYuvCameraFrameData* input_img, 
        uint64_t time_stamp
    );

    // 外部调用的接口：把 RGB 图像数据送进来
    void (NR_INTERFACE_API *SendRgbData)(
        NRPluginHandle handle, 
        const NRRgbCameraFrameData* input_img, 
        uint64_t time_stamp
    );

} MonoDepthProvider;

NR_DECLARE_INTERFACE(MonoDepthInterface) {
    // 注册生命周期相关接口（启动、停止等）
    NRPluginResult(NR_INTERFACE_API * RegisterLifecycleProvider)(
        NRPluginHandle handle, 
        const char *plugin_id, 
        const char *plugin_version,
        const NRPluginLifecycleProvider *provider, 
        uint32_t provider_size
    );

    // 注册数据处理接口（MonoDepthProvider）
    NRPluginResult(NR_INTERFACE_API * RegisterProvider)(
        NRPluginHandle handle, 
        const MonoDepthProvider *provider, 
        uint32_t provider_size
    );

    // 回调的接口：把结果灰度图像发给外部
    NRPluginResult (NR_INTERFACE_API *NotifyData)(
        NRPluginHandle handle, 
        const NRMonoDepthResult* result,
        uint64_t time_stamp
    );

    // 获取使用模式的接口
    NRPluginResult(NR_INTERFACE_API *GetDepthShiftedMode)(
        NRPluginHandle handle,
        NRDepthModelType* depth_shifted_mode
    );
};

NR_REGISTER_INTERFACE_GUID(0x8D4E2F1A9C3B5D7EULL, 0x6F2A1B3C4D5E6F7AULL, MonoDepthInterface)
