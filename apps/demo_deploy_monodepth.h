#include <iostream>
#include <map>

#include <aibase/interface/public/nr_plugin_interface.h>
#include <aibase/interface/public/nr_plugin_types.h>
#include <aibase/interface/channel/nr_plugin_rgb_camera_types.h>
#include <aibase/interface/channel/nr_plugin_yuv_camera_types.h>
#include <aibase/interface/common/nr_plugin_generic.h>
#include <aibase/interface/common/nr_plugin_hmd.h>

#include "monodepth/interface/monodepth_sdk_interface.h"

#include "opencv2/opencv.hpp"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*_NRPluginCreate)(NRPluginHandle handle, NRInterfaces *interfaces);
typedef void (*_NRPluginUnload)();

#ifdef __cplusplus
}
#endif

struct StreamData {
    StreamData() = default;  // 默认构造

    int frame_id = 0;
    cv::Mat rgb_img;
    NRYuvCameraFrameData yuv_img;
    uint64_t time_stamp = 0;
};

class MonoDepthSdk {
public:
    //单例模式，对外的统一接口
    static MonoDepthSdk& GetMonoDepthInstance();

    int StartSdk(std::map<std::string, std::string> &config_params);
    int StopSdk();
    int SendStream(const StreamData& data);    
private:
    // private构造和析构，禁止所有拷贝和移动操作
    MonoDepthSdk();
    ~MonoDepthSdk();
    MonoDepthSdk(const MonoDepthSdk&) = delete;
    MonoDepthSdk(MonoDepthSdk&&) = delete;
    void operator=(const MonoDepthSdk&) = delete;
    void operator=(MonoDepthSdk&&) = delete;

    int CameraParamsParse(std::string &json_string);

    std::string m_plugin_so;
    void *m_plugin_fd = nullptr;
    _NRPluginCreate m_plugin_create = nullptr;
    _NRPluginUnload m_plugin_unload = nullptr;
    bool m_sdk_started = false;
};