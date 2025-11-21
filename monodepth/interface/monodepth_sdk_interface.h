#ifndef _MONODEPTH_SDK_INTERFACE_H_
#define _MONODEPTH_SDK_INTERFACE_H_

// c++ .h
#include <string>
#include <mutex>
#include <shared_mutex>
#include <thread>

#include <opencv2/opencv.hpp>

#include "nr_perception_mono_depth.h"
#include <aibase/interface/common/nr_plugin_generic.h>
#include <aibase/source/base/mem_buffer.h>
#include "monodepth/source/task/nrcore_pipeline.h"

namespace aisdk::interface {
// 具体进行单目深度估计操作的接口类
class MonoDepth {
public:
    MonoDepth() = default;
    ~MonoDepth();

    static void SendRgbData(NRPluginHandle handle, const NRRgbCameraFrameData* input_img, uint64_t time_stamp);
    static void SendYuvData(NRPluginHandle handle, const NRYuvCameraFrameData* input_img, uint64_t time_stamp);
    static int InnerResultCallback(const unsigned long &result, u_int64_t time_stamp);

    bool GetApkStorePath();
    
    MonoDepthInterface* m_interface = nullptr;
    xengine::DlSymFuncs m_funcs;
    std::string mNativeLibDir;
    std::string mSharedLibCopyDir;
    std::string mAppPackageName;
    bool m_system_app = false;
};

//通用信息接口类
class Generic {
public:
    NRGenericInterface* m_interface = nullptr;
};

//对外的接口类，提供aisdk代码功能的对外接口
class Plugin {
public:
    static Plugin& GetInstance();
    static void DestroyInstance();
    
    task::Pipeline& GetPipeline();
    void ReleasePipeline();
    
    void SetHandle(NRPluginHandle handle);
    NRPluginHandle GetHandle();

    bool isInit() { return m_is_init; }
    bool isStart() { return m_is_start; }

    bool Init(NRPluginHandle handle, NRInterfaces* interfaces);
    void Start();
    void Stop();

public:
    //注册给外部调用的接口函数
    static NRPluginResult Register(NRPluginHandle handle);
    static NRPluginResult Initialize(NRPluginHandle handle);
    static NRPluginResult Start(NRPluginHandle handle);
    static NRPluginResult Update(NRPluginHandle handle);
    static NRPluginResult Pause(NRPluginHandle handle);
    static NRPluginResult Resume(NRPluginHandle handle);
    static NRPluginResult Stop(NRPluginHandle handle);
    static NRPluginResult Release(NRPluginHandle handle);
    static NRPluginResult Unregister(NRPluginHandle handle);

private:
   // private构造和析构，禁止所有拷贝和移动操作
   Plugin() = default;
   ~Plugin() {};
   Plugin(const Plugin&) = delete;
   Plugin(Plugin&&) = delete;
   void operator=(const Plugin&) = delete;
   void operator=(Plugin&&) = delete;

    std::atomic_bool m_is_init = false;
    std::atomic_bool m_is_start = false;

    std::unique_ptr<task::Pipeline> m_pipeline;
    NRPluginHandle m_handle;

public:
    MonoDepth m_monodepth;
    Generic m_generic;

    bool AnalysisTar();
    xengine::AnalysisTar *m_tar_handle = nullptr;

    static std::string CheckInputMode(const NRDepthModelType mode);
};

}  // namespace aisdk::interface

#endif
