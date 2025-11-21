#include "demo_deploy_monodepth.h"

// c std
#include <dlfcn.h>

// c++ std
#include <iostream>

#include "json/json.h"

// sort from a-z
#include <aibase/interface/common/nr_plugin_types_ext.inl>
#include <monodepth/interface/nr_perception_mono_depth.h>
#include <aibase/interface/public/nr_plugin_lifecycle.h>

MonoDepthInterface g_nr_monodepth_interface;
NRGenericInterface g_generic_interface;
NRInterfaces g_user_interface;

NRPluginLifecycleProvider g_lifecycle_provider;
MonoDepthProvider g_provider;

// 几个逻辑需要的的全局变量
NRDeviceType g_device_type;
NRDepthModelType g_mode;

/*********************************plugin**********************************************/

NRInterface *demo_GetInterface(NRInterfaceGUID guid, unsigned long long *out_interface_size) {
    (void)out_interface_size;
    if (guid == GetNRInterfaceGUID<MonoDepthInterface>()) {
        return &g_nr_monodepth_interface;
    } else if (guid == GetNRInterfaceGUID<NRGenericInterface>()) {
        return &g_generic_interface;
    } else {
        // do nothing
    }

    return nullptr;
}

NRPluginResult monodepth_RegisterLifecycleProvider(NRPluginHandle handle, const char *plugin_id,
                                                   const char *plugin_version,
                                                   const NRPluginLifecycleProvider *provider, uint32_t provider_size) {
    (void)handle;
    (void)plugin_id;
    (void)plugin_version;
    (void)provider_size;
    g_lifecycle_provider = *provider;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult monodepth_RegisterProvider(NRPluginHandle handle, const MonoDepthProvider *provider,
                                          uint32_t provider_size) {
    (void)handle;
    (void)provider_size;
    g_provider = *provider;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_GetSDKVersion(NRVersion *version) {
    version->major = 1;
    version->minor = 0;
    version->revision = 0;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_GetActivityInfo(void **java_vm, void **context, void **class_loader) {
    *java_vm = nullptr;
    *context = nullptr;
    *class_loader = nullptr;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_GetPluginConfig(const char **data, uint32_t *data_size) {
    *data = nullptr;
    *data_size = 0;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_GetDeviceConfig(NRPluginHandle handle, const char **data, uint32_t *data_size) {
    (void)handle;
    *data = nullptr;
    *data_size = 0;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_GetDeviceMiscConfig(NRPluginHandle handle, const char **data, uint32_t *data_size) {
    (void)handle;
    *data = nullptr;
    *data_size = 0;
    return NR_PLUGIN_RESULT_SUCCESS;
}

extern int ReadFromFile(std::string &file_name, std::string &content);
NRPluginResult generic_GetGlobalConfig(NRPluginHandle handle, const char **data, uint32_t *data_size) {
    (void)handle;
    static std::string global_config;
    std::string name("./sdk_global.json");
    if (0 == ReadFromFile(name, global_config)) {
        *data = global_config.data();
        *data_size = global_config.size();
    } else {
        *data = nullptr;
        *data_size = 0;
    }
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_GetNetworkType(NRPluginHandle handle, NRNetworkType *network_type) {
    (void)handle;
    (void)network_type;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_GetDeviceType(NRPluginHandle handle, NRDeviceType *device_type) {
    (void)handle;
    *device_type = g_device_type;
    std::cout << "device_type: " << static_cast<int>(*device_type) << std::endl;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_GetDynamicLibraryPath(NRPluginHandle handle, const char **out_path, uint32_t *path_size) {
    (void)handle;
    *out_path = nullptr;
    *path_size = 0;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_GetChannelIdentifier(NRPluginHandle handle, const char **channel_identifier,
                                            uint32_t *channel_identifier_size) {
    (void)handle;
    *channel_identifier = nullptr;
    *channel_identifier_size = 0;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_SetThreadPriority(NRPluginHandle handle, int32_t tid, int32_t policy, int32_t priority) {
    (void)handle;
    (void)tid;
    (void)policy;
    (void)priority;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_GetPropertyFlag(NRPluginHandle handle, NRProperty property, int32_t *flag) {
    (void)handle;
    (void)property;
    (void)flag;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_UpdateMetricsui64(NRPluginHandle handle, NRMetricsType metrics_type, uint64_t metrics_data) {
    (void)handle;
    (void)metrics_type;
    (void)metrics_data;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult generic_UpdateMetricsui(NRPluginHandle handle, NRMetricsType metrics_type, uint32_t metrics_data) {
    (void)handle;
    (void)metrics_type;
    (void)metrics_data;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult getdepth_shiftedMode(NRPluginHandle handle, NRDepthModelType *depth_shifted_mode) {
    (void)handle;
    *depth_shifted_mode = g_mode;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult NotifyDataCallback(NRPluginHandle handle, const NRMonoDepthResult *ret_img, uint64_t time_stamp) {
    // 这里不裁剪黑边，直接打印出结果。结果应该是最上面带两个像素的黑边
    int height = 272;
    int width = 480;

    // 参数校验
    if (!ret_img || !ret_img->data || ret_img->size != 480 * 272) {
        printf(
            "MyNotifyData func failed, ret_img[%p] is nullptr or ret_img data is nullptr or size [%d] is not equal to "
            "%d.\n",
            (void *)ret_img, ret_img->size, 480 * 272);
        return NR_PLUGIN_RESULT_FAILURE;
    }

    printf("my_notify_data handle[%lu], time_stamp[%lu], data[%p], size[%d]\n", static_cast<unsigned long>(handle),
           time_stamp, ret_img->data, ret_img->size);

    cv::Mat final_mat;
    cv::Mat outputMat = cv::Mat(height, width, CV_32FC1, (uint8_t *)ret_img->data).clone();
    cv::normalize(outputMat, final_mat, 0, 255, cv::NORM_MINMAX, CV_8UC1);

#if !defined(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
    // debug 测试性能的时候，不打印图片
    std::string pic_path = std::to_string(time_stamp) + ".png";
    cv::imwrite(pic_path, final_mat);
#endif

    return NR_PLUGIN_RESULT_SUCCESS;
}

/***********************************************************************************/
MonoDepthSdk &MonoDepthSdk::GetMonoDepthInstance() {
    static MonoDepthSdk instance;
    return instance;
}

MonoDepthSdk::MonoDepthSdk() {
    g_user_interface.GetInterface = &demo_GetInterface;

    g_generic_interface.GetSDKVersion = &generic_GetSDKVersion;
    g_generic_interface.GetActivityInfo = &generic_GetActivityInfo;
    g_generic_interface.GetPluginConfig = &generic_GetPluginConfig;
    g_generic_interface.GetDeviceConfig = &generic_GetDeviceConfig;
    g_generic_interface.GetDeviceMiscConfig = &generic_GetDeviceMiscConfig;
    g_generic_interface.GetGlobalConfig = &generic_GetGlobalConfig;
    g_generic_interface.GetNetworkType = &generic_GetNetworkType;
    g_generic_interface.GetDeviceType = &generic_GetDeviceType;
    g_generic_interface.GetDynamicLibraryPath = &generic_GetDynamicLibraryPath;
    g_generic_interface.GetChannelIdentifier = &generic_GetChannelIdentifier;
    g_generic_interface.SetThreadPriority = &generic_SetThreadPriority;
    g_generic_interface.GetPropertyFlag = &generic_GetPropertyFlag;
    g_generic_interface.UpdateMetricsui64 = &generic_UpdateMetricsui64;
    g_generic_interface.UpdateMetricsui = &generic_UpdateMetricsui;

    g_nr_monodepth_interface.RegisterLifecycleProvider = &monodepth_RegisterLifecycleProvider;
    g_nr_monodepth_interface.RegisterProvider = &monodepth_RegisterProvider;
    g_nr_monodepth_interface.NotifyData = &NotifyDataCallback;
    g_nr_monodepth_interface.GetDepthShiftedMode = &getdepth_shiftedMode;
}

MonoDepthSdk::~MonoDepthSdk() {
    if (nullptr != m_plugin_fd) {
        dlclose(m_plugin_fd);
        m_plugin_fd = nullptr;
    }

    std::cout << "dlclose MonoDepthSdk over" << std::endl;
}

int MonoDepthSdk::CameraParamsParse(std::string &json_string) {
    Json::Value root;
    Json::Reader reader;
    if (!reader.parse(json_string, root)) {
        return -1;
    }

    // 获取眼镜平台
    if (root.isMember("device_type") && root["device_type"].isInt()) {
        g_device_type = static_cast<NRDeviceType>(root["device_type"].asInt());
    }

    return 0;
}

/// @brief sdk启动接口
/// @param config_params 相关配置参数
/// @return 0/-1 0表示成功，-1表示失败
int MonoDepthSdk::StartSdk(std::map<std::string, std::string> &config_params) {
    for (auto iter = config_params.begin(); iter != config_params.end(); iter++) {
        if (iter->first == "plugin_so") {
            m_plugin_so = std::string("./") + iter->second;
        } else if (iter->first == "camera_param") {
            std::string json_string;
            ReadFromFile(iter->second, json_string);
            CameraParamsParse(json_string);
        } else if (iter->first == "mode") {
            g_mode = static_cast<NRDepthModelType>(std::stoi(iter->second));
        } else {
            // do nothing
        }
    }

    //加载动态库，并加载对应接口
    std::cout << "m_plugin_so: " << m_plugin_so << std::endl;
    m_plugin_fd = dlopen(m_plugin_so.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (nullptr == m_plugin_fd) {
        std::cout << "dlopen m_plugin_so " << std::string(dlerror()) << std::endl;
        return -1;
    }

    m_plugin_create = (_NRPluginCreate)dlsym(m_plugin_fd, "NRPluginCreate");
    if (m_plugin_create == nullptr) {
        std::cout << "dlsym NRPluginCreate " << std::string(dlerror()) << std::endl;
        return -1;
    }

    m_plugin_unload = (_NRPluginUnload)dlsym(m_plugin_fd, "NRPluginDestroy");
    if (m_plugin_unload == nullptr) {
        std::cout << "dlsym NRPluginDestroy " << std::string(dlerror()) << std::endl;
        return -1;
    }

    std::cout << "create handle" << std::endl;
    NRPluginHandle handle = 256;
    m_plugin_create(handle, &g_user_interface);

    std::cout << "init handle" << std::endl;
    NRPluginResult ret = g_lifecycle_provider.Initialize(handle);
    if (ret != NR_PLUGIN_RESULT_SUCCESS) {
        std::cout << "initialize handle failed, ret: " << static_cast<int>(ret) << std::endl;
        return -1;
    }

    std::cout << "start handle" << std::endl;
    ret = g_lifecycle_provider.Start(handle);
    if (ret != NR_PLUGIN_RESULT_SUCCESS) {
        std::cout << "start handle failed, ret: " << static_cast<int>(ret) << std::endl;
        return -1;
    }

    m_sdk_started = true;
    std::cout << "Start monodepth Sdk over" << std::endl;
    return 0;
}

int MonoDepthSdk::StopSdk() {
    if (m_sdk_started) {
        NRPluginHandle handle = 256;
        g_lifecycle_provider.Stop(handle);
        g_lifecycle_provider.Release(handle);
        m_plugin_unload();
        m_sdk_started = false;
        std::cout << "Stop monodepth Sdk over" << std::endl;
        return 0;
    }
    return 0;
}

int MonoDepthSdk::SendStream(const StreamData &data) {
    std::cout << "SendStream frame_id=" << data.frame_id << " time_stamp=" << data.time_stamp << " is sending!!"
              << std::endl;

    NRPluginHandle handle = 256;

#if defined(AISDK_PLATFORM_XRLINUX)
    // 发送数据，进行处理
    g_provider.SendYuvData(handle, &(data.yuv_img), data.time_stamp);
#else

    NRRgbCameraFrameData frame{};
    std::memset(&frame, 0, sizeof(frame));
    cv::Mat img = data.rgb_img;

    if (img.empty() || img.channels() != 3) {
        frame.pixel_format = NR_RGB_CAMERA_PIXEL_FORMAT_UNKNOWN;
        return -1;
    }

    // 数据组装
    frame.data = img.data;  // 指向 cv::Mat 内存
    frame.width = img.cols;
    frame.height = img.rows;
    frame.stride = img.step;  // 每行字节数
    frame.data_bytes = static_cast<uint32_t>(img.total() * img.elemSize());
    frame.pixel_format = NR_RGB_CAMERA_PIXEL_FORMAT_RGB_888;
    frame.exposure_start_time_device = 0;
    frame.exposure_duration = 0;
    frame.rolling_shutter_time = 0;
    frame.gain = 0;
    frame.frame_id = 0;
    frame.exposure_start_time_system = 0;

    // 发送数据，进行处理
    g_provider.SendRgbData(handle, &frame, data.time_stamp);
#endif

    return 0;
}