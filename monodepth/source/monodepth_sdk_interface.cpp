#include "monodepth_sdk_interface.h"

// c++ std
#include <algorithm>
#include <iostream>
#include <string>

// other libs .h
#include <json/json.h>

// sort from a-z
#include <aibase/source/base/dlutil.h>
#include <aibase/source/base/image_process.h>
#include <aibase/source/base/log.h>
#include <aibase/source/xengine/models_load.h>

#include <aibase/interface/common/nr_plugin_types_ext.inl>

#include "framework/util/android_globals.h"
#include "framework/util/fileutil.h"
#include "monodepth/source/common/model_resource.h"
#include "monodepth/source/task/xgraph.h"

#if (defined(ANDROID) || defined(__ANDROID__))
#include <jni.h>
#endif

// interface 部分的namespace
namespace aisdk::interface {

std::string dlopen_with_classloader_dir = "";
const std::string default_libdir = "./";
std::string apk_copydir = "";
std::string g_depth_inner_mode = "light";  // 深度的模式选择，分为：light, middle, heavy三种。默认是light

// 返回结果缓存
static NRMonoDepthResult s_result;
std::shared_mutex m_mutex_processdata;  //控制处理图片逻辑和Plugin::Stop逻辑整体的调用时序
std::shared_mutex m_mutex_handle;       //控制handle的读写

/// @brief 选择符合条件的pipeline
/// @param pipelines 所有可供选择的pipeline
/// @return 返回选择的pipeline
std::vector<int> SelectPipeline(std::vector<aisdk::xengine::PipelineConfig>& pipelines,
                                const aisdk::xengine::PlatformStatus& plat, const NRDeviceType device_type) {
    //参数校验
    if (0 == pipelines.size()) {
        AISDK_LOG_ERROR("selectpipeline is failed, pipelines vec is empty");
        return std::vector<int>();
    }

    const std::string prior_processor{"snpedsp"};
    std::sort(pipelines.begin(), pipelines.end(), [prior_processor](const auto& a, const auto& b) {
        bool a_contains = absl::StrContains(a.pipeline_name, prior_processor);
        bool b_contains = absl::StrContains(b.pipeline_name, prior_processor);
        return a_contains && !b_contains;
    });

    std::vector<int> pipeline_policy;
    for (uint32_t i = 0; i < pipelines.size(); i++) {
        auto& config = pipelines[i];
        AISDK_LOG_TRACE(
            "pipeline i[{}], bind_glass[{}], bind_runtime[{}], device_type[{}], is_snpe_support[{}], "
            "is_artosyn_support[{}]",
            i, config.related_feature.bind_glass, config.related_feature.bind_runtime, static_cast<int>(device_type),
            plat.is_snpe_support, plat.is_artosyn_support);
        if (device_type == NR_DEVICE_TYPE_FLORA && config.related_feature.bind_glass == "flora") {
            if (plat.is_snpe_support && config.related_feature.bind_runtime == "snpedsp") {
                pipeline_policy.push_back(i);
                continue;
            }
        } else if (((device_type == NR_DEVICE_TYPE_GINA_FLORA) || (device_type == NR_DEVICE_TYPE_GINA_L) ||
                    (device_type == NR_DEVICE_TYPE_GINA_M) || (device_type == NR_DEVICE_TYPE_GS)) &&
                   (config.related_feature.bind_glass == "gina")) {
            if (plat.is_artosyn_support && config.related_feature.bind_runtime == "artosynnpu") {
                pipeline_policy.push_back(i);
                continue;
            }
        } else {
            // do nothing
        }
    }

    return pipeline_policy;
}

/// @brief 设置库路径
/// @param native_lib_path
/// @param system_app_lib_path
void SetAdspLibraryPath(const std::string& native_lib_path, const std::string& system_app_lib_path) {
    (void)native_lib_path;
    (void)system_app_lib_path;

#if defined(HAVE_HAL_SNPE)
    AISDK_LOG_INFO("SNPE_VERSION={:d}", SNPE_VERSION);

#if (defined(ANDROID) || defined(__ANDROID__))
    std::stringstream path;
    // app自己的库提取路径，在system_app下，此路径可能无效
    path << native_lib_path;
    // vendor通用路径，以及adsp库相关
    path << ";/vendor/lib/rfsa/adsp;/vendor/lib/rfsa/dsp;/vendor/dsp;/vendor/dsp/adsp";
    // cdsp库相关
    path << ";/vendor/dsp/cdsp";
    if (system_app_lib_path.size()) {
        // 优先级低于自身app的lib路径native_lib_path
        // class_loader给到外部共享server路径
        path << ";" << system_app_lib_path;
        // 手机的系统库路径
        path << ";/system/lib64;/system/lib";
    }

    int set_res = setenv("ADSP_LIBRARY_PATH", path.str().c_str(), 0 /*override*/);
    if (set_res != 0) {
        AISDK_LOG_TRACE("SetAdspLibraryPath failed!");
    }

    const char* p;
    if ((p = getenv("ADSP_LIBRARY_PATH"))) {
        AISDK_LOG_WARN("GetAdspLibraryPath success! ADSP_LIBRARY_PATH={}", p);
    } else {
        AISDK_LOG_ERROR("GetAdspLibraryPath failed!");
    }

    AISDK_LOG_TRACE("MonoDepth: SetAdspLibraryPath ok");
#endif
#endif
}

/// @brief 获取apk store的路径
/// @return true/false
bool MonoDepth::GetApkStorePath() {
#if (defined(ANDROID) || defined(__ANDROID__))
    AISDK_LOG_INFO("MonoDepth: env: android");
    JavaVM* java_vm_ = nullptr;
    jobject obj_activity_ = nullptr;
    void* class_loader = nullptr;

    Plugin::GetInstance().m_generic.m_interface->GetActivityInfo(
        reinterpret_cast<void**>(&java_vm_), reinterpret_cast<void**>(&obj_activity_), &class_loader);

    if (java_vm_ && obj_activity_) {
        // note: 使用framework::log功能需要以下2句话先做初始化再打印日志，否则会异常崩溃
        if (framework::util::android::GetJavaVM() == nullptr) {
            framework::util::android::StoreJavaVM(java_vm_);
        }
        if (framework::util::android::GetActivity() == nullptr) {
            framework::util::android::StoreActivity(obj_activity_);
        }
        if (class_loader && framework::util::android::GetExtraClassLoader() == nullptr) {
            framework::util::android::StoreExtraClassLoader(class_loader);
        }
        AISDK_LOG_TRACE("MonoDepth: framework loaded");

        const char* global_lib_path = nullptr;
        uint32_t global_path_length = 0;
        if (NR_PLUGIN_RESULT_SUCCESS == Plugin::GetInstance().m_generic.m_interface->GetDynamicLibraryPath(
                                            Plugin::GetInstance().GetHandle(), &global_lib_path, &global_path_length)) {
            if (global_lib_path && global_path_length) {
                std::string dynlib_str(global_lib_path, global_path_length);
                dlopen_with_classloader_dir = dynlib_str + "/";
                AISDK_LOG_TRACE("MonoDepth: global_lib_path={:s}", dlopen_with_classloader_dir.c_str());
                AISDK_LOG_TRACE("MonoDepth: class_loader return path, running on loader mode.");
            } else {
                AISDK_LOG_TRACE("MonoDepth: global_lib_path={:s}", dlopen_with_classloader_dir.c_str());
                AISDK_LOG_TRACE("MonoDepth: class_loader return null, fall back to basic mode.");
            }
        } else {
            AISDK_LOG_TRACE("GetDynamicLibraryPath failed");
        }

        std::string ext_path;
        if (framework::util::GetExternalFileDir(ext_path)) {
            AISDK_LOG_TRACE("MonoDepth: ext_lib_path={:s}", ext_path.c_str());
            apk_copydir = ext_path + "/";
        } else {
            AISDK_LOG_TRACE("MonoDepth: GetExternalFileDir failed");
        }

        //////////////////////////////////////////
        JNIEnv* jni_env;
        java_vm_->GetEnv((void**)&jni_env, JNI_VERSION_1_6);
        jclass cls_Context = jni_env->GetObjectClass(obj_activity_);
        jmethodID mid_getApplicationInfo =
            jni_env->GetMethodID(cls_Context, "getApplicationInfo", "()Landroid/content/pm/ApplicationInfo;");
        jobject obj_ApplicationInfo = jni_env->CallObjectMethod(obj_activity_, mid_getApplicationInfo);
        jmethodID methodID =
            jni_env->GetMethodID(cls_Context, "getPackageManager", "()Landroid/content/pm/PackageManager;");
        jobject packageManagerObject = jni_env->CallObjectMethod(obj_activity_, methodID);

        // 在apk中通过接口获取 原生lib库的路径
        jclass cls_ApplicationInfo = jni_env->GetObjectClass(obj_ApplicationInfo);
        jfieldID fld_nativeLibraryDir =
            jni_env->GetFieldID(cls_ApplicationInfo, "nativeLibraryDir", "Ljava/lang/String;");
        jstring jstr_dir = (jstring)jni_env->GetObjectField(obj_ApplicationInfo, fld_nativeLibraryDir);
        if (!jstr_dir) {
            AISDK_LOG_ERROR("jni get nativeLibraryDir failed");
            return false;
        }
        const char* nativeString = jni_env->GetStringUTFChars(jstr_dir, 0);
        mNativeLibDir = nativeString;

        // 在apk中通过接口获取 原生app package_name
        jfieldID packageNamefieldID = jni_env->GetFieldID(cls_ApplicationInfo, "packageName", "Ljava/lang/String;");
        jstring packageName = (jstring)jni_env->GetObjectField(obj_ApplicationInfo, packageNamefieldID);
        if (!packageName) {
            AISDK_LOG_ERROR("jni get packageName failed");
            return false;
        }
        mAppPackageName = std::string(jni_env->GetStringUTFChars(packageName, 0));
        AISDK_LOG_TRACE("packageName={}", mAppPackageName.c_str());
        // 在apk中通过接口获取 app的名称，以及是否system_app属性
        jfieldID fieldID = jni_env->GetFieldID(cls_ApplicationInfo, "flags", "I");
        jint applicationFlags = jni_env->GetIntField(obj_ApplicationInfo, fieldID);
        AISDK_LOG_TRACE("applicationFlags={:x}", applicationFlags);
        jboolean isSystemApp = ((applicationFlags & 0x00000001) != 0);
        m_system_app = isSystemApp;

        // 在apk中通过接口获取 app的名称，以及是否system用户权限
        jmethodID getPackageInfoId =
            jni_env->GetMethodID(jni_env->GetObjectClass(packageManagerObject), "getPackageInfo",
                                 "(Ljava/lang/String;I)Landroid/content/pm/PackageInfo;");
        jobject packageInfo = jni_env->CallObjectMethod(packageManagerObject, getPackageInfoId, packageName, 0);
        jfieldID sharedUserIdField =
            jni_env->GetFieldID(jni_env->GetObjectClass(packageInfo), "sharedUserId", "Ljava/lang/String;");
        jstring sharedUserId = (jstring)jni_env->GetObjectField(packageInfo, sharedUserIdField);
        if (sharedUserId) {
            const char* sharedUserIdString = jni_env->GetStringUTFChars(sharedUserId, 0);
            if (sharedUserIdString) {
                AISDK_LOG_TRACE("sharedUserIdString={}", sharedUserIdString);
                std::string sharedUserId1(sharedUserIdString);
                m_system_app = (sharedUserId1 == "android.uid.system");
            }
        }

        //////////////////////////////////////////
        // 在apk中通过接口获取 原生appjni_lib库的路径
        jclass j_context_wrapper_class = jni_env->FindClass("android/content/ContextWrapper");
        if (!j_context_wrapper_class) {
            return false;
        }
        jmethodID j_get_dir_method = jni_env->GetMethodID(j_context_wrapper_class, "getDir",
                                                          "(Ljava/lang/String;I)Ljava/io/File;");  // find method
        if (!j_get_dir_method) {
            return false;
        }
        jclass j_file_class = jni_env->FindClass("java/io/File");
        if (!j_file_class) {
            return false;
        }
        jmethodID j_path_method = jni_env->GetMethodID(j_file_class, "getAbsolutePath",
                                                       "()Ljava/lang/String;");  // find method
        if (!j_path_method) {
            return false;
        }

        jstring jniLibs_String = jni_env->NewStringUTF("jniLibs");

        jobject j_file_object = jni_env->CallObjectMethod(obj_activity_, j_get_dir_method, jniLibs_String, 0);
        if (!j_file_object) {
            return false;
        }
        jobject j_path = jni_env->CallObjectMethod(j_file_object, j_path_method);
        if (!j_path) {
            return false;
        }
        mSharedLibCopyDir = jni_env->GetStringUTFChars(jstring(j_path), 0);
    } else {
        // 终端测试，可在环境变量中获取
        const char* snpe_library = getenv("ADSP_LIBRARY_PATH");
        if (snpe_library) {
            mNativeLibDir = std::string(snpe_library);
        } else {
            mNativeLibDir = default_libdir;
        }
    }

#endif

    AISDK_LOG_WARN("MonoDepth: GetApkStorePath NativeLibDir={:s}", mNativeLibDir.c_str());
    AISDK_LOG_WARN("MonoDepth: GetApkStorePath SharedLibCopyDir={:s}", mSharedLibCopyDir.c_str());
    AISDK_LOG_WARN("MonoDepth: GetApkStorePath apk_copydir={:s}", apk_copydir.c_str());
    SetAdspLibraryPath(mNativeLibDir, dlopen_with_classloader_dir);

    // 设置xengine相关内容
    m_funcs = *aisdk::xengine::GetXengineCapiStaticSymbol();
    if (!(m_funcs.m_getplatform && m_funcs.m_createnetalgo && m_funcs.m_destorynetalgo && m_funcs.m_createanalysistar &&
          m_funcs.m_destoryanalysistar && m_funcs.m_syncdebugprofiling && m_funcs.m_gethalbackend)) {
        AISDK_LOG_ERROR("MonoDepth: GetXengineCapiStaticSymbol error!");
        return false;
    }

    return true;
}

MonoDepth ::~MonoDepth() {}

int MonoDepth::InnerResultCallback(const unsigned long& result, u_int64_t time_stamp) {
    AISDK_LOG_TRACE("call InnerResultCallback to get result out, time_stamp[{}]", time_stamp);

    s_result.data = (void*)(result);  // 这里只传递结果的地址（npu上的虚拟地址）
    s_result.size = 480 * 272;        // 这个值目前是写死的

    AISDK_LOG_TRACE("s_result data[{}], size[{}]", (unsigned long)s_result.data, s_result.size);
    // 这里直接调用外部的回调函数，将结果带出去
    auto& ins = Plugin::GetInstance();
    if (ins.m_monodepth.m_interface && ins.m_monodepth.m_interface->NotifyData) {
        ins.m_monodepth.m_interface->NotifyData(Plugin::GetInstance().GetHandle(), &s_result, time_stamp);
    }

    return 0;
}

void MonoDepth::SendRgbData(NRPluginHandle handle, const NRRgbCameraFrameData* input_img, uint64_t time_stamp) {
    //加锁，允许多线程处理图片数据，但是ParseAllCameraData和Plugin::Stop整体互斥
    std::shared_lock lck(m_mutex_processdata);
    if (!(Plugin::GetInstance().isStart())) {
        AISDK_LOG_ERROR("SendRgbData Failed: Plugin is not start!");
        return;
    }

    // 转换成cv::mat格式传输进去
    cv::Mat img = base::ConvertRgbCameraFrameToCvMat(input_img);
    if (img.empty()) {
        AISDK_LOG_ERROR("SendRgbData Failed: convert from NRRgbCameraFrameData to cv::mat failed!");
        return;
    }

    // // debug 将输入的图片打印出来
    // std::string output_img = std::to_string(time_stamp) + ".png";
    // cv::imwrite(output_img, img);

    std::shared_ptr<task::MonoDepthXGraph> impl =
        std::dynamic_pointer_cast<task::MonoDepthXGraph>(Plugin::GetInstance().GetPipeline().Impl());
    if (impl) {
        // 先设定好结果的回调函数，再pushdata进去
        impl->ResultCallback = &Plugin::GetInstance().m_monodepth.InnerResultCallback;
        auto push_ret = impl->PushRgbData(time_stamp, img);
        if (aisdk::algorithm::Status::SUCCESS != push_ret) {
            AISDK_LOG_ERROR("pushdata to monodepth xgraph failed");
            return;
        }
    } else {
        AISDK_LOG_ERROR("impl is nullptr plugin is stop");
        return;
    }

    AISDK_LOG_TRACE("interface MonoDepthXGraph::PushRgbData");
    return;
}

void MonoDepth::SendYuvData(NRPluginHandle handle, const NRYuvCameraFrameData* input_img, uint64_t time_stamp) {
    //加锁，允许多线程处理图片数据，但是ParseAllCameraData和Plugin::Stop整体互斥
    std::shared_lock lck(m_mutex_processdata);
    if (!(Plugin::GetInstance().isStart())) {
        AISDK_LOG_ERROR("SendRgbData Failed: Plugin is not start!");
        return;
    }

    NRYuvCameraFrameData img;
    memcpy(&img, input_img, sizeof(img));
    std::shared_ptr<task::MonoDepthXGraph> impl =
        std::dynamic_pointer_cast<task::MonoDepthXGraph>(Plugin::GetInstance().GetPipeline().Impl());
    if (impl) {
        // 先设定好结果的回调函数，再pushdata进去
        impl->ResultCallback = &Plugin::GetInstance().m_monodepth.InnerResultCallback;
        auto push_ret = impl->PushYuvData(time_stamp, img);
        if (aisdk::algorithm::Status::SUCCESS != push_ret) {
            AISDK_LOG_ERROR("pushdata to monodepth xgraph failed");
            return;
        }
    } else {
        AISDK_LOG_ERROR("impl is nullptr plugin is stop");
        return;
    }

    AISDK_LOG_TRACE("interface MonoDepthXGraph::PushYuvData");
    return;
}

/// @brief 生成单例对象的函数
/// @return 返回生成的单例对象的引用
Plugin& Plugin::GetInstance() {
    static Plugin instance;
    return instance;
}

void Plugin::DestroyInstance() {
    // do nothing
}

/// @brief 选择pipeline信息
/// @return 返回选择的pipeline
task::Pipeline& Plugin::GetPipeline() {
    if (!m_pipeline) {
        m_pipeline = std::make_unique<task::Pipeline>();
    }

    return *m_pipeline;
}

/// @brief 释放pipeline信息
void Plugin::ReleasePipeline() { m_pipeline = nullptr; }

void Plugin::SetHandle(NRPluginHandle handle) {
    //独占锁控制，写的时候，读操作阻塞
    std::unique_lock lck(m_mutex_handle);
    m_handle = handle;
}

NRPluginHandle Plugin::GetHandle() {
    //共享锁控制，允许多线程读
    std::shared_lock lck(m_mutex_handle);
    return m_handle;
}

/// @brief 解析传过来的mode参数，获取到合理的内部的mode信息
/// @return true/false
std::string Plugin::CheckInputMode(const NRDepthModelType mode) {
    // 这里写死，始终使用heavy模型
    return "heavy";

    if (NR_DEPTH_MODEL_TYPE_LIGHT == mode) {
        return "light";
    } else if (NR_DEPTH_MODEL_TYPE_MIDDLE == mode) {
        return "middle";
    } else if (NR_DEPTH_MODEL_TYPE_HEAVY == mode) {
        return "heavy";
    }

    // 不合理的值，这里不返回错误，都按默认值 light 的模式进行处理
    return "light";
}

/// @brief 解析pipeline tar包，加载对应资源
/// @return true/false
bool Plugin::AnalysisTar() {
    std::string tar_name(NAME_TO_STRING(DEFAULT_PIPELINE_TAR_NAME));
    m_tar_handle = m_monodepth.m_funcs.m_createanalysistar();
    bool is_ok = m_tar_handle->TarMem(tar_name.c_str());

    AISDK_LOG_TRACE("AnalysisTar::TarMem = {:s} is_ok={}", tar_name.c_str(), is_ok);
    return is_ok;
}

/// @brief 初始化，这里完成接口类的初始化
/// @param handle 句柄信息
/// @param interfaces
/// @return true/false。初始化成功返回true,失败返回false
bool Plugin::Init(NRPluginHandle handle, NRInterfaces* interfaces) {
    //参数校验，不对handle进行校验
    if (!interfaces) {
        AISDK_LOG_ERROR("MonoDepth: Init failed. param is illegal. interfaces is nullptr");
        return false;
    }

    // 注册获取incbin回调函数
    registerGetIncbinCallback(get_incbin);

    // 设置unique handle
    Plugin::GetInstance().SetHandle(handle);
    AISDK_LOG_INFO("Plugin::Initialize set handle: {}", handle);

    // 获取generic系列接口
    unsigned long long generic_interface_size = sizeof(NRGenericInterface);
    m_generic.m_interface = interfaces->Get<NRGenericInterface>(&generic_interface_size);
    if (!m_generic.m_interface) {
        AISDK_LOG_TRACE("Plugin::Initialize get invalid interface !!! generic: {}", m_generic.m_interface == nullptr);
        return false;
    }

    // 获取MonoDepthInterface系列接口
    unsigned long long monodepth_interface_size = sizeof(MonoDepthInterface);
    m_monodepth.m_interface = interfaces->Get<MonoDepthInterface>(&monodepth_interface_size);
    if (!m_monodepth.m_interface) {
        AISDK_LOG_ERROR("Plugin::Initialize GetApkStorePath error. can not get interfaces");
        return false;
    }

    // 注册生命周期接口函数
    NRPluginLifecycleProvider lifecycle_provider = {&Plugin::Register, &Plugin::Initialize, &Plugin::Start,
                                                    &Plugin::Update,   &Plugin::Pause,      &Plugin::Resume,
                                                    &Plugin::Stop,     &Plugin::Release,    &Plugin::Unregister};
    m_monodepth.m_interface->RegisterLifecycleProvider(Plugin::GetInstance().GetHandle(), "nr_monodepth_id",
                                                       "version1.0", &lifecycle_provider, sizeof(lifecycle_provider));

    // 注册monodepth 接口函数
    MonoDepthProvider monodepth_provider = {&MonoDepth::SendYuvData, &MonoDepth::SendRgbData};
    m_monodepth.m_interface->RegisterProvider(Plugin::GetInstance().GetHandle(), &monodepth_provider,
                                              sizeof(monodepth_provider));

    // 进行android和xengine模块相关设置
    bool ret = Plugin::GetInstance().m_monodepth.GetApkStorePath();
    if (!ret) {
        AISDK_LOG_ERROR("Plugin::Initialize GetApkStorePath error!!!");
        return false;
    }

    // 初始化
    memset(&s_result, 0, sizeof(s_result));

    return true;
}

void Plugin::Start() { m_is_start = true; }

void Plugin::Stop() { m_is_start = false; }

NRPluginResult Plugin::Register(NRPluginHandle handle) {
    AISDK_LOG_INFO("MonoDepth: Registered");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult Plugin::Initialize(NRPluginHandle handle) {
    AISDK_LOG_WARN("MonoDepth: Initializing");
    auto& ins = Plugin::GetInstance();

    // 获取全局sdk_global.json的配置，并解析log_level属性
    const char* global_json_data = nullptr;
    uint32_t global_json_size = 0;
    ins.m_generic.m_interface->GetGlobalConfig(Plugin::GetInstance().GetHandle(), &global_json_data, &global_json_size);
    if (global_json_size && global_json_data) {
        AISDK_LOG_INFO("Plugin::Initialize sdk_global={}", global_json_data);
        Json::Reader reader;
        Json::Value root;
        std::string root_str(global_json_data, global_json_size);
        if (reader.parse(root_str, root)) {
            AISDK_LOG_INFO("MonoDepth: External config loaded.");
            if (root.isMember("sdk")) {
                if (root["sdk"].isMember("log_level")) {
                    std::string log_level = root["sdk"]["log_level"].asString();
                    if (log_level == "1") {
                        aisdk::base::Logger::GetInstance()->SetLogAllLevel(true);
                        aisdk::base::DebugProfiling::Get().GetOpt().loglevel_trace = true;
                        AISDK_LOG_INFO("MonoDepth: Loglevel set to All");
                    }
                }
            }
        }
    } else {
        AISDK_LOG_TRACE("MonoDepth: Normal config loaded.");
    }

    //获取device_type信息
    NRDeviceType device_type;
    ins.m_generic.m_interface->GetDeviceType(Plugin::GetInstance().GetHandle(), &device_type);
    AISDK_LOG_WARN("MonoDepth: setDeviceType to {}!", device_type);

    // 解析pipeline_tar包
    AISDK_LOG_TRACE("MonoDepth: AnalysisTar");
    bool is_ok = ins.AnalysisTar();
    if (is_ok) {
        std::vector<aisdk::xengine::PipelineConfig> pipeline_configs = ins.m_tar_handle->GetPipelineConfig();
        AISDK_LOG_WARN("MonoDepth: pipeline size={}", pipeline_configs.size());
        if (pipeline_configs.size() > 0) {
            aisdk::xengine::PlatformEnv platenv;
            platenv.is_system_app = ins.m_monodepth.m_system_app;
            platenv.is_untrusted_app = !platenv.is_system_app;
            platenv.app_lib_path = ins.m_monodepth.mNativeLibDir.c_str();
            AISDK_LOG_WARN("MonoDepth: is_system_app={},is_untrusted_app={},app_lib_path={}", platenv.is_system_app,
                           platenv.is_untrusted_app, platenv.app_lib_path);
            aisdk::xengine::PlatformStatus* plat = ins.m_monodepth.m_funcs.m_getplatform(&platenv);
            AISDK_LOG_WARN("MonoDepth: dsp_support={}", plat->is_snpe_support);
            AISDK_LOG_WARN(
                "MonoDepth: "
                "is_snpe_support={},is_hexagon_dsp={},is_hexagon_signedPD_dsp={},is_hexagon_unsignedPD_dsp={},is_"
                "mobile_evapro={}",
                (int)plat->is_snpe_support, (int)plat->is_hexagon_dsp, (int)plat->is_hexagon_signedPD_dsp,
                (int)plat->is_hexagon_unsignedPD_dsp, (int)plat->is_mobile_evapro);

            std::vector<int> valid_pipeline_idx_list = SelectPipeline(pipeline_configs, *plat, device_type);
            AISDK_LOG_WARN("MonoDepth: pipeline_policy size={}", valid_pipeline_idx_list.size());

            if (valid_pipeline_idx_list.size() >= 1) {
                uint32_t pipeline_index = valid_pipeline_idx_list[0];
                if (pipeline_index < pipeline_configs.size()) {
                    AISDK_LOG_WARN("Plugin::Initialize pipline.Init index={} pipline.name={:s}", pipeline_index,
                                   pipeline_configs[pipeline_index].pipeline_name.c_str());
                    AISDK_LOG_TRACE("start init pipeline");
                    auto& pipline = ins.GetPipeline();

                    // 需要指定具体的实现，这里init的时候目前写死light，其实传的值最后不用
                    aisdk::algorithm::Status status;
                    AISDK_LOG_TRACE("start init hand track pipeline");
                    status = pipline.Init<task::MonoDepthXGraph>(ins.m_monodepth.m_funcs,
                                                                 pipeline_configs[pipeline_index], "light");
                    AISDK_LOG_TRACE("finish init hand track pipeline");

                    if (status == aisdk::algorithm::Status::SUCCESS) {
                        ins.m_is_init = true;
                        AISDK_LOG_WARN("MonoDepth: Initialized");
                        return NR_PLUGIN_RESULT_SUCCESS;
                    }
                    AISDK_LOG_ERROR("MonoDepth: init failed since NrCore::Status: {}!", static_cast<int>(status));
                } else {
                    AISDK_LOG_TRACE("Plugin::Initialize error: pipeline_index={} < pipeline_confgis.size={}",
                                    pipeline_index, pipeline_configs.size());
                }
            } else {
                AISDK_LOG_ERROR("valid_pipeline_idx_list.size[{}] should >= 1", valid_pipeline_idx_list.size());
            }
        }
    }

    AISDK_LOG_ERROR("MonoDepth: Initialized failure");
    return NR_PLUGIN_RESULT_FAILURE;
}

NRPluginResult Plugin::Start(NRPluginHandle handle) {
    AISDK_LOG_WARN("MonoDepth: Start");
    auto& ins = Plugin::GetInstance();
    if (!ins.isInit()) {
        AISDK_LOG_WARN("MonoDepth: Start failed. not Inited");
        return NR_PLUGIN_RESULT_FAILURE;
    }

    // 每次start的时候，重新获取mode信息
    NRDepthModelType mode = NR_DEPTH_MODEL_TYPE_LIGHT;
    ins.m_monodepth.m_interface->GetDepthShiftedMode(ins.GetHandle(), &mode);
    g_depth_inner_mode = CheckInputMode(mode);

#if defined(AISDK_PLATFORM_XRLINUX)
    AISDK_LOG_INFO("input_mode[{}], inner_mode[{}]", static_cast<int>(mode), g_depth_inner_mode);
#endif

    ins.GetPipeline().Impl()->Start(g_depth_inner_mode);
    ins.Start();
    AISDK_LOG_WARN("MonoDepth: Started");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult Plugin::Update(NRPluginHandle handle) {
    AISDK_LOG_WARN("MonoDepth: Updated");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult Plugin::Pause(NRPluginHandle handle) {
    AISDK_LOG_WARN("MonoDepth: Pause");
    auto& ins = Plugin::GetInstance();
    if (!ins.isInit()) {
        AISDK_LOG_WARN("MonoDepth: Pause failed. not Inited");
        return NR_PLUGIN_RESULT_FAILURE;
    }

    //加锁，阻塞的等待已有的数据处理完成
    std::unique_lock lck(m_mutex_processdata);

    //接口停止，不再送数据进来，释放local部分资源
    ins.Stop();

    //停止pipeline，释放pipeline部分资源
    ins.GetPipeline().Impl()->Stop();

    AISDK_LOG_WARN("MonoDepth: Paused");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult Plugin::Resume(NRPluginHandle handle) {
    AISDK_LOG_WARN("MonoDepth: Resume");
    auto& ins = Plugin::GetInstance();
    if (!ins.isInit()) {
        AISDK_LOG_WARN("MonoDepth: Resume failed. not Inited.");
        return NR_PLUGIN_RESULT_FAILURE;
    }

    // 每次resume的时候，重新获取mode信息
    NRDepthModelType mode = NR_DEPTH_MODEL_TYPE_LIGHT;
    ins.m_monodepth.m_interface->GetDepthShiftedMode(ins.GetHandle(), &mode);
    g_depth_inner_mode = CheckInputMode(mode);

#if defined(AISDK_PLATFORM_XRLINUX)
    AISDK_LOG_INFO("input_mode[{}], inner_mode[{}]", static_cast<int>(mode), g_depth_inner_mode);
#endif

    ins.GetPipeline().Impl()->Start(g_depth_inner_mode);
    ins.Start();
    AISDK_LOG_WARN("MonoDepth: Resumed");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult Plugin::Stop(NRPluginHandle handle) {
    AISDK_LOG_WARN("MonoDepth: Stop");
    auto& ins = Plugin::GetInstance();
    if (!ins.isInit()) {
        AISDK_LOG_WARN("MonoDepth: Stop failed. not Inited.");
        return NR_PLUGIN_RESULT_FAILURE;
    }

    //加锁，阻塞的等待已有的数据处理完成
    std::unique_lock lck(m_mutex_processdata);

    //接口停止，不再接受数据进来，释放local部分资源
    ins.Stop();

    //停止pipeline，释放pipeline部分资源
    ins.GetPipeline().Impl()->Stop();

    AISDK_LOG_WARN("MonoDepth: Stoped");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult Plugin::Release(NRPluginHandle handle) {
    AISDK_LOG_WARN("MonoDepth: Release");
    auto& ins = Plugin::GetInstance();

    //释放模型资源
    if (ins.m_tar_handle) {
        ins.m_tar_handle->ReleaseCache();
    }

    ins.ReleasePipeline();
    AISDK_LOG_WARN("MonoDepth: Released");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult Plugin::Unregister(NRPluginHandle handle) {
    AISDK_LOG_INFO("MonoDepth: Unregistered");
    return NR_PLUGIN_RESULT_SUCCESS;
}

// 插件初始化接口
extern "C" void NR_INTERFACE_EXPORT NR_INTERFACE_API NRPluginCreate(NRPluginHandle handle, NRInterfaces* interfaces) {
    aisdk::base::Logger::GetInstance()->SetSection("MONODEPTH");
    AISDK_LOG_WARN("MonoDepth: NRPluginCreate");
    const std::string git_version = GIT_VERSION;
    AISDK_LOG_WARN("MonoDepth: git_version={:s}", git_version.c_str());

    Dl_info dl_info;
    if (dladdr((void*)NRPluginCreate, &dl_info)) {
        AISDK_LOG_WARN("SO PATH: {}", dl_info.dli_fname);
    }

    aisdk::interface::Plugin::GetInstance().Init(handle, interfaces);
    AISDK_LOG_WARN("MonoDepth: NRPluginCreated");
}

extern "C" void NR_INTERFACE_EXPORT NR_INTERFACE_API NRPluginDestroy() {
    AISDK_LOG_WARN("MonoDepth: NRPluginDestroy");
    aisdk::interface::Plugin::DestroyInstance();
    AISDK_LOG_WARN("MonoDepth: NRPluginDestroied");
}

}  // namespace aisdk::interface
