#include <handtracking/env/system_config.h>
#include <handtracking/env/export.h>
#include <handtracking/env/version.h>

#include <framework/util/android_globals.h>
#include <framework/util/util.h>
#include <framework/util/plugin_util.h>

#include <handtracking/interface/common/nr_plugin_generic.h>
#include <handtracking/interface/example/nr_plugin_example.h>
#include <handtracking/source/log.h>

using namespace framework::util;

void ShutdownLog();

/// interface
static NRPluginResult ExampleRegister( NRPluginHandle handle );
static NRPluginResult ExampleUnregister( NRPluginHandle handle );
static NRPluginResult ExampleInitialize( NRPluginHandle handle );
static NRPluginResult ExampleStart( NRPluginHandle handle );
static NRPluginResult ExamplePause( NRPluginHandle handle );
static NRPluginResult ExampleResume( NRPluginHandle handle );
static NRPluginResult ExampleStop( NRPluginHandle handle );
static NRPluginResult ExampleRelease( NRPluginHandle handle );

static NRPluginResult GetVariable( uint32_t* out_variable );
static NRPluginResult UpdateVariable( NRPluginHandle handle, uint32_t in_varible );

/// global variables
static NRPluginHandle s_handle;
static std::unique_ptr<NRGenericInterface> s_generic_interface = nullptr;
static std::unique_ptr<NRExampleInterface> s_interface = nullptr;
static uint32_t s_example_variable;

HANDTRACKING_EXTERN_C_BEGIN
void NRPluginLoad_Example(NRInterfaces* interfaces)
{
	s_generic_interface = framework::util::GetInterface<NRGenericInterface>(interfaces);
    s_interface = framework::util::GetInterface<NRExampleInterface>(interfaces);
    NRPluginLifecycleProvider provider = 
    {
        &ExampleRegister,
        &ExampleInitialize,
        &ExampleStart,
        nullptr,
        &ExamplePause,
        &ExampleResume,
        &ExampleStop,
        &ExampleRelease,
        &ExampleUnregister,
    };

    s_interface->RegisterLifecycleProvider("nr_example_id", HANDTRACKING_VERSION_STRING, &provider, sizeof(provider));
}

void NRPluginUnload_Example()
{
}
HANDTRACKING_EXTERN_C_END

/*
 * All log function must be execute after this function has been called.
 * Because android log require android environment.
 */
void InitAndroidEnvironment() {
#ifdef EXAMPLE_SYSTEM_ANDROID
	_JavaVM* java_vm = nullptr;
	void* obj_activity = nullptr;
	void* extra_class_loader = nullptr;
    s_generic_interface->GetActivityInfo(
                                    reinterpret_cast<void**>(&java_vm),
                                    reinterpret_cast<void**>(&obj_activity),
                                    reinterpret_cast<void**>(&extra_class_loader));

    if(framework::util::android::GetJavaVM() == nullptr){
        framework::util::android::StoreJavaVM(java_vm);
    }

    if(framework::util::android::GetActivity() == nullptr){
        framework::util::android::StoreActivity(obj_activity);
    }

    if(framework::util::android::GetExtraClassLoader() == nullptr) {
        framework::util::android::StoreExtraClassLoader(extra_class_loader);
    }
#endif
}

NRPluginResult ExampleRegister( NRPluginHandle handle ) {
	InitAndroidEnvironment();
	// Pay attention: Do not log anything in this function. 
	// If Use log, must use framework::util::Logger::shutdown in ExampleUnregister function. 
	// Because log has alloc thread resource, and should be recovered at right place.
    s_handle = handle;

    NRExampleProvider example_provider =
    {
        &GetVariable,
        &UpdateVariable
    };

    NRPluginResult retcode = s_interface->RegisterProvider(s_handle, &example_provider, sizeof(example_provider));
    return retcode;
}
NRPluginResult ExampleUnregister( NRPluginHandle handle ) {
    UNUSED(handle);
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult ExampleInitialize( NRPluginHandle handle )
{
    HANDTRACKING_LOG_INFO("Handtracking Initializing.");
    UNUSED(handle);

    HANDTRACKING_LOG_INFO("Handtracking Initialized.");
	return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult ExampleStart( NRPluginHandle handle )
{
    HANDTRACKING_LOG_INFO("Handtracking Starting.");
    UNUSED(handle);
    HANDTRACKING_LOG_INFO("Handtracking Started.");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult ExamplePause( NRPluginHandle handle )
{
    HANDTRACKING_LOG_INFO("Handtracking Pausing.");
    UNUSED(handle);
    HANDTRACKING_LOG_INFO("Handtracking Paused.");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult ExampleResume( NRPluginHandle handle )
{
    HANDTRACKING_LOG_INFO("Handtracking Resuming.");
    UNUSED(handle);
    HANDTRACKING_LOG_INFO("Handtracking Resumed.");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult ExampleStop( NRPluginHandle handle )
{
    HANDTRACKING_LOG_INFO("Handtracking Stopping.");
    UNUSED(handle);
    HANDTRACKING_LOG_INFO("Handtracking Stopped.");
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult ExampleRelease( NRPluginHandle handle )
{
    HANDTRACKING_LOG_INFO("Handtracking Releasing.");
    UNUSED(handle);
    HANDTRACKING_LOG_INFO("Handtracking Released.")
	ShutdownLog();
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult GetVariable( uint32_t* out_variable ) {
    *out_variable = s_example_variable;
    return NR_PLUGIN_RESULT_SUCCESS;
}

NRPluginResult UpdateVariable( NRPluginHandle handle, uint32_t in_varible ) {
    s_example_variable = in_varible;
    if (s_interface && s_interface->SetVariable) {
        s_interface->SetVariable(handle, s_example_variable);
    } else {
        HANDTRACKING_LOG_ERROR("Invalid Interface: The interface does not exist or it does not have a method to set the variable.");
        return NR_PLUGIN_RESULT_UNSUPPORTED;
    }
    return NR_PLUGIN_RESULT_SUCCESS;
}
