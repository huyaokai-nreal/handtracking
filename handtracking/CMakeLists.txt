# ================================================================
# 插件基础配置层
# ================================================================
# 设置导出相关的基础名称
set(EXPORT_BASENAME HANDTRACKING)                      # 导出基础名称
set(PLATFORM_CONFIG_BASENAME HANDTRACKING)             # 平台配置基础名称
set(SYSTEM_CONFIG_BASENAME HANDTRACKING)               # 系统配置基础名称
set(VERSION_BASENAME HANDTRACKING)                     # 版本基础名称


# ================================================================
# 编译选项配置层
# ================================================================
# 添加编译定义
add_compile_definitions(NRPLUGIN)                      # 定义 NRPLUGIN 宏

# 配置 C++ 编译器标志
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fno-rtti")    # 禁用运行时类型信息（RTTI）


# ================================================================
# 插件库构建层
# ================================================================
# 设置目标基础名称
set( TARGET_BASE_NAME handtracking )

# 添加插件库（共享库、静态库和源码库）
ADD_PLUGIN_LIBRARIES(${TARGET_BASE_NAME} shared_library static_library source)


# ================================================================
# 子目录构建层
# ================================================================
# 添加环境配置子目录
add_subdirectory(../external/project/cmake/env env)    # 添加环境配置模块

# 添加项目子目录
add_subdirectory(interface)                            # 添加接口子目录
add_subdirectory(library)                              # 添加库子目录
add_subdirectory(source)                               # 添加源码子目录
