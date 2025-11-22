# ================================================================
# 项目基础配置层
# ================================================================
# 这里定义了一系列导出配置文件的命名基准。
# 这些变量会被上层 Project.cmake 使用，用于生成导出/安装配置：
#   - HANDTRACKINGConfig.cmake
#   - HANDTRACKINGVersion.cmake
#   - HANDTRACKINGTargets.cmake
# 这些文件将允许其他项目通过 find_package(HANDTRACKING) 来引用本模块。
set(EXPORT_BASENAME HANDTRACKING)
set(PLATFORM_CONFIG_BASENAME HANDTRACKING)
set(SYSTEM_CONFIG_BASENAME HANDTRACKING)
set(VERSION_BASENAME HANDTRACKING)


# ================================================================
# 编译特性配置层
# ================================================================
# 添加全局编译宏定义
# 所有目标都会自动带上 -DNRPLUGIN
# 通常用于启用插件相关的条件编译逻辑
add_compile_definitions(NRPLUGIN)


# ================================================================
# 目标注册层
# ================================================================
# 设置当前模块的静态库和动态库的基础目标名
set( TARGET_BASE_NAME nr_hand_tracking )

# 生成静态库和动态库
ADD_PLUGIN_LIBRARIES(${TARGET_BASE_NAME} shared_library static_library common func model calculator task source)

# ================================================================
# 平台环境配置层
# ================================================================
# 引入外部环境配置模块
# ../external/project/cmake/env 目录中包含跨平台编译环境定义：
#   - 工具链配置（Android / XR Linux 等）
#   - 平台宏定义（NR_ANDROID、NR_XRLINUX）
#   - 架构信息与 SDK 路径
# 第二个参数 "env" 指定生成文件在构建目录下的输出子路径
add_subdirectory(../external/project/cmake/env env)


# ================================================================
# 子模块构建层
# ================================================================
# 按功能划分的核心子模块入口：
#   interface/ : 对外接口、头文件与示例接口
#   library/   : 逻辑与框架核心实现
#   source/    : 插件或业务层实现
add_subdirectory(interface)
add_subdirectory(library)
add_subdirectory(source)


# ================================================================
# 结束指令执行层
# ================================================================
if(DEFINED DEFAULT_PIPELINE_TAR_PATH AND DEFINED DEFAULT_PIPELINE_TAR_KEY_PATH)
    # 确保共享库生成之后，执行清理
    if(TARGET ${TARGET_BASE_NAME})
        add_custom_command(
            TARGET ${TARGET_BASE_NAME} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E remove
                "${DEFAULT_PIPELINE_TAR_PATH}"
                "${DEFAULT_PIPELINE_TAR_KEY_PATH}"
            COMMENT "Removing temporary pipeline tar and key files after build"
        )
    endif()
endif()