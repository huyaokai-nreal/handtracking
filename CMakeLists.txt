# ================================================================
# 项目元信息配置层
# ================================================================
cmake_minimum_required( VERSION 3.25.3 )
project(handtracking                                  # 项目名
        VERSION 3.0.0                                 # 版本号
        LANGUAGES CXX C                               # 语言（C++ 和 C）
        )


# ================================================================
# 全局构建系统配置层
# ================================================================
set(CMAKE_CXX_STANDARD 17)                              # 强制C++17
set(CMAKE_CXX_STANDARD_REQUIRED ON)                     # 编译器不支持C++17，cmake会终止并报错

## 基础构建选项
set(CMAKE_EXPORT_COMPILE_COMMANDS True)                 # 生成compile_command.json，供代码分析工具使用

## 全局路径配置
set(EXTERNAL_PROJECT_DIR ${PROJECT_SOURCE_DIR}/external/project)

# cmake模块搜索路径，find_package()和include()会优先从这个路径开始查找
list( APPEND CMAKE_MODULE_PATH "${EXTERNAL_PROJECT_DIR}/cmake" )   # 这个是继承的项目的cmake路径
list( APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")      # 这个是自己建立的cmake路径，我们的clang这些就放在这里面


# ================================================================
# 源代码管理层
# ================================================================
# 设置项目源码相对路径
set(PROJECT_SRC_DIR "handtracking")


# ================================================================
# 平台适配层
# ================================================================
## Android平台特定配置
if(CMAKE_SYSTEM_NAME MATCHES "^Android")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-c++11-narrowing")  # 抑制c++11 narrowing警告
    if(${ANDROID_ABI} MATCHES "arm64-v8a")
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=armv8.2-a+dotprod")  # arm64架构下启用ARMv8.2的dotprod指令集
    endif()
endif()

## macOS平台特定配置
if(CMAKE_SYSTEM_NAME MATCHES "Darwin|macOS")
    if(${CMAKE_SYSTEM_PROCESSOR} STREQUAL "arm64")
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=armv8.2-a+dotprod")  # macOS平台下，Apple Silicon芯片启用相同指令集
    endif()
endif()

## xrlinux平台特定配置
if(Xrlinux)
    add_definitions(-DAISDK_PLATFORM_XRLINUX=1)
endif()


# ================================================================
# 构建模式配置层
# ================================================================
## 默认构建类型设置
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Release")
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release")
endif()


# ================================================================
# 项目功能选项层
# ================================================================
## 手势SDK构建模式选项
# 构建标准业务的SDK
option(BUILD_HANDTRACKING_STD_SDK "build lib for hand_tracking std sdk" ON)
# 开启"Gina眼镜+手机的分段联合模式"，默认模式是全部业务都在手机上，注意这个和BUILD_HANDTRACKING_STD_SDK都要开启才有效
option(ENABLE_SEGMENT_JOINT_INFERENCE_MODE "enable prior inference 'detect and key2d model' in glass" OFF)
# 构建fptool工具业务的SDK，暂时未实现
option(BUILD_HANDTRACKING_FPTOOL_SDK "build lib for detect fp_tool sdk" OFF)
# 开启以OpenXR定义手势关键点的实现
option(ENABLE_OPENXR_HANDJOINT_FORMAT "enable hand key_points in OpenXR format" ON)

## 算法调试设置
option(ENABLE_XGRAPH_PROFILER "enable mediapipe graph framework profiler."  OFF)
# 开启单帧在图的推理下耗时统计
option(ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME "enable algorithm mediapipe graph stream eval time."  OFF)
# 开启单帧在单模型的推理下耗时统计
option(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME "enable algorithm mediapipe calculator process eval time."  OFF)
# 开启数据录制功能
option(ENABLE_ALGORITHM_DATA_RECORD "enable algorithm data record/debug"  OFF)
# 导出中间数据
option(ENABLE_EXPORT_DATA_RECORD "enable export algorithm data record as json file"  OFF)
# 开启M2P延时测试
option(ENBALE_M2P_DELAYED_TIME_PROFILER "enable gesture M2P delayed time profiler" OFF)
# 切换到离线测试模式下
option(ENABLE_OFFLINE_TEST "enable offline test" OFF)

## 辅助功能选项
option(BUILD_TESTS "Build unit tests." ON)     # 构建tests目录（单元测试）
option(BUILD_APPS "Build offline demos." ON)   # 构建app目录（离线demo）
option(BUILD_TOOL "Build tools."  OFF)         # 构建tool目录（默认不开启，无用代码）

## 推理引擎配置选项
option(ENABLE_XENGINE_MNN_NN "enable mnn nn."  ON)  # 启动mnn推理引擎

## 平台专用推理引擎配置选项
if(NOT Xrlinux AND (CMAKE_SYSTEM_NAME STREQUAL "Android" OR CMAKE_SYSTEM_NAME STREQUAL "Linux"))
    # android和linux平台选项；启动snpe推理引擎
    option(ENABLE_XENGINE_SNPE_NN "enable snpe nn."  ON)
    set(SNPE_VERSION "snpe-2.36.0" CACHE STRING "set snpe version.")
    message(STATUS "SNPE_VERSION=" ${SNPE_VERSION})
    # 启动snpe的Debug
    option(ENABLE_XENGINE_TRACE_SNPE_LOG "enable trace snpe log."  OFF)
    option(ENABLE_XENGINE_TRACE_SNPE_PROFILER_DIAGLOG "enable trace snpe profiler diaglog."  OFF)
    # 启动晓龙adsp/cdsp加速库
    option(ENABLE_HEXAGON_DSP_OP "enable hexagon dsp op."  OFF)
elseif(Xrlinux)
    # xrlinux平台选项；启动artosyn npu推理引擎
    option(ENABLE_XENGINE_ARTOSYN_NN "enable artosyn nn."  ON)
    set(ARTOSYN_VERSION "ar9481_0.17.02-00" CACHE STRING "set artosyn sdk version.")
    message(STATUS "ARTOSYN_VERSION=" ${ARTOSYN_VERSION})
elseif(CMAKE_SYSTEM_NAME STREQUAL "Windows")
    # window平台选项；启动tensorrt推理引擎
    option(ENABLE_XENGINE_TENSORRT_NN "enable tensorrt nn."  ON)
endif()

## 算法调试选项
if(ENABLE_ALGORITHM_DATA_RECORD)
    # 启动数据录制的方式
    # add_definitions(-DDATA_RECORD_METHOD="Gesture")
    # add_definitions(-DDATA_RECORD_METHOD="UnityButton")
    add_definitions(-DDATA_RECORD_METHOD="DebugConfig")
endif()

if(ENABLE_EXPORT_DATA_RECORD)
    add_definitions(-DENABLE_EXPORT_DATA_RECORD)
endif()

if(ENBALE_M2P_DELAYED_TIME_PROFILER)
    add_definitions(-DENBALE_M2P_DELAYED_TIME_PROFILER)
endif()

if(ENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
    add_definitions(-DENABLE_ALGORITHM_CALCULATOR_PROCESS_EVAL_TIME)
endif()

if(ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME)
    add_definitions(-DENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME)
endif()

if(ENABLE_XGRAPH_PROFILER)
    add_definitions(-DENABLE_XGRAPH_PROFILER)
endif()

if(ENABLE_XENGINE_SNPE_NN)
    add_definitions(-DHAVE_HAL_SNPE)

    if(SNPE_VERSION STREQUAL "snpe-1.55.0")
        add_definitions(-DSNPE_VERSION=1550)
    endif()
    if(SNPE_VERSION STREQUAL "snpe-1.61.0")
        add_definitions(-DSNPE_VERSION=1610)
    endif()
    if(SNPE_VERSION STREQUAL "snpe-1.66.0")
        add_definitions(-DSNPE_VERSION=1660)
    endif()
    if(SNPE_VERSION STREQUAL "snpe-2.17.0")
        add_definitions(-DSNPE_VERSION=2170)
    endif()
    if(SNPE_VERSION STREQUAL "snpe-2.36.0")
        add_definitions(-DSNPE_VERSION=2360)
    endif()
endif()

if(ENABLE_XENGINE_SHARED_LIB)
    add_definitions(-DXENGINE_SHARED_LIB)
    add_definitions(-DXENGINE_LIB_NAME="nr_hand_algo")
else()
    add_definitions(-DXENGINE_STATIC_LIB)
endif()

if(ENABLE_ALGORITHM_DATA_RECORD)
    add_definitions(-DENABLE_ALGORITHM_DATA_RECORD)
endif()

if(Xrlinux AND ENABLE_SEGMENT_JOINT_INFERENCE_MODE)
    add_definitions(-DENABLE_SEGMENT_JOINT_INFERENCE_MODE)
    add_definitions(-DPRIOR_GLASS_INFERENCE)
elseif(ENABLE_SEGMENT_JOINT_INFERENCE_MODE)
    add_definitions(-DENABLE_SEGMENT_JOINT_INFERENCE_MODE)
    add_definitions(-DNEXT_HOST_INFERENCE)
endif()

if(ENABLE_OPENXR_HANDJOINT_FORMAT) 
    add_definitions(-DENABLE_OPENXR_HANDJOINT_FORMAT)
endif()


# ================================================================
# 依赖管理层
# ================================================================
## 1. 基础运行时依赖（这些依赖是跨平台通用的，提供基础功能支持）
find_package(fmt REQUIRED)                     # 格式化库（日志、序列化）
find_package(jsoncpp REQUIRED)                 # JSON 解析库
find_package(spdlog REQUIRED)                  # 高性能日志库
add_compile_definitions(SPDLOG_FMT_EXTERNAL)   # 启用外部 fmt 集成
find_package(Eigen3 REQUIRED)                  # 线性代数库（矩阵运算）
find_package(openssl REQUIRED)                 # 加密通信库 
find_package(OpenCV REQUIRED)                  # 计算机视觉库（图像处理）
#find_package(TBB REQUIRED)                    # 需要先切换conanfile.py中opencv版本到4.5.5-tbb才能使用
find_package(protobuf REQUIRED)                # Protocol Buffers（序列化）
find_package(glog REQUIRED)                    # Google 日志库
find_package(Ceres REQUIRED)                   # 非线性优化库（SLAM 等场景）
find_package(gflags REQUIRED)                  # 命令行参数解析库
find_package(libyuv REQUIRED)                  # google开发的高性能图像处理库，主要用于YUV图像的处理和转换

## 2. 第三方库依赖（项目功能模块的直接依赖项）
find_package(camera_model REQUIRED)            # 相机模型抽象层
find_package(nreal_mnn REQUIRED)               # Nreal 的 MNN 推理引擎
find_package(xgraph REQUIRED)                  # 项目自定义图计算框架
find_package(absl REQUIRED)                    # Absl 基础库（C++ 工具集）

## 3. 平台相关依赖（条件编译。根据不同平台选择不同的推理引擎或硬件加速库）
if(NOT Xrlinux AND (CMAKE_SYSTEM_NAME STREQUAL "Android" OR CMAKE_SYSTEM_NAME STREQUAL "Linux"))
    # Android/Linux平台使用 SNPE 推理引擎（高通 DSP 加速）
    find_package(snpe REQUIRED)
# elseif(Xrlinux)
#     # Xrlinux平台使用 Artosyn NPU 加速
#     find_package(artosyn REQUIRED)
endif()

## 4. 项目框架核心依赖
find_package(framework CONFIG REQUIRED)
find_package(aibase CONFIG REQUIRED)
message(STATUS "Framework version: ${framework_VERSION}")

## 5. 依赖后处理（编译选项调整）
# 移除-fno-rtti等对我们的影响
set_property(TARGET framework::framework
    PROPERTY INTERFACE_COMPILE_OPTIONS
    $<$<CONFIG:Release>:$<$<COMPILE_LANGUAGE:CXX>:-frtti>>
)


# ================================================================
# 资源生成层
# ================================================================
## 版本文件生成
configure_file(
  ${CMAKE_SOURCE_DIR}/cmake/version.h.in
  ${PROJECT_NAME}/interface/version.h
  @ONLY
)

## 安装生成的版本文件到${CMAKE_INSTALL_INCLUDEDIR}
install(
  FILES
  ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}/interface/version.h
  DESTINATION
  ${CMAKE_INSTALL_INCLUDEDIR}
)

## 查询当前分支 和 commit ID
# 获取 git 分支名
execute_process(
    COMMAND git rev-parse --abbrev-ref HEAD 
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_CURRENT_BRANCH 
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)

# 获取 git 最后一次提交的 hash（完整版本）
execute_process(
    COMMAND git log -1 --format=%H 
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_LAST_COMMIT 
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)

# 如果获取失败，设置默认值
if(NOT GIT_CURRENT_BRANCH)
    set(GIT_CURRENT_BRANCH "unknown")
endif()

if(NOT GIT_LAST_COMMIT)
    set(GIT_LAST_COMMIT "unknown")
endif()

message("Current Branch: ${GIT_CURRENT_BRANCH}")
message("Last Commit: ${GIT_LAST_COMMIT}")

## 模型打包配置
if(Xrlinux)       # xrlinux环境下的配置选择
    set(tar_ppls "xrlinux_ppls")
    set(tar_model "hand_tracking_xrlinux")
else()            # android环境下的配置选择
    set(tar_ppls "android_ppls")
    set(tar_model "hand_tracking_android")
endif()

execute_process(
    COMMAND bash tool/tar_pipeline.sh ${CMAKE_CURRENT_BINARY_DIR} ${tar_ppls} ${tar_model} 
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}           # 可选：指定工作目录
    RESULT_VARIABLE result_code                     # 可选：捕获退出状态码
    OUTPUT_VARIABLE output                          # 可选：捕获标准输出
    ERROR_VARIABLE error                            # 可选：捕获标准错误
)
message(STATUS "tool/tar_pipeline.sh result_code: ${result_code}")
message(STATUS "tool/tar_pipeline.sh output: ${output}")
message(STATUS "tool/tar_pipeline.sh Error: ${error}")

# build xengine model package
set(MODEL_TAR_NAME "pipeline.tar")                                                      # 模型和pipeline包基础名称
set(DEFAULT_PIPELINE_TAR_PATH "${CMAKE_CURRENT_BINARY_DIR}/${MODEL_TAR_NAME}.enc")      # 加密包路径
set(DEFAULT_PIPELINE_TAR_KEY_PATH "${CMAKE_CURRENT_BINARY_DIR}/${MODEL_TAR_NAME}.key")  # 密钥路径
if(NOT EXISTS ${DEFAULT_PIPELINE_TAR_PATH})
    message(FATAL_ERROR "${DEFAULT_PIPELINE_TAR_PATH} does not exist!!!!!!")
endif()

file(STRINGS ${DEFAULT_PIPELINE_TAR_KEY_PATH} file_content)   # 读取密钥文件
list(GET file_content 2 DEFAULT_PIPELINE_TAR_KEY)             # 提取第三行作为密钥
#message(STATUS "MODEL_KEY: ${DEFAULT_PIPELINE_TAR_KEY}")

# 设置脚本路径
set(ENCODE_SCRIPT "${CMAKE_SOURCE_DIR}/tool/encode_key.sh")

# 检查脚本是否存在
if(NOT EXISTS ${ENCODE_SCRIPT})
    message(FATAL_ERROR "Encode script not found: ${ENCODE_SCRIPT}")
endif()

# 使用外部脚本进行XOR处理
execute_process(
    COMMAND ${ENCODE_SCRIPT} "${DEFAULT_PIPELINE_TAR_KEY}"
    OUTPUT_VARIABLE PIPELINE_TAR_KEY_ENCODE
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE ENCODE_RESULT
    ERROR_VARIABLE ENCODE_ERROR
)

# 检查处理结果
if(NOT ENCODE_RESULT EQUAL 0)
    message(WARNING "XOR processing failed: ${ENCODE_ERROR}")
    message(WARNING "Using original key")
    set(PIPELINE_TAR_KEY_ENCODE "${DEFAULT_PIPELINE_TAR_KEY}")
else()
    message(STATUS "Successfully encoded key with XOR")
endif()

message(STATUS "Encoded key (XOR): ${PIPELINE_TAR_KEY_ENCODE}")

# 每次编译使用新的DEFAULT_PIPELINE_TAR_PATH和DEFAULT_PIPELINE_TAR_KEY替换models.h.in中的占位符，从而更新内容
configure_file (
    "${CMAKE_SOURCE_DIR}/handtracking/source/common/models.h.in"  # 输入模板文件
    "${CMAKE_SOURCE_DIR}/handtracking/source/common/models.h"     # 输出目标文件
)


# ================================================================
# 代码质量层
# ================================================================
# 代码格式检查（集成clang-format和clang-tidy进行代码格式化/静态检查）
option(ENABLE_CLANG_TIDY_CHECK "Analyze code with clang-tidy." OFF)
include(clang_format)
if(ENABLE_CLANG_TIDY_CHECK)
    message(STATUS "clang-tidy enabled")
    set(CMAKE_CXX_CLANG_TIDY clang-tidy -format-style=file)
endif()


# ================================================================
# 子项目构建层
# ================================================================
include(Project)
add_subdirectory(thirdparty)


# ================================================================
# 后处理层
# ================================================================
# git钩子配置
execute_process(COMMAND git config core.hooksPath external/project/githook)
