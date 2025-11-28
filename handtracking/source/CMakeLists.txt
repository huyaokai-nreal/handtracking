# ================================================================
# 目标初始化层
# ================================================================
# 初始化 source 模块相关目标变量
# 会设置：
#   - TARGET_NAME        : 当前目标名称 (source)
#   - TARGET_HEADER_FILES: 当前模块头文件列表
#   - TARGET_SOURCE_FILES: 当前模块源文件列表
#   - TARGET_INCLUDE_PATH: 当前模块 include 路径
PROJECT_INIT_TARGET_VARIABLE(source)


# ================================================================
# OBJECT 库注册层
# ================================================================
# 创建 OBJECT 类型库
# OBJECT 库只会编译源文件生成目标对象 (.o)
# 不会生成可链接的静态库或共享库
add_library( ${TARGET_NAME} OBJECT )

# 添加源文件和头文件（自动收集当前目录下所有头文件和源文件）
target_sources( ${TARGET_NAME}
	PRIVATE
	"$<BUILD_INTERFACE:${TARGET_HEADER_FILES}>"
	"$<BUILD_INTERFACE:${TARGET_SOURCE_FILES}>"
	)

# 配置 include 路径
# PUBLIC 表示依赖这个库的下游目标也会继承这些 include 路径
target_include_directories( ${TARGET_NAME}
	PUBLIC
	"$<BUILD_INTERFACE:${TARGET_INCLUDE_PATH}>"       # 初始化的 include 路径
	"$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"        # 构建生成文件路径
	"$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"        # handtracking 主目录
	)

# 链接依赖库
# PUBLIC 表示依赖此库的目标也会自动链接这些依赖
target_link_libraries(${TARGET_NAME}
	PUBLIC
	interface
	framework::framework
	common
	func
	model
	calculator
	task
	)

# 附加的编译选项
# GIT_CURRENT_BRANCH 和 GIT_LAST_COMMIT 由主 CMakeLists.txt 定义
target_compile_options(${TARGET_NAME}
    PRIVATE
    -DHANDTRACKING_SHARED_LIBS
	-DGIT_VERSION="${GIT_CURRENT_BRANCH}:${GIT_LAST_COMMIT}"
    -Wno-error
)

# 条件编译逻辑
if(ENABLE_XENGINE_SNPE_NN)
    target_compile_options(${TARGET_NAME} PRIVATE -DHAVE_HAL_SNPE)

    if(SNPE_VERSION STREQUAL "snpe-1.55.0")
        target_compile_options(${TARGET_NAME} PRIVATE -DSNPE_VERSION=1550)
    endif()
    if(SNPE_VERSION STREQUAL "snpe-1.61.0")
        target_compile_options(${TARGET_NAME} PRIVATE -DSNPE_VERSION=1610)
    endif()
    if(SNPE_VERSION STREQUAL "snpe-1.66.0")
        target_compile_options(${TARGET_NAME} PRIVATE -DSNPE_VERSION=1660)
    endif()
    if(SNPE_VERSION STREQUAL "snpe-2.17.0")
        target_compile_options(${TARGET_NAME} PRIVATE -DSNPE_VERSION=2170)
    endif()
    if(SNPE_VERSION STREQUAL "snpe-2.36.0")
        target_compile_options(${TARGET_NAME} PRIVATE -DSNPE_VERSION=2360)
    endif()
endif()

if(ENABLE_XENGINE_SHARED_LIB)
    target_compile_options(${TARGET_NAME} PRIVATE -DXENGINE_SHARED_LIB -DXENGINE_LIB_NAME="nr_hand_algo")
else()
    target_compile_options(${TARGET_NAME} PRIVATE -DXENGINE_STATIC_LIB)
endif()

if(ENABLE_ALGORITHM_DATA_RECORD)
    target_compile_options(${TARGET_NAME} PRIVATE -DENABLE_ALGORITHM_DATA_RECORD)
endif()

if(Xrlinux AND ENABLE_SEGMENT_JOINT_INFERENCE_MODE)
    target_compile_options(${TARGET_NAME} PRIVATE -DENABLE_SEGMENT_JOINT_INFERENCE_MODE)
    target_compile_options(${TARGET_NAME} PRIVATE -DPRIOR_GLASS_INFERENCE)
elseif(ENABLE_SEGMENT_JOINT_INFERENCE_MODE)
    target_compile_options(${TARGET_NAME} PRIVATE -DENABLE_SEGMENT_JOINT_INFERENCE_MODE)
    target_compile_options(${TARGET_NAME} PRIVATE -DNEXT_HOST_INFERENCE)
endif()

if(ENABLE_OPENXR_HANDJOINT_FORMAT) 
    target_compile_options(${TARGET_NAME} PRIVATE -DENABLE_OPENXR_HANDJOINT_FORMAT)
endif()


# ================================================================
# 安装层
# ================================================================
# 安装模块头文件到系统 include 目录
# 例如安装到：
#   <install_prefix>/include/handtracking/source/
install(FILES ${TARGET_HEADER_FILES}
	DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}/${TARGET_NAME}")

# 注册 CMake 导出信息
# 便于其他项目通过 find_package(source) 使用
PROJECT_INSTALL(${TARGET_NAME} ${TARGETS_EXPORT_NAME})


# ================================================================
# 子模块构建层
# ================================================================
add_subdirectory(common)
add_subdirectory(func)
add_subdirectory(model)
add_subdirectory(calculator)
add_subdirectory(task)


# ================================================================
# 代码格式化层
# ================================================================
# 添加代码格式化目标
add_clang_format_target(${TARGET_NAME})
