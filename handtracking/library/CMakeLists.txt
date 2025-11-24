# ================================================================
# shared_library 构建层
# ================================================================
# 初始化 shared_library 目标相关变量
# 会设置 ：
#   - TARGET_NAME        : 当前目标名称 (shared_library)
#   - TARGET_HEADER_FILES: 当前模块头文件列表
#   - TARGET_SOURCE_FILES: 当前模块源文件列表
#   - TARGET_INCLUDE_PATH: 当前模块 include 路径
PROJECT_INIT_TARGET_VARIABLE(shared_library)

# 创建 OBJECT 库
# OBJECT 库只编译源文件，但不生成可链接的静态/动态库
add_library( ${TARGET_NAME} OBJECT )

# 添加源文件和头文件到 OBJECT 库
# 使用 BUILD_INTERFACE 以确保在构建过程中可访问
target_sources( ${TARGET_NAME}
	PRIVATE
	"$<BUILD_INTERFACE:${TARGET_HEADER_FILES}>"
	"$<BUILD_INTERFACE:${TARGET_SOURCE_FILES}>"
	)

# 配置 include 路径
# PUBLIC 表示依赖这个库的目标也会继承这些 include
target_include_directories( ${TARGET_NAME}
	PUBLIC
	"$<BUILD_INTERFACE:${TARGET_INCLUDE_PATH}>"
	"$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"
	"$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"
	)

# 依赖其他库
# PUBLIC 表示依赖该库的目标也会继承 interface 和 framework::framework
target_link_libraries(${TARGET_NAME}
	PUBLIC
	interface
	framework::framework
	)


# ================================================================
# 平台特定 Artosyn 依赖配置
# ================================================================
if(Xrlinux)
    # 明确指定 Artosyn 库的路径
    set(ARTOSYN_THIRD_PARTY_LIB_DIR "${CMAKE_SOURCE_DIR}/thirdparty/artosyn/lib")
    set(ARTOSYN_THIRD_PARTY_INC_DIR "${CMAKE_SOURCE_DIR}/thirdparty/artosyn/inc")

    # 1. 确保头文件被包含（如果在 library 中使用了 Artosyn 头文件）
    target_include_directories(${TARGET_NAME} PUBLIC ${ARTOSYN_THIRD_PARTY_INC_DIR})

    # 2. 定义 Artosyn 库列表
    set(ARTOSYN_LIBS
        cjson hal_sys osal utils hal_npu hal_dsp mpi_npu mpi_dsp binder_ipc
        fuse3 rpc_fs rpc_proxy tools cnn_sr hal_proc hal_efuse hal_sysctl mpi_sysctl
    )

    # 3. 收集 Artosyn 库的完整路径，用于最终链接
    set(ARTOSYN_FULL_PATHS)
    foreach(lib ${ARTOSYN_LIBS})
        set(LIB_FILE "${ARTOSYN_THIRD_PARTY_LIB_DIR}/lib${lib}.so")

        # 检查库文件是否存在，如果不存在则阻止配置
        if(NOT EXISTS ${LIB_FILE})
            message(SEND_ERROR "fatal mistake: Artosyn lib file does not exist - ${LIB_FILE}")
        endif()

        list(APPEND ARTOSYN_FULL_PATHS "${LIB_FILE}")
        
        # 将 Artosyn 依赖链接到 OBJECT 目标，以确保依赖信息可以被继承
        target_link_libraries(${TARGET_NAME} PUBLIC "${LIB_FILE}")
    endforeach()
    
    # 4. 导出变量，供父级 handtracking/CMakeLists.txt 使用
    # 使用 CACHE INTERNAL FORCED 确保变量能跨越目录边界传递
    set(MONODEPTH_ARTOSYN_DEPENDENCIES ${ARTOSYN_FULL_PATHS}
        CACHE INTERNAL "Artosyn libraries needed for final link of nr_hand_tracking."
        FORCE
    )

    # 备注：由于 TARGET_NAME 是 OBJECT 库，target_link_libraries 仅导出链接信息。
    # 实际的 RPATH/DTAGS 设置应该放在最终链接目标的父级或定义处。
    # 为了简化，我们只在父级 CMakeLists 中进行最终链接。

endif()

# 为编译添加宏定义
# EXPORT_BASENAME 由上层 handtracking/CMakeLists.txt 定义，这里用于标记共享库
target_compile_definitions(${TARGET_NAME} PUBLIC ${EXPORT_BASENAME}_SHARED_LIBS)

# 注册安装信息，便于导出 cmake 配置
PROJECT_INSTALL(${TARGET_NAME} ${TARGETS_EXPORT_NAME})


# ================================================================
# static_library 构建层
# ================================================================
# 初始化 static_library 目标相关变量
PROJECT_INIT_TARGET_VARIABLE(static_library)

# 创建 OBJECT 库
add_library( ${TARGET_NAME} OBJECT )

# 添加源文件和头文件
target_sources( ${TARGET_NAME}
	PRIVATE
	"$<BUILD_INTERFACE:${TARGET_HEADER_FILES}>"
	"$<BUILD_INTERFACE:${TARGET_SOURCE_FILES}>"
	)

# 配置 include 路径
target_include_directories( ${TARGET_NAME}
	PUBLIC
	"$<BUILD_INTERFACE:${TARGET_INCLUDE_PATH}>"
	"$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"
	"$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"
	)

# 链接依赖库
target_link_libraries(${TARGET_NAME}
	PUBLIC
	interface
	framework::framework
	)

# 注册安装信息
PROJECT_INSTALL(${TARGET_NAME} ${TARGETS_EXPORT_NAME})


# ================================================================
# 安装头文件层
# ================================================================
# 将 library 模块的头文件安装到系统 include 目录下
# 例如：
#   <install_prefix>/include/handtracking/library/
install(FILES ${TARGET_HEADER_FILES}
	DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}/library")


# ================================================================
# 代码格式化层
# ================================================================
# 添加代码格式化目标（需确保已定义 add_clang_format_target 宏）
add_clang_format_target(${TARGET_NAME})
