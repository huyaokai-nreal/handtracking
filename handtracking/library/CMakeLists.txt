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
