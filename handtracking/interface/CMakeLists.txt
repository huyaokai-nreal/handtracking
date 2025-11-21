# ================================================================
# 目标初始化层
# ================================================================
# 初始化 interface 模块相关目标变量
# 会设置：
#   - TARGET_NAME        : 当前目标名称 (interface)
#   - TARGET_HEADER_FILES: 当前模块头文件列表
#   - TARGET_SOURCE_FILES: 当前模块源文件列表
#   - TARGET_INCLUDE_PATH: 当前模块 include 路径
PROJECT_INIT_TARGET_VARIABLE(interface)


# ================================================================
# INTERFACE 库注册层
# ================================================================
# 创建一个 INTERFACE 类型的 CMake 库
# INTERFACE 库不会生成实际二进制文件，只会导出 include 路径和编译选项
add_library( ${TARGET_NAME} INTERFACE )

# 配置 INTERFACE 库的 include 目录
# INTERFACE 关键字表示这些 include 会传递给依赖它的目标
target_include_directories( ${TARGET_NAME}
	INTERFACE
	"$<BUILD_INTERFACE:${TARGET_INCLUDE_PATH}>"
	"$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"
	"$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"
	"$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>"
	)


# ================================================================
# 安装层
# ================================================================
# 安装模块头文件到系统 include 目录下
# 例如安装到：
#   <install_prefix>/include/handtracking/interface/
install(FILES ${TARGET_HEADER_FILES}
	DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}/${TARGET_NAME}")

# 调用 Project.cmake 中的安装宏
# 该宏会注册 target 到导出文件（*.cmake）中，以便其他模块或项目 find_package(interface)
PROJECT_INSTALL(${TARGET_NAME} ${TARGETS_EXPORT_NAME})
