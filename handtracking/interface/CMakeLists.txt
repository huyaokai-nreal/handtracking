# ================================================================
# 接口库构建层
# ================================================================
# 初始化接口库目标变量
PROJECT_INIT_TARGET_VARIABLE(interface)

# 创建接口库目标（INTERFACE 库类型，仅包含头文件）
add_library( ${TARGET_NAME} INTERFACE )

# 配置接口库的头文件包含目录
target_include_directories( ${TARGET_NAME}
	INTERFACE
	"$<BUILD_INTERFACE:${TARGET_INCLUDE_PATH}>"        # 目标包含路径
	"$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"         # 项目二进制目录
	"$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"         # 项目源码目录
	"$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>"   # 当前源码目录
	"$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/public>"   # public 子目录
	"$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/common>"   # common 子目录
	)


# ================================================================
# 安装配置层
# ================================================================
# 安装接口库头文件
install(FILES ${TARGET_HEADER_FILES}
	DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}/${TARGET_NAME}")  # 安装到接口库头文件目录

# 安装接口库目标
PROJECT_INSTALL(${TARGET_NAME} ${TARGETS_EXPORT_NAME})
