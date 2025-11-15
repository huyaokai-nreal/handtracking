# ================================================================
# 源码库构建层
# ================================================================
# 初始化源码库目标变量
PROJECT_INIT_TARGET_VARIABLE(source)

# 创建源码库目标（OBJECT 库类型）
add_library( ${TARGET_NAME} OBJECT )

# 添加源码库的源文件
target_sources( ${TARGET_NAME}
	PRIVATE
	"$<BUILD_INTERFACE:${TARGET_HEADER_FILES}>"        # 头文件
	"$<BUILD_INTERFACE:${TARGET_SOURCE_FILES}>"        # 源文件
	)

# 配置源码库的头文件包含目录
target_include_directories( ${TARGET_NAME}
	PUBLIC
	"$<BUILD_INTERFACE:${TARGET_INCLUDE_PATH}>"        # 目标包含路径
	"$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"         # 项目二进制目录
	"$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"         # 项目源码目录
	)

# 配置源码库的链接库依赖
target_link_libraries(${TARGET_NAME}
	PUBLIC
	interface                                          # 接口库
	framework::framework                               # 框架库
	)


# ================================================================
# 安装配置层
# ================================================================
# 安装源码库头文件
install(FILES ${TARGET_HEADER_FILES}
	DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}/${TARGET_NAME}")  # 安装到源码库头文件目录

# 安装源码库目标
PROJECT_INSTALL(${TARGET_NAME} ${TARGETS_EXPORT_NAME})
