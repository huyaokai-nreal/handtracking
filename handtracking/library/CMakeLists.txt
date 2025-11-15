# ================================================================
# 共享库构建层
# ================================================================
# 初始化共享库目标变量
PROJECT_INIT_TARGET_VARIABLE(shared_library)

# 创建共享库目标（OBJECT 库类型）
add_library( ${TARGET_NAME} OBJECT )

# 添加共享库的源文件
target_sources( ${TARGET_NAME}
	PRIVATE
	"$<BUILD_INTERFACE:${TARGET_HEADER_FILES}>"        # 头文件
	"$<BUILD_INTERFACE:${TARGET_SOURCE_FILES}>"        # 源文件
	)

# 配置共享库的头文件包含目录
target_include_directories( ${TARGET_NAME}
	PUBLIC
	"$<BUILD_INTERFACE:${TARGET_INCLUDE_PATH}>"        # 目标包含路径
	"$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"         # 项目二进制目录
	"$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"         # 项目源码目录
	)

# 配置共享库的链接库依赖
target_link_libraries(${TARGET_NAME}
	PUBLIC
	interface                                          # 接口库
	framework::framework                               # 框架库
	)

# 添加共享库编译定义
target_compile_definitions(${TARGET_NAME} PUBLIC ${EXPORT_BASENAME}_SHARED_LIBS)

# 安装共享库目标
PROJECT_INSTALL(${TARGET_NAME} ${TARGETS_EXPORT_NAME})


# ================================================================
# 静态库构建层
# ================================================================
# 初始化静态库目标变量
PROJECT_INIT_TARGET_VARIABLE(static_library)

# 创建静态库目标（OBJECT 库类型）
add_library( ${TARGET_NAME} OBJECT )

# 添加静态库的源文件
target_sources( ${TARGET_NAME}
	PRIVATE
	"$<BUILD_INTERFACE:${TARGET_HEADER_FILES}>"        # 头文件
	"$<BUILD_INTERFACE:${TARGET_SOURCE_FILES}>"        # 源文件
	)

# 配置静态库的头文件包含目录
target_include_directories( ${TARGET_NAME}
	PUBLIC
	"$<BUILD_INTERFACE:${TARGET_INCLUDE_PATH}>"        # 目标包含路径
	"$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"         # 项目二进制目录
	"$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"         # 项目源码目录
	)

# 配置静态库的链接库依赖
target_link_libraries(${TARGET_NAME}
	PUBLIC
	interface                                          # 接口库
	framework::framework                               # 框架库
	)

# 安装静态库目标
PROJECT_INSTALL(${TARGET_NAME} ${TARGETS_EXPORT_NAME})


# ================================================================
# 安装配置层
# ================================================================
# 安装库头文件
install(FILES ${TARGET_HEADER_FILES}
	DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}/library")  # 安装到库头文件目录

