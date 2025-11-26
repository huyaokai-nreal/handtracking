# ==================== 强制全链接接口库定义 ==================== 
# 定义全链接模式接口库（解决符号未包含问题）
add_library(xgraph_stream_handler_whole_archive INTERFACE)

# 使用链接器参数强制包含整个库
target_link_libraries(
    xgraph_stream_handler_whole_archive
    INTERFACE 
    -Wl,--whole-archive     # 强制包含所有符号
    xgraph::stream_handler 
    -Wl,--no-whole-archive  # 恢复默认链接行为
)
# ================================================================


# ================================================================
# 目标初始化层
# ================================================================
# 初始化 task 模块相关目标变量
# 会设置：
#   - TARGET_NAME        : 当前目标名称 (task)
#   - TARGET_HEADER_FILES: 当前模块头文件列表
#   - TARGET_SOURCE_FILES: 当前模块源文件列表
#   - TARGET_INCLUDE_PATH: 当前模块 include 路径
PROJECT_INIT_TARGET_VARIABLE(task)


# ================================================================
# OBJECT 库构建层
# ================================================================
# 创建 OBJECT 类型库
# OBJECT 库只会编译源文件生成目标对象 (.o)
# 不会生成可链接的静态库或共享库
add_library(${TARGET_NAME} OBJECT)

# 添加源文件和头文件（自动收集当前目录下所有头文件和源文件）
target_sources(${TARGET_NAME}
    PRIVATE
    "$<BUILD_INTERFACE:${TARGET_HEADER_FILES}>"
    "$<BUILD_INTERFACE:${TARGET_SOURCE_FILES}>"
)

# 配置 include 路径
# PUBLIC 表示依赖这个库的下游目标也会继承这些 include 路径
target_include_directories(${TARGET_NAME}
    PUBLIC
    "$<BUILD_INTERFACE:${TARGET_INCLUDE_PATH}>"
    "$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"
    "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"
)

# 链接依赖库
# PUBLIC 表示依赖此库的目标也会自动链接这些依赖
target_link_libraries(${TARGET_NAME}
    PUBLIC
    interface
    Eigen3::Eigen
    opencv::opencv
    camera_model::camera_model
    framework::framework
    absl::time
    aibase::aibase
    calculator
    mano
    xgraph_stream_handler_whole_archive
)

# 附加的编译选项
target_compile_options(${TARGET_NAME}
    PRIVATE
    -Wno-error
)


# ================================================================
# 安装层
# ================================================================
# 安装头文件：<install_prefix>/include/handtracking/task/
install(FILES ${TARGET_HEADER_FILES}
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}/${TARGET_NAME}"
)

# 注册 CMake 导出信息
# 便于其他项目通过 find_package(task) 使用
PROJECT_INSTALL(${TARGET_NAME} ${TARGETS_EXPORT_NAME})


# ================================================================
# 代码格式化层
# ================================================================
# 添加代码格式化目标
add_clang_format_target(${TARGET_NAME})