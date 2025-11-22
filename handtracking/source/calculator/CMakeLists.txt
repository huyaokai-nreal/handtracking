# ================================================================
# 目标初始化层
# ================================================================
# 初始化 calculator 模块相关目标变量
# 会设置：
#   - TARGET_NAME         : 当前目标名称 (calculator)
#   - TARGET_HEADER_FILES : 当前模块头文件列表
#   - TARGET_SOURCE_FILES : 当前模块源文件列表 (会自动包含 .proto，但需额外处理生成文件)
#   - TARGET_INCLUDE_PATH : 当前模块 include 路径
PROJECT_INIT_TARGET_VARIABLE(calculator)


# ================================================================
# Protobuf 编译层
# ================================================================
# 查找 Protobuf 库（通常在根目录已经 find 过了，这里确保变量可用）
find_package(Protobuf REQUIRED)

# 获取当前目录下的 .proto 文件
file(GLOB PROTO_FILES "${CMAKE_CURRENT_SOURCE_DIR}/*.proto")

# 使用 CMake 标准命令生成 C++ 代码 (.pb.cc 和 .pb.h)
# 生成的文件默认位于 ${CMAKE_CURRENT_BINARY_DIR}，保持源码目录整洁
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${PROTO_FILES})


# ================================================================
# OBJECT 库构建层
# ================================================================
# 创建 OBJECT 类型库
add_library(${TARGET_NAME} OBJECT)

# 添加源文件和头文件
# 注意：需要显式添加 Protobuf 生成的源文件和头文件
target_sources(${TARGET_NAME}
    PRIVATE
    ${PROTO_SRCS}
    ${PROTO_HDRS}
    "$<BUILD_INTERFACE:${TARGET_HEADER_FILES}>"
    "$<BUILD_INTERFACE:${TARGET_SOURCE_FILES}>"
)

# 配置 include 路径
target_include_directories(${TARGET_NAME}
    PUBLIC
    "$<BUILD_INTERFACE:${TARGET_INCLUDE_PATH}>"
    "$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"       # 确保能找到 config.h 等
    "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"       # 确保能找到 handtracking/source/ 下的头文件
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>" # 关键：确保能找到生成的 .pb.h 文件
)

# 链接依赖库
# 这里根据 calculator 的常见需求添加了 protobuf 和 xgraph
target_link_libraries(${TARGET_NAME}
    PUBLIC
    interface
    framework::framework
    protobuf::libprotobuf   # 链接 Protobuf 运行时库
    xgraph::xgraph          # 链接 XGraph 图计算框架
    aibase::aibase
    common
)

# 附加的编译选项
target_compile_options(${TARGET_NAME}
    PRIVATE
    -Wno-error
    -Wno-unused-parameter   # Protobuf 生成的代码通过会有这类警告，建议忽略
)


# ================================================================
# 安装层
# ================================================================
# 安装普通头文件
install(FILES ${TARGET_HEADER_FILES}
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}/${TARGET_NAME}"
)

# 安装生成的 Protobuf 头文件 (.pb.h)
# 因为它们在 build 目录，所以需要单独指定
install(FILES ${PROTO_HDRS}
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}/${TARGET_NAME}"
)

# 注册 CMake 导出信息
PROJECT_INSTALL(${TARGET_NAME} ${TARGETS_EXPORT_NAME})


# ================================================================
# 代码格式化层
# ================================================================
# 添加代码格式化目标
add_clang_format_target(${TARGET_NAME})