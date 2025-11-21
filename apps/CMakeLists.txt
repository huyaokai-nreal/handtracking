# ================================================================
# 目标初构建层
# ================================================================
# 设置可执行文件的名称变量
set(HANDTRACKING_SDK_DEMO_NAME handtracking_demo)

# 创建可执行文件目标
# 指定目标名称和构建所需的源文件
add_executable(${HANDTRACKING_SDK_DEMO_NAME}
    ${CMAKE_CURRENT_SOURCE_DIR}/demo_main.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/demo_deploy_handTracking.cpp
)

# 添加目标包含目录（头文件搜索路径）
target_include_directories(${HANDTRACKING_SDK_DEMO_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/interface/
)

# 添加目标编译选项
target_compile_options(${HANDTRACKING_SDK_DEMO_NAME} PRIVATE
    -DNRPLUGIN
)

# 链接目标所需的库
target_link_libraries(${HANDTRACKING_SDK_DEMO_NAME} PUBLIC
    interface
    jsoncpp
    Eigen3::Eigen
    opencv::opencv
    aibase::aibase
    nr_hand_tracking_static
)


# ================================================================
# 安装层
# ================================================================
# 安装规则配置
install(TARGETS ${HANDTRACKING_SDK_DEMO_NAME}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}     # 库文件安装目录（适用于动态库/静态库）
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}     # 可执行文件安装目录（主要安装位置）
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}     # 归档文件安装目录（适用于静态库）
)


# ================================================================
# 代码格式化层
# ================================================================
# 添加代码格式化目标
add_clang_format_target(${HANDTRACKING_SDK_DEMO_NAME})
