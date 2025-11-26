# ================================================================
# 测试基础库配置层
# ================================================================
# 创建测试基础 INTERFACE 库
# INTERFACE 库不会生成实际二进制文件，只会导出 include 路径和编译选项
add_library(test_base INTERFACE)

# 配置 INTERFACE 库的 include 目录
# INTERFACE 关键字表示这些 include 会传递给依赖它的目标
target_include_directories(test_base
	INTERFACE
	"$<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>"
	"$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>"
	"$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>"
	)

# 配置 INTERFACE 库的链接库
target_link_libraries(test_base
	INTERFACE
	doctest::doctest
	libyuv::libyuv
    xgraph::xgraph
	nr_hand_tracking_static
	)

# 附加的编译选项（warn 不认定为 error）
target_compile_options(test_base
    INTERFACE
	-Wno-error
)

# 添加预处理器宏定义 TEST_DATA_ROOT，指向 test_data 目录的绝对路径
# ${CMAKE_CURRENT_SOURCE_DIR} 代表当前 CMakeLists.txt 所在目录
add_definitions(-DTEST_DATA_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/test_data/")


# ================================================================
# Artosyn 依赖传递给测试目标
# ================================================================
if(Xrlinux)
    # 检查 library 子目录设置的 Artosyn 依赖列表是否存在
    if(DEFINED MONODEPTH_ARTOSYN_DEPENDENCIES)
        message(STATUS "Passing Artosyn dependencies to test_base INTERFACE library.")

        # 将 Artosyn 库列表作为 INTERFACE 依赖添加到 test_base。
        # 任何依赖 test_base 的目标 (如 test_example, test_mono_depth) 都会继承这些链接。
        target_link_libraries(test_base
            INTERFACE
            ${MONODEPTH_ARTOSYN_DEPENDENCIES}
        )
    else()
        message(WARNING "MONODEPTH_ARTOSYN_DEPENDENCIES variable is not defined for testing.")
    endif()

    # 解决 verify_artosyn_libs 重复定义导致的错误
    # 检查 verify_artosyn_libs 是否已在其他地方定义（例如 library 目录）
    if(NOT TARGET verify_artosyn_libs)
        # 如果 library 目录中没有定义，则在这里定义一个占位符或运行检查
        # 警告: 最好在 library 目录中集中定义。
        # 如果您已在 library 中定义，这里不需要做任何操作。
    endif()
endif()


# ================================================================
# 测试用例构建层
# ================================================================
TEST_TARGET(test_example test_example.cpp test_base)


# ================================================================
# 子模块测试入口
# ================================================================
add_subdirectory(common)
add_subdirectory(func)
add_subdirectory(model)
add_subdirectory(calculator)

