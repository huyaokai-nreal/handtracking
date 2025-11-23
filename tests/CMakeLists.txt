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

