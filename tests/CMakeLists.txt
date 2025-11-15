# ================================================================
# 测试基础配置层
# ================================================================
# 创建测试基础接口库
add_library( test_base INTERFACE )

# 配置测试基础库的头文件包含目录
target_include_directories( test_base
    INTERFACE
    )

# 配置测试基础库的链接库依赖
target_link_libraries( test_base
    INTERFACE
    doctest::doctest                                   # 链接 doctest 测试框架
    handtracking_static                                # 链接 handtracking 静态库
    )


# ================================================================
# 测试目标构建层
# ================================================================
# 添加测试目标
TEST_TARGET(test_example test_example.cc test_base)   # 创建 test_example 测试，源文件为 test_example.cc，基于 test_base
