# ================================================================
# 应用程序基础配置层
# ================================================================
# 创建应用程序基础接口库
add_library( app_base INTERFACE )

# 配置应用程序基础库的头文件包含目录
target_include_directories( app_base
    INTERFACE
    )

# 配置应用程序基础库的链接库依赖
target_link_libraries( app_base
    INTERFACE
    handtracking_static                                # 链接 handtracking 静态库
    )


# ================================================================
# 应用程序目标构建层
# ================================================================
# 添加应用程序目标
APP_TARGET(app_log app_log.cc app_base)               # 创建 app_log 应用程序，源文件为 app_log.cc，基于 app_base
