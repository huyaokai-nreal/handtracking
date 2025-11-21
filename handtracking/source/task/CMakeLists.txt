# 定义一个静态库 target，名称为 handtracking，包含以下源文件
add_library(handtracking STATIC
    ${CMAKE_CURRENT_SOURCE_DIR}/handtracking_calculators_register.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/handtracking_xgraph.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/handtracking_prior_glass_xgraph.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/handtracking_next_host_xgraph.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/base_xgraph.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/nrcore_pipeline.cpp
)

# 根据是否开启不同宏定义，给 handtracking 目标添加编译选项定义宏
if(ENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME)
    target_compile_options(handtracking PRIVATE -DENABLE_ALGORITHM_GRAPH_STREAM_EVAL_TIME)
endif()

if(ENABLE_ALGORITHM_DATA_RECORD)
    target_compile_options(handtracking PRIVATE -DENABLE_ALGORITHM_DATA_RECORD)
endif()

if(ENABLE_SEGMENT_JOINT_INFERENCE_MODE)
    target_compile_options(handtracking PRIVATE -DENABLE_SEGMENT_JOINT_INFERENCE_MODE)
endif()

if(ENABLE_OPENXR_HANDJOINT_FORMAT) 
    target_compile_options(handtracking PRIVATE -DENABLE_OPENXR_HANDJOINT_FORMAT)
endif()    

# 指定 handtracking 目标依赖链接的库
target_link_libraries(handtracking PRIVATE 
    base 
    algorithm 
    opencv::opencv
)

# 指定 handtracking 目标的头文件包含路径
target_include_directories(handtracking PRIVATE 
    ${CMAKE_SOURCE_DIR}/interface/include
    ${CMAKE_SOURCE_DIR}/interface/include/channel
    ${CMAKE_SOURCE_DIR}/interface/include/common
    ${CMAKE_SOURCE_DIR}/interface/include/perception
    ${CMAKE_SOURCE_DIR}/interface/include/public
)

# 安装规则，将 handtracking 目标安装到系统对应的目录
install(TARGETS handtracking
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}   # 动态库安装目录
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}   # 可执行文件安装目录
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}   # 静态库安装目录
)

# 收集当前目录下所有的头文件（.h）
FILE(GLOB HEADERS "${CMAKE_CURRENT_SOURCE_DIR}/*.h")

# 安装头文件到指定的 include 目录
install(
    FILES
    ${HEADERS}
    DESTINATION
    ${AISDK_INCLUDE_INSTALL_DIR}/task/handtracking
)

# 给 handtracking 目标添加额外的编译选项
# -Wno-error 关闭警告当作错误的处理
target_compile_options(handtracking 
    PRIVATE -Wno-error
    PRIVATE -DNRPLUGIN  # handtracking_sdk需要的宏定义
)

# 调用自定义函数或宏，为 handtracking 目标生成 clang-format 相关目标
# 方便代码格式检查或自动格式化
add_clang_format_target(handtracking)
