function(add_clang_format_target target_name)
    find_program(${PROJECT_NAME}_CLANG_FORMAT_BINARY clang-format)
    
    # 找到实际的源文件（递归遍历 .cpp/.h/.cc）
    file(GLOB_RECURSE TARGET_SOURCES
        "${CMAKE_SOURCE_DIR}/handtracking/source/*.cpp"
        "${CMAKE_SOURCE_DIR}/handtracking/source/*.h"
        "${CMAKE_SOURCE_DIR}/handtracking/library/*.cc"
    )

    add_custom_target(clang-format_${target_name} ALL
        COMMAND ${${PROJECT_NAME}_CLANG_FORMAT_BINARY} -i ${TARGET_SOURCES}
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    message(STATUS "Format the project using clang-format for target ${target_name}")
endfunction()
