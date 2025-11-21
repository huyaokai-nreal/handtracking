# 添加当前目录为${ALGORITHM_LIBRARY_NAME}的头文件搜索路径
target_include_directories(${ALGORITHM_LIBRARY_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

target_sources(${ALGORITHM_LIBRARY_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_detect.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_detect_artosyn.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_rsntiny.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_rsnnano.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_rtmtiny.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_rtmtiny_flora.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_rtmtiny_artosyn.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_rtmtiny_nimble.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_rtmtiny_nimble_flora.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_rtmtiny_nimble_artosyn.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/landmark_filter.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_lift.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/hand_lift_nimble.cpp
)
