# ================================================================
# 测试用例构建层
# ================================================================
if(ANDROID)
    TEST_TARGET( test_block_hard_rules_calculator test_block_hard_rules_calculator.cpp test_base)
    TEST_TARGET( test_hand_detection_track_calculator test_hand_detection_track_calculator.cpp test_base)
endif()