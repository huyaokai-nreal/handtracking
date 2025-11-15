#include <handtracking/source/log.h>

int main() {
	HANDTRACKING_LOG_TRACE("log_test!");
	HANDTRACKING_LOG_DEBUG("log_test!");
	HANDTRACKING_LOG_INFO("log_test!");
	HANDTRACKING_LOG_WARN("log_test!");
	HANDTRACKING_LOG_ERROR("log_test!");
	HANDTRACKING_LOG_FATAL("log_test!");
	HANDTRACKING_LOG_TRACE("log_test_after_set_level!");
	HANDTRACKING_LOG_INFO("log_test_after_set_level!");
	framework::util::log::Logger::shutdown();
	return 0;
}

