px4_add_library(drivers__wh__whpwm
	WHPWM.cpp
)

target_link_libraries(drivers__wh__whpwm
	PRIVATE
		uorb_msgs
)

target_include_directories(drivers__wh__whpwm
	PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
	PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/..
)
