set(WH_CONFIGS module.yaml)
set(WH_DEPENDS)

if(CONFIG_WH_WHPWM)
	add_subdirectory(whpwm)
	list(APPEND WH_CONFIGS whpwm/module.yaml)
	list(APPEND WH_DEPENDS drivers__wh__whpwm)
endif()

#if(CONFIG_DRIVERS_MY_DRIVER_IMPL_B)
##	add_subdirectory(impl_b)
#	list(APPEND MY_DRIVER_CONFIGS impl_b/module.yaml)
#	list(APPEND MY_DRIVER_DEPENDS drivers__my_driver__impl_b)
#endif()

file(CREATE_LINK
	"${CMAKE_CURRENT_SOURCE_DIR}/wh_status.xml"
	"${PX4_SOURCE_DIR}/src/modules/mavlink/mavlink/message_definitions/v1.0/wh_status.xml"
	SYMBOLIC
)

add_compile_definitions(
	MAVLINK_EXTENSION_STREAMS_HEADER="${CMAKE_CURRENT_SOURCE_DIR}/WH_STATUS.hpp"
)

px4_add_module(
	MODULE drivers__wh
	MAIN wh
	SRCS
		WH.cpp
		WHDriverBase.cpp
	MODULE_CONFIG
		${WH_CONFIGS}
	DEPENDS
		${WH_DEPENDS}
)
