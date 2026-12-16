#include "WHDriverBase.h"
#include <parameters/param.h>
#include <px4_platform_common/log.h>

#if defined(CONFIG_WH_WHPWM)
#include <WHPWM.h>
#endif

// #if defined(CONFIG_DRIVERS_WH_WHCAN)
// #include <WHCAN.hpp>
// #endif

DriverBase::DriverBase() :
	ModuleParams(nullptr)
{
}

DriverBase *DriverBase::create(uint8_t driver_type)
{
	switch (driver_type)
	{
	case 0:
		PX4_INFO("Driver disabled (SENS_WH_TYPE = 0)");
		return nullptr;

	case 1:
#if defined(CONFIG_WH_WHPWM)
		return new WHPWM();
#else
		PX4_ERR("WHPWM not compiled in this board config");
		return nullptr;
#endif

// 	case 2:
// #if defined(CONFIG_DRIVERS_MY_DRIVER_IMPL_B)
// 		return new ImplB();
// #else
// 		PX4_ERR("ImplB not compiled in this board config");
// 		return nullptr;
// #endif

	default:
		PX4_ERR("Unknown MY_DRV_TYPE: %ld", (long)driver_type);
		return nullptr;
	}
}
