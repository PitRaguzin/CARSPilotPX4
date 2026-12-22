#pragma once

#include "WHDriverBase.h"
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/parameter_update.h>

class WH : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static ModuleBase::Descriptor desc;  ///< Статический дескриптор модуля, который требует архитектура PX4

	WH();
	~WH() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();

private:
	void Run() override;
	void checkParameters(bool force = false);

	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};

	DriverBase *m_impl{nullptr};	// Объект реализации класса БЧ
	int32_t m_current_type{-1};	// -1 гарантирует первичную инициализацию при старте

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::SENS_WH_MIN_ALT>) _param_wh_min_alt,
		(ParamFloat<px4::params::SENS_WH_MIN_SPD>) _param_wh_min_spd,
		(ParamFloat<px4::params::SENS_WH_MIN_DST>) _param_wh_min_dst,
		(ParamBool<px4::params::SENS_WH_USE_FLN>) _param_wh_use_fln,
		(ParamInt<px4::params::SENS_WH_TYPE>) _param_wh_type
	)
};
