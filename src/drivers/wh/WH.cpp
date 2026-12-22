#include "WH.h"

// Инициализация дескриптора модуля. Связываем функции с дескриптором. Использует constexpr конструктор: Descriptor(task_spawn, custom_command, print_usage)
ModuleBase::Descriptor WH::desc{task_spawn, custom_command, print_usage};

WH::WH() : ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default)
{
	PX4_INFO("Starting...");
}

WH::~WH()
{
	ScheduleClear();
	delete m_impl;
}

int WH::task_spawn(int argc, char *argv[])
{
	// // Базовый класс сам решает, кого инстанцировать
	// DriverBase *driver = DriverBase::create();
	// if (driver == nullptr)
	// {
	// 	PX4_ERR("Allocation failed.");
	// 	return PX4_ERROR;
	// }
	// if (!driver->init())
	// {
	// 	delete driver;
	// 	return PX4_ERROR;
	// }
	PX4_INFO("Starting...");
	WH *instance = new WH();
	if (instance == nullptr)
	{
//		delete driver;
		return PX4_ERROR;
	}
	instance->init();
	desc.object.store(instance);
	desc.task_id = task_id_is_work_queue;
	return PX4_OK;
}

int WH::custom_command(int argc, char *argv[])
{
	return print_usage("Unknown command"); // Если команда не распознана, возвращаем вызов справки
}

int WH::print_usage(const char *reason)
{
    if (reason) PX4_WARN("%s", reason);
    PRINT_MODULE_DESCRIPTION("WH Driver");
    PRINT_MODULE_USAGE_NAME("wh", "driver");
    PRINT_MODULE_USAGE_COMMAND_DESCR("start", "Start driver");
    return 0;
}

bool WH::init()
{
	PX4_INFO("Initialization");
	checkParameters(true); // Начальная реализация
	ScheduleOnInterval(10000); // Период повторения цикла драйвера
	return true;
}

void WH::checkParameters(bool force)
{
	if (_parameter_update_sub.updated() || force)
	{
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		updateParams(); // Обновляем _param_type в WH

		const int32_t new_type = _param_wh_type.get();

		if (new_type != m_current_type)
		{
			// 1. Удаляем старую реализацию (вызовется её деструктор и освободит ШИМ)
			delete m_impl;
			m_impl = nullptr;
			m_current_type = new_type;

			// 2. Создаем новую реализацию через фабрику базового класса
			DriverBase *new_impl = DriverBase::create(new_type);

			if (new_impl != nullptr)
			{
				if (new_impl->init())
				{
					m_impl = new_impl;
					PX4_INFO("Switched to implementation %" PRId32, new_type);


				}
				else
				{
					PX4_ERR("Failed to init implementation %" PRId32, new_type);
					delete new_impl;
				}
			}
		}
		else if (m_impl != nullptr) // Тип не менялся, но могли измениться параметры внутри активной реализации
		{
			m_impl->updateImplementationParams();
		}

		/// Установка параметров ограничений
		if (m_impl != nullptr)
		{
			m_impl->SetMinAltitude(_param_wh_min_alt.get());
			m_impl->SetMinSpeed(_param_wh_min_spd.get());
			m_impl->SetMinDistance(_param_wh_min_dst.get());
			m_impl->SetUseIsFlying(_param_wh_use_fln.get() == 1);
		}

	}
}

void WH::Run()
{
	if (should_exit())
	{
		ScheduleClear();
		delete m_impl;
		m_impl = nullptr;
		exit_and_cleanup(desc);
		return;
	}

	checkParameters();

	if (m_impl != nullptr)
		m_impl->update();
}

extern "C" __EXPORT int wh_main(int argc, char *argv[]);

int wh_main(int argc, char *argv[])
{
    return ModuleBase::main(WH::desc, argc, argv);
}
