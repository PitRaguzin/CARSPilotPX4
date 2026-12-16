#pragma once
#include <stdint.h>

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>

class DriverBase : public ModuleBase, public ModuleParams
{
public:
	/// @brief Значения статусов БЧ
	enum class State : uint8_t
	{
		NotInitState              = 0,	///< Непроинициализированное состояние
		ConnectionDetect          = 1,	///< Режим проверки правильности подключения
		Connected_CommandWait     = 2,	///< Штатное подключение: ожидание команды на взведение
		CockReceived              = 3,	///< Команда на взведение получена
		ReadyToDetonate           = 4,	///< Готовность к подрыву
		ErrorControl_ErrorConnect = 5,	///< Ошибка управления\питания
		NotConnected              = 6,	///< Отсутствие подключения (нет телеметрии от БЧ)
	};

	/// @brief Тип запроса
	enum class RequestType : uint8_t
	{
		Cock = 1,
		Detonate = 2
	};

	DriverBase();
	virtual ~DriverBase() = default;

	/// @brief Фабрика объектов DriverBase
	/// @param driver_type - тип реализации драйвера БЧ
	/// @return Указатель на реализацию БЧ
	static DriverBase *create(uint8_t driver_type);

	/// @brief Инициализация интерфейса обмена данными с БЧ
	virtual bool init() = 0;

	/// @brief Периодически вызываемая функция для реализации логики работы драйвера
	virtual void update() = 0;

	/// @brief Публичная обёртка над protected-методом ModuleParams::updateParams()
	void updateImplementationParams() { updateParams(); }

protected:
	State m_current_state{State::NotInitState};	///< Текущее состояние БЧ
};
