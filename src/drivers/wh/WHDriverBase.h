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

	/// @brief Установка минимального значения высоты
	/// @param alt - минимальное значение высоты
	void SetMinAltitude(float alt) { m_min_altitude = alt; PX4_INFO("Min altitude: %f", (double)m_min_altitude); }

	/// @brief Установка минимального значения скорости
	/// @param spd - минимальное значение скорости
	void SetMinSpeed(float spd) { m_min_speed = spd; PX4_INFO("Min speed: %f", (double)m_min_speed); }

	/// @brief Установка минимального значения расстояния до точки "дом"
	/// @param dst - минимальное значение расстояния до точки "дом"
	void SetMinDistance(float dst) { m_min_distance = dst; PX4_INFO("Min distance: %f", (double)m_min_distance); }

	/// @brief Установка значения использования флага полёта
	/// @param isfl - значение использования флага полёта
	void SetUseIsFlying(bool isfl) { m_use_is_flying = isfl; PX4_INFO("Min distance: %d", m_use_is_flying); }


protected:
	float m_min_altitude;				///<
	float m_min_speed;				///<
	float m_min_distance;				///<
	bool m_use_is_flying;				///<
	State m_current_state{State::NotInitState};	///< Текущее состояние БЧ
};
