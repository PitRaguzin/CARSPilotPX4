#pragma once

#include "../WHDriverBase.h"
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/wh_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/actuator_servos.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/home_position.h>

/// @brief Класс реализации БЧ с ШИМ
/// Особенности использования: можно управлять выходами ШИМ, указанными в SENS_WH_COCK_CH
/// и SENS_WH_DETN_CH, через MAV_CMD_DO_SET_SERVO (из ЦАРСАэро), либо через виртуальные выход
/// (actuator) №6 и команду MAV_CMD_SET_ACTUATOR (из QGroundControl). Для второго аврианта
/// нужно использовать один дополнительный сервовыход, на который будут отправляться команды
/// от control_allocator и физически выставляться значение ШИМ, чтобы не вмешиваться в логику
/// control_allocator и этот модуль работал автономно. При подаче на сервовывод, назначенный
/// как Peripheral via Actuator Set 6 (6-й виртуальны выход (actuator)), значения 0 - на выходе
/// SENS_WH_COCK_CH выставляется высокий уровень при выполнении условий, касающихся ограничений,
/// при подаче значения 1 - на выходе SENS_WH_DETN_CH выставляется высокий уровень при выполнении
/// условий, касающихся ограничений.
class WHPWM : public DriverBase
{
public:
	WHPWM();
	~WHPWM() override;

	/// @brief Инициализация интерфейса обмена данными с БЧ
	bool init() override;

	/// @brief Периодически вызываемая функция для реализации логики работы драйвера
	void update() override;

private:
	/// @brief Типы состояний, в которые нужно перевести БЧ
	enum class WHAllowType
	{
		Undefined,	///< Неопределён
		Cock,		///< Взведение
		Detonate,	///< Детонация
		SpeedAltitude	///< Разрешение по скорости и высоте
	};

	/// @brief Перевод значения ШИМ в статус БЧ
	/// @param pwm - значение ШИМ
	/// @return Статус БЧ
	State TelemetryPWMToState(uint16_t pwm);

	/// @brief Отправка сообщения WH_STATUS
	void SendState();

	/// @brief Отправка результата выполнения команды MAV_CMD
	/// @param cmd - значение исполняемой команды MAV_CMD
	/// @param result - значение результата выполнения команды
	void SendCommandAck(const vehicle_command_s &cmd, uint8_t result);

	/// @brief Разрешение на переход в указанное состояние
	bool WHAllow(WHAllowType allowtype);

	/// @brief Поиск номера сервовыхода по номеру виртуального выхода (actuator)
	/// @param actuator - номер виртуального выхода
	/// @return - номер найденной сервы, если она совпадает с указанным выходом для управления БЧ (взведением или подрывом)
	int FindActuatorServo(int actuator, float val) const;

	/// Значения длительности импульса ШИМ для каждого режима, принимаемых от БЧ, мс
	const uint16_t Delta = 50;				///< Допустимое отклонение значения, мс
	const uint16_t ConnectionDetect = 800;			///< Режим проверки правильности подключения
	const uint16_t Connected_CommandWait = 900;		///< Штатное подключение: ожидание команды на взведение
	const uint16_t CockReceived = 1300;			///< Команда на взведение получена
	const uint16_t ReadyToDetonate = 1400;			///< Готовность к подрыву
	const uint16_t ErrorControl_ErrorConnect = 2100;	///< Ошибка управления\питания

	/// Значения отправляемых ШИМ
	const uint16_t DeltaSet = 50;		///< Допустимое отклонение значения, мс
	const uint16_t MinimumSet = 1150;	///< Минимальное значение ШИМ для взведения и детонации, мс
	const uint16_t CockSet = 1650;		///< Значение ШИМ для взведения, мс
	const uint16_t DetonateSet = 1825;	///< Значение ШИМ для детонации, мс

	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};	///< Получение статуса обновления параметров
	uORB::Subscription _input_rc_sub{ORB_ID(input_rc)};			///< Получение значений входов ШИМ
	uORB::Subscription _vehicle_cmd_sub{ORB_ID(vehicle_command)};		///< Получение информации о полученном из-вне запросе MAV_CMD
	uORB::Subscription _land_detected_sub{ORB_ID(vehicle_land_detected)};	///< Получение значения статуса приземления
	uORB::Subscription _local_pos_sub{ORB_ID(vehicle_local_position)};	///< Получение текущей позиции борта
	uORB::Subscription _home_pos_sub{ORB_ID(home_position)};		///< Получение позиции домашней точки

	uORB::Publication<wh_status_s> _wh_status_pub{ORB_ID(wh_status)};			///< Отправка значения статусов БЧ и НДЦ
	uORB::Publication<vehicle_command_ack_s> _command_ack_pub{ORB_ID(vehicle_command_ack)};	///< Отправка ответов на запрос установки выходов БЧ в указанный уровень
	uORB::Publication<actuator_servos_s> _actuator_servos_pub{ORB_ID(actuator_servos)};	///< Отправка значений ШИМ в сервы

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::SENS_WH_TELM_CH>) _param_sens_wh_telm_ch,
		(ParamInt<px4::params::SENS_WH_COCK_CH>) _param_sens_wh_cock_ch,
		(ParamInt<px4::params::SENS_WH_DETN_CH>) _param_sens_wh_detn_ch
	)

	int16_t m_telemetry_channel{-1};		///< Вход для телеметрии
	int16_t m_cock_request_channel{-1};		///< Выход для подачи команды взведения
	int16_t m_detonate_request_channel{-1};		///< Выход для подачи команды подрыва

	uint16_t m_current_pwm{MinimumSet};		///< Текущее значение ШИМ
};
