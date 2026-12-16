#pragma once

#include "../WHDriverBase.h"
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/wh_status.h>
#include <uORB/topics/parameter_update.h>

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
	/// @brief Перевод значения ШИМ в статус БЧ
	/// @param pwm - значение ШИМ
	/// @return Статус БЧ
	State TelemetryPWMToState(uint16_t pwm);

	/// @brief Отправка сообщения WH_STATUS
	void SendState();

	/// @brief Значения длительности импульса ШИМ для каждого режима, мс
	const uint16_t Delta = 50;				///< Допустимое отклонение значения, мс
	const uint16_t ConnectionDetect = 800;			///< Режим проверки правильности подключения
	const uint16_t Connected_CommandWait = 900;		///< Штатное подключение: ожидание команды на взведение
	const uint16_t CockReceived = 1300;			///< Команда на взведение получена
	const uint16_t ReadyToDetonate = 1400;			///< Готовность к подрыву
	const uint16_t ErrorControl_ErrorConnect = 2100;	///< Ошибка управления\питания

	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};	///< Получение статуса обновления параметров
	uORB::Subscription _input_rc_sub{ORB_ID(input_rc)};			///< Получение значений входов ШИМ
	uORB::Publication<wh_status_s> _wh_status_pub{ORB_ID(wh_status)};	///< Отправка значения статусов БЧ и НДЦ
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::SENS_WH_TELM_CH>) _param_sens_wh_telm_ch,
		(ParamInt<px4::params::SENS_WH_COCK_CH>) _param_sens_wh_cock_ch,
		(ParamInt<px4::params::SENS_WH_DETN_CH>) _param_sens_wh_detn_ch
	)

	int16_t m_telemetry_channel{-1};		///< Вход для телеметрии
	int16_t m_cock_request_channel{-1};		///< Выход для подачи команды взведения
	int16_t m_detonate_request_channel{-1};		///< Выход для подачи команды подрыва

	uint16_t m_current_pwm;				///< Текущее значение ШИМ
};
