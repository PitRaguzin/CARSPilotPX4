#include "WHPWM.h"
//#include <drivers/drv_hrt.h>

WHPWM::WHPWM() : DriverBase()
{
	PX4_INFO("Starting PWM realization...");
}

WHPWM::~WHPWM()
{
	PX4_INFO("Destroying PWM realization...");
	/// Остановить ШИМ
}

bool WHPWM::init()
{
	PX4_INFO("Initializing");
	return true;
}

void WHPWM::update()
{
	// 1. Проверка обновления параметров по подпискам
	if (_parameter_update_sub.updated())
	{
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		updateParams(); // Обновляет параметры

		m_telemetry_channel = _param_sens_wh_telm_ch.get() - 1;
                m_cock_request_channel = _param_sens_wh_cock_ch.get() - 1;
                m_detonate_request_channel = _param_sens_wh_detn_ch.get() - 1;

		PX4_INFO("Channels: telem=%d,cock=%d,dtn=%d", m_telemetry_channel, m_cock_request_channel, m_detonate_request_channel);
	}

	// 2. Получение телеметрии
	if (m_telemetry_channel >= 0)
	{
		input_rc_s rc{};
		if (_input_rc_sub.update(&rc) && !rc.rc_lost && rc.channel_count > m_telemetry_channel)
		{
			m_current_state = TelemetryPWMToState(rc.values[m_telemetry_channel]);
			SendState(); // Отправка статуса
		}
	}

	// 3. Периодическая отправка статуса
	static uint64_t ts_next = hrt_absolute_time() + 5000000;
	if (ts_next < hrt_absolute_time())
	{
//		m_current_state = (DriverBase::State)(((uint8_t)m_current_state + 1) % 7);
		ts_next = hrt_absolute_time() + 5000000;
		SendState();
	}
}

DriverBase::State WHPWM::TelemetryPWMToState(uint16_t pwm)
{
	if (pwm >= ConnectionDetect - Delta && pwm <= ConnectionDetect + Delta)
		return State::ConnectionDetect;
	else if (pwm >= Connected_CommandWait - Delta && pwm <= Connected_CommandWait + Delta)
		return State::Connected_CommandWait;
	else if (pwm >= CockReceived - Delta && pwm <= CockReceived + Delta)
		return State::CockReceived;
	else if (pwm >= ReadyToDetonate - Delta && pwm <= ReadyToDetonate + Delta)
		return State::ReadyToDetonate;
	else if (pwm >= ErrorControl_ErrorConnect - Delta && pwm <= ErrorControl_ErrorConnect + Delta)
		return State::ErrorControl_ErrorConnect;
	else
		return State::NotConnected;
}

void WHPWM::SendState()
{
	wh_status_s msg{};
	msg.wh_state = (uint8_t)m_current_state;
	msg.timestamp = hrt_absolute_time();
	_wh_status_pub.publish(msg);
	PX4_INFO("Send status.");
}
