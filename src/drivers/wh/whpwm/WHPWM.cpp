#include "WHPWM.h"

static constexpr uint32_t MAV_CMD_DO_SET_SERVO = 183;
static constexpr uint32_t MAV_CMD_DO_SET_ACTUATOR = 187;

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

	// 4. Проверка запроса взведения или подрыва
	vehicle_command_s cmd{};
	WHAllowType whsetstate;
	if (_vehicle_cmd_sub.update(&cmd))
	{
		PX4_INFO("Command %" PRIu32 " read.", cmd.command);
		const int target_ch = (cmd.command == MAV_CMD_DO_SET_SERVO) ? static_cast<int>(cmd.param1 + 0.5f) : // Для точно преобразования из float в int
					(cmd.command == MAV_CMD_DO_SET_ACTUATOR) ? FindActuatorServo(6, cmd.param6):
					-1;

		// Реагируем только если команда адресована нашему каналу из параметров
		if (target_ch >= 0)
		{
			whsetstate = (m_cock_request_channel != -1 && target_ch == m_detonate_request_channel && cmd.param2 >= DetonateSet - DeltaSet) ? WHAllowType::Detonate :
					(m_cock_request_channel != -1 && target_ch == m_cock_request_channel && cmd.param2 >= CockSet - DeltaSet) ? WHAllowType::Cock :
					WHAllowType::Undefined;
			const bool request_high = whsetstate != WHAllowType::Undefined;

			PX4_INFO("state = %d, ishigh = %d, ch = %d", (int)whsetstate, request_high, target_ch);

			if (request_high)
			{
				if (WHAllow(whsetstate)) // Включение: проверяем полетные условия строго в момент приема команды
				{
					m_current_pwm = (whsetstate == WHAllowType::Cock) ? CockSet : (whsetstate == WHAllowType::Detonate) ? DetonateSet : MinimumSet;
					SendCommandAck(cmd, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
					PX4_INFO("New high PWM value accepted: pwm = %u", m_current_pwm);
				}
				else // Не меняем текущее состояние выхода и отклоняем команду
				{
					SendCommandAck(cmd, vehicle_command_ack_s::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED);
					PX4_INFO("New PWM value rejected: pwm = %u", m_current_pwm);
				}
			}
			else // Выключение (низкий уровень): разрешаем всегда без проверки условий
			{
				m_current_pwm = (whsetstate == WHAllowType::Detonate) ? CockSet : MinimumSet;
				SendCommandAck(cmd, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
				PX4_INFO("New low PWM value accepted: pwm = %u", m_current_pwm);
			}
		}
        }

	// Поддерживаем актуальное состояние выхода в ControlAllocator (чтобы не сработал таймаут)
	actuator_servos_s servos{};
	servos.timestamp = hrt_absolute_time();
	for (int i = 0; i < actuator_servos_s::NUM_CONTROLS; i++)
		servos.control[i] = NAN;
	if (m_cock_request_channel >= 0)
		servos.control[m_cock_request_channel] = m_current_pwm >= CockSet ? 1.0f : -1.0f;
	if (m_detonate_request_channel >= 0)
		servos.control[m_detonate_request_channel] = m_current_pwm >= DetonateSet ? 1.0f : -1.0f;
	_actuator_servos_pub.publish(servos);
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

void WHPWM::SendCommandAck(const vehicle_command_s &cmd, uint8_t result)
{
    vehicle_command_ack_s ack{};
    ack.timestamp = hrt_absolute_time();
    ack.command = cmd.command;
    ack.result = result;
    ack.target_system = cmd.source_system;
    ack.target_component = cmd.source_component;

    _command_ack_pub.publish(ack);
}

bool WHPWM::WHAllow(WHAllowType allowtype)
{
	// 1. Обновляем локальные копии данных из uORB
	vehicle_land_detected_s _land_detected{};
	_land_detected_sub.update(&_land_detected);
	vehicle_local_position_s _local_pos{};
	_local_pos_sub.update(&_local_pos);
	home_position_s _home_pos{};
	_home_pos_sub.update(&_home_pos);

	// 2. Проверяем актуальность (таймаут) и валидность данных: не должны быть старше 500 мс (на случай отказа EKF2/GPS)
	// const hrt_abstime now = hrt_absolute_time();
	// const bool pos_fresh = (_local_pos.timestamp > 0) && ((now - _local_pos.timestamp) < 500000);
	// const bool home_valid = (_home_pos.timestamp > 0) && _home_pos.valid_hpos;
	const bool land_fresh = (_land_detected.timestamp > 0);

	// 3. Извлекаем физические величины (в PX4 используется система координат NED (North-East-Down), поэтому ось Z направлена вниз)
	// Высота над точкой старта (или началом координат EKF) равна -z.
	const float altitude = -_local_pos.z;

	// Горизонтальная (путевая) скорость по осям Север (vx) и Восток (vy)
	const float ground_speed = sqrtf(_local_pos.vx * _local_pos.vx + _local_pos.vy * _local_pos.vy);

	// Расстояние до точки дом по горизонтали (в метрах)
	const float dx = _local_pos.x - _home_pos.x;
	const float dy = _local_pos.y - _home_pos.y;
	const float dist_to_home = sqrtf(dx * dx + dy * dy);

	// 4. Итоговая проверка полетных условий
	const bool is_flying = m_use_is_flying ? land_fresh && !_land_detected.landed : true;

	static bool cock_allow_spalt = false; // Флаг однократного достижения высоты при допустимой скорости
	if (!cock_allow_spalt)
		cock_allow_spalt = ground_speed > m_min_speed && altitude > m_min_altitude;

	switch(allowtype)
	{
		case WHAllowType::Cock:
			return altitude > m_min_altitude && is_flying && cock_allow_spalt && dist_to_home > m_min_distance;
		case WHAllowType::Detonate:
			return dist_to_home > m_min_distance && m_current_pwm == CockSet;
		case WHAllowType::SpeedAltitude:
			return cock_allow_spalt;
		default:
			return false;
	}

	// const bool flight_conditions_ok = is_flying &&
	// 				  pos_fresh &&
	// 				  _local_pos.xy_valid &&
	// 				  _local_pos.z_valid &&
	// 				  home_valid &&
	// 				  (altitude >= m_min_altitude) &&
	// 				  (ground_speed >= m_min_speed) &&
	// 				  (dist_to_home >= m_min_distance);
}

int WHPWM::FindActuatorServo(int actuator, float val) const
{
	if (actuator == 6)
	{
		if (val > (float)-0.1 && val < (float)0.1)
			return m_cock_request_channel;
		if (val > (float)0.9 && val < (float)1.1)
			return m_detonate_request_channel;
	}
	return -1;
}
