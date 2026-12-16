#include "ZKTurbine.hpp"

#include <termios.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/stat.h>

#include <drivers/drv_hrt.h>
#include <px4_platform_common/param.h>

// Инициализация дескриптора модуля. Связываем функции с дескриптором. Использует constexpr конструктор: Descriptor(task_spawn, custom_command, print_usage)
ModuleBase::Descriptor ZKTurbine::desc{task_spawn, custom_command, print_usage};

ZKTurbine::ZKTurbine(const char *port_name) : ModuleParams(nullptr)
{
    PX4_INFO("Constructor with port name: %s", port_name);
    strncpy(_port, port_name, sizeof(_port));
}

ZKTurbine::~ZKTurbine()
{
    closePort();
}

int ZKTurbine::task_main_trampoline(int argc, char *argv[])
{
    ZKTurbine *instance = (ZKTurbine *)desc.object.load(); // Извлекаем указатель на созданный объект из дескриптора
    if (instance) {
        return instance->task_main();
    }
    return PX4_ERROR;
}

int ZKTurbine::task_main()
{
    // Инициализация объекта класса
    if (!init()) {
        PX4_ERR("Init error");
        desc.object.store(nullptr);
        delete this;
        return PX4_ERROR;
    }

    // Основной цикл программы (ВАЖНО!!! Последовательность шагов обработки выверена: её изменение может повлиять на правильность работы)
    while (!should_exit()) {
        // 1. Проверка обновления параметров по подпискам
        // 1.1. Обновление параметров турбины пользователем из-вне
        if (_parameter_update_sub.updated()) {
            parameter_update_s param_update;
            _parameter_update_sub.copy(&param_update);
            updateParams(); // Обновляет параметры

            int32_t user_channel = _param_sens_zk_out_ch.get(); // Получаем выбранный пользователем канал (например, 1..16)
            if (user_channel != _last_out_channel_num)
                _last_out_channel_num = (user_channel >= 0 && user_channel <= 16) ? user_channel - 1 : -1;

            _takeoff_idle_timeout = _param_sens_zk_idle_to.get() * 1000000;
            _takeoff_idle_time = _param_sens_zk_idle_t.get() * 1000000;
            _takeoff_idle_speed = _param_sens_zk_idle_sp.get();
            _takeoff_max_rpm_timeout = _param_sens_zk_max_to.get() * 1000000;
            _takeoff_max_rpm_time = _param_sens_zk_max_t.get() * 1000000;
            _takeoff_max_rpm_speed = _param_sens_zk_max_sp.get();
            _takeoff_x_overdrive = _param_sens_zk_overdrv.get() * g;
            _takeoff_x_overdrive_timeout = _param_sens_zk_ovdr_to.get() * 1000000;
            _takeoff_x_overdrive_time = _param_sens_zk_ovdrv_t.get() * 1000000;
            _takeoff_elevator_angle_start = _param_sens_zk_elvtr_s.get();
            _takeoff_elevator_angle_max = _param_sens_zk_elv_max.get();

            user_channel = _param_sens_zk_elv_ch.get();
            _elevator_channel = (user_channel >= 0 && user_channel <= 16) ? user_channel - 1 : -1;
            _takeoff_pitch_angle_finish = _param_sens_zk_pitch_f.get();

            user_channel = _param_sens_zk_ksw_ch.get();
            _takeoff_killswitch_channel_num = (user_channel >= 0 && user_channel <= 16) ? user_channel - 1 : -1;
        }

//        // 1.2. Получение номера выхода для управления рулём тангажа
//        if (_actuator_status_sub.updated())
//        {
//            actuator_output_status_s output_status;
//            if (_actuator_status_sub.copy(&output_status))
//            {
//                for (int i = 0;i < actuator_output_status_s::NUM_ACTUATOR_OUTPUTS;i++)
//                {
//                    if (output_status.function[i] == actuator_output_status_s::FUNCTION_PERIPHERIAL_VIA_ACTUATOR_SET1)
//                        _pitch_channel = i;
//                }
//            }
//        }

        // 1.3. Значение arm и режима взлёта
        if (_vehicle_status_sub.updated()) {
            vehicle_status_s status;
            _vehicle_status_sub.copy(&status);
            bool current_arm = status.arming_state == vehicle_status_s::ARMING_STATE_ARMED;
            if (current_arm != _is_armed)
                _is_armed = current_arm;

            bool current_takeoff = status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF;
            if (_is_takeoff != current_takeoff)
            {
                _is_takeoff = current_takeoff;
                _current_takeoff_state = _is_takeoff ? TakeoffState::SetIdle : TakeoffState::NoTakeoff;
                PX4_INFO("TakeoffState: %s", _is_takeoff ? "set idle" : "no takeoff");
                if (_is_takeoff)
                    _takeoff_state_timeout = hrt_absolute_time() + _takeoff_idle_timeout;
            }
        }

        // 1.4. Значение на выходе включения рабочего режима турбины
        if (_actuator_outputs_sub.updated() && _last_out_channel_num != -1) {
            actuator_outputs_s outputs;
            _actuator_outputs_sub.copy(&outputs);
            float raw_value = outputs.output[_last_out_channel_num]; // Получаем значение с нужного нам канала вывода

            // Универсальная логика определения состояния: если значение близко к 1 (чистый GPIO High) ИЛИ больше 1500 (ШИМ max)
            bool turbine_should_on = (raw_value > 0.5f && raw_value < 2.0f) || raw_value > 999.0f;
            if (turbine_should_on != _is_work)
            {
                _is_work = turbine_should_on;
                PX4_INFO("Activating: %s", turbine_should_on ? "ON" : "OFF");
            }

            _current_pitch_angle = outputs.output[_elevator_channel] * _takeoff_elevator_angle_max;
        }

        // 1.5. Проверка обновления значения уровня подачи газа
        if (_thrust_sp_sub.updated()) {
            vehicle_thrust_setpoint_s thrust_sp;
            if (_thrust_sp_sub.copy(&thrust_sp))
                m_setThrottle = thrust_sp.xyz[0] * 1000; // Индекс 3 отвечает за газ (THROTTLE) во всех стандартных микшерах, значение от 0.0 до 1.0
        }

        // 1.6. Проверка обновления данных об ускорениях по осям
        if (_sensor_combined_sub.updated())
        {
            sensor_combined_s imu;
            if (_sensor_combined_sub.copy(&imu))
                _current_x_overdrive = abs(imu.accelerometer_m_s2[0]);
        }

        // 2. Расчёт данных для отправки в турбину
        // 2.1. Статус работы турбины для отправки
        SW_1 new_turbine_status = (!_is_armed) ? SW_1::ControlEngineIntoStopState : (_is_work) ? SW_1::ControlEngineIntoRunningState : SW_1::ControlEngineIntoStandbyMode;
        if (new_turbine_status != m_mode) {
            m_mode = new_turbine_status;
            PX4_INFO("Set mode: %s", m_mode == SW_1::ControlEngineIntoStopState ? "STOP" : m_mode == SW_1::ControlEngineIntoRunningState ? "RUN" : "STANDBY");
        }
////////////////////////// PR: ЗАГЛУШКА ДЛЯ ОТЛАДКИ!!!!!!!!!!!!!!! //////////////////////////////
//if (_current_takeoff_state == TakeoffState::SetIdle)
//{
//    m_rpm = (_takeoff_state_timeout - hrt_absolute_time() > 10000000) ? _takeoff_idle_speed + 2001 : _takeoff_idle_speed - 1;
//}
//if (_current_takeoff_state == TakeoffState::SetMaxSpeed)
//{
//    m_rpm = (_takeoff_state_timeout - hrt_absolute_time() > 10000000) ? _takeoff_max_rpm_speed - 1 : _takeoff_max_rpm_speed + 1;
//}
////////////////////////// PR: ЗАГЛУШКА ДЛЯ ОТЛАДКИ!!!!!!!!!!!!!!! //////////////////////////////
////////////////////////// PR: ОСТАВИТЬ??????????????????????????? //////////////////////////////
static uint64_t ttt = hrt_absolute_time() + 5000000;
if (ttt < hrt_absolute_time())
{
    ttt = hrt_absolute_time() + 5000000;
    PX4_INFO("RPM = %u", m_rpm);
}
////////////////////////// PR: ОСТАВИТЬ??????????????????????????? //////////////////////////////
        // 2.2. Управление взлётом (здесь может заменяться значение подаваемого газа)
        if (_is_takeoff && m_mode == SW_1::ControlEngineIntoRunningState /*&& m_throttle >= 50*/) // Если режим взлёта и турбина включена (соответственно заармелена и включен рабочий режим)
        {
            // Этап 1. Выход на холостые обороты
            if (_current_takeoff_state == TakeoffState::SetIdle)
            {
                static uint64_t wait_time = 0;
                m_setThrottle = (m_maxRPM == 0 || wait_time != 0) ? 0 : 1000 * _takeoff_idle_speed / m_maxRPM;
                if (m_rpm >= _takeoff_idle_speed - 2000 && m_rpm <= _takeoff_idle_speed + 2000)
                {
                    if (wait_time == 0) // Не назначили время ожидания работы на холостом ходу
                    {
                        PX4_INFO("TakeoffState: RPM=%u - waiting for timeout", m_rpm);
                        wait_time = hrt_absolute_time() + _takeoff_idle_time;
                        _takeoff_state_timeout+= _takeoff_idle_time + 1000000; // Чтобы не было проблемы из-за того, что осталось меньше, чем нужно поработать
                    }

                    if (wait_time != 0 && wait_time <= hrt_absolute_time())
                    {
                        wait_time = 0;
                        _current_takeoff_state = TakeoffState::SetMaxSpeed;
                        PX4_INFO("RPM = %u", m_rpm);
                        PX4_INFO("TakeoffState: %s", "set max speed");
                        _takeoff_state_timeout = hrt_absolute_time() + _takeoff_max_rpm_timeout;
                    }
                }
            }

            // Этап 2. Выход на максимальный газ
            if (_current_takeoff_state == TakeoffState::SetMaxSpeed)
            {
                static uint64_t wait_time = 0;
                m_setThrottle = 1000;
                if (m_rpm >= _takeoff_max_rpm_speed)
                {
                    if (wait_time == 0) // Не назначили время ожидания работы на максимальных оборотах
                    {
                        PX4_INFO("TakeoffState: RPM=%u - waiting for timeout", m_rpm);
                        wait_time = hrt_absolute_time() + _takeoff_max_rpm_time;
                        _takeoff_state_timeout+= _takeoff_max_rpm_time + 1000000; // Чтобы не было проблемы из-за того, что осталось меньше, чем нужно поработать
                    }

                    if (wait_time != 0 && wait_time <= hrt_absolute_time())
                    {
                        wait_time = 0;
                        _current_takeoff_state = TakeoffState::NoTakeoff;
//                        _current_takeoff_state = TakeoffState::SetKillswitch;
//                        PX4_INFO("TakeoffState: %s", "overdrive by x-axis");
//                        _takeoff_state_timeout = hrt_absolute_time() + _takeoff_x_overdrive_timeout;
//                        _is_overdrive = false;

                        if (_takeoff_killswitch_channel_num != -1)
                        {
                            sendServo(_takeoff_killswitch_channel_num, 1.0f);
                            PX4_INFO("TakeoffState: %s", "set killswitch");
//                            _takeoff_killswitch_timeout = hrt_absolute_time() + 2000000;
                        }
                        else
                        {
                            PX4_ERR("TakeoffState: ERROR! No killswitch output number");
//                            _takeoff_state_timeout = hrt_absolute_time() - 1;
                        }

                        PX4_INFO("PRM = %u", m_rpm);
                        PX4_INFO("TakeoffState: %s", "set stab.");
                        vehicle_command_s cmd{};
                        cmd.timestamp = hrt_absolute_time();
                        cmd.command = vehicle_command_s::VEHICLE_CMD_DO_SET_MODE; // MAV_CMD_DO_SET_MODE
                        cmd.param1 = 1.0f; // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED - базовый режим (для кастомных режимов PX4 всегда 1.0)
                        cmd.param2 = 1.0f; // PX4_CUSTOM_MAIN_MODE_STABILIZED (Main Mode = 1)
                        cmd.param3 = 0.0f; // Sub Mode для Stabilized отсутствует (0.0f)
                        cmd.target_system = 1;
                        cmd.target_component = 1;
                        cmd.source_system = 1;
                        cmd.source_component = 1; // Можно указать компонент вашего драйвера
                        cmd.from_external = false; // Важно: команда генерируется внутри прошивки
                        _vehicle_command_pub.publish(cmd);
                    }
                }
            }

            // Этап 3. Поджиг и выход в перегрузку
            static uint64_t overdrive_time = 0;
            if (_current_takeoff_state == TakeoffState::SetKillswitch)
            {
                if (_takeoff_killswitch_timeout < hrt_absolute_time())
                    sendServo(_takeoff_killswitch_channel_num, 0.0f);

                if (_current_x_overdrive > _takeoff_x_overdrive)
                {
                    if (overdrive_time == 0)
                        overdrive_time = hrt_absolute_time() + _takeoff_x_overdrive_time;

                    _is_overdrive = hrt_absolute_time() > overdrive_time;

                    if (_is_overdrive)
                    {
                        _current_takeoff_state = TakeoffState::Pitching;
                        PX4_INFO("TakeoffState: %s", "pitch control");
                        _takeoff_state_timeout = UINT64_MAX;
                        sendServo(_elevator_channel, _takeoff_elevator_angle_start / _takeoff_elevator_angle_max);
                    }
                }
                else
                    overdrive_time = 0;
            }

            // Этап 4. Руление до завершения взлёта
            if (_current_takeoff_state == TakeoffState::Pitching)
            {
                if (_current_pitch_angle > _takeoff_pitch_angle_finish)
                {
                    PX4_INFO("TakeoffState: %s", "takeoff finish");
                    vehicle_command_s cmd{};
                    cmd.timestamp = hrt_absolute_time();
                    cmd.command = vehicle_command_s::VEHICLE_CMD_DO_SET_MODE; // MAV_CMD_DO_SET_MODE
                    cmd.param1 = 1.0f; // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED - базовый режим (для кастомных режимов PX4 всегда 1.0)
                    cmd.param2 = 1.0f; // PX4_CUSTOM_MAIN_MODE_STABILIZED (Main Mode = 1)
                    cmd.param3 = 0.0f; // Sub Mode для Stabilized отсутствует (0.0f)
//                    cmd.param1 = 1.0f; // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED - базовый режим (для кастомных режимов PX4 всегда 1.0)
//                    cmd.param2 = 3.0f; // PX4_CUSTOM_MAIN_MODE_AUTO - задаем Main Mode
//                    cmd.param3 = 3.0f; // PX4_CUSTOM_SUB_MODE_AUTO_LOITER - задаем Sub Mode (переключение в режим HOLD (Loiter))
                    cmd.target_system = 1;
                    cmd.target_component = 1;
                    cmd.source_system = 1;
                    cmd.source_component = 1; // Можно указать компонент вашего драйвера
                    cmd.from_external = false; // Важно: команда генерируется внутри прошивки
                    _vehicle_command_pub.publish(cmd);
                }
            }

            // Обработка ошибки и выхода из режима взлёта
            if (hrt_absolute_time() > _takeoff_state_timeout)
            {
                PX4_ERR("TakeoffState: %s", "takeoff fail");
                sendServo(_last_out_channel_num, 0.0f);// Выключение входа для is working

                // ТУДУ: (Это правильно?????) Отправка в режим Stab
                vehicle_command_s cmd{};
                cmd.timestamp = hrt_absolute_time();
                cmd.command = vehicle_command_s::VEHICLE_CMD_DO_SET_MODE; // MAV_CMD_DO_SET_MODE
                cmd.param1 = 1.0f; // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED - базовый режим (для кастомных режимов PX4 всегда 1.0)
                cmd.param2 = 1.0f; // PX4_CUSTOM_MAIN_MODE_STABILIZED (Main Mode = 1)
                cmd.param3 = 0.0f; // Sub Mode для Stabilized отсутствует (0.0f)
//                cmd.param1 = 1.0f; // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED - базовый режим (для кастомных режимов PX4 всегда 1.0)
//                cmd.param2 = 3.0f; // PX4_CUSTOM_MAIN_MODE_AUTO - задаем Main Mode
//                cmd.param3 = 3.0f; // PX4_CUSTOM_SUB_MODE_AUTO_LOITER - задаем Sub Mode (переключение в режим HOLD (Loiter))
                cmd.target_system = 1;
                cmd.target_component = 1;
                cmd.source_system = 1;
                cmd.source_component = 1; // Можно указать компонент вашего драйвера
                cmd.from_external = false; // Важно: команда генерируется внутри прошивки
                _vehicle_command_pub.publish(cmd);
            }
        }

        // 3. Работа с турбиной
        if (_fd >= 0) {
            // 3.1. Отправка данных
            uint8_t wr_bytes[4];
            wr_bytes[0] = SendHeaderByte;
            SendPacketData wr_packet;

            wr_packet.Command.ID = (uint16_t)SendCommand::ID_1;
            wr_packet.ID1Data.SW = (uint16_t)m_mode;
            wr_packet.ID1Data.Throttle = m_setThrottle;//(m_mode == SW_1::ControlEngineIntoRunningState) ? static_cast<uint16_t>(SRV_Channels::get_output_scaled(SRV_Channel::k_throttle) * 10) : 0;
            wr_bytes[1] = wr_packet.bytes[1];
            wr_bytes[2] = wr_packet.bytes[0];
            wr_bytes[3] = crc8(&wr_bytes[1], 2, 0);

            ssize_t wr_res = write(_fd, wr_bytes, 4);
            if (wr_res == -1) {
                static uint64_t last_err_t = 0;
                if (hrt_absolute_time() - last_err_t > 1000000) {
                    struct stat st;
                    int fstat_res = fstat(_fd, &st);
                    PX4_ERR("Failed to write UART port %s: descriptor=%d, fstat_res=%d, errno=%d", _port, _fd, fstat_res, errno);
                    last_err_t = hrt_absolute_time();
                }
            }

            // 3.2. Чтение данных
            struct pollfd fds[1];
            fds[0].fd = _fd;
            fds[0].events = POLLIN;
            int pres = poll(fds, 1, 10); // Ждем данные до 10 мс внутри своего потока

            if (pres > 0 && (fds[0].revents & POLLIN)) {
                int rd_res = read(_fd, &_buffer[_offset], sizeof(_buffer) - sizeof(_buffer[0]) * _offset);

                if (rd_res > 0)
                {
                    _offset+= rd_res;
                    int local_offset = 0;
                    while (_offset > local_offset && _offset - local_offset >= 7) {

                        while (local_offset < _offset && _buffer[local_offset] >> 4 != ReadHeader)
                            local_offset++;

                        if (_offset - local_offset >= 7)
                        {
                            ReceivePacket rd_packet;
                            memcpy(&rd_packet.bytes, &_buffer[local_offset], sizeof(rd_packet.bytes));
                            if (rd_packet.data.Command < (uint8_t)ReadCommand::ID_1 ||  // Если идентификатор команды меньше известного нам
                                rd_packet.data.Command > (uint8_t)ReadCommand::ID_9 ||  // ... или больше известного нам
                                !checkPacket(rd_packet))                                // ... или пакет не прошёл проверку целостности
                            {                                                           // .., значит мы за заголовок приняли часть предыдущего пакета
                                local_offset++;
                                continue;
                            }

                            parseData(rd_packet);
                            if (rd_packet.data.Command == (uint8_t)ReadCommand::ID_9)
                                sendTelemetry();

                            local_offset+= sizeof(rd_packet.bytes);
                        }
                    }

                    if (local_offset > 0)
                    {
                        int remain = _offset - local_offset;
                        if (remain > 0)
                            memmove(_buffer, &_buffer[local_offset], remain);
                        _offset = remain;
                    }
                }
                else if (rd_res < 0) {
                    if (errno != EAGAIN) {
                        static uint64_t last_r_err = 0;
                        if (hrt_absolute_time() - last_r_err > 1000000) {
                            PX4_ERR("Failed to read port %s: errno=%d", _port, errno);
                            last_r_err = hrt_absolute_time();
                        }
                    }
                }
            }
        }

        px4_usleep(20000);
    }

    PX4_INFO("Finishing thread...");

    desc.task_id = -1;
    desc.object.store(nullptr);

    delete this;

    return PX4_OK;
}

bool ZKTurbine::init()
{
    PX4_INFO("Initializing...");

//	// Динамически ищем параметр в системе по его текстовому имени
//	param_t param_handle = param_find("SENS_ZK_CFG");
//
//	// Если параметр существует, читаем его значение в нашу переменную
//	if (param_handle != PARAM_INVALID) {
//		param_get(param_handle, &_turbine_port_val);
//	} else {
//		PX4_WARN("Parameter SENS_ZK_CFG not found, using default");
//		_turbine_port_val = 0; // Значение по умолчанию
//	}
//
//	// Пример использования: если параметр равен 0 (Disabled), можем сразу выйти
//	if (_turbine_port_val == 0) {
//		PX4_INFO("Turbine driver is disabled via parameter");
//		return false;
//	}

    if (_port == nullptr || strlen(_port) == 0) {
        PX4_ERR("Failed to open empty UART port name.");
        return false;
    }

    _fd = open(_port, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (_fd < 0) {
        PX4_ERR("Failed to open UART port %s", _port);
        return false;
    }
    PX4_INFO("Port %s opened with descriptor = %d", _port, _fd);

    tcflush(_fd, TCIOFLUSH);

    // Настройка параметров порта (Baudrate, 8N1 и т.д.)
    struct termios uart_config;
    tcgetattr(_fd, &uart_config);
    cfsetispeed(&uart_config, B9600);
    cfsetospeed(&uart_config, B9600);
    uart_config.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
    uart_config.c_cflag |= CS8 | CLOCAL | CREAD;
    uart_config.c_cflag &= ~CRTSCTS;
    tcsetattr(_fd, TCSANOW, &uart_config);

    tcflush(_fd, TCIOFLUSH);

    PX4_INFO("Initialized successfully");

    return true;
}

bool ZKTurbine::checkPacket(const ReceivePacket &p) const
{
    return p.data.CRC == crc8(p.bytes, 6, 0);
}

void ZKTurbine::parseData(ReceivePacket p)
{
    if ((ReadCommand)p.data.Command >= ReadCommand::ID_1 && (ReadCommand)p.data.Command <= ReadCommand::ID_9)
        m_rpm = (uint32_t)p.data.RPM * 10;

    switch ((ReadCommand)p.data.Command)
    {
        case ReadCommand::ID_1:
        {
            ReceivePacket::Data::DiffParameters::ID_1 d = p.data.DiffParams.ID1Data;
            m_state = (EngineStatusCode)d.EngineState;
            m_error = (ErrorCode)((d.ECodeH << 3) + d.ECodeL);
            m_exhTemperature = ((int16_t)d.TempH << 8) + d.TempL - 50;
            m_hostStatus = (HostStatus)d.SwSt;
            break;
        }
        case ReadCommand::ID_2:
        {
            ReceivePacket::Data::DiffParameters::ID_2 d = p.data.DiffParams.ID2Data;
            m_radioVoltage = d.RadioVoltage * ((m_protocolVersion >= 4) ? 0.2 : 0.1);
            m_powerVoltage = d.PowerVoltage * ((m_protocolVersion >= 4) ? 0.2 : 0.1);
            m_pumpVoltage = d.PumpVoltage * ((m_protocolVersion >= 4) ? 0.2 : 0.1);
            break;
        }
        case ReadCommand::ID_3:
        {
            ReceivePacket::Data::DiffParameters::ID_3 d = p.data.DiffParams.ID3Data;
            m_throttle = d.Throttle;
            m_pressure = (uint32_t)d.Pressure * 2;
            break;
        }
        case ReadCommand::ID_4:
        {
            ReceivePacket::Data::DiffParameters::ID_4 d = p.data.DiffParams.ID4Data;
            m_current = d.Current * 0.1;
            m_thrust = ((d.ThrustH << 8) + d.ThrustL) * 0.1;
            break;
        }
        case ReadCommand::ID_5:
        {
            ReceivePacket::Data::DiffParameters::ID_5 d = p.data.DiffParams.ID5Data;
            m_ignPumpVoltage = d.IgnPumpVoltage * 2 * 0.01;
            m_acceleration = d.CurveINC;
            m_deceleration = d.CurveDEC;
            break;
        }
        case ReadCommand::ID_6:
        {
            ReceivePacket::Data::DiffParameters::ID_6 d = p.data.DiffParams.ID6Data;
            m_maxRPM = (uint32_t)d.MaxRPM * 1000;
            m_protocolVersion = d.ProtocolVersion;
            m_maxPumpVoltage = d.MaxPumpVoltage * ((m_protocolVersion >= 4) ? 0.2 : 0.1);
            m_updateRate = (DataUpdateRate)d.SRate;
            break;
        }
        case ReadCommand::ID_7:
        {
            ReceivePacket::Data::DiffParameters::ID_7 d = p.data.DiffParams.ID7Data;
            m_flowRate = d.FlowRate * 0.01;
            m_flowTotal = (((uint16_t)d.FlowTotalH << 6) + d.FlowTotalL) * 0.1;
            break;
        }
        case ReadCommand::ID_8:
        {
            ReceivePacket::Data::DiffParameters::ID_8 d = p.data.DiffParams.ID8Data;
            m_idleRPM = (uint32_t)d.IdleRPM * 1000;
            m_esr = (ESR)d.ESR;
            m_scl = (SCL)d.SCL;
            m_startupTime = (((uint32_t)d.StartupTimeH << 8) + d.StartupTimeL) * 100;
            break;
        }
        case ReadCommand::ID_9:
        {
            ReceivePacket::Data::DiffParameters::ID_9 d = p.data.DiffParams.ID9Data;
            m_ecuTemperature = (int16_t)d.ECUTemperature - 50;
            break;
        }
    }
}

uint8_t ZKTurbine::crc8(const uint8_t *puchMsg, uint8_t crc_len, uint8_t seed) const
{
    uint8_t k, crc8 = seed;
    for(uint8_t i = 0; i < crc_len; i++)
    {
        k = puchMsg[i] ^ crc8;
        crc8 = 0;
        if (k & 0x01) crc8 ^= 0x5e;
        if (k & 0x02) crc8 ^= 0xbc;
        if (k & 0x04) crc8 ^= 0x61;
        if (k & 0x08) crc8 ^= 0xc2;
        if (k & 0x10) crc8 ^= 0x9d;
        if (k & 0x20) crc8 ^= 0x23;
        if (k & 0x40) crc8 ^= 0x46;
        if (k & 0x80) crc8 ^= 0x8c;
    }
    return crc8;
}

void ZKTurbine::sendTelemetry()
{
    internal_combustion_engine_status_s efi;
    memset(&efi, 0, sizeof(efi));

    uint32_t errors = 0;

//    NoError = 0,                                ///< Нет ошибок
//    TimeOut = 1,                                ///< Время истекло
//    VoltageLow = 2,                             ///< Низкое напряжение
//    GlowplugFailure = 3,                        ///< Ошибка свечи накаливания
//    PumpFailure = 4,                            ///< Ошибка насоса
//    StarterFailure = 5,                         ///< Ошибка стартера
//    RPMLow = 6,                                 ///< Низкие оборосты двигателя
//    RPMInstability = 7,                         ///< Нестабильная скорость вращения двигателя
//    ExhaustTemperatureIsHigh = 8,               ///< Высокая температура выхлопных газов
//    ExhaustTemperatureIsLow = 9,                ///< Низкая температура выхлопных газов
//    ExhaustGasTemperatureSensorFailure = 10,    ///< Ошибка датчика температуры выхлопных газов
//    IgnitionValveFailure = 11,                  ///< Ошибка клапана зажигания
//    MainValveFailure = 12,                      ///< Ошибка главного клапана
//    LossOfControlSignal = 13,                   ///< Потеря управляющего сигнала
//    StarterControllerTemperatureIsHigh = 14,    ///< Высокая температура контроллера запуска
//    PumpControllerTemperatureIsHigh = 15,       ///< Высокая температура контроллера насоса
//    ClutchFailure = 16,                         ///< Ошибка сцепления (схватывания)
//    CurrentOverload = 18,                       ///< Перегрузка по току
//    EngineOffline = 19                          ///< Потеря связи

//    1. Флаги ошибок датчиков и общие сбои
// FLAG_GENERAL_ERROR (1) — Общая (неспецифицированная) ошибка ДВС.
// FLAG_CRANKSHAFT_SENSOR_ERROR_SUPPORTED (2) — Флаг-индикатор: показывает, поддерживает ли ECU диагностику датчика коленвала.
// FLAG_CRANKSHAFT_SENSOR_ERROR (4) — Ошибка/сбой датчика положения коленчатого вала.
//    2. Флаги контроля температуры (Охл. жидкость / Выхлоп)
// FLAG_TEMPERATURE_SUPPORTED (8) — Поддерживается ли мониторинг температуры.
// FLAG_TEMPERATURE_BELOW_NOMINAL (16) — Температура двигателя ниже номинальной (мотор не прогрет).
// FLAG_TEMPERATURE_ABOVE_NOMINAL (32) — Температура выше номинальной (предупреждение о перегреве).
// FLAG_TEMPERATURE_OVERHEATING (64) — Критический перегрев двигателя.
// FLAG_TEMPERATURE_EGT_ABOVE_NOMINAL (128) — Превышение температуры выхлопных газов (EGT).
//    3. Флаги давления топлива
// FLAG_FUEL_PRESSURE_SUPPORTED (256) — Поддерживается ли мониторинг давления топлива.
// FLAG_FUEL_PRESSURE_BELOW_NOMINAL (512) — Низкое давление топлива (опасность обеднения смеси).
// FLAG_FUEL_PRESSURE_ABOVE_NOMINAL (1024) — Слишком высокое давление топлива.
//    4. Детонация и пропуски зажигания
// FLAG_DETONATION_SUPPORTED (2048) — Поддерживается ли датчик детонации.
// FLAG_DETONATION_OBSERVED (4096) — Обнаружена детонация в цилиндрах.
// FLAG_MISFIRE_SUPPORTED (8192) — Поддерживается ли определение пропусков зажигания.
// FLAG_MISFIRE_OBSERVED (16384) — Зафиксирован пропуск зажигания (misfire).
//    5. Флаги давления масла
// FLAG_OIL_PRESSURE_SUPPORTED (32768) — Поддерживается ли мониторинг давления масла.
// FLAG_OIL_PRESSURE_BELOW_NOMINAL (65536) — Низкое давление масла (опасно для двигателя).
// FLAG_OIL_PRESSURE_ABOVE_NOMINAL (131072) — Избыточное давление масла.
//    6. Металлическая стружка (Debris) в масле
// FLAG_DEBRIS_SUPPORTED (262144) — Поддерживается ли магнитный датчик стружки.
// FLAG_DEBRIS_DETECTED (524288) — В масле обнаружена металлическая стружка (индикатор разрушения мотора).

    // ТУДУ: пересмотреть флаги!!! Сделано по интуиции
    errors |= internal_combustion_engine_status_s::FLAG_TEMPERATURE_SUPPORTED;
    if (m_error == ErrorCode::ExhaustTemperatureIsLow) errors |= internal_combustion_engine_status_s::FLAG_TEMPERATURE_BELOW_NOMINAL;
	if (m_error == ErrorCode::ExhaustTemperatureIsHigh) errors |= internal_combustion_engine_status_s::FLAG_TEMPERATURE_ABOVE_NOMINAL;
	if (m_error == ErrorCode::ExhaustGasTemperatureSensorFailure) errors |= internal_combustion_engine_status_s::FLAG_TEMPERATURE_OVERHEATING;
	if (m_error == ErrorCode::PumpControllerTemperatureIsHigh ||
        m_error == ErrorCode::StarterControllerTemperatureIsHigh) errors |= internal_combustion_engine_status_s::FLAG_TEMPERATURE_EGT_ABOVE_NOMINAL;

	errors |= internal_combustion_engine_status_s::FLAG_FUEL_PRESSURE_SUPPORTED;
	if (m_error == ErrorCode::PumpFailure ||
        m_error == ErrorCode::PumpControllerTemperatureIsHigh) errors |= internal_combustion_engine_status_s::FLAG_FUEL_PRESSURE_BELOW_NOMINAL;

	errors |= internal_combustion_engine_status_s::FLAG_DETONATION_SUPPORTED;
	if (m_error == ErrorCode::GlowplugFailure ||
        m_error == ErrorCode::StarterFailure) errors |= internal_combustion_engine_status_s::FLAG_DETONATION_OBSERVED;

	errors |= internal_combustion_engine_status_s::FLAG_MISFIRE_SUPPORTED;
	if (m_error == ErrorCode::ClutchFailure ||
        m_error == ErrorCode::StarterFailure) errors |= internal_combustion_engine_status_s::FLAG_MISFIRE_OBSERVED;

	errors |= internal_combustion_engine_status_s::FLAG_OIL_PRESSURE_SUPPORTED;
	if (m_error == ErrorCode::IgnitionValveFailure ||
        m_error == ErrorCode::MainValveFailure) errors |= internal_combustion_engine_status_s::FLAG_OIL_PRESSURE_BELOW_NOMINAL;

    if (m_error != ErrorCode::NoError && errors == 0)
        errors |= internal_combustion_engine_status_s::FLAG_GENERAL_ERROR;

	// Заполняем поля, которые подходят под параметры турбины:
    efi.timestamp                           = hrt_absolute_time();    // Обязательный системный таймштамп PX4
	efi.flags                               = errors;
	efi.engine_speed_rpm                    = static_cast<float>(m_rpm);       // Обороты турбины (RPM)
	efi.spark_dwell_time_ms                 = 0;
	efi.atmospheric_pressure_kpa            = 0;
	efi.intake_manifold_pressure_kpa        = 0;
	efi.intake_manifold_temperature         = 0;
	efi.coolant_temperature                 = 0;
	efi.oil_pressure                        = m_pressure / 1000.0;
	efi.oil_temperature                     = 0;
	efi.fuel_pressure                       = 0;
	efi.fuel_consumption_rate_cm3pm         = m_flowRate * 1000;
	efi.estimated_consumed_fuel_volume_cm3  = m_flowTotal * 1000;
	efi.ignition_timing_deg                 = 0;
	efi.injection_time_ms                   = 0;
	efi.cylinder_head_temperature           = 0;
	efi.exhaust_gas_temperature             = m_exhTemperature;
	efi.lambda_coefficient                  = 0;
//	efi.pid_idle_rpm_integral
	efi.state                               = (uint8_t)m_state;
                                              //(m_error != ErrorCode::NoError) ? internal_combustion_engine_status_s::STATE_FAULT :
                                              //(m_state == EngineStatusCode::Stop) ? internal_combustion_engine_status_s::STATE_STOPPED :
                                              //internal_combustion_engine_status_s::STATE_RUNNING;
	efi.substate                            = (!_is_armed) ? internal_combustion_engine_status_s::SUBSTATE_REST :
                                              (_is_work) ? internal_combustion_engine_status_s::SUBSTATE_RUN :
                                              internal_combustion_engine_status_s::SUBSTATE_IDLE;
	efi.engine_load_percent                 = (m_maxRPM == 0) ? 0 : static_cast<uint8_t>(m_rpm * 100 / m_maxRPM);
	efi.throttle_position_percent           = m_setThrottle / 10;
	efi.ecu_index                           = 0;
	efi.spark_plug_usage                    = (m_error == ErrorCode::MainValveFailure) ? internal_combustion_engine_status_s::SPARK_PLUG_SECOND_ACTIVE :
                                              (m_error == ErrorCode::IgnitionValveFailure) ? internal_combustion_engine_status_s::SPARK_PLUG_FIRST_ACTIVE :
                                              internal_combustion_engine_status_s::SPARK_PLUG_BOTH_ACTIVE;

    // Код из нашего ardupilot (CarsPilot)
//        internal_state.last_updated_ms                      = AP_HAL::millis();
//        internal_state.engine_state                         = (m_error != ErrorCode::NoError) ? Engine_State::FAULT :
//                                                              (m_state == EngineStatusCode::Stop) ? Engine_State::STOPPED : Engine_State::RUNNING;
//        internal_state.general_error                        = (m_error != ErrorCode::NoError);
//        internal_state.crankshaft_sensor_status             = Crankshaft_Sensor_Status::NOT_SUPPORTED;
//        internal_state.temperature_status                   = (m_error == ErrorCode::ExhaustTemperatureIsHigh) ? Temperature_Status::ABOVE_NOMINAL :
//                                                              (m_error == ErrorCode::PumpControllerTemperatureIsHigh ||
//                                                               m_error == ErrorCode::StarterControllerTemperatureIsHigh) ? Temperature_Status::EGT_ABOVE_NOMINAL :
//                                                              (m_error == ErrorCode::ExhaustTemperatureIsLow) ? Temperature_Status::BELOW_NOMINAL :
//                                                              (m_error == ErrorCode::ExhaustGasTemperatureSensorFailure) ? Temperature_Status::OVERHEATING : Temperature_Status::OK;
//        internal_state.fuel_pressure_status                 = (m_error == ErrorCode::PumpFailure ||
//                                                               m_error == ErrorCode::PumpControllerTemperatureIsHigh) ? Fuel_Pressure_Status::BELOW_NOMINAL : Fuel_Pressure_Status::OK;
//        internal_state.oil_pressure_status                  = (m_error == ErrorCode::IgnitionValveFailure ||
//                                                               m_error == ErrorCode::MainValveFailure) ? Oil_Pressure_Status::BELOW_NOMINAL : Oil_Pressure_Status::OK;
//        internal_state.detonation_status                    = (m_error == ErrorCode::GlowplugFailure ||
//                                                               m_error == ErrorCode::StarterFailure) ? Detonation_Status::OBSERVED : Detonation_Status::NOT_OBSERVED;
//        internal_state.misfire_status                       = (m_error == ErrorCode::ClutchFailure ||
//                                                               m_error == ErrorCode::StarterFailure) ? Misfire_Status::OBSERVED : Misfire_Status::NOT_OBSERVED;
//        internal_state.debris_status                        = Debris_Status::NOT_SUPPORTED;
//        internal_state.engine_load_percent                  = (m_maxRPM == 0) ? 0 : static_cast<uint8_t>(m_rpm * 100 / m_maxRPM);
//        internal_state.engine_speed_rpm                     = m_rpm;
//        internal_state.spark_dwell_time_ms                  = 0;
//        internal_state.atmospheric_pressure_kpa             = 0;
//        internal_state.intake_manifold_pressure_kpa         = 0;
//        internal_state.intake_manifold_temperature          = 0;
//        internal_state.coolant_temperature                  = 0;
//        internal_state.oil_pressure                         = m_pressure / 1000.0;
//        internal_state.oil_temperature                      = 0;
//        internal_state.fuel_pressure                        = 0;
//        internal_state.fuel_consumption_rate_cm3pm          = m_flowRate / 1000;
//        internal_state.estimated_consumed_fuel_volume_cm3   = m_flowTotal / 1000;
//        internal_state.throttle_position_percent            = m_setThrottle / 10;
//        internal_state.ecu_index                            = 0;
//        internal_state.spark_plug_usage                     = (m_error == ErrorCode::MainValveFailure) ? Spark_Plug_Usage::SECOND_ACTIVE :
//                                                              (m_error == ErrorCode::IgnitionValveFailure) ? Spark_Plug_Usage::FIRST_ACTIVE : Spark_Plug_Usage::BOTH_ACTIVE;
//        internal_state.cylinder_status.cylinder_head_temperature    = 0;
//        internal_state.cylinder_status.exhaust_gas_temperature      = C_TO_KELVIN(m_exhTemperature);
//        internal_state.cylinder_status.ignition_timing_deg          = 0;
//        internal_state.cylinder_status.injection_time_ms            = 0;
//        internal_state.cylinder_status.lambda_coefficient           = 0;
//        internal_state.ignition_voltage                     = m_ignPumpVoltage;
//        internal_state.throttle_out                         = m_throttle;
//        internal_state.pt_compensation                      = 0;

	_efi_status_pub.publish(efi); // Публикуем в uORB. Модуль MAVLink подхватит это автоматически!

}

void ZKTurbine::closePort()
{
    if (_fd >= 0) {
        if (close(_fd) == 0) {
            _fd = -1;
            PX4_INFO("Port %s closed successfully.", _port);
        }
        else
            PX4_ERR("Close port %s error: %d.", _port, errno);
    }
}

void ZKTurbine::sendServo(int32_t num, float val)
{
    if (num == -1) return;

    actuator_servos_s msg{};
    msg.timestamp = hrt_absolute_time();
    for (int i = 0;i < actuator_servos_s::NUM_CONTROLS;i++)
        msg.control[i] = (i == num) ? val : NAN;
    _actuator_servos_pub.publish(msg);
}

int ZKTurbine::task_spawn(int argc, char *argv[])
{
    char *port = nullptr;

    if (argc > 1)
    {
        int ch;
        while ((ch = getopt(argc, argv, "d:")) != EOF)
        {
            switch (ch)
            {
                case 'd':   port = optarg;  break;
                default:                    break;
            }
        }
    }
    optind = 0;

    if (port == nullptr || strlen(port) == 0) {
        PX4_ERR("Empty port name");
        return PX4_ERROR;
    }

    ZKTurbine *instance = new ZKTurbine(port);

    if (!instance) {
        PX4_ERR("Alloc failed");
        return PX4_ERROR;
    }

    desc.object.store(instance);

    int task_id = px4_task_spawn_cmd(
        "zk_turbine_thread",                // Имя потока в ОС
        SCHED_DEFAULT,                      // Планировщик
        SCHED_PRIORITY_DEFAULT,             // Приоритет драйвера
        2000,                               // Размер стека в байтах
        &ZKTurbine::task_main_trampoline,   // Точка входа
        (char *const *)argv
    );

    if (task_id < 0) {
        PX4_ERR("Task spawn failed");
        desc.object.store(nullptr);
        delete instance;
        return PX4_ERROR;
    }

    desc.task_id = task_id;

    return PX4_OK;
}

int ZKTurbine::custom_command(int argc, char *argv[])
{
	return print_usage("Unknown command"); // Если команда не распознана, возвращаем вызов справки
}

int ZKTurbine::print_usage(const char *reason)
{
    if (reason) PX4_WARN("%s", reason);
    PRINT_MODULE_DESCRIPTION("ZK Turbine Driver");
    PRINT_MODULE_USAGE_NAME("zk_turbine", "driver");
    PRINT_MODULE_USAGE_COMMAND_DESCR("start", "Start driver");
    PRINT_MODULE_USAGE_ARG("<port>", "UART device port (e.g. /dev/ttyS3)", true);
    return 0;
}

extern "C" __EXPORT int zk_turbine_main(int argc, char *argv[]);

int zk_turbine_main(int argc, char *argv[])
{
    return ModuleBase::main(ZKTurbine::desc, argc, argv);
}
