#ifndef WH_STATUS_HPP
#define WH_STATUS_HPP

#include <uORB/topics/wh_status.h>

class MavlinkStreamWHStatus : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamWHStatus(mavlink); }

	static constexpr const char *get_name_static() { return "WH_STATUS"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_WH_STATUS; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _sub.advertised() ? (MAVLINK_MSG_ID_WH_STATUS_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES) : 0;
	}

private:
	explicit MavlinkStreamWHStatus(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _sub{ORB_ID(wh_status)};

	bool send() override
	{
		wh_status_s data{};

		if (_sub.update(&data)) {
			mavlink_wh_status_t msg{};
			msg.timestamp = data.timestamp;
			msg.last_change_us = data.last_change_us;
			msg.wh_state = data.wh_state;
			msg.ndc_state = data.ndc_state;

			mavlink_msg_wh_status_send_struct(_mavlink->get_channel(), &msg);
			return true;
		}

		return false;
	}
};

//#define MAVLINK_EXTENSION_STREAMS create_stream_list_item<MavlinkStreamWHStatus>(),

#endif // WH_STATUS_HPP
