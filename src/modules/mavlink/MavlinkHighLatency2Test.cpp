/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>

#include <mathlib/mathlib.h>
#include <matrix/math.hpp>
#include <uORB/PublicationMulti.hpp>
#define DEFINE_GET_PX4_CUSTOM_MODE
#include <commander/px4_custom_mode.h>
#include <mavlink.h>

#include "mavlink_simple_analyzer.h"
#include "mavlink_stream.h"

using namespace time_literals;

// Always allow transmission, and capture the outgoing struct without starting
// a MAVLink task or opening a socket.
class Mavlink
{
public:
	bool should_transmit() const { return true; }
	unsigned get_system_type() const { return MAV_TYPE_QUADROTOR; }
	mavlink_channel_t get_channel() const { return MAVLINK_COMM_0; }
};

MavlinkStream::MavlinkStream(Mavlink *mavlink) : _mavlink(mavlink) {}

static mavlink_high_latency2_t sent;
static int sent_count;

static void mavlink_msg_high_latency2_send_struct(mavlink_channel_t, const mavlink_high_latency2_t *msg)
{
	sent = *msg;
	++sent_count;
}

#include "streams/HIGH_LATENCY2.hpp"

// update_data() is protected: expose it.
class StreamAccess : public MavlinkStream
{
public:
	using MavlinkStream::update_data;
};

class MavlinkHighLatency2Test : public ::testing::Test
{
protected:
	void SetUp() override
	{
		// The analyzers only count samples once the measured update rate is above 1 Hz.
		update_data();
		update_data();
	}

	void update_data()
	{
		px4_usleep(1000);
		(_stream.get()->* &StreamAccess::update_data)();
	}

	void publish_batteries(bool connected_0, float remaining_0, bool connected_1, float remaining_1)
	{
		battery_status_s battery{};
		battery.timestamp = hrt_absolute_time();
		battery.connected = connected_0;
		battery.remaining = remaining_0;
		ASSERT_TRUE(_battery_0_pub.publish(battery));

		battery.connected = connected_1;
		battery.remaining = remaining_1;
		ASSERT_TRUE(_battery_1_pub.publish(battery));
		update_data();
	}

	int8_t send_and_get_battery()
	{
		sent_count = 0;
		EXPECT_TRUE(_stream->request_message());
		EXPECT_EQ(sent_count, 1);
		return sent.battery;
	}

	Mavlink _transport;
	std::unique_ptr<MavlinkStream> _stream{MavlinkStreamHighLatency2::new_instance(&_transport)};
	// Static so that every test publishes to instances 0 and 1.
	static uORB::PublicationMulti<battery_status_s> _battery_0_pub;
	static uORB::PublicationMulti<battery_status_s> _battery_1_pub;
	uORB::Publication<vehicle_air_data_s> _air_data_pub{ORB_ID(vehicle_air_data)};
};

uORB::PublicationMulti<battery_status_s> MavlinkHighLatency2Test::_battery_0_pub{ORB_ID(battery_status)};
uORB::PublicationMulti<battery_status_s> MavlinkHighLatency2Test::_battery_1_pub{ORB_ID(battery_status)};

TEST_F(MavlinkHighLatency2Test, LowestConnectedBatteryIsReported)
{
	publish_batteries(true, 0.5f, true, 0.75f);
	EXPECT_EQ(send_and_get_battery(), 50);

	publish_batteries(true, 0.75f, true, 0.5f);
	EXPECT_EQ(send_and_get_battery(), 50);
}

TEST_F(MavlinkHighLatency2Test, DisconnectedFirstBatteryIsSkipped)
{
	publish_batteries(false, 0.f, true, 0.75f);
	EXPECT_EQ(send_and_get_battery(), 75);

	publish_batteries(false, 1.f, true, 0.75f);
	EXPECT_EQ(send_and_get_battery(), 75);
}

TEST_F(MavlinkHighLatency2Test, NoConnectedBatteryIsUnavailable)
{
	publish_batteries(false, 0.5f, false, 0.5f);
	EXPECT_EQ(send_and_get_battery(), -1);
}

TEST_F(MavlinkHighLatency2Test, NoNewBatterySampleIsUnavailable)
{
	publish_batteries(true, 0.75f, true, 0.8f);
	EXPECT_EQ(send_and_get_battery(), 75);

	// Another topic triggers the next message.
	vehicle_air_data_s air_data{};
	air_data.timestamp = hrt_absolute_time();
	air_data.ambient_temperature = 20.f;
	ASSERT_TRUE(_air_data_pub.publish(air_data));
	update_data();
	EXPECT_EQ(send_and_get_battery(), -1);
}
