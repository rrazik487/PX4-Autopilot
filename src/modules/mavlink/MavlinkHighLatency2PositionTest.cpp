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

class MavlinkHighLatency2PositionTest : public ::testing::Test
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

	void publish_position_and_heading(double lat, double lon, float alt, float heading_deg)
	{
		vehicle_local_position_s local_pos{};
		local_pos.timestamp = hrt_absolute_time();
		ASSERT_TRUE(_local_pos_pub.publish(local_pos));

		vehicle_global_position_s global_pos{};
		global_pos.timestamp = hrt_absolute_time();
		global_pos.lat = lat;
		global_pos.lon = lon;
		global_pos.alt = alt;
		ASSERT_TRUE(_global_pos_pub.publish(global_pos));

		vehicle_attitude_s attitude{};
		attitude.timestamp = hrt_absolute_time();
		matrix::Quatf(matrix::Eulerf(0.f, 0.f, math::radians(heading_deg))).copyTo(attitude.q);
		ASSERT_TRUE(_attitude_pub.publish(attitude));
	}

	void publish_air_temperature()
	{
		vehicle_air_data_s air_data{};
		air_data.timestamp = hrt_absolute_time();
		air_data.ambient_temperature = 20.f;
		ASSERT_TRUE(_air_data_pub.publish(air_data));
		update_data();
	}

	bool send()
	{
		sent_count = 0;
		sent = {};
		const bool ret = _stream->request_message();
		EXPECT_EQ(sent_count, ret ? 1 : 0);
		return ret;
	}

	Mavlink _transport;
	std::unique_ptr<MavlinkStream> _stream{MavlinkStreamHighLatency2::new_instance(&_transport)};
	uORB::Publication<vehicle_local_position_s> _local_pos_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_global_position_s> _global_pos_pub{ORB_ID(vehicle_global_position)};
	uORB::Publication<vehicle_attitude_s> _attitude_pub{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_air_data_s> _air_data_pub{ORB_ID(vehicle_air_data)};
};

TEST_F(MavlinkHighLatency2PositionTest, UnrelatedUpdateKeepsPositionAndHeading)
{
	publish_position_and_heading(47.25, 11.5, 143.f, 63.f);
	ASSERT_TRUE(send());
	EXPECT_EQ(sent.latitude, 472500000);
	EXPECT_EQ(sent.longitude, 115000000);
	EXPECT_EQ(sent.altitude, 143);
	EXPECT_EQ(sent.heading, 31); // deg / 2

	publish_air_temperature();
	ASSERT_TRUE(send());
	EXPECT_EQ(sent.temperature_air, 20);
	EXPECT_EQ(sent.latitude, 472500000);
	EXPECT_EQ(sent.longitude, 115000000);
	EXPECT_EQ(sent.altitude, 143);
	EXPECT_EQ(sent.heading, 31);
}

TEST_F(MavlinkHighLatency2PositionTest, NewPositionAndHeadingAreReported)
{
	publish_position_and_heading(47.25, 11.5, 143.f, 63.f);
	ASSERT_TRUE(send());

	publish_position_and_heading(-33.5, -70.25, -20.f, 271.f);
	ASSERT_TRUE(send());
	EXPECT_EQ(sent.latitude, -335000000);
	EXPECT_EQ(sent.longitude, -702500000);
	EXPECT_EQ(sent.altitude, -20);
	EXPECT_EQ(sent.heading, 135);
}

TEST_F(MavlinkHighLatency2PositionTest, NoMessageWithoutAnyUpdate)
{
	publish_position_and_heading(47.25, 11.5, 143.f, 63.f);
	ASSERT_TRUE(send());
	EXPECT_FALSE(send());
}
