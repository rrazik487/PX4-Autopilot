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


/**
 * @file NnControlStartupTest.cpp
 *
 * The observation check runs on every cycle from the first one, before any of the
 * three observation topics has necessarily published. The caches it reads start
 * empty, so that first check reports a missing position instead of reading whatever
 * the memory held.
 */

#include <gtest/gtest.h>
#include <cstring>
#include <new>

#include "mc_nn_control.hpp"

#include <drivers/drv_hrt.h>
#include <hrt_work.h>
#include <parameters/param.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/time.h>
#include <uORB/Publication.hpp>

class NnControlStartupTestPeer
{
public:
	static nn_control::ObservationFault checkObservations(MulticopterNeuralNetworkControl &module)
	{
		module.CheckObservations();
		return module._observation_fault;
	}

	// Ready to fly on external setpoints, without the commander or motor limits
	static bool prepare(MulticopterNeuralNetworkControl &module, int8_t mode_id)
	{
		module._sent_mode_registration = true;
		module._arming_check_id = 0;
		module._mode_id = mode_id;
		module._mapping_valid = true;
		module._param_mc_nn_manl_ctrl.set(false);
		return module.InitializeNetwork() == PX4_OK;
	}

	static void run(MulticopterNeuralNetworkControl &module)
	{
		module.Run();
		module.ScheduleClear();
	}

	static bool networkRan(const MulticopterNeuralNetworkControl &module) { return module._have_last_command; }

	static matrix::Vector3f target(const MulticopterNeuralNetworkControl &module)
	{
		return matrix::Vector3f(module._trajectory_setpoint.position);
	}
};

class NnControlStartupTestEnvironment : public ::testing::Environment
{
public:
	void TearDown() override
	{
		px4::WorkQueueManagerStop();
	}
};

static const auto *global_env = ::testing::AddGlobalTestEnvironment(new NnControlStartupTestEnvironment());

class NnControlStartupTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		static bool work_queue_started = false;

		if (!work_queue_started) {
			// The module is a scheduled work item, so its construction needs the work
			// queue manager, and the manager's timer lock needs hrt_init() first
			hrt_init();
			hrt_work_queue_init();
			ASSERT_EQ(px4::WorkQueueManagerStart(), 0);
			work_queue_started = true;
		}

		param_control_autosave(false);
	}
};

TEST_F(NnControlStartupTest, nothingPublishedIsReportedAsPositionInvalid)
{
	// The module as it is right after construction, before init() and before any of
	// the observation topics has published. Its storage is filled beforehand so the
	// outcome does not depend on what the stack happened to hold, which is how the
	// caches were read before they were initialised.
	alignas(MulticopterNeuralNetworkControl) static unsigned char storage[sizeof(MulticopterNeuralNetworkControl)];
	memset(storage, 0xff, sizeof(storage));
	MulticopterNeuralNetworkControl *module = new (storage) MulticopterNeuralNetworkControl();

	EXPECT_EQ(NnControlStartupTestPeer::checkObservations(*module), nn_control::ObservationFault::PositionInvalid);

	module->~MulticopterNeuralNetworkControl();
}

class NnControlTargetTest : public NnControlStartupTest
{
protected:
	static constexpr uint8_t NEURAL = vehicle_status_s::NAVIGATION_STATE_EXTERNAL1;
	static constexpr uint8_t OTHER = vehicle_status_s::NAVIGATION_STATE_POSCTL;

	void SetUp() override
	{
		NnControlStartupTest::SetUp();

		if (!_module) {
			// The operators of the network can only be registered once per process
			_module = new MulticopterNeuralNetworkControl();
			ASSERT_TRUE(NnControlStartupTestPeer::prepare(*_module, NEURAL));

			// The observations need a time stamp other than 0, where the lockstep clock starts. Set
			// once the module has its work queue, creating that sleeps.
			const timespec one_second{1, 0};
			ASSERT_EQ(px4_clock_settime(CLOCK_MONOTONIC, &one_second), 0);
		}
	}

	static void TearDownTestSuite()
	{
		// Stopping the work queues sleeps too, which only returns while the clock is not set
		const timespec unset{};
		px4_clock_settime(CLOCK_MONOTONIC, &unset);

		delete _module;
		_module = nullptr;
	}

	// One cycle on fresh observations, returns the position the network was given as target
	matrix::Vector3f fly(uint8_t nav_state, const matrix::Vector3f &position)
	{
		vehicle_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.nav_state = nav_state;
		_status_pub.publish(status);

		vehicle_local_position_s local_position{};
		local_position.timestamp = hrt_absolute_time();
		local_position.xy_valid = local_position.z_valid = true;
		local_position.v_xy_valid = local_position.v_z_valid = true;
		local_position.x = position(0);
		local_position.y = position(1);
		local_position.z = position(2);
		_position_pub.publish(local_position);

		vehicle_attitude_s attitude{};
		attitude.timestamp = hrt_absolute_time();
		attitude.q[0] = 1.f;
		_attitude_pub.publish(attitude);

		vehicle_angular_velocity_s angular_velocity{};
		angular_velocity.timestamp = angular_velocity.timestamp_sample = hrt_absolute_time();
		_angular_velocity_pub.publish(angular_velocity);

		NnControlStartupTestPeer::run(*_module);
		EXPECT_EQ(NnControlStartupTestPeer::networkRan(*_module), nav_state == NEURAL);
		return NnControlStartupTestPeer::target(*_module);
	}

	void publishSetpoint(const matrix::Vector3f &position)
	{
		trajectory_setpoint_s setpoint{};
		setpoint.timestamp = hrt_absolute_time();
		position.copyTo(setpoint.position);
		_setpoint_pub.publish(setpoint);
	}

	static MulticopterNeuralNetworkControl *_module;
	uORB::Publication<vehicle_status_s> _status_pub{ORB_ID(vehicle_status)};
	uORB::Publication<vehicle_local_position_s> _position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_attitude_s> _attitude_pub{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_angular_velocity_s> _angular_velocity_pub{ORB_ID(vehicle_angular_velocity)};
	uORB::Publication<trajectory_setpoint_s> _setpoint_pub{ORB_ID(trajectory_setpoint)};
};

MulticopterNeuralNetworkControl *NnControlTargetTest::_module{nullptr};

TEST_F(NnControlTargetTest, entryHoldsCurrentPosition)
{
	const matrix::Vector3f before{2.f, 3.f, -4.f};
	const matrix::Vector3f entry{8.f, 3.f, -6.f};

	fly(OTHER, before);
	EXPECT_EQ(fly(NEURAL, entry), entry);

	// Drifting away does not move the target
	EXPECT_EQ(fly(NEURAL, before), entry);
}

TEST_F(NnControlTargetTest, reentryDropsTargetOfPreviousSession)
{
	const matrix::Vector3f target{10.f, 20.f, -10.f};
	const matrix::Vector3f entry{1.f, 2.f, -3.f};

	fly(OTHER, entry);
	fly(NEURAL, entry);
	publishSetpoint(target);
	EXPECT_EQ(fly(NEURAL, entry), target);

	fly(OTHER, entry);
	EXPECT_EQ(fly(NEURAL, entry), entry);
}

TEST_F(NnControlTargetTest, onlySetpointsSentAfterEntryAreFollowed)
{
	const matrix::Vector3f target{10.f, 20.f, -10.f};
	const matrix::Vector3f entry{1.f, 2.f, -3.f};

	fly(OTHER, entry);
	publishSetpoint(target);
	EXPECT_EQ(fly(NEURAL, entry), entry);

	publishSetpoint(target);
	EXPECT_EQ(fly(NEURAL, entry), target);
}
