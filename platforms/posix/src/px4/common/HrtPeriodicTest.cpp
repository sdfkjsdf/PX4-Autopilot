// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <thread>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/workqueue.h>
#include <px4_platform_common/sem.h>
#include "hrt_work.h"

namespace
{
struct Timers {
	hrt_call periodic{}, independent{};
	std::atomic<unsigned> ticks{0}, completed{0}, independent_ticks{0};
	std::atomic<hrt_abstime> delay_start{0}, resumed{0};
};

void changed_period(void *arg)
{
	auto &t = *static_cast<Timers *>(arg);
	const unsigned n = ++t.ticks;

	if (n == 2) {
		t.delay_start = hrt_absolute_time();
		hrt_call_delay(&t.periodic, 10000);

	} else if (n == 3) {
		t.resumed = hrt_absolute_time();
		hrt_cancel(&t.periodic);
		++t.completed;
	}
}

void start_new_period(void *arg)
{
	auto &t = *static_cast<Timers *>(arg);
	hrt_call_every(&t.periodic, 5000, 5000, changed_period, arg);
}

void other_timer(void *arg)
{
	auto &t = *static_cast<Timers *>(arg);
	++t.independent_ticks;
}

TEST(HrtPeriodic, ExplicitPeriodChangeKeepsBothTimersRunning)
{
	// The functional test executable is separate from a running PX4 instance.
	static Timers timers;
	static const bool initialized = [] { hrt_init(); hrt_work_queue_init(); return true; }();
	ASSERT_TRUE(initialized);
	timers.ticks = timers.completed = timers.independent_ticks = 0;
	hrt_call_every(&timers.independent, 1000, 3000, other_timer, &timers);
	hrt_call_every(&timers.periodic, 2000, 3000, start_new_period, &timers);
	const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(3);

	while (!timers.completed && std::chrono::steady_clock::now() < limit) {
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
	}

	const unsigned before = timers.independent_ticks;
	while (timers.independent_ticks < before + 5 && std::chrono::steady_clock::now() < limit) {
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
	}

	hrt_cancel(&timers.periodic);
	hrt_cancel(&timers.independent);
	EXPECT_EQ(1u, timers.completed.load());
	EXPECT_EQ(3u, timers.ticks.load());
	EXPECT_GE(timers.resumed.load() - timers.delay_start.load(), 10000u);
	EXPECT_GT(timers.independent_ticks.load(), before);
}
} // namespace
