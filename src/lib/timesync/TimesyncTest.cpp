#include <gtest/gtest.h>

#include "Timesync.hpp"

#include <algorithm>
#include <cmath>

namespace
{
// A known clock offset, not an offset inferred from a flight recording.
constexpr int64_t kEpochOffsetUs = -1'600'000'000'000'000LL;

void sample(Timesync &filter, uint64_t now_us, int64_t offset_us, uint64_t rtt_us = 0)
{
	const int64_t remote_us = static_cast<int64_t>(now_us - rtt_us / 2) - offset_us;
	filter.update(now_us, remote_us * 1000, static_cast<int64_t>(now_us - rtt_us) * 1000);
}

int64_t clockOffset(uint64_t elapsed_us)
{
	// -500 us/s of drift, representative in scale only; not a fitted correction.
	return kEpochOffsetUs - static_cast<int64_t>(elapsed_us / 2000);
}

void train(Timesync &filter, uint64_t &now_us, uint64_t period_us = 10'000)
{
	for (unsigned i = 0; i < CONVERGENCE_WINDOW; ++i) {
		now_us += period_us;
		sample(filter, now_us, clockOffset(now_us));
	}

	ASSERT_TRUE(filter.sync_converged());
}
}

TEST(TimesyncTest, ConstantOffset)
{
	Timesync filter;

	for (uint64_t i = 1; i <= CONVERGENCE_WINDOW; ++i) {
		sample(filter, i * 10'000, kEpochOffsetUs);
	}

	EXPECT_TRUE(filter.sync_converged());
	EXPECT_EQ(filter.offset(), kEpochOffsetUs);
}

TEST(TimesyncTest, StartupToOperationalCadence)
{
	Timesync filter;
	uint64_t now_us = 0;
	train(filter, now_us);
	double maximum_error_us = 0;

	for (unsigned i = 0; i < 200; ++i) {
		now_us += 1'000'000;
		sample(filter, now_us, clockOffset(now_us));
		maximum_error_us = std::max(maximum_error_us,
					   std::abs(static_cast<double>(filter.offset() - clockOffset(now_us))));
	}

	// Regression tolerance for this noise-free clock, not an operational limit.
	RecordProperty("maximum_error_us", std::to_string(maximum_error_us));
	EXPECT_LT(maximum_error_us, 500);
}

TEST(TimesyncTest, FixedCadenceRemainsEquivalentToPerSampleFilter)
{
	Timesync filter;
	uint64_t now_us = 0;
	double estimate = 0;
	double skew_per_sample = 0;

	for (unsigned i = 0; i < 700; ++i) {
		now_us += 10'000;
		const int64_t observation = clockOffset(now_us);
		sample(filter, now_us, observation);

		if (i == 0) {
			estimate = observation;

		} else {
			const double p = i < CONVERGENCE_WINDOW
					 ? 1.0 - std::exp(0.5 * (1.0 - 1.0 / (1.0 - static_cast<double>(i) / CONVERGENCE_WINDOW)))
					 : 1.0;
			const double a = p * ALPHA_GAIN_FINAL + (1.0 - p) * ALPHA_GAIN_INITIAL;
			const double b = p * BETA_GAIN_FINAL + (1.0 - p) * BETA_GAIN_INITIAL;
			const double previous = estimate;
			estimate = a * observation + (1.0 - a) * (estimate + skew_per_sample);
			skew_per_sample = b * (estimate - previous) + (1.0 - b) * skew_per_sample;
		}

		EXPECT_NEAR(filter.offset(), estimate, 4);
	}
}

TEST(TimesyncTest, OperationalToFastCadence)
{
	Timesync filter;
	uint64_t now_us = 0;
	train(filter, now_us, 1'000'000);

	for (unsigned i = 0; i < 200; ++i) {
		now_us += 10'000;
		sample(filter, now_us, clockOffset(now_us));
		ASSERT_LT(std::abs(filter.offset() - clockOffset(now_us)), 500);
	}
}

TEST(TimesyncTest, CadenceChangeWithBoundedObservationNoise)
{
	Timesync filter;
	uint64_t now_us = 0;
	const int64_t noise_us[] {40, -50, 10};

	for (unsigned i = 0; i < 700; ++i) {
		now_us += i < 500 ? 10'000 : 1'000'000;
		sample(filter, now_us, clockOffset(now_us) + noise_us[i % 3]);

		if (i >= 500) {
			ASSERT_LT(std::abs(filter.offset() - clockOffset(now_us)), 2000);
		}
	}
}

TEST(TimesyncTest, ChangingAcceptedSampleIntervals)
{
	Timesync filter;
	uint64_t now_us = 0;
	train(filter, now_us);

	for (unsigned i = 0; i < 200; ++i) {
		now_us += (i % 2 == 0) ? 200'000 : 3'000'000;
		sample(filter, now_us, clockOffset(now_us));
		ASSERT_LT(std::abs(filter.offset() - clockOffset(now_us)), 500);
	}
}

TEST(TimesyncTest, EqualOrOlderLocalTimeCannotAdvanceConvergence)
{
	Timesync filter;
	sample(filter, 100'000, kEpochOffsetUs);

	for (unsigned i = 0; i < 600; ++i) {
		sample(filter, (i % 2 == 0) ? 100'000 : 90'000, kEpochOffsetUs + 1000);
	}

	EXPECT_FALSE(filter.sync_converged());
	EXPECT_EQ(filter.offset(), kEpochOffsetUs);
}

TEST(TimesyncTest, HighRttDoesNotMoveAcceptedSampleOrigin)
{
	Timesync reference;
	Timesync with_rejected_sample;
	uint64_t now_us = 0;
	train(reference, now_us);
	uint64_t other_now_us = 0;
	train(with_rejected_sample, other_now_us);
	sample(with_rejected_sample, now_us + 400'000,
	       clockOffset(now_us + 400'000) + 20'000, MAX_RTT_SAMPLE);
	now_us += 1'000'000;
	sample(reference, now_us, clockOffset(now_us));
	sample(with_rejected_sample, now_us, clockOffset(now_us));
	EXPECT_EQ(reference.offset(), with_rejected_sample.offset());
}

TEST(TimesyncTest, ResetClearsTimeOriginAndDrift)
{
	Timesync filter;
	uint64_t now_us = 0;
	train(filter, now_us);
	filter.reset_filter();
	EXPECT_FALSE(filter.sync_converged());
	sample(filter, 100, kEpochOffsetUs + 400'000);
	EXPECT_EQ(filter.offset(), kEpochOffsetUs + 400'000);
	sample(filter, 200, kEpochOffsetUs + 400'000);
	EXPECT_EQ(filter.offset(), kEpochOffsetUs + 400'000);
}

TEST(TimesyncTest, RemoteClockStepStillResets)
{
	Timesync filter;
	uint64_t now_us = 0;
	train(filter, now_us);

	for (unsigned i = 0; i <= MAX_CONSECUTIVE_HIGH_DEVIATION; ++i) {
		now_us += 1'000'000;
		sample(filter, now_us, clockOffset(now_us) + 1'000'000);
	}

	EXPECT_FALSE(filter.sync_converged());
	now_us += 1'000'000;
	sample(filter, now_us, clockOffset(now_us) + 1'000'000);
	EXPECT_EQ(filter.offset(), clockOffset(now_us) + 1'000'000);
}

TEST(TimesyncTest, InvalidRoundTripCannotUpdateEstimate)
{
	Timesync filter;
	sample(filter, 100'000, kEpochOffsetUs);
	filter.update(200'000, 1'600'000'000'200'000'000LL, 201'000'000);
	EXPECT_EQ(filter.offset(), kEpochOffsetUs);
	EXPECT_FALSE(filter.sync_converged());
}

TEST(TimesyncTest, EpochOriginDoesNotChangeTracking)
{
	Timesync epoch_filter;
	Timesync relative_filter;
	uint64_t now_us = 0;

	for (unsigned i = 0; i < 700; ++i) {
		now_us += i < CONVERGENCE_WINDOW ? 10'000 : 1'000'000;
		const int64_t change_us = static_cast<int64_t>(now_us / 2000);
		sample(epoch_filter, now_us, kEpochOffsetUs + change_us);
		sample(relative_filter, now_us, -100'000 + change_us);
		EXPECT_EQ(epoch_filter.offset() - kEpochOffsetUs, relative_filter.offset() + 100'000);

		if (i >= CONVERGENCE_WINDOW) {
			ASSERT_LT(std::abs(epoch_filter.offset() - kEpochOffsetUs - change_us), 500);
		}
	}
}

TEST(TimesyncTest, ObservationTimeIsRoundTripMidpointNotReceiveTime)
{
	Timesync reference;
	Timesync varying_rtt;
	uint64_t midpoint_us = 0;

	for (unsigned i = 0; i < 700; ++i) {
		midpoint_us += i < CONVERGENCE_WINDOW ? 10'000 : 1'000'000;
		const uint64_t rtt_us = i % 2 ? 8'000 : 0;
		const int64_t observation_us = clockOffset(midpoint_us);
		sample(reference, midpoint_us, observation_us);
		sample(varying_rtt, midpoint_us + rtt_us / 2, observation_us, rtt_us);
		EXPECT_EQ(reference.offset(), varying_rtt.offset());
	}
}

TEST(TimesyncTest, OlderMidpointCannotUpdateEvenWhenReceiveTimeIncreases)
{
	Timesync filter;
	sample(filter, 100'000, kEpochOffsetUs);
	// Later receive time, but the observation midpoint is 98 ms, before 100 ms.
	sample(filter, 101'000, kEpochOffsetUs + 1000, 6'000);
	EXPECT_EQ(filter.offset(), kEpochOffsetUs);
	EXPECT_FALSE(filter.sync_converged());
}

TEST(TimesyncTest, DeviationRejectionDoesNotMoveAcceptedSampleOrigin)
{
	Timesync reference;
	Timesync with_rejected_sample;
	uint64_t now_us = 0;
	uint64_t other_now_us = 0;
	train(reference, now_us);
	train(with_rejected_sample, other_now_us);
	sample(with_rejected_sample, now_us + 400'000,
	       clockOffset(now_us + 400'000) + 1'000'000);
	now_us += 1'000'000;
	sample(reference, now_us, clockOffset(now_us));
	sample(with_rejected_sample, now_us, clockOffset(now_us));
	EXPECT_EQ(reference.offset(), with_rejected_sample.offset());
	EXPECT_TRUE(with_rejected_sample.sync_converged());
}

TEST(TimesyncTest, ConvergenceStillRequiresAllAcceptedSamples)
{
	Timesync filter;
	for (unsigned i = 1; i < CONVERGENCE_WINDOW; ++i) {
		sample(filter, i * 10'000, kEpochOffsetUs);
	}
	EXPECT_FALSE(filter.sync_converged());
	// Neither a duplicate nor a high-RTT observation counts as a new sample.
	sample(filter, (CONVERGENCE_WINDOW - 1) * 10'000, kEpochOffsetUs);
	sample(filter, CONVERGENCE_WINDOW * 10'000, kEpochOffsetUs, MAX_RTT_SAMPLE);
	EXPECT_FALSE(filter.sync_converged());
	sample(filter, (CONVERGENCE_WINDOW + 1) * 10'000, kEpochOffsetUs);
	EXPECT_TRUE(filter.sync_converged());
}

TEST(TimesyncTest, TimestampConversionKeepsSampleToPublicationInterval)
{
	Timesync filter;
	uint64_t now_us = 0;
	train(filter, now_us);
	const uint64_t local_publication_us = now_us;
	const uint64_t local_sample_us = now_us - 152'000;
	// The XRCE callback uses the opposite sign to convert local to remote.
	const int64_t session_offset_us = -filter.offset();
	const uint64_t wire_publication_us = static_cast<int64_t>(local_publication_us) + session_offset_us;
	const uint64_t wire_sample_us = static_cast<int64_t>(local_sample_us) + session_offset_us;
	EXPECT_EQ(wire_publication_us - wire_sample_us, 152'000);
	EXPECT_EQ(filter.sync_stamp(wire_publication_us), local_publication_us);
	EXPECT_EQ(filter.sync_stamp(wire_sample_us), local_sample_us);
}

TEST(TimesyncTest, NoisyStartupDoesNotFreezeWrongDriftAtSlowCadence)
{
	Timesync filter;
	uint64_t now_us = 0;
	// Millisecond-scale offset observations during the fast startup phase.
	// Noise ends at startup; neither the phase nor its amplitude tunes the filter.
	for (unsigned i = 0; i < CONVERGENCE_WINDOW; ++i) {
		now_us += 4'000;
		const int64_t noise_us = static_cast<int64_t>((i * 7919) % 4001) - 2000;
		sample(filter, now_us, clockOffset(now_us) + noise_us);
	}

	double maximum_error_us = 0;
	for (unsigned i = 0; i < 200; ++i) {
		now_us += 1'000'000;
		sample(filter, now_us, clockOffset(now_us));
		const double error_us = std::abs(static_cast<double>(filter.offset() - clockOffset(now_us)));
		maximum_error_us = std::max(maximum_error_us, error_us);
		if (i >= 10) {
			ASSERT_LT(error_us, 500);
		}
	}
	RecordProperty("maximum_error_us", std::to_string(maximum_error_us));
	EXPECT_LT(maximum_error_us, 5000);
}

TEST(TimesyncTest, DriftChangeAfterStartupTracksInElapsedTime)
{
	Timesync filter;
	uint64_t now_us = 0;
	for (unsigned i = 0; i < CONVERGENCE_WINDOW; ++i) {
		now_us += 10'000;
		sample(filter, now_us, kEpochOffsetUs);
	}
	const auto operational_start_us = now_us;
	double maximum_error_us = 0;
	double unit_only_offset_us = 0;
	double unit_only_rate_us_per_s = 0;
	double unit_only_maximum_error_us = 0;
	for (unsigned i = 0; i < 200; ++i) {
		now_us += 1'000'000;
		const int64_t observation = kEpochOffsetUs - static_cast<int64_t>((now_us - operational_start_us) / 2000);
		sample(filter, now_us, observation);
		const double error_us = std::abs(static_cast<double>(filter.offset() - observation));
		maximum_error_us = std::max(maximum_error_us, error_us);
		// Counterexample: fixing trend units but retaining per-update gains
		// still tracks a post-startup drift change too slowly at 1 Hz.
		const double relative_observation_us = static_cast<double>(observation - kEpochOffsetUs);
		const double innovation_us = relative_observation_us - unit_only_offset_us - unit_only_rate_us_per_s;
		unit_only_offset_us += unit_only_rate_us_per_s + ALPHA_GAIN_FINAL * innovation_us;
		unit_only_rate_us_per_s += BETA_GAIN_FINAL * ALPHA_GAIN_FINAL * innovation_us;
		unit_only_maximum_error_us = std::max(unit_only_maximum_error_us,
						   std::abs(unit_only_offset_us - relative_observation_us));
		if (i >= 30) {
			ASSERT_LT(error_us, 500);
		}
	}
	RecordProperty("maximum_error_us", std::to_string(maximum_error_us));
	RecordProperty("unit_only_maximum_error_us", std::to_string(unit_only_maximum_error_us));
	EXPECT_LT(maximum_error_us, 5000);
	EXPECT_GT(unit_only_maximum_error_us, 60'000);
}
