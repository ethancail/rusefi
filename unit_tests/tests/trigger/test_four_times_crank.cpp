/*
 * @file test_four_times_crank.cpp
 *
 * GM Vortec 4X crank (4 identical teeth) + one cam edge per engine cycle, TT_4_TOOTH_CRANK.
 *
 * Failure these tests catch: any of the 4 identical crank teeth being taken as cylinder 1. That is a
 * silent 90/180/270 degree sequential fuel (and individual coil spark) mis-phase: no trigger error,
 * and an engine or bench idles through it, so nobody would notice by using it.
 */

#include "pch.h"

#include <cmath>

// 1000 rpm: 90 crank degrees = 15 ms
static constexpr int STEPS_PER_TOOTH = 30;
static constexpr int STEP_US = 500;
static constexpr int DEGREES_PER_STEP = 90 / STEPS_PER_TOOTH;
static constexpr int STEPS_PER_CYCLE = 8 * STEPS_PER_TOOTH;
// cam rises half way between two crank rising edges, 45 degrees after physical tooth #0
static constexpr int CAM_RISE_STEP = STEPS_PER_TOOTH / 2;

struct SpinResult {
	// physical angle of the last rising edge, NAN if the output never turned on
	float injector1 = NAN;
	float coil1 = NAN;
	int injectorPulses = 0;
	int coilPulses = 0;
};

static void setup4x(EngineTestHelper& eth, ignition_mode_e ignitionMode) {
	engineConfiguration->cylindersCount = 8;
	engineConfiguration->firingOrder = FO_1_8_4_3_6_5_7_2;
	engineConfiguration->injectionMode = IM_SEQUENTIAL;
	engineConfiguration->crankingInjectionMode = IM_SEQUENTIAL;
	engineConfiguration->ignitionMode = ignitionMode;
	engineConfiguration->isPhaseSyncRequiredForIgnition = true;
	engineConfiguration->isFasterEngineSpinUpEnabled = false;
	engineConfiguration->vvtMode[0] = VVT_SINGLE_TOOTH;
	engineConfiguration->vvtOffsets[0] = 0;
	engineConfiguration->globalTriggerAngleOffset = 0;
	// some fuel to inject: without it the refuse case would pass for the wrong reason
	EXPECT_CALL(*eth.mockAirmass, getAirmass(testing::_, testing::_))
		.WillRepeatedly(testing::Return(AirmassResult{0.2f, 50.0f}));
	setCrankOperationMode();
	eth.setTriggerType(trigger_type_e::TT_4_TOOTH_CRANK);
}

// Physical position is counted here, independently of the decoder: tooth #0..#7 of the 720 degree cycle
static SpinResult spin4x(EngineTestHelper& eth, int firstTooth, int cycles, bool withCam) {
	SpinResult result;
	bool wasInjector[8] = {};
	bool wasCoil[8] = {};

	const int start = firstTooth * STEPS_PER_TOOTH;
	for (int step = start; step < start + cycles * STEPS_PER_CYCLE; step++) {
		if (step % STEPS_PER_TOOTH == 0) {
			eth.firePrimaryTriggerRise();
			engine->periodicFastCallback();
		} else if (step % STEPS_PER_TOOTH == STEPS_PER_TOOTH / 3) {
			eth.firePrimaryTriggerFall();
		}

		if (withCam && step % STEPS_PER_CYCLE == CAM_RISE_STEP) {
			hwHandleVvtCamSignal(TriggerValue::RISE, getTimeNowNt(), 0);
		} else if (withCam && step % STEPS_PER_CYCLE == CAM_RISE_STEP + STEPS_PER_CYCLE / 2) {
			hwHandleVvtCamSignal(TriggerValue::FALL, getTimeNowNt(), 0);
		}

		eth.moveTimeForwardAndInvokeEventsUs(STEP_US);

		const float angle = (step % STEPS_PER_CYCLE) * DEGREES_PER_STEP;
		for (int i = 0; i < 8; i++) {
			const bool injector = enginePins.injectors[i].getLogicValue();
			const bool coil = enginePins.coils[i].getLogicValue();
			if (injector && !wasInjector[i]) {
				result.injectorPulses++;
				if (i == 0) {
					result.injector1 = angle;
				}
			}
			if (coil && !wasCoil[i]) {
				result.coilPulses++;
				if (i == 0) {
					result.coil1 = angle;
				}
			}
			wasInjector[i] = injector;
			wasCoil[i] = coil;
		}
	}
	return result;
}

// PERMIT: whichever tooth is seen first, the cam edge must lead to the same cylinder 1
TEST(fourTimesCrank, sameCylinderOnePhaseFromEveryFirstTooth) {
	SpinResult reference;

	for (int firstTooth = 0; firstTooth < 8; firstTooth++) {
		SCOPED_TRACE(testing::Message() << "first tooth " << firstTooth);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		setup4x(eth, IM_INDIVIDUAL_COILS);

		const auto result = spin4x(eth, firstTooth, 6, /*withCam*/ true);

		auto& tc = engine->triggerCentral;
		EXPECT_NEAR(1000, Sensor::getOrZero(SensorType::Rpm), 5);
		EXPECT_TRUE(tc.triggerState.hasSynchronizedPhase());
		EXPECT_EQ(0u, tc.triggerState.totalTriggerErrorCounter);
		// cam edge is 45 degrees after physical tooth #0, so tooth #0 is index 0
		EXPECT_NEAR(-45, tc.getVVTPosition(0, 0), 1);

		ASSERT_FALSE(std::isnan(result.injector1));
		ASSERT_FALSE(std::isnan(result.coil1));
		if (firstTooth == 0) {
			reference = result;
		}
		EXPECT_NEAR(reference.injector1, result.injector1, DEGREES_PER_STEP);
		EXPECT_NEAR(reference.coil1, result.coil1, DEGREES_PER_STEP);
	}
}

// REFUSE: without the cam the tooth is unknown, so nothing sequential may fire.
// IM_ONE_COIL matters: it skips the symmetrical crank check, only isPhaseSyncRequiredForIgnition holds it.
TEST(fourTimesCrank, noCamNoSequentialFuelOrSpark) {
	for (auto ignitionMode : {IM_ONE_COIL, IM_INDIVIDUAL_COILS}) {
		SCOPED_TRACE(testing::Message() << "ignition mode " << (int)ignitionMode);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		setup4x(eth, ignitionMode);

		const auto result = spin4x(eth, 0, 6, /*withCam*/ false);

		// the crank itself is fine, so it is the missing cam that holds fuel and spark
		EXPECT_NEAR(1000, Sensor::getOrZero(SensorType::Rpm), 5);
		EXPECT_TRUE(engine->triggerCentral.triggerState.getShaftSynchronized());
		EXPECT_FALSE(engine->triggerCentral.triggerState.hasSynchronizedPhase());
		EXPECT_EQ(ClearReason::EnginePhase, getLimpManager()->allowInjection().reason);
		EXPECT_EQ(ClearReason::EnginePhase, getLimpManager()->allowIgnition().reason);

		EXPECT_EQ(0, result.injectorPulses);
		EXPECT_EQ(0, result.coilPulses);
	}
}
