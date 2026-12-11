/*
 * @file	test_tcu.cpp
 *
 * @date Oct 24, 2025
 * @author David Holdeman, (c) 2025
*/

#include "gear_controller.h"
#include "pch.h"

void blipGearControllerPin(EngineTestHelper* eth, brain_pin_e pin, int time) {
	engine->gearController->update();
	// Close switch/button
	setMockState(pin, false);
	engine->gearController->update();

	// update gearController every ms
	for (int i = 0; i < time; i = i+1000) {
		eth->moveTimeForwardAndInvokeEventsUs(minI(time - i, 1000));
		engine->gearController->update();
	}
	// And release
	setMockState(pin, true);
	engine->gearController->update();
}

TEST(tcu, testButtonshift) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	engineConfiguration->gearControllerMode = GearControllerMode::ButtonShift;
	initGearController();

	// pinMode is PI_PULLUP, so true = off
	setMockState(engineConfiguration->tcuUpshiftButtonPin, true);
	setMockState(engineConfiguration->tcuDownshiftButtonPin, true);

	ASSERT_NE(nullptr, engine->gearController);
	ASSERT_EQ(NEUTRAL, engine->gearController->getDesiredGear());

	// Press upshift button for 200ms
	blipGearControllerPin(&eth, engineConfiguration->tcuUpshiftButtonPin, 200000);

	// and now a bounce
	eth.moveTimeForwardAndInvokeEventsUs(20);
	blipGearControllerPin(&eth, engineConfiguration->tcuUpshiftButtonPin, 20);

	ASSERT_EQ(GEAR_1, engine->gearController->getDesiredGear());

	// Wait 500ms
	eth.moveTimeForwardAndInvokeEventsUs(500000);
	// Press upshift button for 200ms
	blipGearControllerPin(&eth, engineConfiguration->tcuUpshiftButtonPin, 200000);

	ASSERT_EQ(GEAR_2, engine->gearController->getDesiredGear());

	// Wait 500ms
	eth.moveTimeForwardAndInvokeEventsUs(500000);
	// Press upshift button for 1ms
	blipGearControllerPin(&eth, engineConfiguration->tcuUpshiftButtonPin, 1000);

	ASSERT_EQ(GEAR_3, engine->gearController->getDesiredGear());

	// Wait 500ms
	eth.moveTimeForwardAndInvokeEventsUs(500000);
	// Press upshift button for 3s
	blipGearControllerPin(&eth, engineConfiguration->tcuUpshiftButtonPin, 3000000);

	ASSERT_EQ(GEAR_4, engine->gearController->getDesiredGear());

	// Wait 10ms
	// Because this is a different pin, the 500ms debounce timeout is not in play.
	eth.moveTimeForwardAndInvokeEventsUs(10000);
	// Press downshift button for 200ms
	blipGearControllerPin(&eth, engineConfiguration->tcuDownshiftButtonPin, 200000);

	ASSERT_EQ(GEAR_3, engine->gearController->getDesiredGear());

	// Wait 10ms
	// This shouldn't be long enough for the debounce to have reset,
	// so the downshift won't trigger until ~490ms after pressing the button.
	eth.moveTimeForwardAndInvokeEventsUs(10000);
	// Press downshift button for 1.2s
	blipGearControllerPin(&eth, engineConfiguration->tcuDownshiftButtonPin, 1200000);

	ASSERT_EQ(GEAR_1, engine->gearController->getDesiredGear());
}

TEST(tcu, testGenericGC) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	engineConfiguration->gearControllerMode = GearControllerMode::Generic;
	initGearController();

	// Need to set some engine settings for airmass calc
	engineConfiguration->cylindersCount = 8.0;

	// pinMode is PI_PULLUP, so true = off
	setMockState(engineConfiguration->tcuUpshiftButtonPin, true);
	setMockState(engineConfiguration->tcuDownshiftButtonPin, true);
	setMockState(engineConfiguration->tcu_rangeInput[1], true);
	setMockState(engineConfiguration->tcu_rangeInput[2], true);

	ASSERT_NE(nullptr, engine->gearController);
	ASSERT_EQ(NEUTRAL, engine->gearController->getDesiredGear());

	Sensor::setMockValue(SensorType::VehicleSpeed, 55);
	Sensor::setMockValue(SensorType::Rpm, 2500);
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 15);
	Sensor::setMockValue(SensorType::Maf, 0.1f);

	engine->gearController->update();
	// Make sure we stay in neutral with undefined range selector pins
	ASSERT_EQ(NEUTRAL, engine->gearController->getDesiredGear());

	Sensor::setMockValue(SensorType::RangeInput1, 2000);
	engine->gearController->update();
	ASSERT_EQ(GEAR_2, engine->gearController->getDesiredGear());
}

// ---------------------------------------------------------------------------
// #6380: coverage for the parts of the TCU which had none - the automatic
// shift decisions and the shift timing helpers of the transmission controller.
// ---------------------------------------------------------------------------

static void setTcuCurve(uint8_t (&curve)[TCU_TABLE_WIDTH], uint8_t speed) {
	for (size_t i = 0; i < efi::size(curve); i++) {
		curve[i] = speed;
	}
}

// Flat curves: the shift point does not depend on throttle, which keeps these tests about
// the gear state machine rather than about interpolation.
static void setupAutomaticShiftCurves() {
	for (size_t i = 0; i < efi::size(config->tcu_shiftTpsBins); i++) {
		config->tcu_shiftTpsBins[i] = i * 10;
	}
	setTcuCurve(config->tcu_shiftSpeed12, 20);
	setTcuCurve(config->tcu_shiftSpeed23, 40);
	setTcuCurve(config->tcu_shiftSpeed34, 60);
	setTcuCurve(config->tcu_shiftSpeed43, 50);
	setTcuCurve(config->tcu_shiftSpeed32, 30);
	setTcuCurve(config->tcu_shiftSpeed21, 10);
}

TEST(tcu, automaticGearControllerLeavesNeutralOnFirstUpdate) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupAutomaticShiftCurves();

	AutomaticGearController gc;
	ASSERT_EQ(NEUTRAL, gc.getDesiredGear());

	// no valid speed or throttle yet, but neutral is still left behind: for 3rd, the limp gear,
	// since without them nothing would shift it up from 1st (k1500 fix f follow-up)
	gc.update();
	ASSERT_EQ(GEAR_3, gc.getDesiredGear());
}

TEST(tcu, automaticGearControllerUpshiftsThroughTheGears) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupAutomaticShiftCurves();

	AutomaticGearController gc;
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 25);

	Sensor::setMockValue(SensorType::VehicleSpeed, 5);
	gc.update();
	ASSERT_EQ(GEAR_1, gc.getDesiredGear());

	// still below the 1-2 shift speed
	gc.update();
	ASSERT_EQ(GEAR_1, gc.getDesiredGear());

	Sensor::setMockValue(SensorType::VehicleSpeed, 25);
	gc.update();
	ASSERT_EQ(GEAR_2, gc.getDesiredGear());

	// between the 2-1 and the 2-3 shift speeds, so it holds
	gc.update();
	ASSERT_EQ(GEAR_2, gc.getDesiredGear());

	Sensor::setMockValue(SensorType::VehicleSpeed, 45);
	gc.update();
	ASSERT_EQ(GEAR_3, gc.getDesiredGear());

	Sensor::setMockValue(SensorType::VehicleSpeed, 65);
	gc.update();
	ASSERT_EQ(GEAR_4, gc.getDesiredGear());

	// top gear, nothing above it
	gc.update();
	ASSERT_EQ(GEAR_4, gc.getDesiredGear());
}

TEST(tcu, automaticGearControllerDownshiftsThroughTheGears) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupAutomaticShiftCurves();

	AutomaticGearController gc;
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 25);

	// climb to top gear first
	Sensor::setMockValue(SensorType::VehicleSpeed, 65);
	for (int i = 0; i < 4; i++) {
		gc.update();
	}
	ASSERT_EQ(GEAR_4, gc.getDesiredGear());

	Sensor::setMockValue(SensorType::VehicleSpeed, 45);
	gc.update();
	ASSERT_EQ(GEAR_3, gc.getDesiredGear());

	Sensor::setMockValue(SensorType::VehicleSpeed, 25);
	gc.update();
	ASSERT_EQ(GEAR_2, gc.getDesiredGear());

	Sensor::setMockValue(SensorType::VehicleSpeed, 5);
	gc.update();
	ASSERT_EQ(GEAR_1, gc.getDesiredGear());

	// bottom gear, nothing below it
	gc.update();
	ASSERT_EQ(GEAR_1, gc.getDesiredGear());
}

TEST(tcu, automaticGearControllerHoldsGearWithoutValidSensors) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupAutomaticShiftCurves();

	AutomaticGearController gc;
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 25);
	Sensor::setMockValue(SensorType::VehicleSpeed, 25);
	gc.update();
	ASSERT_EQ(GEAR_2, gc.getDesiredGear());

	// speed way above the 2-3 shift point, but the sensor is no longer trustworthy
	Sensor::resetMockValue(SensorType::VehicleSpeed);
	gc.update();
	ASSERT_EQ(GEAR_2, gc.getDesiredGear());

	Sensor::setMockValue(SensorType::VehicleSpeed, 100);
	Sensor::resetMockValue(SensorType::DriverThrottleIntent);
	gc.update();
	ASSERT_EQ(GEAR_2, gc.getDesiredGear());
}

// measureShiftTime()/isShiftCompleted() are protected; expose them rather than reaching
// into the class from the test.
class TestTransmissionController : public TransmissionControllerBase {
public:
	using TransmissionControllerBase::isShiftCompleted;
	using TransmissionControllerBase::measureShiftTime;
};

TEST(tcu, shiftIsNotCompletedBeforeItStarts) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);

	TestTransmissionController tc;
	ASSERT_FLOAT_EQ(0, tc.isShiftCompleted());
}

TEST(tcu, shiftCompletesWhenTheTargetGearIsDetected) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);

	TestTransmissionController tc;
	Sensor::setMockValue(SensorType::InputShaftSpeed, 1500);
	Sensor::setMockValue(SensorType::DetectedGear, GEAR_1);

	tc.measureShiftTime(GEAR_2);
	ASSERT_FLOAT_EQ(0, tc.isShiftCompleted());

	eth.moveTimeForwardAndInvokeEventsUs(300000);
	// still in the old gear
	ASSERT_FLOAT_EQ(0, tc.isShiftCompleted());

	Sensor::setMockValue(SensorType::DetectedGear, GEAR_2);
	ASSERT_NEAR(0.3, tc.isShiftCompleted(), 0.01);

	// the shift is only reported once
	ASSERT_FLOAT_EQ(0, tc.isShiftCompleted());
}

TEST(tcu, shiftFallsBackToConfiguredTimeWithoutInputShaftSpeed) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);

	TestTransmissionController tc;
	Sensor::resetMockValue(SensorType::InputShaftSpeed);
	Sensor::resetMockValue(SensorType::DetectedGear);
	config->tcu_shiftTime = 500;

	tc.measureShiftTime(GEAR_2);
	eth.moveTimeForwardAndInvokeEventsUs(400000);
	ASSERT_FLOAT_EQ(0, tc.isShiftCompleted());

	eth.moveTimeForwardAndInvokeEventsUs(200000);
	ASSERT_FLOAT_EQ(0.5, tc.isShiftCompleted());

	ASSERT_FLOAT_EQ(0, tc.isShiftCompleted());
}

// ---------------------------------------------------------------------------
// k1500 fix a: gearControllerMode = Automatic has no controller behind it.
// initGearController() leaves engine->gearController NULL for it, and the slow callback used to
// call update() through that NULL pointer. Failure caught: one tune value crashing the whole ECU,
// engine included. Nothing shows it until the mode is selected.
// ---------------------------------------------------------------------------

TEST(tcu, unsupportedGearControllerModeLeavesTheTcuIdle) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	ASSERT_TRUE(engineConfiguration->tcuEnabled);

	// selected from boot
	engineConfiguration->gearControllerMode = GearControllerMode::Automatic;
	updateGearController();
	EXPECT_EQ(nullptr, engine->gearController);

	// and switched to while a supported controller is running
	engineConfiguration->gearControllerMode = GearControllerMode::Generic;
	updateGearController();
	ASSERT_NE(nullptr, engine->gearController);
	engineConfiguration->gearControllerMode = GearControllerMode::Automatic;
	updateGearController();
	EXPECT_EQ(nullptr, engine->gearController);
}

TEST(tcu, supportedGearControllerModeStillRuns) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	engineConfiguration->gearControllerMode = GearControllerMode::Generic;
	engineConfiguration->cylindersCount = 8.0;
	setMockState(engineConfiguration->tcu_rangeInput[1], true);
	setMockState(engineConfiguration->tcu_rangeInput[2], true);
	Sensor::setMockValue(SensorType::VehicleSpeed, 55);
	Sensor::setMockValue(SensorType::Rpm, 2500);
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 15);
	Sensor::setMockValue(SensorType::Maf, 0.1f);
	Sensor::setMockValue(SensorType::RangeInput1, 2000);

	updateGearController();

	ASSERT_NE(nullptr, engine->gearController);
	EXPECT_EQ(GearControllerMode::Generic, engine->gearController->getMode());
	// the same range and sensors as testGenericGC: the controller really ran
	EXPECT_EQ(GEAR_2, engine->gearController->getDesiredGear());
}

// ---------------------------------------------------------------------------
// k1500 fix b: in 4th, dropping below the TCC unlock speed set the TCC on/off solenoid to 1
// (lock) instead of 0. Only the gauge value went to 0. Failure caught: a converter clutch that
// never releases in 4th as the truck slows, so the engine lugs and can stall. The gauge reads
// "unlocked", so it would not be noticed from the tuner.
// ---------------------------------------------------------------------------

static void setupFlatTccCurves(uint8_t lockSpeed, uint8_t unlockSpeed) {
	for (size_t i = 0; i < efi::size(config->tcu_tccTpsBins); i++) {
		config->tcu_tccTpsBins[i] = i * 10;
	}
	setTcuCurve(config->tcu_tccLockSpeed, lockSpeed);
	setTcuCurve(config->tcu_tccUnlockSpeed, unlockSpeed);
}

// Shift into the gear and wait out the shift, so the TCC logic runs as it does in steady driving.
// Without input shaft speed or detected gear, a shift ends after tcu_shiftTime.
static void settleInGear(EngineTestHelper& eth, Generic4TransmissionController& tc, gear_e gear) {
	Sensor::resetMockValue(SensorType::InputShaftSpeed);
	Sensor::resetMockValue(SensorType::DetectedGear);
	config->tcu_shiftTime = 500;
	tc.update(gear);
	eth.moveTimeForwardAndInvokeEventsUs(600000);
	// this update ends the shift; the TCC was evaluated before that, while still shifting
	tc.update(gear);
	ASSERT_FALSE(tc.isShifting);
	tc.update(gear);
}

TEST(tcu, tccLocksIn4thAboveLockSpeedAndHoldsInTheHysteresisBand) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupFlatTccCurves(/*lock*/ 80, /*unlock*/ 70);
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	Sensor::setMockValue(SensorType::VehicleSpeed, 90);

	Generic4TransmissionController tc;
	settleInGear(eth, tc, GEAR_4);
	EXPECT_TRUE(enginePins.tcuTccOnoffSolenoid.getLogicValue());

	// between unlock and lock speed: stays locked
	Sensor::setMockValue(SensorType::VehicleSpeed, 75);
	tc.update(GEAR_4);
	EXPECT_TRUE(enginePins.tcuTccOnoffSolenoid.getLogicValue());
}

TEST(tcu, tccReleasesIn4thBelowUnlockSpeed) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupFlatTccCurves(/*lock*/ 80, /*unlock*/ 70);
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	Sensor::setMockValue(SensorType::VehicleSpeed, 90);

	Generic4TransmissionController tc;
	settleInGear(eth, tc, GEAR_4);
	ASSERT_TRUE(enginePins.tcuTccOnoffSolenoid.getLogicValue());

	Sensor::setMockValue(SensorType::VehicleSpeed, 60);
	tc.update(GEAR_4);
	EXPECT_FALSE(enginePins.tcuTccOnoffSolenoid.getLogicValue());
	EXPECT_EQ(0, tc.torqueConverterDuty);
}

// ---------------------------------------------------------------------------
// k1500 fix c: the TCC held its last state when throttle or speed went invalid, and never read
// the brake. Failure caught: a speed sensor that drops out while locked in 4th, or a driver
// braking to a stop, leaving the converter locked so the engine lugs and can stall. Neither
// happens often enough to be noticed on a drive before it matters.
// ---------------------------------------------------------------------------

static void setupTccBrakeInput(bool pressed) {
	engineConfiguration->brakePedalPin = Gpio::D9;
	engineConfiguration->brakePedalPinMode = PI_DEFAULT;
	setMockState(engineConfiguration->brakePedalPin, pressed);
}

TEST(tcu, tccReleasesWhenSpeedOrThrottleGoesInvalid) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupFlatTccCurves(/*lock*/ 80, /*unlock*/ 70);
	setupTccBrakeInput(false);
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	Sensor::setMockValue(SensorType::VehicleSpeed, 90);

	Generic4TransmissionController tc;
	settleInGear(eth, tc, GEAR_4);
	ASSERT_TRUE(enginePins.tcuTccOnoffSolenoid.getLogicValue());

	Sensor::resetMockValue(SensorType::VehicleSpeed);
	tc.update(GEAR_4);
	EXPECT_FALSE(enginePins.tcuTccOnoffSolenoid.getLogicValue());

	// relocks once speed is back, then the same for throttle
	Sensor::setMockValue(SensorType::VehicleSpeed, 90);
	tc.update(GEAR_4);
	ASSERT_TRUE(enginePins.tcuTccOnoffSolenoid.getLogicValue());
	Sensor::resetMockValue(SensorType::DriverThrottleIntent);
	tc.update(GEAR_4);
	EXPECT_FALSE(enginePins.tcuTccOnoffSolenoid.getLogicValue());
}

TEST(tcu, tccReleasesOnBrakeAndStaysLockedWithout) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupFlatTccCurves(/*lock*/ 80, /*unlock*/ 70);
	setupTccBrakeInput(false);
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	Sensor::setMockValue(SensorType::VehicleSpeed, 90);

	Generic4TransmissionController tc;
	settleInGear(eth, tc, GEAR_4);
	// permit: valid inputs, brake off, above lock speed
	tc.update(GEAR_4);
	EXPECT_TRUE(enginePins.tcuTccOnoffSolenoid.getLogicValue());

	// refuse: same state, brake on
	setMockState(engineConfiguration->brakePedalPin, true);
	tc.update(GEAR_4);
	EXPECT_FALSE(enginePins.tcuTccOnoffSolenoid.getLogicValue());
	EXPECT_EQ(0, tc.torqueConverterDuty);
}

// ---------------------------------------------------------------------------
// k1500 fix d: setPcState() left its table pointer uninitialised for a gear with no case
// (INVALID, GEAR_5..GEAR_8), then read through it: undefined behaviour, a pressure duty from a
// random address. Failure caught: an undefined line pressure command, invisible until a clutch
// slips.
// ---------------------------------------------------------------------------

static void setupFlatPressureTables(uint8_t duty) {
	for (size_t i = 0; i < efi::size(config->tcu_pcAirmassBins); i++) {
		config->tcu_pcAirmassBins[i] = i * 100;
	}
	setTcuCurve(config->tcu_pcVals1, duty);
	setTcuCurve(config->tcu_pcVals2, duty);
	setTcuCurve(config->tcu_pcVals12, duty);
	setTcuCurve(config->tcu_pcVals21, duty);
}

TEST(tcu, pressureControlUsesTheGearTable) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupFlatPressureTables(40);
	engine->engineState.airflowEstimate = 200;

	Generic4TransmissionController tc;
	settleInGear(eth, tc, GEAR_2);
	EXPECT_EQ(40, tc.pressureControlDuty);
}

TEST(tcu, pressureControlFallsBackToZeroDutyForAGearWithNoTable) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupFlatPressureTables(40);
	engine->engineState.airflowEstimate = 200;

	Generic4TransmissionController tc;
	settleInGear(eth, tc, GEAR_2);
	ASSERT_EQ(40, tc.pressureControlDuty);

	tc.update(GEAR_5);
	EXPECT_EQ(0, tc.pressureControlDuty);
}

// ---------------------------------------------------------------------------
// k1500 fix e: Gm4l6xTransmissionController declared its own isShifting and shiftingFrom, hiding
// the ones Generic4TransmissionController::update() sets. Its copies were never written, so the
// 3-2 solenoid was never driven. Failure caught: the 3-2 control going dead again, which nothing
// reports. On the truck it would show only as harsher 3-2 downshifts.
// ---------------------------------------------------------------------------

static void setupGm4l6x32Solenoid() {
	engineConfiguration->transmissionControllerMode = TransmissionControllerMode::Gm4l6x;
	engineConfiguration->tcu_32_solenoid_pin = Gpio::D10;
	engineConfiguration->tcu_32_solenoid_pin_mode = OM_DEFAULT;
	engineConfiguration->tcu_32_solenoid_freq = 100;
	for (size_t i = 0; i < efi::size(config->tcu_32SpeedBins); i++) {
		config->tcu_32SpeedBins[i] = i * 20;
	}
	// full duty: the PWM then drives the pin as a plain on/off output, which the test can read
	setTcuCurve(config->tcu_32Vals, 100);
}

TEST(tcu, gm4l6x32SolenoidRunsDuringA32Shift) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupGm4l6x32Solenoid();
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	Sensor::setMockValue(SensorType::VehicleSpeed, 50);

	Gm4l6xTransmissionController tc;
	tc.init();
	settleInGear(eth, tc, GEAR_3);
	ASSERT_FALSE(enginePins.tcu32Solenoid.getLogicValue());

	tc.update(GEAR_2);
	ASSERT_TRUE(tc.isShifting);
	EXPECT_TRUE(enginePins.tcu32Solenoid.getLogicValue());
}

TEST(tcu, gm4l6x32SolenoidStaysOffOutsideA32Shift) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupGm4l6x32Solenoid();
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	Sensor::setMockValue(SensorType::VehicleSpeed, 50);

	Gm4l6xTransmissionController tc;
	tc.init();
	settleInGear(eth, tc, GEAR_1);

	// a 1-2 shift is not a 3-2 shift
	tc.update(GEAR_2);
	ASSERT_TRUE(tc.isShifting);
	EXPECT_FALSE(enginePins.tcu32Solenoid.getLogicValue());

	// and once a 3-2 shift is over, the solenoid goes off again
	settleInGear(eth, tc, GEAR_3);
	tc.update(GEAR_2);
	ASSERT_TRUE(enginePins.tcu32Solenoid.getLogicValue());
	eth.moveTimeForwardAndInvokeEventsUs(600000);
	tc.update(GEAR_2);
	ASSERT_FALSE(tc.isShifting);
	EXPECT_FALSE(enginePins.tcu32Solenoid.getLogicValue());
}

// ---------------------------------------------------------------------------
// k1500 fix f: in Drive, AutomaticGearController only turned NEUTRAL into 1st. Coming straight
// from REVERSE (a quick R->D move that skips the N reading) it held REVERSE while the selector
// was in D: the shadow replay of a truck log showed 16.2 s of it. Failure caught: the
// transmission held in its reverse pattern with the lever in Drive, until the next P/N reading.
// ---------------------------------------------------------------------------

// setDesiredGear() is protected; expose it to put the controller where the range logic leaves it.
class TestAutomaticGearController : public AutomaticGearController {
public:
	using AutomaticGearController::setDesiredGear;
};

TEST(tcu, automaticGearControllerLeavesReverseInDrive) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupAutomaticShiftCurves();
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	Sensor::setMockValue(SensorType::VehicleSpeed, 0);

	TestAutomaticGearController gc;
	gc.setDesiredGear(REVERSE);
	gc.update();
	EXPECT_EQ(GEAR_1, gc.getDesiredGear());

	// with no valid speed, or no valid throttle: 3rd, the limp gear, not 1st at an unknown speed
	Sensor::resetMockValue(SensorType::VehicleSpeed);
	gc.setDesiredGear(REVERSE);
	gc.update();
	EXPECT_EQ(GEAR_3, gc.getDesiredGear());

	Sensor::setMockValue(SensorType::VehicleSpeed, 0);
	Sensor::resetMockValue(SensorType::DriverThrottleIntent);
	gc.setDesiredGear(REVERSE);
	gc.update();
	EXPECT_EQ(GEAR_3, gc.getDesiredGear());
}

TEST(tcu, automaticGearControllerKeepsForwardGearsInDrive) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupAutomaticShiftCurves();
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	// between the 4-3 (50) and 3-4 (60) points: every forward gear above 2nd holds here
	Sensor::setMockValue(SensorType::VehicleSpeed, 55);

	TestAutomaticGearController gc;
	gc.setDesiredGear(GEAR_4);
	gc.update();
	EXPECT_EQ(GEAR_4, gc.getDesiredGear());

	gc.setDesiredGear(GEAR_3);
	gc.update();
	EXPECT_EQ(GEAR_3, gc.getDesiredGear());
}

// k1500 fix e, follow-up: with an invalid speed during a 3-2 shift, set32State() returned without
// writing, so the 3-2 solenoid held whatever duty it last had until the shift ended. Dead code
// before fix e, live after it. Failure caught: the 3-2 solenoid held on with no speed to justify
// it. The permit side is gm4l6x32SolenoidRunsDuringA32Shift.
TEST(tcu, gm4l6x32SolenoidGoesOffWhenSpeedGoesInvalidDuringA32Shift) {
	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	setupGm4l6x32Solenoid();
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	Sensor::setMockValue(SensorType::VehicleSpeed, 50);

	Gm4l6xTransmissionController tc;
	tc.init();
	settleInGear(eth, tc, GEAR_3);
	tc.update(GEAR_2);
	ASSERT_TRUE(enginePins.tcu32Solenoid.getLogicValue());

	// still in the same 3-2 shift, speed lost
	Sensor::resetMockValue(SensorType::VehicleSpeed);
	tc.update(GEAR_2);
	ASSERT_TRUE(tc.isShifting);
	EXPECT_FALSE(enginePins.tcu32Solenoid.getLogicValue());
}
