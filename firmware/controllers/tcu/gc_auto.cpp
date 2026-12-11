#include "pch.h"

#include "gc_auto.h"

#if EFI_TCU
AutomaticGearController automaticGearController;

AutomaticGearController::AutomaticGearController() {
}

void AutomaticGearController::update() {
	auto tps = Sensor::get(SensorType::DriverThrottleIntent);
	auto vss = Sensor::get(SensorType::VehicleSpeed);

	// Drive starts from anything that is not a forward gear this logic shifts between. Not only
	// NEUTRAL: a quick R->D move can skip the N reading, and REVERSE would then be held in Drive.
	// With valid speed and throttle it starts in 1st and the shift checks below take it up. Without
	// them nothing would ever shift it, so it starts in 3rd instead: the 4L60E's limp gear (both
	// shift solenoids off), which cannot over-rev the engine at any realistic speed.
	switch (getDesiredGear()) {
	case GEAR_1:
	case GEAR_2:
	case GEAR_3:
	case GEAR_4:
		break;
	default:
		setDesiredGear(tps.Valid && vss.Valid ? GEAR_1 : GEAR_3);
		break;
	}

	if (tps.Valid && vss.Valid) {
		switch (getDesiredGear()) {
		case GEAR_1 :
			shift(vss.Value, tps.Value, &config->tcu_shiftSpeed12, GEAR_2);
			break;
		case GEAR_2 :
			shift(vss.Value, tps.Value, &config->tcu_shiftSpeed21, GEAR_1, true);
			shift(vss.Value, tps.Value, &config->tcu_shiftSpeed23, GEAR_3);
			break;
		case GEAR_3 :
			shift(vss.Value, tps.Value, &config->tcu_shiftSpeed32, GEAR_2, true);
			shift(vss.Value, tps.Value, &config->tcu_shiftSpeed34, GEAR_4);
			break;
		case GEAR_4 :
			shift(vss.Value, tps.Value, &config->tcu_shiftSpeed43, GEAR_3, true);
			break;
		default :
			break;
		}
	}
	
	GearControllerBase::update();
}

void AutomaticGearController::shift(float speed, float throttle, uint8_t (*curve)[TCU_TABLE_WIDTH], gear_e gear) {
	shift(speed, throttle, curve, gear, false);
}

void AutomaticGearController::shift(float speed, float throttle, uint8_t (*curve)[TCU_TABLE_WIDTH], gear_e gear, bool down) {
	int curveSpeed = static_cast<int>(interpolate2d(throttle, config->tcu_shiftTpsBins, *curve));

	if ((down && speed < curveSpeed) || (!down && speed > curveSpeed)) {
		setDesiredGear(gear);
	}
}

AutomaticGearController* getAutomaticGearController() {
	return &automaticGearController;
}
#endif // EFI_TCU
