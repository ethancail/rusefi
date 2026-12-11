#pragma once

#include "global.h"
#include "io_pins.h"
#include "persistent_configuration.h"
#include "generated_lookup_engine_configuration.h"
#include "simple_tcu.h"
#include "tc_4l6x.h"

#if EFI_TCU
class GearControllerBase {
public:
	virtual void update();
	virtual gear_e getDesiredGear() const;
	virtual void init();
	virtual GearControllerMode getMode() const {
		return GearControllerMode::ButtonShift;
	}
	// update() checks this against NULL before dereferencing it, which only worked because every
	// production controller is a file-scope instance and therefore zero initialized
	TransmissionControllerBase *transmissionController = nullptr;
protected:
	virtual gear_e setDesiredGear(gear_e);
	void initTransmissionController();
	float* getRangeStateArray(int);
private:
	gear_e desiredGear = NEUTRAL;
	void postState();
};

void initGearController();
// Called from the slow callback: selects the gear controller the configuration asks for and runs it.
void updateGearController();
#endif // EFI_TCU
