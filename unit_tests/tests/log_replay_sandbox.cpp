#include "pch.h"

/**
 * Gear-selection log replay: `rusefi_test replay_log`.
 *
 * Feeds recorded (time, vehicle speed, throttle, selector range) rows through the real
 * GenericGearController -> AutomaticGearController path and writes the desired gear the
 * controller picks for every row. Used to compare rusEFI's shift decisions with another
 * transmission controller's on the same drive, offline.
 *
 * This is a sandbox, not a test: it is not part of the gtest suite and never runs unless
 * invoked explicitly. No log data lives in this repository; every input is a path given at
 * run time:
 *
 *   TCU_REPLAY_CAL   calibration file: 7 lines, each a name and 8 integers 0..255
 *                      tps_bins  speed12  speed23  speed34  speed21  speed32  speed43
 *                    (tcu_shiftTpsBins and tcu_shiftSpeedXY, speeds in kph); '#' starts a comment
 *   TCU_REPLAY_ROWS  CSV with header t,vss,tps,range
 *                      t     seconds, increasing (the controller runs once per row)
 *                      vss   vehicle speed, kph; empty = invalid sensor
 *                      tps   driver throttle intent, %; empty = invalid sensor
 *                      range PN, R or D; empty = no range pin pattern matches
 *   TCU_REPLAY_OUT   output CSV, header t,gear: one row per input row, gear as gear_e
 *                    (-1 REVERSE, 0 NEUTRAL, 1..4)
 *
 * The range goes through GenericGearController's own pin decoding: three mocked digital
 * range inputs, one per range (PN, R, D), and tcu_rangeP/R/D patterns that each match one of
 * them. Every other range pattern is made impossible. PN decodes as Park, which the
 * controller treats exactly like Neutral. A row with no range lights no pin, so no pattern
 * matches and the range is Invalid.
 *
 * Only the desired gear is replayed. The transmission controller (solenoids, TCC, line
 * pressure) is switched off: it receives the desired gear but never feeds back into it.
 */

#include "gear_controller.h"

#include <array>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

[[noreturn]] void replayFail(const std::string& msg) {
	fprintf(stderr, "replay_log: %s\n", msg.c_str());
	exit(1);
}

const char* requireEnv(const char* name) {
	const char* v = getenv(name);
	if (v == nullptr || v[0] == '\0') {
		replayFail(std::string("environment variable ") + name + " is not set; see the comment at the top of log_replay_sandbox.cpp");
	}
	return v;
}

template <typename TCell>
void setTable(TCell (&table)[TCU_TABLE_WIDTH], const std::array<long, TCU_TABLE_WIDTH>& values) {
	for (size_t i = 0; i < TCU_TABLE_WIDTH; i++) {
		table[i] = static_cast<uint8_t>(values[i]);
	}
}

void loadCalibration(const char* path) {
	const char* names[] = { "tps_bins", "speed12", "speed23", "speed34", "speed21", "speed32", "speed43" };
	std::map<std::string, std::array<long, TCU_TABLE_WIDTH>> tables;
	std::ifstream in(path);
	if (!in) {
		replayFail(std::string("cannot open calibration file ") + path);
	}
	std::string line;
	int lineNo = 0;
	while (std::getline(in, line)) {
		lineNo++;
		size_t hash = line.find('#');
		if (hash != std::string::npos) {
			line.resize(hash);
		}
		std::istringstream ls(line);
		std::string name;
		if (!(ls >> name)) {
			continue;
		}
		bool known = false;
		for (const char* n : names) {
			known = known || name == n;
		}
		if (!known) {
			replayFail("calibration line " + std::to_string(lineNo) + ": unknown table '" + name + "'");
		}
		if (tables.count(name) != 0) {
			replayFail("calibration line " + std::to_string(lineNo) + ": table '" + name + "' given twice");
		}
		std::array<long, TCU_TABLE_WIDTH> values;
		for (size_t i = 0; i < TCU_TABLE_WIDTH; i++) {
			if (!(ls >> values[i]) || values[i] < 0 || values[i] > 255) {
				replayFail("calibration line " + std::to_string(lineNo) + ": table '" + name + "' needs " +
					std::to_string(TCU_TABLE_WIDTH) + " integers 0..255");
			}
		}
		std::string extra;
		if (ls >> extra) {
			replayFail("calibration line " + std::to_string(lineNo) + ": more than " +
				std::to_string(TCU_TABLE_WIDTH) + " values for '" + name + "'");
		}
		tables[name] = values;
	}
	for (const char* n : names) {
		if (tables.count(n) == 0) {
			replayFail(std::string("calibration file has no '") + n + "' line");
		}
	}
	for (size_t i = 1; i < TCU_TABLE_WIDTH; i++) {
		if (tables["tps_bins"][i] <= tables["tps_bins"][i - 1]) {
			replayFail("tps_bins must be strictly increasing");
		}
	}
	setTable(config->tcu_shiftTpsBins, tables["tps_bins"]);
	setTable(config->tcu_shiftSpeed12, tables["speed12"]);
	setTable(config->tcu_shiftSpeed23, tables["speed23"]);
	setTable(config->tcu_shiftSpeed34, tables["speed34"]);
	setTable(config->tcu_shiftSpeed21, tables["speed21"]);
	setTable(config->tcu_shiftSpeed32, tables["speed32"]);
	setTable(config->tcu_shiftSpeed43, tables["speed43"]);
}

double parseNumber(const std::string& s, int lineNo, const char* what) {
	errno = 0;
	char* end = nullptr;
	double d = strtod(s.c_str(), &end);
	if (s.empty() || end == s.c_str() || *end != '\0' || errno != 0) {
		replayFail("rows line " + std::to_string(lineNo) + ": bad " + what + " '" + s + "'");
	}
	return d;
}

std::vector<std::string> splitCsv(const std::string& line) {
	std::vector<std::string> out;
	std::string cur;
	for (char c : line) {
		if (c == ',') {
			out.push_back(cur);
			cur.clear();
		} else if (c != '\r') {
			cur += c;
		}
	}
	out.push_back(cur);
	return out;
}

// Empty field = invalid sensor. A value is narrowed to float once, as a float sensor reading is.
void setSensor(SensorType type, const std::string& field, int lineNo, const char* what) {
	if (field.empty()) {
		Sensor::setInvalidMockValue(type);
	} else {
		Sensor::setMockValue(type, static_cast<float>(parseNumber(field, lineNo, what)));
	}
}

// One mocked digital input per range, like the recorded one-hot range.
constexpr Gpio rangePinPN = Gpio::D10;
constexpr Gpio rangePinR = Gpio::D11;
constexpr Gpio rangePinD = Gpio::D12;

void configureRangeInputs() {
	for (size_t p = 0; p < efi::size(engineConfiguration->tcu_rangeInput); p++) {
		engineConfiguration->tcu_rangeInput[p] = Gpio::Unassigned;
		engineConfiguration->tcu_rangeInputMode[p] = PI_DEFAULT;
		engineConfiguration->tcu_rangeAnalogInput[p] = EFI_ADC_NONE;
	}
	engineConfiguration->tcu_rangeInput[0] = rangePinPN;
	engineConfiguration->tcu_rangeInput[1] = rangePinR;
	engineConfiguration->tcu_rangeInput[2] = rangePinD;

	// 3 matches no pin state (only 0, 1 and 2 = "don't care" do), which disables a range.
	float* all[] = { config->tcu_rangePlus, config->tcu_rangeMinus, config->tcu_rangeP, config->tcu_rangeR,
		config->tcu_rangeN, config->tcu_rangeD, config->tcu_rangeM, config->tcu_rangeM3, config->tcu_rangeM2,
		config->tcu_rangeM1, config->tcu_rangeLow };
	for (float* table : all) {
		for (size_t i = 0; i < efi::size(config->tcu_rangeP); i++) {
			table[i] = 3;
		}
	}
	const float p[] = { 1, 0, 0 };
	const float r[] = { 0, 1, 0 };
	const float d[] = { 0, 0, 1 };
	for (size_t i = 0; i < 3; i++) {
		config->tcu_rangeP[i] = p[i];
		config->tcu_rangeR[i] = r[i];
		config->tcu_rangeD[i] = d[i];
	}
}

void setRange(const std::string& range, int lineNo) {
	bool pn = range == "PN";
	bool r = range == "R";
	bool d = range == "D";
	if (!pn && !r && !d && !range.empty()) {
		replayFail("rows line " + std::to_string(lineNo) + ": range must be PN, R, D or empty, not '" + range + "'");
	}
	setMockState(rangePinPN, pn);
	setMockState(rangePinR, r);
	setMockState(rangePinD, d);
}

} // namespace

void runLogReplay() {
	const char* calPath = requireEnv("TCU_REPLAY_CAL");
	const char* rowsPath = requireEnv("TCU_REPLAY_ROWS");
	const char* outPath = requireEnv("TCU_REPLAY_OUT");

	EngineTestHelper eth(engine_type_e::TCU_4R70W);
	engineConfiguration->tcuEnabled = true;
	engineConfiguration->gearControllerMode = GearControllerMode::Generic;
	engineConfiguration->transmissionControllerMode = TransmissionControllerMode::None;
	configureRangeInputs();
	loadCalibration(calPath);
	initGearController();
	if (engine->gearController == nullptr || engine->gearController->getMode() != GearControllerMode::Generic) {
		replayFail("the Generic gear controller did not initialise");
	}

	std::ifstream in(rowsPath);
	if (!in) {
		replayFail(std::string("cannot open rows file ") + rowsPath);
	}
	FILE* out = fopen(outPath, "w");
	if (out == nullptr) {
		replayFail(std::string("cannot write ") + outPath);
	}
	fprintf(out, "t,gear\n");

	std::string line;
	int lineNo = 0;
	long rows = 0;
	double prevT = 0;
	while (std::getline(in, line)) {
		lineNo++;
		if (lineNo == 1) {
			if (line.rfind("t,vss,tps,range", 0) != 0) {
				replayFail("rows file must start with the header t,vss,tps,range");
			}
			continue;
		}
		if (line.empty() || line == "\r") {
			continue;
		}
		auto f = splitCsv(line);
		if (f.size() != 4) {
			replayFail("rows line " + std::to_string(lineNo) + ": expected 4 fields");
		}
		double t = parseNumber(f[0], lineNo, "t");
		if (rows > 0) {
			if (t <= prevT) {
				replayFail("rows line " + std::to_string(lineNo) + ": t must increase");
			}
			eth.moveTimeForwardUs(static_cast<int>((t - prevT) * 1e6 + 0.5));
		}
		prevT = t;

		setSensor(SensorType::VehicleSpeed, f[1], lineNo, "vss");
		setSensor(SensorType::DriverThrottleIntent, f[2], lineNo, "tps");
		setRange(f[3], lineNo);

		engine->gearController->update();

		fprintf(out, "%s,%d\n", f[0].c_str(), static_cast<int>(engine->gearController->getDesiredGear()));
		rows++;
	}
	if (fclose(out) != 0) {
		replayFail(std::string("error writing ") + outPath);
	}
	printf("replay_log: %ld rows replayed, gears written to %s\n", rows, outPath);
}
