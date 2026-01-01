#include "TOF.h"

TOF::TOF(TwoWire &wirePort) {
  _wire = &wirePort;
}

bool TOF::begin(VL53L1X::DistanceMode range_mode, bool high_speed) {
  _wire->begin();
  sensor.setTimeout(500);
  sensor.setBus(_wire);

  if (!sensor.init()) {
    Serial.println("❌ TOF sensor init failed!");
    _initialized = false;
    return false;
  }

  sensor.setDistanceMode(range_mode);
  int budget = high_speed ? 33000 : 140000;
  sensor.setMeasurementTimingBudget(budget);
  sensor.startContinuous(100);
  _initialized = true;
  return true;
}

int TOF::readDistance() {
  return _initialized ? sensor.read() : -1;
}
