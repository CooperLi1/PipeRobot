#ifndef TOF_H
#define TOF_H

#include <Wire.h>
#include "VL53L1X.h"

class TOF {
  public:
    TOF(TwoWire &wirePort);
    bool begin(VL53L1X::DistanceMode range_mode = VL53L1X::Medium, bool high_speed = false);
    int readDistance();
    bool isReady() const { return _initialized; }

  private:
    VL53L1X sensor;
    TwoWire* _wire;
    bool _initialized = false;
};

#endif
