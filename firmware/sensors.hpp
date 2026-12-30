// What the sensor drivers hand over at each control tick. The slow sensors only sometimes have a new sample.
#pragma once

#include "math3d.hpp"

namespace fw {

struct SensorReadings {
    double t = 0.0;                 // s, firmware clock
    Vec3 gyro;                      // rad/s, body frame
    Vec3 accel;                     // m/s^2, body frame specific force (reads +g up at rest)
    bool has_baro = false, has_mag = false, has_gps_position = false, has_gps_velocity = false;
    double baro_altitude = 0.0;     // m above sea level
    double mag_heading = 0.0;       // rad, 0 = east, CCW positive
    Vec3 gps_position;              // m, local ENU relative to a fixed datum
    Vec3 gps_velocity;              // m/s, ENU
};

}  // namespace fw
