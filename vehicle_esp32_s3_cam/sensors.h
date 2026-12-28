// Distance, motion, climate and wheel speed.
//
// Everything on the I2C bus is read from the sensor task, so the bus has one
// owner. Other tasks only read the published values.
#pragma once

#include <rc_core.h>

void sensorsBegin();

// Reads whatever is due. Blocks for the length of one distance measurement.
void sensorsPoll(uint32_t now_ms);

// Latest distance from the bumper; safe to call from any task.
uint16_t sensorsDistance();

// Fills the measured fields of a telemetry packet. Sensor task only.
void sensorsFill(rc::TelemetryPacket &packet);
