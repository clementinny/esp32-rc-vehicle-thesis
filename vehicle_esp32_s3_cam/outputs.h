// Motors, lights and the RGB LED.
//
// Eight of these outputs sit behind one shift register and are always written
// together. Only the control task may call these functions.
#pragma once

#include <rc_core.h>

void outputsBegin();
void outputsWrite(const rc::WheelCommand &wheels, uint8_t rgb_mode);
