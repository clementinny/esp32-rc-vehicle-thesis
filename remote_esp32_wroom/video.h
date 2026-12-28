// Fetches JPEG frames from the vehicle and draws them.
#pragma once

#include <TFT_eSPI.h>

void videoBegin(TFT_eSPI &display);
void videoDrawFrame();  // may block while the network is slow
