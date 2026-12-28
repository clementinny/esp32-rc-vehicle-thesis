// OV3660 camera behind a small HTTP server: GET /jpg returns the newest frame.
#pragma once

bool cameraBegin();
void cameraServe();
