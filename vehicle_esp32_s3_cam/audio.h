// Sound effects: WAV files from the SD card to an I2S amplifier, in a task of
// their own.
#pragma once

#include <rc_core.h>

void audioBegin();
void audioRequest(rc::AudioMode mode);  // safe to call from any task
rc::AudioMode audioPlaying();
