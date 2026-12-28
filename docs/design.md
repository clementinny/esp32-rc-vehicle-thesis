# Design notes

## One radio, two jobs

The ESP32 has a single 2.4 GHz radio. ESP-NOW carries the commands and the telemetry, Wi-Fi carries the video, and both have to stay on channel 1. The vehicle is the access point, so it decides the channel. The remote names the channel when it connects, which starts its scan where the commands already are.

Commands are broadcast. The remote needs no pairing, but nobody acknowledges a broadcast, so it cannot know what was lost. Every command therefore carries a sequence number, the vehicle counts the gaps and sends the percentage back.

| Packet | Size | Rate |
| --- | --- | --- |
| Control: throttle, steering, buttons, colour | 13 bytes | 20 per second |
| Telemetry: sensors, state, link quality | 33 bytes | 5 per second |

Both start with a magic number, a version, a type and a sequence number. The vehicle drops a packet with the wrong size, header or range of values. The layout is in one file, [`rc_protocol.h`](../libraries/rc_core/src/rc_protocol.h), which both programs compile.

## Who may touch what

| Task on the vehicle | Priority | Owns |
| --- | --- | --- |
| `control`, every 10 ms | 5 | motors, lights, shift register |
| `sensors`, every 5 ms | 3 | I²C bus, telemetry |
| `audio` | 1, other core | SD card, I²S |
| `loop()` | 1 | HTTP server, camera |

The Wi-Fi task only checks a packet and puts it in a queue of length one: an old command is worth nothing once a newer one is there.

The motor directions, the lights and two colours of the LED share one 74HC595 and are always written as one byte, so exactly one task is allowed to write it.

## What changed since the thesis

The version submitted with the thesis is kept at the tag [`thesis-v1.0`](https://github.com/clementinny/esp32-rc-vehicle-thesis/tree/thesis-v1.0). Reading it again a few months later turned up these problems:

| Problem in v1.0 | Consequence | Now |
| --- | --- | --- |
| The distance after correction was 0 for anything closer than 40 mm, and 0 meant "no reading" | The obstacle stop let go exactly at contact | 0 mm is the closest obstacle. Test: *obstacle rule, also at contact* |
| The 500 ms stop was checked in the same loop as the video server | A video client that disappeared in mid-frame could delay the stop | The stop has its own task with the highest priority of the application |
| The remote sent commands from the loop that also fetched the video | One slow frame was enough for the vehicle to stop | Commands have their own task |
| The shift register was written from the Wi-Fi task and from the loop | Two writes could mix, with a wrong motor direction as the result | One owner |
| The temperature sensor blocked the loop for 100 ms, five times per second | Half of the time was spent waiting | Started and collected in separate steps, every 2 s |
| The remote showed `TX OK` for broadcasts, which are never acknowledged | The display said nothing about the link | Link quality measured by the vehicle |
| Packet structures were written twice, once per program | They could drift apart without an error | One shared file, with the sizes checked at compile time |
| The display was configured inside the installed library | The remote did not build on another computer | `build_opt.h` in the sketch |

The driving feel should be the same: the tests compare the new joystick curve and wheel mixing with the arithmetic of v1.0 over every stick position, and allow a difference of one PWM step.

## Known limits

- Commands are not encrypted or authenticated. Someone nearby with the same protocol could drive the vehicle.
- The Wi-Fi password is a demonstration value, in the source.
- Speed comes from one magnet per wheel turn, so it moves in steps of about 0.4 m/s.
- The distance sensor looks straight ahead and does not see an obstacle at the side.
