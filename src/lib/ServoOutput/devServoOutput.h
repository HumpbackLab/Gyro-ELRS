#pragma once
#if defined(TARGET_RX)

#include "device.h"
#include "common.h"

#if defined(PLATFORM_ESP32)
#include "DShotRMT.h"
#endif

extern device_t ServoOut_device;

// Notify this unit that new channel data has arrived
void servoNewChannelsAvailable();
// Copy the current output values to the config's failsafe values
void servoCurrentToFailsafeConfig();
#if defined(PLATFORM_ESP32) && defined(TARGET_RX)
// Reserve an output pin for a peripheral such as the AM32 single-wire bus.
bool servoReserveOutputPin(uint8_t pin);
void servoRestoreOutputPin(uint8_t pin);
#endif

#endif
