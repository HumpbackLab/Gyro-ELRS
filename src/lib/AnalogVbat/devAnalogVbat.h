#pragma once

#if defined(TARGET_RX)

#include "common.h"
#include "device.h"

void Vbat_enableSlowUpdate(bool enable);
void Vbat_setCalibrationActive(bool active);
uint16_t GetVbatVoltage();

extern device_t AnalogVbat_device;

#endif
