#pragma once

#include "device.h"

extern device_t WIFI_device;
void setWifiUpdateMode();
#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
void setFlightControlWifiCoexist(bool enabled);
bool isFlightControlWifiCoexist();
#endif
