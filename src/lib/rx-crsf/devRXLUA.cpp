#include "RXEndpoint.h"
#include "device.h"

extern RXEndpoint crsfReceiver;
#if defined(HAS_BASIC_FLIGHT_CONTROL)
static constexpr int LUA_FLIGHT_CONTROL_STATUS_REFRESH_INTERVAL_MS = 250;
#endif

static int event()
{
    crsfReceiver.updateParameters();
#if defined(HAS_BASIC_FLIGHT_CONTROL)
    return LUA_FLIGHT_CONTROL_STATUS_REFRESH_INTERVAL_MS;
#else
    return DURATION_NEVER;
#endif
}

static int start()
{
    crsfReceiver.registerParameters();
    return event();
}

#if defined(HAS_BASIC_FLIGHT_CONTROL)
static int timeout()
{
    crsfReceiver.updateFlightControlStatus();
    return LUA_FLIGHT_CONTROL_STATUS_REFRESH_INTERVAL_MS;
}
#endif

device_t RXLUA_device = {
  .initialize = nullptr,
  .start = start,
  .event = event,
#if defined(HAS_BASIC_FLIGHT_CONTROL)
  .timeout = timeout,
#else
  .timeout = nullptr,
#endif
  .subscribe = EVENT_ALL
};
