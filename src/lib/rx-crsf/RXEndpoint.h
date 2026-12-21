#ifndef RX_ENDPOINT_H
#define RX_ENDPOINT_H
#include "RxTxEndpoint.h"

class RXEndpoint final : public RxTxEndpoint {
public:
    RXEndpoint();
    bool handleRaw(const crsf_header_t *message) override;
    void handleMessage(const crsf_header_t *message) override;

    void registerParameters() override;
    void updateParameters() override;
#if defined(HAS_BASIC_FLIGHT_CONTROL)
    void updateFlightControlStatus();
#endif

private:
    void luaparamMappingChannelOut(propertiesCommon *item, uint8_t arg);
    void luaparamSetFailsafe(propertiesCommon *item, uint8_t arg);
#if defined(HAS_BASIC_FLIGHT_CONTROL)
    void updateFlightControlSensitivity();
    void saveFlightControlRateTuning(const struct FlightControlRateTuning &rate);
    void applyFlightControlSensitivity(uint8_t level);
#endif
};

#endif //RX_ENDPOINT_H
