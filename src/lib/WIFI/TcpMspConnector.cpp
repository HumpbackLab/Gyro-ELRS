#if defined(TARGET_RX)

#include "TcpMspConnector.h"
#include "logging.h"

#include "CRSFRouter.h"
#include "crsf2msp.h"
#include "msp2crsf.h"

#define TCP_PORT_BETAFLIGHT 5761 //port 5761 as used by BF configurator

TcpMspConnector::TcpMspConnector() : CRSFConnector()
{
    addDevice(CRSF_ADDRESS_BLUETOOTH_WIFI);
}

void TcpMspConnector::begin()
{
    crsfRouter.addConnector(this);

    TCPserver = new AsyncServer(TCP_PORT_BETAFLIGHT);
    TCPserver->onClient(handleNewClient, this);
    TCPserver->begin();
}

void TcpMspConnector::handleNewClient(void *arg, AsyncClient *client)
{
    DBGLN("TCP(%x) connected ip %s", client, client->remoteIP().toString().c_str());
    ((TcpMspConnector *)arg)->clientConnect(client);
}

void TcpMspConnector::handleDataIn(void *arg, AsyncClient *client, void *data, const size_t len)
{
    DBGLN("TCP(%x) read %u", client, len);
    ((TcpMspConnector *)arg)->processData(client, data, len);
}

void TcpMspConnector::handleDisconnect(void *arg, AsyncClient *client)
{
    DBGLN("TCP(%x) disconnected", client);
    ((TcpMspConnector *)arg)->clientDisconnect(client);
}

void TcpMspConnector::handleTimeOut(void *arg, AsyncClient *client, uint32_t time)
{
    DBGLN("TCP(%x) timeout", client);
}

void TcpMspConnector::handleError(void *arg, AsyncClient *client, int8_t error)
{
    DBGLN("TCP(%x) connection error %s", client, client->errorToString(error));
    ((TcpMspConnector *)arg)->clientDisconnect(client);
}

void TcpMspConnector::clientConnect(AsyncClient *client)
{
    if (crsf2msp == nullptr) {
        crsf2msp = new CROSSFIRE2MSP();
        msp2crsf = new MSP2CROSSFIRE();
    }
    if (TCPclient != nullptr)
    {
        crsf2msp->reset();
        TCPclient->close();
        TCPclient = client;
    }

    // register events
    client->onData(handleDataIn, this);
    client->onError(handleError, this);
    client->onDisconnect(handleDisconnect, this);
    client->onTimeout(handleTimeOut, this);
    client->setRxTimeout(clientTimeoutS);
}

void TcpMspConnector::clientDisconnect(AsyncClient *client)
{
    if (client == TCPclient)
    {
        TCPclient = nullptr;
    }
    client->close();
    delete client;
}

void TcpMspConnector::processData(AsyncClient *client, void *data, const size_t len)
{
    TCPclient = client;
    if (!handleLocalMspRequest((const uint8_t *)data, (uint16_t)len))
    {
        msp2crsf->parse(this, (uint8_t *)data, len, CRSF_ADDRESS_BLUETOOTH_WIFI, CRSF_ADDRESS_FLIGHT_CONTROLLER);
    }
}

bool TcpMspConnector::handleLocalMspRequest(const uint8_t *data, uint16_t len)
{
    if (len < 9 || data[0] != '$' || data[1] != 'X' || data[2] != '<')
    {
        return false;
    }

    const uint16_t function = (uint16_t)data[4] | ((uint16_t)data[5] << 8);
    const uint16_t payloadLen = (uint16_t)data[6] | ((uint16_t)data[7] << 8);
    if ((uint16_t)(payloadLen + 9) != len)
    {
        return false;
    }

    uint8_t crc = 0;
    for (uint16_t i = 3; i < len - 1; i++)
    {
        crc = crc8_dvb_s2(crc, data[i]);
    }
    if (crc != data[len - 1])
    {
        return false;
    }

    if (localMspHandler == nullptr)
    {
        return false;
    }

    uint8_t responsePayload[64];
    uint16_t responsePayloadLen = 0;
    if (!localMspHandler(function, &data[8], payloadLen,
        responsePayload, sizeof(responsePayload), responsePayloadLen) ||
        responsePayloadLen > sizeof(responsePayload))
    {
        return false;
    }

    writeMspResponse(function, responsePayload, responsePayloadLen);
    return true;
}

void TcpMspConnector::writeMspResponse(uint16_t function, const uint8_t *payload, uint16_t payloadLen)
{
    if (TCPclient == nullptr)
    {
        return;
    }
    uint8_t frame[80];
    uint16_t offset = 0;
    frame[offset++] = '$';
    frame[offset++] = 'X';
    frame[offset++] = '>';
    frame[offset++] = 0;
    frame[offset++] = function & 0xFF;
    frame[offset++] = function >> 8;
    frame[offset++] = payloadLen & 0xFF;
    frame[offset++] = payloadLen >> 8;
    memcpy(&frame[offset], payload, payloadLen);
    offset += payloadLen;

    uint8_t crc = 0;
    for (uint16_t i = 3; i < offset; i++)
    {
        crc = crc8_dvb_s2(crc, frame[i]);
    }
    frame[offset++] = crc;
    TCPclient->write((const char *)frame, offset);
}

void TcpMspConnector::forwardMessage(const crsf_header_t *message)
{
    if (TCPclient != nullptr && (message->type == CRSF_FRAMETYPE_MSP_RESP || message->type == CRSF_FRAMETYPE_MSP_REQ))
    {
        DBGLN("TCP(CRSF) msg %u", message->frame_size);
        crsf2msp->parse((uint8_t *)message, [&](const uint8_t *data, const size_t len) {
            TCPclient->write((const char *)data, len);
            DBGLN("TCP(%x) write %u", TCPclient, len);
        });
    }
}

#endif