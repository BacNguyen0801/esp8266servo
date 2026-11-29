#pragma once

#include <Arduino.h>

#include "swUpdater.h"

class SwMotor;

class SwCmdProc
{
public:
    SwCmdProc(SwMotor &motor, SwUpdater &updater);

    void poll(Stream &serial);
    void sendServoDirectionResponse(Stream &serial) const;
    void sendVoltageTargetResponse(Stream &serial) const;

private:
    void processFrame(Stream &serial);
    void processCommand(Stream &serial, const uint8_t *data, size_t length);
    bool HandleReadDid(Stream &serial, const uint8_t *frame, size_t frameLength);
    void sendPositiveUdsResponse(
        Stream &serial,
        const uint8_t *response,
        size_t responseLength,
        const uint8_t *payload,
        size_t payloadLength) const;
    void sendNegativeUdsResponse(Stream &serial, uint8_t service, uint8_t code) const;

    SwMotor &m_motor;
    SwUpdater &m_updater;
    uint8_t m_rxBuffer[SwUpdater::MAX_TRANSFER_DATA_SIZE + 2] = {};
    size_t m_receivedLength = 0;
    size_t m_expectedLength = 0;
};
