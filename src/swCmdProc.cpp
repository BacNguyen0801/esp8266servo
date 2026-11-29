#include "swCmdProc.h"

#include <Esp.h>

#include "swMotor.h"
#include "swVersion.h"

namespace
{
constexpr size_t MAX_FRAME_LENGTH = SwUpdater::MAX_TRANSFER_DATA_SIZE + 2;
constexpr uint8_t COMMAND_LENGTH_BYTE = 0x05;
constexpr uint8_t RESET_COMMAND_LENGTH_BYTE = 0x02;
constexpr uint8_t READ_DID_LENGTH_BYTE = 0x03;
constexpr uint8_t SID_DIAGNOSTIC_SESSION_CONTROL = 0x10;
constexpr uint8_t SID_ECU_RESET = 0x11;
constexpr uint8_t SID_READ_DATA_BY_IDENTIFIER = 0x22;
constexpr uint8_t SID_ROUTINE_CONTROL = 0x31;
constexpr uint8_t SID_REQUEST_DOWNLOAD = 0x34;
constexpr uint8_t SID_TRANSFER_DATA = 0x36;
constexpr uint8_t SID_REQUEST_TRANSFER_EXIT = 0x37;
constexpr uint8_t SID_SET_SERVO_ANGLE_RESPONSE = 0x71;
constexpr uint8_t SID_ECU_RESET_RESPONSE = 0x51;
constexpr uint8_t SID_READ_DATA_BY_IDENTIFIER_RESPONSE = 0x62;
constexpr uint8_t SID_REQUEST_DOWNLOAD_RESPONSE = 0x74;
constexpr uint8_t SID_TRANSFER_DATA_RESPONSE = 0x76;
constexpr uint8_t SID_TRANSFER_EXIT_RESPONSE = 0x77;
constexpr uint8_t SID_NEGATIVE_RESPONSE = 0x7F;
constexpr uint8_t ECU_RESET_SUB_FUNCTION = 0x01;
constexpr uint8_t SESSION_PROGRAMMING = 0x02;
constexpr uint8_t ROUTINE_START = 0x01;
constexpr uint16_t ROUTINE_ERASE_FLASH = 0xFF00;
constexpr uint16_t ROUTINE_CHECK_DEPENDENCIES = 0xFF01;
constexpr uint16_t ROUTINE_VERIFY_IMAGE = 0xFF02;
constexpr uint8_t DID_SOFTWARE_VERSION_HIGH = 0xF1;
constexpr uint8_t DID_SOFTWARE_VERSION_LOW = 0x81;
constexpr uint8_t UDS_POSITIVE_RESPONSE_LENGTH = 4;
constexpr size_t COMMAND_FRAME_LENGTH = 5;
constexpr size_t COMMAND_FRAME_WITH_LENGTH_LENGTH = 6;
constexpr size_t RESET_COMMAND_FRAME_LENGTH = 2;
constexpr size_t RESET_COMMAND_FRAME_WITH_LENGTH_LENGTH = 3;
constexpr uint8_t CMD_SET_SERVO_DIRECTION_HI = 0xF0;
constexpr uint8_t CMD_SET_SERVO_DIRECTION_LOW = 0x01;
constexpr uint8_t CMD_SET_VOLTAGE_TARGET_HI = 0xC0;
constexpr uint8_t CMD_SET_VOLTAGE_TARGET_LOW = 0x01;
constexpr uint8_t NRC_INCORRECT_MESSAGE_LENGTH = 0x13;
constexpr uint8_t NRC_REQUEST_OUT_OF_RANGE = 0x31;
constexpr uint8_t NRC_CONDITIONS_NOT_CORRECT = 0x22;
constexpr uint8_t NRC_REQUEST_SEQUENCE_ERROR = 0x24;
constexpr uint8_t NRC_WRONG_BLOCK_SEQUENCE = 0x73;
constexpr uint8_t NRC_GENERAL_PROGRAMMING_FAILURE = 0x72;

bool IsValidHeader(uint8_t value)
{
    return value == SID_DIAGNOSTIC_SESSION_CONTROL ||
        value == SID_ECU_RESET ||
        value == SID_READ_DATA_BY_IDENTIFIER ||
        value == SID_ROUTINE_CONTROL ||
        value == SID_REQUEST_DOWNLOAD ||
        value == SID_TRANSFER_DATA ||
        value == SID_REQUEST_TRANSFER_EXIT ||
        value == COMMAND_LENGTH_BYTE ||
        value == RESET_COMMAND_LENGTH_BYTE ||
        value == READ_DID_LENGTH_BYTE;
}

size_t ExpectedFrameLength(uint8_t firstByte)
{
    switch (firstByte)
    {
        case COMMAND_LENGTH_BYTE:
            return COMMAND_FRAME_WITH_LENGTH_LENGTH;
        case RESET_COMMAND_LENGTH_BYTE:
            return RESET_COMMAND_FRAME_WITH_LENGTH_LENGTH;
        case READ_DID_LENGTH_BYTE:
            return 4;
        case SID_DIAGNOSTIC_SESSION_CONTROL:
            return 2;
        case SID_ECU_RESET:
            return RESET_COMMAND_FRAME_LENGTH;
        case SID_READ_DATA_BY_IDENTIFIER:
            return 3;
        case SID_ROUTINE_CONTROL:
            return COMMAND_FRAME_LENGTH;
        case SID_REQUEST_DOWNLOAD:
            return 11;
        case SID_REQUEST_TRANSFER_EXIT:
            return 1;
        default:
            return 0;
    }
}

bool IsProgrammingRoutine(const uint8_t *frame, size_t frameLength)
{
    return frameLength == 4 &&
        frame[0] == SID_ROUTINE_CONTROL &&
        frame[1] == ROUTINE_START &&
        frame[2] == 0xFF &&
        frame[3] <= 0x02;
}

uint32_t ReadUint32BigEndian(const uint8_t *bytes)
{
    return (static_cast<uint32_t>(bytes[0]) << 24) |
        (static_cast<uint32_t>(bytes[1]) << 16) |
        (static_cast<uint32_t>(bytes[2]) << 8) |
        static_cast<uint32_t>(bytes[3]);
}
}

SwCmdProc::SwCmdProc(SwMotor &motor, SwUpdater &updater)
    : m_motor(motor),
      m_updater(updater)
{
}

bool SwCmdProc::HandleReadDid(
    Stream &serial,
    const uint8_t *frame,
    size_t frameLength)
{
    const uint8_t *request = frame;
    size_t requestLength = frameLength;
    if (frameLength == 4 && frame[0] == READ_DID_LENGTH_BYTE)
    {
        request = frame + 1;
        requestLength = 3;
    }

    if (requestLength == 0 || request[0] != SID_READ_DATA_BY_IDENTIFIER)
        return false;

    if (requestLength != 3)
    {
        sendNegativeUdsResponse(
            serial,
            SID_READ_DATA_BY_IDENTIFIER,
            NRC_INCORRECT_MESSAGE_LENGTH);
        return true;
    }

    if (request[1] != DID_SOFTWARE_VERSION_HIGH ||
        request[2] != DID_SOFTWARE_VERSION_LOW)
    {
        sendNegativeUdsResponse(
            serial,
            SID_READ_DATA_BY_IDENTIFIER,
            NRC_REQUEST_OUT_OF_RANGE);
        return true;
    }

    const uint8_t response[] = {
        SID_READ_DATA_BY_IDENTIFIER_RESPONSE,
        DID_SOFTWARE_VERSION_HIGH,
        DID_SOFTWARE_VERSION_LOW
    };
    sendPositiveUdsResponse(
        serial,
        response,
        sizeof(response),
        SwVersion::getBytes(),
        SwVersion::getByteCount());
    return true;
}

void SwCmdProc::sendPositiveUdsResponse(
    Stream &serial,
    const uint8_t *response,
    size_t responseLength,
    const uint8_t *payload,
    size_t payloadLength) const
{
    serial.write(response, responseLength);
    if (payloadLength > 0)
        serial.write(payload, payloadLength);
    serial.println();
    serial.print("[RX] UDSResp(");
    for (size_t i = 0; i < responseLength; ++i)
        serial.printf("%02X", response[i]);
    for (size_t i = 0; i < payloadLength; ++i)
        serial.printf("%02X", payload[i]);
    serial.println(")");
}

void SwCmdProc::sendNegativeUdsResponse(
    Stream &serial,
    uint8_t service,
    uint8_t code) const
{
    const uint8_t response[] = {SID_NEGATIVE_RESPONSE, service, code};
    serial.write(response, sizeof(response));
    serial.println();
    serial.printf("[RX] UDSResp(%02X%02X%02X)\n",
                  response[0], response[1], response[2]);
}

void SwCmdProc::sendServoDirectionResponse(Stream &serial) const
{
    const uint8_t response[UDS_POSITIVE_RESPONSE_LENGTH] = {
        SID_SET_SERVO_ANGLE_RESPONSE,
        0x01,
        CMD_SET_SERVO_DIRECTION_HI,
        CMD_SET_SERVO_DIRECTION_LOW
    };
    sendPositiveUdsResponse(serial, response, sizeof(response), nullptr, 0);
}

void SwCmdProc::sendVoltageTargetResponse(Stream &serial) const
{
    const uint8_t response[UDS_POSITIVE_RESPONSE_LENGTH] = {
        SID_SET_SERVO_ANGLE_RESPONSE,
        0x01,
        CMD_SET_VOLTAGE_TARGET_HI,
        CMD_SET_VOLTAGE_TARGET_LOW
    };
    sendPositiveUdsResponse(serial, response, sizeof(response), nullptr, 0);
}

void SwCmdProc::poll(Stream &serial)
{
    while (serial.available() > 0)
    {
        const uint8_t rxByte = static_cast<uint8_t>(serial.read());

        if (m_receivedLength == 0)
        {
            if (!IsValidHeader(rxByte))
            {
                Serial.printf("[RX] Invalid header: 0x%02X\n", rxByte);
                continue;
            }

            m_rxBuffer[m_receivedLength++] = rxByte;
            if (rxByte == SID_TRANSFER_DATA)
            {
                const size_t dataLength = m_updater.expectedTransferDataSize();
                if (dataLength == 0)
                {
                    Serial.println("[RX] TransferData received outside an active download");
                    m_receivedLength = 0;
                    sendNegativeUdsResponse(
                        serial,
                        SID_TRANSFER_DATA,
                        NRC_REQUEST_SEQUENCE_ERROR);
                    continue;
                }
                m_expectedLength = dataLength + 2;
            }
            else
            {
                m_expectedLength = ExpectedFrameLength(rxByte);
            }
        }
        else
        {
            if (m_receivedLength >= MAX_FRAME_LENGTH)
            {
                m_receivedLength = 0;
                m_expectedLength = 0;
                Serial.println("[RX] Frame exceeded maximum length");
                continue;
            }

            m_rxBuffer[m_receivedLength++] = rxByte;
        }

        if (IsProgrammingRoutine(m_rxBuffer, m_receivedLength) ||
            (m_expectedLength > 0 && m_receivedLength == m_expectedLength))
        {
            if (m_rxBuffer[0] == SID_TRANSFER_DATA)
            {
                Serial.printf(
                    "[RX] TransferData block %u: %u bytes\n",
                    m_rxBuffer[1],
                    static_cast<unsigned int>(m_receivedLength - 2));
            }
            else
            {
                Serial.print("[RX] Frame: ");
                for (size_t i = 0; i < m_receivedLength; ++i)
                    Serial.printf("%02X ", m_rxBuffer[i]);
                Serial.println();
            }

            processFrame(serial);
            m_receivedLength = 0;
            m_expectedLength = 0;
        }
    }
}

void SwCmdProc::processFrame(Stream &serial)
{
    if (HandleReadDid(serial, m_rxBuffer, m_receivedLength))
        return;

    processCommand(serial, m_rxBuffer, m_receivedLength);
}

void SwCmdProc::processCommand(
    Stream &serial,
    const uint8_t *data,
    size_t length)
{
    if (length == 0)
        return;

    const uint8_t *frame = data;
    size_t frameLength = length;
    if (length == RESET_COMMAND_FRAME_WITH_LENGTH_LENGTH &&
        data[0] == RESET_COMMAND_LENGTH_BYTE)
    {
        frame = data + 1;
        frameLength = RESET_COMMAND_FRAME_LENGTH;
    }
    else if (length == COMMAND_FRAME_WITH_LENGTH_LENGTH &&
             data[0] == COMMAND_LENGTH_BYTE)
    {
        frame = data + 1;
        frameLength = COMMAND_FRAME_LENGTH;
    }

    const uint8_t sid = frame[0];
    switch (sid)
    {
        case SID_DIAGNOSTIC_SESSION_CONTROL:
        {
            if (frameLength != 2 || frame[1] != SESSION_PROGRAMMING)
            {
                sendNegativeUdsResponse(serial, sid, NRC_REQUEST_OUT_OF_RANGE);
                return;
            }
            if (!m_updater.enterProgrammingSession())
            {
                sendNegativeUdsResponse(serial, sid, NRC_CONDITIONS_NOT_CORRECT);
                return;
            }
            const uint8_t response[] = {0x50, SESSION_PROGRAMMING};
            sendPositiveUdsResponse(serial, response, sizeof(response), nullptr, 0);
            return;
        }

        case SID_ECU_RESET:
        {
            if (frameLength != RESET_COMMAND_FRAME_LENGTH ||
                frame[1] != ECU_RESET_SUB_FUNCTION)
            {
                sendNegativeUdsResponse(serial, sid, NRC_INCORRECT_MESSAGE_LENGTH);
                return;
            }

            Serial.println("[RX] ECU reset requested");
            const uint8_t response[] = {
                SID_ECU_RESET_RESPONSE,
                ECU_RESET_SUB_FUNCTION
            };
            sendPositiveUdsResponse(serial, response, sizeof(response), nullptr, 0);
            serial.flush();
            delay(100);
            ESP.restart();
            return;
        }

        case SID_ROUTINE_CONTROL:
        {
            if (frameLength < 4 || frame[1] != ROUTINE_START)
            {
                sendNegativeUdsResponse(serial, sid, NRC_INCORRECT_MESSAGE_LENGTH);
                return;
            }

            const uint16_t routineId =
                (static_cast<uint16_t>(frame[2]) << 8) | frame[3];
            if (routineId == ROUTINE_ERASE_FLASH ||
                routineId == ROUTINE_CHECK_DEPENDENCIES ||
                routineId == ROUTINE_VERIFY_IMAGE)
            {
                if (frameLength != 4)
                {
                    sendNegativeUdsResponse(serial, sid, NRC_INCORRECT_MESSAGE_LENGTH);
                    return;
                }

                bool succeeded = false;
                if (routineId == ROUTINE_CHECK_DEPENDENCIES)
                    succeeded = m_updater.checkProgrammingDependencies();
                else if (routineId == ROUTINE_ERASE_FLASH)
                    succeeded = m_updater.eraseInactivePartition();
                else
                    succeeded = m_updater.verifyAndActivate();

                if (!succeeded)
                {
                    sendNegativeUdsResponse(
                        serial,
                        sid,
                        routineId == ROUTINE_CHECK_DEPENDENCIES
                            ? NRC_CONDITIONS_NOT_CORRECT
                            : NRC_GENERAL_PROGRAMMING_FAILURE);
                    return;
                }

                const uint8_t response[] = {
                    0x71,
                    ROUTINE_START,
                    frame[2],
                    frame[3]
                };
                sendPositiveUdsResponse(serial, response, sizeof(response), nullptr, 0);
                return;
            }

            if (frameLength != COMMAND_FRAME_LENGTH)
            {
                sendNegativeUdsResponse(serial, sid, NRC_REQUEST_OUT_OF_RANGE);
                return;
            }

            const uint8_t channel = frame[1];
            const uint8_t cmdHi = frame[2];
            const uint8_t cmdLow = frame[3];
            const uint8_t value = frame[4];
            if (channel != 0x01)
            {
                Serial.printf("[RX] Unsupported channel: %u\n", channel);
                sendNegativeUdsResponse(serial, sid, NRC_REQUEST_OUT_OF_RANGE);
                return;
            }

            if (cmdHi == CMD_SET_SERVO_DIRECTION_HI &&
                cmdLow == CMD_SET_SERVO_DIRECTION_LOW)
            {
                m_motor.setDirection(value);
                return;
            }

            if (cmdHi == CMD_SET_VOLTAGE_TARGET_HI &&
                cmdLow == CMD_SET_VOLTAGE_TARGET_LOW)
            {
                const SwMotor::CommandResult result =
                    m_motor.setVoltageTarget(value);
                if (result == SwMotor::CommandResult::Completed)
                    sendVoltageTargetResponse(serial);
                return;
            }

            Serial.printf("[RX] Unsupported command: %02X %02X\n", cmdHi, cmdLow);
            sendNegativeUdsResponse(serial, sid, NRC_REQUEST_OUT_OF_RANGE);
            return;
        }

        case SID_REQUEST_DOWNLOAD:
        {
            if (frameLength != 11 || frame[1] != 0x00 || frame[2] != 0x44)
            {
                sendNegativeUdsResponse(serial, sid, NRC_INCORRECT_MESSAGE_LENGTH);
                return;
            }

            const uint32_t address = ReadUint32BigEndian(frame + 3);
            const uint32_t imageSize = ReadUint32BigEndian(frame + 7);
            if (address != 0)
            {
                sendNegativeUdsResponse(serial, sid, NRC_REQUEST_OUT_OF_RANGE);
                return;
            }
            if (!m_updater.requestDownload(imageSize))
            {
                sendNegativeUdsResponse(serial, sid, NRC_REQUEST_OUT_OF_RANGE);
                return;
            }

            constexpr uint16_t MAX_BLOCK_LENGTH =
                SwUpdater::MAX_TRANSFER_DATA_SIZE + 2;
            const uint8_t response[] = {
                SID_REQUEST_DOWNLOAD_RESPONSE,
                0x20,
                static_cast<uint8_t>(MAX_BLOCK_LENGTH >> 8),
                static_cast<uint8_t>(MAX_BLOCK_LENGTH)
            };
            sendPositiveUdsResponse(serial, response, sizeof(response), nullptr, 0);
            return;
        }

        case SID_TRANSFER_DATA:
        {
            if (frameLength < 2)
            {
                sendNegativeUdsResponse(serial, sid, NRC_INCORRECT_MESSAGE_LENGTH);
                return;
            }

            const size_t dataLength = frameLength - 2;
            if (frame[1] != m_updater.expectedBlockSequence())
            {
                sendNegativeUdsResponse(
                    serial,
                    sid,
                    NRC_WRONG_BLOCK_SEQUENCE);
                return;
            }
            if (!m_updater.transferData(frame[1], frame + 2, dataLength))
            {
                sendNegativeUdsResponse(
                    serial,
                    sid,
                    NRC_GENERAL_PROGRAMMING_FAILURE);
                return;
            }

            const uint8_t response[] = {SID_TRANSFER_DATA_RESPONSE, frame[1]};
            sendPositiveUdsResponse(serial, response, sizeof(response), nullptr, 0);
            return;
        }

        case SID_REQUEST_TRANSFER_EXIT:
        {
            if (frameLength != 1)
            {
                sendNegativeUdsResponse(serial, sid, NRC_INCORRECT_MESSAGE_LENGTH);
                return;
            }
            if (!m_updater.transferExit())
            {
                sendNegativeUdsResponse(serial, sid, NRC_REQUEST_SEQUENCE_ERROR);
                return;
            }

            const uint8_t response[] = {SID_TRANSFER_EXIT_RESPONSE};
            sendPositiveUdsResponse(serial, response, sizeof(response), nullptr, 0);
            return;
        }

        default:
            Serial.printf("[RX] Unsupported SID: 0x%02X\n", sid);
            sendNegativeUdsResponse(serial, sid, 0x11);
            return;
    }
}
