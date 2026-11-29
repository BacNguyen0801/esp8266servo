#pragma once

#include <Arduino.h>

#if defined(ARDUINO_ARCH_ESP32)
#include <esp_ota_ops.h>
#endif

class SwUpdater
{
public:
    static constexpr size_t MAX_TRANSFER_DATA_SIZE = 4096;

    SwUpdater() = default;
    ~SwUpdater();

    void setTransportReady(bool ready);
    bool enterProgrammingSession();
    bool checkProgrammingDependencies() const;
    bool eraseInactivePartition();
    bool requestDownload(size_t imageSize);
    size_t expectedTransferDataSize() const;
    uint8_t expectedBlockSequence() const;
    bool transferData(
        uint8_t blockSequence,
        const uint8_t *data,
        size_t length);
    bool transferExit();
    bool verifyAndActivate();
    void abort();

private:
    enum class State
    {
        Idle,
        ProgrammingSession,
        Erased,
        Downloading,
        DownloadComplete,
        Complete,
        Failed
    };

#if defined(ARDUINO_ARCH_ESP32)
    const esp_partition_t *m_partition = nullptr;
    esp_ota_handle_t m_otaHandle = 0;
#endif
    size_t m_imageSize = 0;
    size_t m_bytesWritten = 0;
    uint8_t m_nextBlockSequence = 1;
    State m_state = State::Idle;
#if defined(ARDUINO_ARCH_ESP32)
    bool m_otaHandleValid = false;
    bool m_transportReady = false;
#endif
};
