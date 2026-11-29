#include "swUpdater.h"

#if defined(ARDUINO_ARCH_ESP32)

#include <esp_err.h>

SwUpdater::~SwUpdater()
{
    abort();
}

void SwUpdater::setTransportReady(bool ready)
{
    m_transportReady = ready;
}

bool SwUpdater::enterProgrammingSession()
{
    if (!m_transportReady || m_otaHandleValid)
        return false;

    m_partition = nullptr;
    m_imageSize = 0;
    m_bytesWritten = 0;
    m_nextBlockSequence = 1;
    m_state = State::ProgrammingSession;
    return true;
}

bool SwUpdater::checkProgrammingDependencies() const
{
    if (m_state != State::ProgrammingSession)
        return false;

    const esp_partition_t *runningPartition = esp_ota_get_running_partition();
    const esp_partition_t *updatePartition =
        esp_ota_get_next_update_partition(nullptr);
    return runningPartition != nullptr &&
        updatePartition != nullptr &&
        updatePartition != runningPartition &&
        updatePartition->size > 0;
}

bool SwUpdater::eraseInactivePartition()
{
    if (!checkProgrammingDependencies())
        return false;

    m_partition = esp_ota_get_next_update_partition(nullptr);
    const esp_err_t error = esp_ota_begin(
        m_partition,
        OTA_SIZE_UNKNOWN,
        &m_otaHandle);
    if (error != ESP_OK)
    {
        Serial.printf("[OTA] Erase failed: %s\n", esp_err_to_name(error));
        m_partition = nullptr;
        m_state = State::Failed;
        return false;
    }

    m_otaHandleValid = true;
    m_state = State::Erased;
    return true;
}

bool SwUpdater::requestDownload(size_t imageSize)
{
    if (m_state != State::Erased ||
        m_partition == nullptr ||
        imageSize == 0 ||
        imageSize > m_partition->size)
    {
        return false;
    }

    m_imageSize = imageSize;
    m_bytesWritten = 0;
    m_nextBlockSequence = 1;
    m_state = State::Downloading;
    return true;
}

size_t SwUpdater::expectedTransferDataSize() const
{
    if (m_state != State::Downloading || m_bytesWritten >= m_imageSize)
        return 0;

    const size_t remaining = m_imageSize - m_bytesWritten;
    return remaining < MAX_TRANSFER_DATA_SIZE
        ? remaining
        : MAX_TRANSFER_DATA_SIZE;
}

uint8_t SwUpdater::expectedBlockSequence() const
{
    return m_nextBlockSequence;
}

bool SwUpdater::transferData(
    uint8_t blockSequence,
    const uint8_t *data,
    size_t length)
{
    const size_t expectedLength = expectedTransferDataSize();
    if (expectedLength == 0 ||
        length != expectedLength ||
        data == nullptr ||
        blockSequence != m_nextBlockSequence)
    {
        return false;
    }

    const esp_err_t error = esp_ota_write(m_otaHandle, data, length);
    if (error != ESP_OK)
    {
        Serial.printf("[OTA] Write failed: %s\n", esp_err_to_name(error));
        m_state = State::Failed;
        abort();
        return false;
    }

    m_bytesWritten += length;
    ++m_nextBlockSequence;
    return true;
}

bool SwUpdater::transferExit()
{
    if (m_state != State::Downloading || m_bytesWritten != m_imageSize)
        return false;

    m_state = State::DownloadComplete;
    return true;
}

bool SwUpdater::verifyAndActivate()
{
    if (m_state != State::DownloadComplete || !m_otaHandleValid)
        return false;

    esp_err_t error = esp_ota_end(m_otaHandle);
    m_otaHandleValid = false;
    if (error != ESP_OK)
    {
        Serial.printf("[OTA] Image verification failed: %s\n", esp_err_to_name(error));
        m_state = State::Failed;
        return false;
    }

    error = esp_ota_set_boot_partition(m_partition);
    if (error != ESP_OK)
    {
        Serial.printf("[OTA] Boot partition selection failed: %s\n", esp_err_to_name(error));
        m_state = State::Failed;
        return false;
    }

    m_state = State::Complete;
    return true;
}

void SwUpdater::abort()
{
    if (m_otaHandleValid)
    {
        const esp_err_t error = esp_ota_abort(m_otaHandle);
        if (error != ESP_OK)
            Serial.printf("[OTA] Abort failed: %s\n", esp_err_to_name(error));
        m_otaHandleValid = false;
    }

    if (m_state != State::Complete)
        m_state = State::Failed;
}

#else

SwUpdater::~SwUpdater() = default;

void SwUpdater::setTransportReady(bool)
{
}

bool SwUpdater::enterProgrammingSession()
{
    return false;
}

bool SwUpdater::checkProgrammingDependencies() const
{
    return false;
}

bool SwUpdater::eraseInactivePartition()
{
    return false;
}

bool SwUpdater::requestDownload(size_t)
{
    return false;
}

size_t SwUpdater::expectedTransferDataSize() const
{
    return 0;
}

uint8_t SwUpdater::expectedBlockSequence() const
{
    return 0;
}

bool SwUpdater::transferData(uint8_t, const uint8_t *, size_t)
{
    return false;
}

bool SwUpdater::transferExit()
{
    return false;
}

bool SwUpdater::verifyAndActivate()
{
    return false;
}

void SwUpdater::abort()
{
}

#endif
