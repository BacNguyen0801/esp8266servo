#include "swStorage.h"

#include <LittleFS.h>

namespace
{
constexpr char WIFI_CONFIG_PATH[] = "/wifi.cfg";
constexpr char WIFI_CONFIG_TEMP_PATH[] = "/wifi.tmp";
constexpr uint8_t WIFI_CONFIG_HEADER_SIZE = 7;
constexpr uint8_t WIFI_MAX_SSID_LENGTH = 32;
constexpr uint8_t WIFI_MAX_PASSWORD_LENGTH = 63;
}

bool SwStorage::begin()
{
    if (LittleFS.begin())
        return true;

    Serial.println("[STORAGE] LittleFS mount failed; formatting filesystem");
    if (!LittleFS.format() || !LittleFS.begin())
    {
        Serial.println("[STORAGE] Failed to format or mount LittleFS");
        return false;
    }

    return true;
}

bool SwStorage::hasWifiCredentials() const
{
    return LittleFS.exists(WIFI_CONFIG_PATH);
}

bool SwStorage::loadWifiCredentials(String &ssid, String &password) const
{
    File file = LittleFS.open(WIFI_CONFIG_PATH, "r");
    if (!file)
    {
        Serial.println("[STORAGE] Failed to open credential file");
        return false;
    }

    uint8_t header[WIFI_CONFIG_HEADER_SIZE];
    if (file.read(header, sizeof(header)) != sizeof(header) ||
        header[0] != 'W' || header[1] != 'I' || header[2] != 'F' ||
        header[3] != 'I' || header[4] != '1')
    {
        file.close();
        Serial.println("[STORAGE] Credential file has an invalid header");
        return false;
    }

    const uint8_t ssidLength = header[5];
    const uint8_t passwordLength = header[6];
    const uint16_t credentialsLength =
        static_cast<uint16_t>(ssidLength) + passwordLength;
    if (ssidLength > WIFI_MAX_SSID_LENGTH ||
        passwordLength > WIFI_MAX_PASSWORD_LENGTH ||
        file.size() != WIFI_CONFIG_HEADER_SIZE + credentialsLength)
    {
        file.close();
        Serial.println("[STORAGE] Credential file has invalid lengths");
        return false;
    }

    uint8_t credentials[WIFI_MAX_SSID_LENGTH + WIFI_MAX_PASSWORD_LENGTH];
    if (file.read(credentials, credentialsLength) != credentialsLength)
    {
        file.close();
        Serial.println("[STORAGE] Failed to read credentials");
        return false;
    }
    file.close();

    String loadedSsid;
    String loadedPassword;
    loadedSsid.reserve(ssidLength);
    loadedPassword.reserve(passwordLength);
    for (uint8_t i = 0; i < ssidLength; ++i)
        loadedSsid += static_cast<char>(credentials[i]);
    for (uint8_t i = 0; i < passwordLength; ++i)
        loadedPassword += static_cast<char>(credentials[ssidLength + i]);

    ssid = loadedSsid;
    password = loadedPassword;
    return true;
}

bool SwStorage::saveWifiCredentials(
    const String &ssid,
    const String &password) const
{
    if (ssid.length() > WIFI_MAX_SSID_LENGTH ||
        password.length() > WIFI_MAX_PASSWORD_LENGTH)
    {
        Serial.println("[STORAGE] Credentials exceed storage limits");
        return false;
    }

    File file = LittleFS.open(WIFI_CONFIG_TEMP_PATH, "w");
    if (!file)
    {
        Serial.println("[STORAGE] Failed to open temporary credential file");
        return false;
    }

    const uint8_t header[WIFI_CONFIG_HEADER_SIZE] = {
        'W', 'I', 'F', 'I', '1',
        static_cast<uint8_t>(ssid.length()),
        static_cast<uint8_t>(password.length())
    };

    bool written = file.write(header, sizeof(header)) == sizeof(header);
    if (written && ssid.length() > 0)
    {
        written = file.write(
            reinterpret_cast<const uint8_t *>(ssid.c_str()),
            ssid.length()) == ssid.length();
    }
    if (written && password.length() > 0)
    {
        written = file.write(
            reinterpret_cast<const uint8_t *>(password.c_str()),
            password.length()) == password.length();
    }
    file.close();

    if (!written)
    {
        LittleFS.remove(WIFI_CONFIG_TEMP_PATH);
        Serial.println("[STORAGE] Failed to write credentials");
        return false;
    }

    if (!LittleFS.rename(WIFI_CONFIG_TEMP_PATH, WIFI_CONFIG_PATH))
    {
        LittleFS.remove(WIFI_CONFIG_TEMP_PATH);
        Serial.println("[STORAGE] Failed to replace credential file");
        return false;
    }

    return true;
}
