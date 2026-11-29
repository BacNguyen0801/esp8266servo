#include "swWifiConn.h"

#if defined(ARDUINO_ARCH_ESP32)
#include <WiFi.h>
#else
#include <ESP8266WiFi.h>
#endif

#ifndef WIFI_DEFAULT_SSID
#define WIFI_DEFAULT_SSID "Pixel_Bac"
#endif

#ifndef WIFI_DEFAULT_PASSWORD
#define WIFI_DEFAULT_PASSWORD "0902630801"
#endif

namespace
{
constexpr uint8_t WIFI_MAX_SSID_LENGTH = 32;
constexpr uint8_t WIFI_MAX_PASSWORD_LENGTH = 63;
constexpr uint32_t WIFI_CONNECTION_TIMEOUT_MS = 10000;

bool IsValidPassword(const String &password)
{
    return password.length() == 0 ||
        (password.length() >= 8 && password.length() <= WIFI_MAX_PASSWORD_LENGTH);
}
}

bool SwWifiConn::begin()
{
    if (!m_storage.begin())
        return false;

    m_storageReady = true;
    WiFi.persistent(false);

    if (!m_storage.hasWifiCredentials())
    {
        const String defaultSsid = WIFI_DEFAULT_SSID;
        const String defaultPassword = WIFI_DEFAULT_PASSWORD;
        if (defaultSsid.length() == 0)
            return true;

        if (defaultSsid.length() > WIFI_MAX_SSID_LENGTH ||
            !IsValidPassword(defaultPassword))
        {
            Serial.println("[WIFI] Default credentials are invalid");
            return false;
        }

        m_ssid = defaultSsid;
        m_password = defaultPassword;
        if (!saveCredentials())
        {
            m_ssid = "";
            m_password = "";
            return false;
        }

        Serial.println("[WIFI] Default credentials saved");
        return true;
    }

    if (!m_storage.loadWifiCredentials(m_ssid, m_password))
        return false;
    if (m_ssid.length() > WIFI_MAX_SSID_LENGTH ||
        !IsValidPassword(m_password))
    {
        Serial.println("[WIFI] Stored credentials are invalid");
        return false;
    }

    return true;
}

bool SwWifiConn::setSsid(const String &ssid)
{
    if (!isStorageReady() || ssid.length() > WIFI_MAX_SSID_LENGTH)
    {
        Serial.println("[WIFI] Cannot set SSID: storage unavailable or SSID too long");
        return false;
    }

    if (m_ssid == ssid)
        return true;

    const String previousSsid = m_ssid;
    m_ssid = ssid;
    if (!saveCredentials())
    {
        m_ssid = previousSsid;
        return false;
    }

    m_credentialsChanged = true;
    return true;
}

String SwWifiConn::getSsid() const
{
    return m_ssid;
}

bool SwWifiConn::setPassword(const String &password)
{
    if (!isStorageReady() || !IsValidPassword(password))
    {
        Serial.println("[WIFI] Cannot set password: storage unavailable or password length is invalid");
        return false;
    }

    if (m_password == password)
        return true;

    const String previousPassword = m_password;
    m_password = password;
    if (!saveCredentials())
    {
        m_password = previousPassword;
        return false;
    }

    m_credentialsChanged = true;
    return true;
}

String SwWifiConn::getPassword() const
{
    return m_password;
}

bool SwWifiConn::connect()
{
    if (!isStorageReady() || m_ssid.length() == 0 || !IsValidPassword(m_password))
    {
        Serial.println("[WIFI] Cannot connect: storage or credentials are invalid");
        Serial.println("[WIFI] Connection not successful");
        return false;
    }

    WiFi.mode(WIFI_STA);
    m_connectionStartedAtMs = millis();
    m_connectionPending = true;
    WiFi.begin(m_ssid.c_str(), m_password.c_str());
    m_credentialsChanged = false;
    Serial.printf("[WIFI] Connection attempt started for SSID: %s\n", m_ssid.c_str());
    return true;
}

void SwWifiConn::disconnect()
{
    m_connectionPending = false;
    WiFi.disconnect();
}

bool SwWifiConn::reconnect()
{
    if (m_ssid.length() == 0)
    {
        Serial.println("[WIFI] Cannot reconnect: SSID is empty");
        return false;
    }

    WiFi.disconnect();
    return connect();
}

bool SwWifiConn::isConnected() const
{
    return WiFi.status() == WL_CONNECTED;
}

bool SwWifiConn::isChanged() const
{
    return m_credentialsChanged;
}

void SwWifiConn::updateConnectionStatus()
{
    if (!m_connectionPending)
        return;

    const int status = WiFi.status();
    if (status == WL_CONNECTED)
    {
        m_connectionPending = false;
        Serial.printf("[WIFI] Connection successful: %s\n", m_ssid.c_str());
        return;
    }

    if (status == WL_CONNECT_FAILED ||
        status == WL_NO_SSID_AVAIL ||
        millis() - m_connectionStartedAtMs >= WIFI_CONNECTION_TIMEOUT_MS)
    {
        m_connectionPending = false;
        Serial.printf("[WIFI] Connection not successful (status %d)\n", status);
    }
}

bool SwWifiConn::saveCredentials()
{
    return m_storage.saveWifiCredentials(m_ssid, m_password);
}

bool SwWifiConn::isStorageReady() const
{
    return m_storageReady;
}
