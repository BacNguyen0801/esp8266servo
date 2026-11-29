#pragma once

#include <Arduino.h>
#include "swStorage.h"

class SwWifiConn
{
public:
    bool begin();

    bool setSsid(const String &ssid);
    String getSsid() const;

    bool setPassword(const String &password);
    String getPassword() const;

    bool connect();
    void disconnect();
    bool reconnect();
    bool isConnected() const;
    bool isChanged() const;
    void updateConnectionStatus();

private:
    bool saveCredentials();
    bool isStorageReady() const;

    SwStorage m_storage;
    String m_ssid;
    String m_password;
    bool m_storageReady = false;
    bool m_credentialsChanged = false;
    bool m_connectionPending = false;
    uint32_t m_connectionStartedAtMs = 0;
};
