#pragma once

#include <Arduino.h>

class SwStorage
{
public:
    bool begin();
    bool hasWifiCredentials() const;
    bool loadWifiCredentials(String &ssid, String &password) const;
    bool saveWifiCredentials(const String &ssid, const String &password) const;
};
