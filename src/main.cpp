#include <Arduino.h>
#include "swCmdProc.h"
#include "swMotor.h"
#include "swUpdater.h"
#include "swVersion.h"
#include "swWifiConn.h"

// ============================================================
// Configuration
// ============================================================

constexpr uint32_t RX_TASK_INTERVAL_MS    = 1;
constexpr uint32_t MOTOR_TASK_INTERVAL_MS = 20;
constexpr uint32_t MOTOR_MONITOR_TASK_INTERVAL_MS = 10;
constexpr uint32_t ALIVE_TASK_INTERVAL_MS = 10000;
constexpr uint32_t WIFI_TASK_INTERVAL_MS = 100;
constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 10000;

uint32_t g_aliveCounter = 0;

SwMotor g_motor;
SwUpdater g_swUpdater;
SwCmdProc g_swCmdProc(g_motor, g_swUpdater);
SwWifiConn g_wifiConnection;

// ============================================================
// Motor control task
// ============================================================

void MotorControlTask()
{
    switch (g_motor.controlTask())
    {
        case SwMotor::Completion::Direction:
            g_swCmdProc.sendServoDirectionResponse(Serial);
            break;
        case SwMotor::Completion::VoltageTarget:
            g_swCmdProc.sendVoltageTargetResponse(Serial);
            break;
        case SwMotor::Completion::None:
            break;
    }
}

// ============================================================
// Motor stop-condition monitor
// ============================================================

void MonitorConditionStopMotor()
{
    g_motor.monitorTask();
}

// ============================================================
// MCU alive monitor
// ============================================================

void AliveMonitorTask()
{
    ++g_aliveCounter;

    Serial.printf(
        "[MCU] eMotor Alive! Counter: %lu\n",
        (unsigned long)g_aliveCounter
    );
}

void WifiConnectionTask()
{
    static bool connectionAttempted = false;
    static uint32_t lastConnectionAttemptMs = 0;

    g_wifiConnection.updateConnectionStatus();
    const bool alreadyConnected = g_wifiConnection.isConnected();
    const bool credentialsChanged = g_wifiConnection.isChanged();
    if (g_wifiConnection.getSsid().length() == 0 ||
        (alreadyConnected && !credentialsChanged))
        return;

    const uint32_t now = millis();
    if (connectionAttempted && !credentialsChanged &&
        now - lastConnectionAttemptMs < WIFI_RETRY_INTERVAL_MS)
        return;

    const bool started = connectionAttempted || credentialsChanged
        ? g_wifiConnection.reconnect()
        : g_wifiConnection.connect();
    if (started)
    {
        connectionAttempted = true;
        lastConnectionAttemptMs = now;
    }
}

// ============================================================
// Arduino setup
// ============================================================

void setup()
{
#if defined(ARDUINO_ARCH_ESP32)
    constexpr size_t SERIAL_RX_BUFFER_SIZE =
        SwUpdater::MAX_TRANSFER_DATA_SIZE * 2;
    const size_t configuredRxBufferSize =
        Serial.setRxBufferSize(SERIAL_RX_BUFFER_SIZE);
#endif
    Serial.begin(921600);
    delay(500);

#if defined(ARDUINO_ARCH_ESP32)
    Serial.printf(
        "[INIT] UART RX buffer: %u bytes\n",
        static_cast<unsigned int>(configuredRxBufferSize));
    const size_t requiredRxBufferSize =
        SwUpdater::MAX_TRANSFER_DATA_SIZE + 2;
    const bool updaterTransportReady =
        configuredRxBufferSize >= requiredRxBufferSize;
    g_swUpdater.setTransportReady(updaterTransportReady);
    if (!updaterTransportReady)
    {
        Serial.printf(
            "[INIT] OTA disabled: UART RX buffer is %u bytes; %u required\n",
            static_cast<unsigned int>(configuredRxBufferSize),
            static_cast<unsigned int>(requiredRxBufferSize));
    }
#endif

    Serial.printf("[INIT] Software version: %s\n", SwVersion::get());
    g_motor.begin();
    g_wifiConnection.begin();
}

// ============================================================
// Cooperative task scheduler
// ============================================================

void loop()
{
    static uint32_t lastRxTask = 0;
    static uint32_t lastMotorTask = 0;
    static uint32_t lastMotorMonitorTask = 0;
    static uint32_t lastAliveTask = 0;
    static uint32_t lastWifiTask = 0;

    uint32_t now = millis();

    if (now - lastRxTask >= RX_TASK_INTERVAL_MS)
    {
        lastRxTask = now;
        g_swCmdProc.poll(Serial);
    }

    if (now - lastMotorTask >= MOTOR_TASK_INTERVAL_MS)
    {
        lastMotorTask = now;
        MotorControlTask();
    }

    if (now - lastMotorMonitorTask >= MOTOR_MONITOR_TASK_INTERVAL_MS)
    {
        lastMotorMonitorTask = now;
        MonitorConditionStopMotor();
    }

    if (now - lastAliveTask >= ALIVE_TASK_INTERVAL_MS)
    {
        lastAliveTask = now;
        AliveMonitorTask();
    }

    if (now - lastWifiTask >= WIFI_TASK_INTERVAL_MS)
    {
        lastWifiTask = now;
        WifiConnectionTask();
    }

    yield();
}
