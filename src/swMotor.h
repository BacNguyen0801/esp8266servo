#pragma once

#include <Arduino.h>
#if defined(ARDUINO_ARCH_ESP32)
#include <ESP32Servo.h>
#else
#include <Servo.h>
#endif

class SwMotor
{
public:
    enum class CommandResult
    {
        Rejected,
        Started,
        Completed
    };

    enum class Completion
    {
        None,
        Direction,
        VoltageTarget
    };

    void begin();
    CommandResult setDirection(uint8_t direction);
    CommandResult setVoltageTarget(uint8_t targetVolts);
    Completion controlTask();
    void monitorTask();

private:
    uint32_t readMeasuredVoltageMv();
    bool isVoltageTargetReached(
        uint32_t currentVoltageMv,
        bool increaseTarget,
        uint32_t targetVoltageMv) const;
    bool isVoltageUnchanged(uint32_t currentVoltageMv);
    uint16_t getVoltageControlPulseUs(
        uint32_t currentVoltageMv,
        uint32_t targetVoltageMv,
        bool increaseTarget) const;
    void requestStop();
    void completeVoltageAdjustment();

    Servo m_servo;
    uint16_t m_targetPulseUs = 1500;
    uint32_t m_commandStartMs = 0;
    bool m_newCommand = false;
    bool m_voltageControlActive = false;
    bool m_stopMotorRequested = false;
    bool m_voltageIncreaseTarget = false;
    uint32_t m_voltageTargetMv = 0;
    uint32_t m_lastMeasuredVoltageMv = 0;
    uint8_t m_voltageUnchangedCount = 0;
};
