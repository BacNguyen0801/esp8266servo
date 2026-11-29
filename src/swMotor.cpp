#include "swMotor.h"

namespace
{
constexpr uint16_t SERVO_STOP_US = 1500;
constexpr uint16_t SERVO_CLOCKWISE_US = 1550;
constexpr uint16_t SERVO_ANTICLOCKWISE_US = 1450;
constexpr uint32_t SERVO_RUN_DURATION_MS = 50;
constexpr uint32_t VOLTAGE_UNCHANGED_OFFSET_MV = 100;
constexpr uint8_t ADC_VOLTAGE_MIN_TARGET = 3;
constexpr uint8_t ADC_VOLTAGE_MAX_TARGET = 24;
constexpr uint8_t ADC_WINDOW_SIZE = 4;

#if defined(ARDUINO_ARCH_ESP32)
#if defined(CONFIG_IDF_TARGET_ESP32S3)
constexpr uint8_t SERVO_PIN = 4;
constexpr uint8_t ADC_INPUT_PIN = 1;
#else
constexpr uint8_t SERVO_PIN = 4;
constexpr uint8_t ADC_INPUT_PIN = 36;
constexpr uint8_t DAC_OUTPUT_PIN = 25;
#endif
constexpr uint16_t ADC_FULL_SCALE_INPUT_MV = 4095;
#else
constexpr uint8_t SERVO_PIN = D2;
constexpr uint8_t ADC_INPUT_PIN = A0;
constexpr uint16_t ADC_FULL_SCALE_INPUT_MV = 1023;
#endif

constexpr uint16_t ADC_FULL_SCALE_PHYSICAL_MV = 33000;

struct AdcCalibrationPoint
{
    uint16_t raw;
    uint32_t physicalVoltageMv;
};

#if defined(ARDUINO_ARCH_ESP32)
constexpr AdcCalibrationPoint ADC_CALIBRATION_TABLE[] = {
    {0, 0},
    {240, 3300},
    {409, 4700},
    {815, 8230},
    {1120, 10730},
    {1194, 11340},
    {1412, 13180},
    {1530, 14150},
    {1709, 15600},
    {2014, 18220},
    {2336, 20000},
    {2813, 24800},
    {4095, 33000},
};
#else
constexpr AdcCalibrationPoint ADC_CALIBRATION_TABLE[] = {
    {0, 0},
    {240 >> 2, 3300},
    {409 >> 2, 4700},
    {815 >> 2, 8230},
    {1120 >> 2, 10730},
    {1194 >> 2, 11340},
    {1412 >> 2, 13180},
    {1530 >> 2, 14150},
    {1709 >> 2, 15600},
    {2014 >> 2, 18220},
    {2336 >> 2, 20000},
    {2813 >> 2, 24800},
    {4095 >> 2, 33000},
};
#endif

constexpr uint16_t PULSE_MOTOR_TABLE_REFERENCE[24] = {
    0, 35, 49, 65, 85,
    109, 136, 166, 199, 233, 269,
    307, 500, 500, 500, 500, 500,
    500, 500, 500, 500, 500, 500, 500
};
}

void SwMotor::begin()
{
    pinMode(ADC_INPUT_PIN, INPUT);
#if defined(ARDUINO_ARCH_ESP32)
    analogReadResolution(12);
    analogSetPinAttenuation(ADC_INPUT_PIN, ADC_11db);
#if !defined(CONFIG_IDF_TARGET_ESP32S3)
    dacWrite(DAC_OUTPUT_PIN, 85);
#endif
#endif

    m_servo.attach(SERVO_PIN);
    m_servo.writeMicroseconds(SERVO_STOP_US);

    Serial.print("[INIT] Servo initialized on ");
#if defined(ARDUINO_ARCH_ESP32)
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    Serial.println("ESP32-S3 GPIO 4");
    Serial.println("[INIT] ADC voltage monitoring enabled on ESP32-S3 GPIO 1");
#else
    Serial.println("ESP32 GPIO 4");
    Serial.println("[INIT] ADC voltage monitoring enabled on ESP32 GPIO 36");
#endif
#else
    Serial.println("ESP8266 D2");
    Serial.println("[INIT] ADC voltage monitoring enabled on ESP8266 A0");
#endif
}

SwMotor::CommandResult SwMotor::setDirection(uint8_t direction)
{
    uint16_t pulseUs;
    switch (direction)
    {
        case 0x00:
            pulseUs = SERVO_CLOCKWISE_US;
            break;
        case 0x01:
            pulseUs = SERVO_ANTICLOCKWISE_US;
            break;
        default:
            Serial.printf("[RX] Invalid direction: 0x%02X\n", direction);
            return CommandResult::Rejected;
    }

    m_targetPulseUs = pulseUs;
    m_commandStartMs = millis();
    m_voltageControlActive = false;
    m_stopMotorRequested = false;
    m_voltageIncreaseTarget = false;
    m_voltageTargetMv = 0;
    m_newCommand = true;

    Serial.printf("[RX] Set servo direction: %s -> %u us\n",
                  (direction == 0x00) ? "clockwise" : "anticlockwise",
                  pulseUs);
    return CommandResult::Started;
}

SwMotor::CommandResult SwMotor::setVoltageTarget(uint8_t targetVolts)
{
    if (targetVolts < ADC_VOLTAGE_MIN_TARGET ||
        targetVolts > ADC_VOLTAGE_MAX_TARGET)
    {
        Serial.printf("[RX] Invalid target voltage: %u (valid 3..24 V)\n", targetVolts);
        return CommandResult::Rejected;
    }

    const uint32_t currentVoltageMv = readMeasuredVoltageMv();
    const uint32_t targetVoltageMv = static_cast<uint32_t>(targetVolts) * 1000U;
    const bool shouldIncrease = currentVoltageMv < targetVoltageMv;
    if (isVoltageTargetReached(
            currentVoltageMv, shouldIncrease, targetVoltageMv))
    {
        m_servo.writeMicroseconds(SERVO_STOP_US);
        Serial.printf("[RX] Voltage target already reached: %lu mV (target %lu mV)\n",
                      static_cast<unsigned long>(currentVoltageMv),
                      static_cast<unsigned long>(targetVoltageMv));
        completeVoltageAdjustment();
        return CommandResult::Completed;
    }

    m_targetPulseUs = getVoltageControlPulseUs(
        currentVoltageMv, targetVoltageMv, shouldIncrease);
    m_commandStartMs = millis();
    m_voltageControlActive = true;
    m_stopMotorRequested = false;
    m_voltageIncreaseTarget = shouldIncrease;
    m_voltageTargetMv = targetVoltageMv;
    m_lastMeasuredVoltageMv = currentVoltageMv;
    m_voltageUnchangedCount = 0;
    m_newCommand = true;

    Serial.printf("[RX] Set voltage target: %lu mV, current %lu mV -> %s\n",
                  static_cast<unsigned long>(targetVoltageMv),
                  static_cast<unsigned long>(currentVoltageMv),
                  shouldIncrease ? "clockwise" : "anticlockwise");
    return CommandResult::Started;
}

SwMotor::Completion SwMotor::controlTask()
{
    if (!m_newCommand)
    {
        m_servo.writeMicroseconds(SERVO_STOP_US);
        return Completion::None;
    }

    if (m_stopMotorRequested)
    {
        const bool wasVoltageControlActive = m_voltageControlActive;
        m_servo.writeMicroseconds(SERVO_STOP_US);
        if (wasVoltageControlActive)
        {
            completeVoltageAdjustment();
            return Completion::VoltageTarget;
        }

        m_newCommand = false;
        Serial.printf("[MOTOR] Stop after %lu ms -> %u us\n",
                      static_cast<unsigned long>(millis() - m_commandStartMs),
                      SERVO_STOP_US);
        return Completion::Direction;
    }

    m_servo.writeMicroseconds(m_targetPulseUs);
    return Completion::None;
}

void SwMotor::monitorTask()
{
    if (!m_newCommand || m_stopMotorRequested)
        return;

    const uint32_t elapsedMs = millis() - m_commandStartMs;
    if (!m_voltageControlActive)
    {
        if (elapsedMs >= SERVO_RUN_DURATION_MS)
            requestStop();
        return;
    }

    const uint32_t currentVoltageMv = readMeasuredVoltageMv();
    if (isVoltageTargetReached(
            currentVoltageMv, m_voltageIncreaseTarget, m_voltageTargetMv))
    {
        Serial.printf("[MOTOR] Voltage target reached: %lu mV (target %lu mV, elapsed %lu ms)\n",
                      static_cast<unsigned long>(currentVoltageMv),
                      static_cast<unsigned long>(m_voltageTargetMv),
                      static_cast<unsigned long>(elapsedMs));
        requestStop();
        return;
    }

    m_targetPulseUs = getVoltageControlPulseUs(
        currentVoltageMv, m_voltageTargetMv, m_voltageIncreaseTarget);
    if (isVoltageUnchanged(currentVoltageMv))
    {
        Serial.printf("[MOTOR] Voltage unchanged 5 times: stopped at %lu mV (target %lu mV, elapsed %lu ms)\n",
                      static_cast<unsigned long>(currentVoltageMv),
                      static_cast<unsigned long>(m_voltageTargetMv),
                      static_cast<unsigned long>(elapsedMs));
        requestStop();
    }
}

uint32_t SwMotor::readMeasuredVoltageMv()
{
    static uint16_t samples[ADC_WINDOW_SIZE] = {};
    static uint8_t sampleCount = 0;
    static uint8_t nextSampleIndex = 0;
    static uint32_t rawSum = 0;

    if (sampleCount == ADC_WINDOW_SIZE)
        rawSum -= samples[nextSampleIndex];

    samples[nextSampleIndex] = analogRead(ADC_INPUT_PIN);
    rawSum += samples[nextSampleIndex];
    if (sampleCount < ADC_WINDOW_SIZE)
        ++sampleCount;
    nextSampleIndex = (nextSampleIndex + 1) % ADC_WINDOW_SIZE;

    const uint16_t averagedRaw = static_cast<uint16_t>(rawSum / sampleCount);
    Serial.printf("[ADC] Raw: %u, Avg: %u, Samples: %u\n",
                  analogRead(ADC_INPUT_PIN),
                  averagedRaw,
                  sampleCount);

    if (averagedRaw >= ADC_FULL_SCALE_INPUT_MV)
        return ADC_FULL_SCALE_PHYSICAL_MV;

    const size_t calibrationPointCount =
        sizeof(ADC_CALIBRATION_TABLE) / sizeof(ADC_CALIBRATION_TABLE[0]);
    for (size_t i = 1; i < calibrationPointCount; ++i)
    {
        const AdcCalibrationPoint &lower = ADC_CALIBRATION_TABLE[i - 1];
        const AdcCalibrationPoint &upper = ADC_CALIBRATION_TABLE[i];
        if (averagedRaw <= upper.raw)
        {
            return lower.physicalVoltageMv +
                (static_cast<uint32_t>(averagedRaw - lower.raw) *
                 (upper.physicalVoltageMv - lower.physicalVoltageMv)) /
                    (upper.raw - lower.raw);
        }
    }

    return ADC_CALIBRATION_TABLE[calibrationPointCount - 1].physicalVoltageMv;
}

bool SwMotor::isVoltageTargetReached(
    uint32_t currentVoltageMv,
    bool increaseTarget,
    uint32_t targetVoltageMv) const
{
    return increaseTarget
        ? currentVoltageMv >= targetVoltageMv
        : currentVoltageMv <= targetVoltageMv;
}

bool SwMotor::isVoltageUnchanged(uint32_t currentVoltageMv)
{
    if (m_lastMeasuredVoltageMv == 0)
    {
        m_lastMeasuredVoltageMv = currentVoltageMv;
        m_voltageUnchangedCount = 0;
        return false;
    }

    const uint32_t voltageDifferenceMv =
        currentVoltageMv > m_lastMeasuredVoltageMv
            ? currentVoltageMv - m_lastMeasuredVoltageMv
            : m_lastMeasuredVoltageMv - currentVoltageMv;

    if (voltageDifferenceMv <= VOLTAGE_UNCHANGED_OFFSET_MV)
    {
        if (m_voltageUnchangedCount < 255)
            ++m_voltageUnchangedCount;
    }
    else
    {
        m_lastMeasuredVoltageMv = currentVoltageMv;
        m_voltageUnchangedCount = 0;
    }

    return m_voltageUnchangedCount >= 100;
}

uint16_t SwMotor::getVoltageControlPulseUs(
    uint32_t currentVoltageMv,
    uint32_t targetVoltageMv,
    bool increaseTarget) const
{
    const uint32_t voltageGapMv = currentVoltageMv > targetVoltageMv
        ? currentVoltageMv - targetVoltageMv
        : targetVoltageMv - currentVoltageMv;
    const uint16_t voltageGapTenths =
        static_cast<uint16_t>((voltageGapMv + 50U) / 100U);
    const uint16_t maxGapIndex =
        (sizeof(PULSE_MOTOR_TABLE_REFERENCE) /
         sizeof(PULSE_MOTOR_TABLE_REFERENCE[0])) - 1;
    const uint16_t gapIndex = voltageGapTenths < maxGapIndex
        ? voltageGapTenths
        : maxGapIndex;
    const uint16_t pulseOffsetUs = PULSE_MOTOR_TABLE_REFERENCE[gapIndex];

    return increaseTarget
        ? SERVO_STOP_US + pulseOffsetUs
        : SERVO_STOP_US - pulseOffsetUs;
}

void SwMotor::requestStop()
{
    m_stopMotorRequested = true;
}

void SwMotor::completeVoltageAdjustment()
{
    m_newCommand = false;
    m_stopMotorRequested = true;
    m_voltageControlActive = false;
    m_voltageIncreaseTarget = false;
    m_voltageTargetMv = 0;
    m_lastMeasuredVoltageMv = 0;
    m_voltageUnchangedCount = 0;
}
