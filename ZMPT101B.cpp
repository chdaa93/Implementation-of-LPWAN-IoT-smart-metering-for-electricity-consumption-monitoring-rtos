/**
 * @file    ZMPT101B.cpp
 * @brief   Implementation of ZMPT101B AC Voltage Sensor Library
 * @author  Smart Meter Team
 * @version 2.0
 */

#include "ZMPT101B.h"
#include <Arduino.h>
#include <math.h>

using namespace SensorConfig;
using namespace MeasurementConfig;
using namespace HardwareConfig;

/**
 * @brief Constructor - Initialize ZMPT101B sensor
 * @param pin Analog pin connected to sensor output
 */
ZMPT101B::ZMPT101B(uint8_t pin)
    : m_zeroPoint(ADC_MAX_VALUE / 2),  // Default to mid-point (2047 for 12-bit)
      m_sensitivity(ZMPT101B_SENSITIVITY),
      m_pin(pin),
      m_lastInstantaneous(0.0),
      m_cachedADC(0),
      m_isHealthy(false)
{
    // Sensor is not healthy until calibrated
}

/**
 * @brief Calibrate sensor to find zero-point offset
 *
 * This function measures the ADC value when no AC voltage is present.
 * The ZMPT101B outputs VCC/2 at zero input, but the exact value varies
 * due to component tolerances.
 *
 * @return Zero-point ADC value
 * @note Must be called during setup when no voltage is present
 */
uint16_t ZMPT101B::calibrate() {
    uint32_t accumulator = 0;

    // Take multiple samples for accuracy
    for (uint16_t i = 0; i < ZMPT101B_CALIBRATION_SAMPLES; ++i) {
        accumulator += analogRead(m_pin);
    }

    // Calculate average zero-point
    m_zeroPoint = static_cast<uint16_t>(accumulator / ZMPT101B_CALIBRATION_SAMPLES);

    // Sensor is now healthy after successful calibration
    m_isHealthy = true;

    return m_zeroPoint;
}

/**
 * @brief Manually set zero-point calibration value
 * @param zeroPoint ADC value representing zero voltage
 */
void ZMPT101B::setZeroPoint(uint16_t zeroPoint) {
    m_zeroPoint = zeroPoint;
    m_isHealthy = true;  // Assume healthy if manually calibrated
}

/**
 * @brief Set voltage sensitivity calibration
 * @param sensitivity Sensor sensitivity factor
 */
void ZMPT101B::setSensitivity(double sensitivity) {
    if (sensitivity > 0.0) {
        m_sensitivity = sensitivity;
    }
}

/**
 * @brief Read ADC value (cached to avoid redundant calls)
 * @return Raw ADC value
 */
uint16_t ZMPT101B::readADC() {
    m_cachedADC = static_cast<uint16_t>(analogRead(m_pin));
    return m_cachedADC;
}

/**
 * @brief Check if voltage is near zero (idle detection)
 * @param voltage Voltage value in Volts
 * @return true if voltage is in idle/zero range
 */
bool ZMPT101B::isNearZero(double voltage) const {
    return (voltage >= ZMPT101B_ZERO_VOLTAGE_LOW &&
            voltage <= ZMPT101B_ZERO_VOLTAGE_HIGH);
}

/**
 * @brief Measure DC voltage (averaged over multiple samples)
 *
 * Useful for debugging or measuring DC offset drift.
 *
 * @return DC voltage in Volts
 */
double ZMPT101B::getVoltageDC() {
    int32_t accumulator = 0;

    // Accumulate offset-corrected samples
    for (uint16_t i = 0; i < ZMPT101B_DC_AVERAGE_SAMPLES; ++i) {
        int16_t offsetCorrected = analogRead(m_pin) - static_cast<int16_t>(m_zeroPoint);
        accumulator += offsetCorrected;
    }

    // Calculate average and convert to voltage
    const double averageADC = static_cast<double>(accumulator) / ZMPT101B_DC_AVERAGE_SAMPLES;
    const double voltage = (averageADC / ADC_SCALE) * ADC_REFERENCE_VOLTAGE / m_sensitivity;

    return voltage;
}

/**
 * @brief Measure AC RMS voltage over one complete cycle
 *
 * Calculates the RMS (Root Mean Square) voltage by sampling over exactly
 * one AC period. Uses the sum-of-squares method for accurate RMS calculation.
 *
 * Algorithm:
 * 1. Calculate AC period from frequency (e.g., 50Hz → 20ms)
 * 2. Sample continuously for one complete period
 * 3. For each sample:
 *    - Read ADC value
 *    - Subtract zero-point offset
 *    - Square the value and accumulate
 * 4. Calculate RMS: sqrt(sum of squares / count)
 * 5. Convert to actual voltage
 *
 * @param frequency AC line frequency in Hz (default 50)
 * @return RMS voltage in Volts (0 if near zero or invalid)
 */
double ZMPT101B::getVoltageAC(uint16_t frequency) {
    // Validation: check frequency is reasonable
    if (frequency < 40 || frequency > 70) {
        // Invalid frequency (outside 40-70 Hz range)
        return 0.0;
    }

    // Calculate one complete AC period in microseconds
    // Example: 50Hz → period = 1,000,000/50 = 20,000 μs
    const uint32_t periodMicros = 1000000UL / frequency;
    const uint32_t startTime = micros();

    // Check if voltage is near zero before expensive calculation
    // Read once and cache the value
    const uint16_t initialReading = readADC();
    const double initialVoltage = (static_cast<double>(initialReading) / ADC_SCALE) * ADC_REFERENCE_VOLTAGE;

    if (isNearZero(initialVoltage)) {
        m_lastInstantaneous = 0.0;
        return 0.0;  // No voltage present
    }

    // Measurement variables
    uint64_t sumOfSquares = 0;
    uint32_t sampleCount = 0;

    // Sample for exactly one AC period
    while (micros() - startTime < periodMicros) {
        const uint16_t rawADC = readADC();
        const int32_t offsetCorrected = static_cast<int32_t>(rawADC) - static_cast<int32_t>(m_zeroPoint);

        // Accumulate square for RMS calculation
        sumOfSquares += static_cast<uint64_t>(offsetCorrected * offsetCorrected);
        ++sampleCount;
    }

    // Safety check: ensure we got enough samples
    if (sampleCount == 0) {
        m_isHealthy = false;
        return 0.0;
    }

    // Calculate RMS: sqrt(average of squares)
    const double meanSquare = static_cast<double>(sumOfSquares) / sampleCount;
    const double rmsADC = sqrt(meanSquare);

    // Convert ADC counts to actual voltage
    const double rmsVoltage = (rmsADC / ADC_SCALE) * ADC_REFERENCE_VOLTAGE / m_sensitivity;

    // Store for instantaneous reading
    m_lastInstantaneous = rmsVoltage;

    return rmsVoltage;
}

/**
 * @brief Get instantaneous voltage reading
 *
 * Returns the last calculated voltage from getVoltageAC() without
 * performing a new measurement. Useful for quick access to current value.
 *
 * @return Last measured voltage in Volts
 */
double ZMPT101B::getInstantaneousVoltage() {
    // Read once, check if near zero, and return
    const uint16_t rawADC = readADC();
    const double voltage = (static_cast<double>(rawADC) / ADC_SCALE) * ADC_REFERENCE_VOLTAGE;

    if (isNearZero(voltage)) {
        return 0.0;
    }

    // Calculate instantaneous value from last ADC reading
    const int32_t offsetCorrected = static_cast<int32_t>(m_cachedADC) - static_cast<int32_t>(m_zeroPoint);
    const double instantaneous = (static_cast<double>(offsetCorrected) / ADC_SCALE) *
                                  ADC_REFERENCE_VOLTAGE / m_sensitivity;

    return instantaneous;
}
