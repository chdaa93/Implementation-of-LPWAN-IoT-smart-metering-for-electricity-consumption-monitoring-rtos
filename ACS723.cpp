/**
 * @file    ACS723.cpp
 * @brief   Implementation of ACS723 Hall-Effect Current Sensor Library
 * @author  Smart Meter Team
 * @version 2.0
 */

#include "ACS723.h"
#include <Arduino.h>
#include <math.h>

using namespace SensorConfig;
using namespace MeasurementConfig;
using namespace HardwareConfig;

/**
 * @brief Constructor - Initialize ACS723 sensor
 * @param pin Analog pin connected to sensor output
 */
ACS723::ACS723(uint8_t pin)
    : m_zeroPoint(ADC_MAX_VALUE / 2),  // Default to mid-point
      m_sensitivity(ACS723_SENSITIVITY_MV_PER_A),
      m_pin(pin),
      m_lastInstantaneous(0.0),
      m_isHealthy(false),
      m_noiseFilterEnabled(true),
      m_noiseFilterLow(ACS723_NOISE_FILTER_LOW_A),
      m_noiseFilterHigh(ACS723_NOISE_FILTER_HIGH_A)
{
    // Sensor is not healthy until calibrated
}

/**
 * @brief Calibrate sensor to find zero-current ADC value
 *
 * IMPORTANT: No current should be flowing during calibration!
 *
 * The ACS723 outputs VCC/2 when current = 0A. Due to component
 * tolerances and ADC offset, this value varies slightly.
 *
 * @return Zero-current ADC value (typically ~2047 for 12-bit)
 */
uint16_t ACS723::calibrate() {
    uint32_t accumulator = 0;

    // Accumulate samples for accurate zero-point
    for (uint16_t i = 0; i < ACS723_CALIBRATION_SAMPLES; ++i) {
        accumulator += analogRead(m_pin);
    }

    // Calculate average zero-point
    m_zeroPoint = static_cast<uint16_t>(accumulator / ACS723_CALIBRATION_SAMPLES);

    // Sensor is now healthy after successful calibration
    m_isHealthy = true;

    return m_zeroPoint;
}

/**
 * @brief Manually set zero-current calibration value
 * @param zeroPoint ADC value representing zero current
 */
void ACS723::setZeroPoint(uint16_t zeroPoint) {
    m_zeroPoint = zeroPoint;
    m_isHealthy = true;  // Assume healthy if manually calibrated
}

/**
 * @brief Set current sensitivity calibration
 * @param sensitivity Sensor sensitivity in mV/A
 */
void ACS723::setSensitivity(double sensitivity) {
    if (sensitivity > 0.0) {
        m_sensitivity = sensitivity;
    }
}

/**
 * @brief Set noise filter range
 * @param lowThreshold Lower bound in Amperes
 * @param highThreshold Upper bound in Amperes
 */
void ACS723::setNoiseFilterRange(double lowThreshold, double highThreshold) {
    if (lowThreshold < highThreshold) {
        m_noiseFilterLow = lowThreshold;
        m_noiseFilterHigh = highThreshold;
    }
}

/**
 * @brief Apply noise filter to current reading
 *
 * Filters out readings that fall within a known noise range.
 * This is hardware-specific and can be disabled if not needed.
 *
 * @param current Raw current measurement
 * @return Filtered current (0 if in noise range, otherwise unchanged)
 */
double ACS723::applyNoiseFilter(double current) const {
    if (!m_noiseFilterEnabled) {
        return current;
    }

    const double absCurrent = fabs(current);
    if (absCurrent > m_noiseFilterLow && absCurrent < m_noiseFilterHigh) {
        return 0.0;  // Filter out noise
    }

    return current;
}

/**
 * @brief Measure DC current (averaged over multiple samples)
 *
 * Takes multiple samples and averages them to reduce noise.
 * Useful for measuring steady DC loads.
 *
 * Calculation:
 * 1. Read ADC and subtract zero-offset
 * 2. Average multiple readings
 * 3. Convert to current: (ADC / ADC_SCALE) × VREF / sensitivity
 *
 * @return DC current in Amperes (positive or negative)
 */
double ACS723::getCurrentDC() {
    int32_t accumulator = 0;

    // Accumulate offset-corrected samples
    for (uint16_t i = 0; i < ACS723_DC_AVERAGE_SAMPLES; ++i) {
        const int16_t offsetCorrected = analogRead(m_pin) - static_cast<int16_t>(m_zeroPoint);
        accumulator += offsetCorrected;
    }

    // Calculate average and convert to current
    // Formula: I = (ADC_avg / ADC_SCALE) × (VREF / sensitivity)
    const double averageADC = static_cast<double>(accumulator) / ACS723_DC_AVERAGE_SAMPLES;
    const double current = (averageADC / ADC_SCALE) * ADC_REFERENCE_VOLTAGE / m_sensitivity;

    return current;
}

/**
 * @brief Measure AC RMS current over one complete cycle
 *
 * Measures RMS current over exactly one complete AC cycle for accuracy.
 * Uses sum-of-squares method: I_rms = √(average of I²)
 *
 * Algorithm:
 * 1. Validate frequency is in reasonable range (40-70 Hz)
 * 2. Calculate AC period from frequency (e.g., 50Hz → 20ms)
 * 3. Sample continuously for one complete period
 * 4. For each sample:
 *    - Read ADC value
 *    - Subtract zero-point offset
 *    - Square the value and accumulate
 * 5. Calculate RMS: √(sum of squares / count)
 * 6. Convert to actual current
 * 7. Apply configurable noise filter
 *
 * @param frequency AC line frequency in Hz (default 50)
 * @return RMS current in Amperes
 */
double ACS723::getCurrentAC(uint16_t frequency) {
    // Validation: check frequency is reasonable
    if (frequency < 40 || frequency > 70) {
        // Invalid frequency (outside 40-70 Hz range)
        m_isHealthy = false;
        return 0.0;
    }

    // Calculate one complete AC period in microseconds
    // Example: 50Hz → period = 1,000,000/50 = 20,000 μs = 20 ms
    const uint32_t periodMicros = 1000000UL / frequency;
    const uint32_t startTime = micros();

    // Measurement variables
    uint64_t sumOfSquares = 0;
    uint32_t sampleCount = 0;
    int32_t lastSample = 0;

    // Sample for exactly one AC period
    while (micros() - startTime < periodMicros) {
        const uint16_t rawADC = analogRead(m_pin);
        lastSample = static_cast<int32_t>(rawADC) - static_cast<int32_t>(m_zeroPoint);

        // Accumulate square of current (for RMS)
        sumOfSquares += static_cast<uint64_t>(lastSample * lastSample);
        ++sampleCount;
    }

    // Safety check: ensure we got enough samples
    if (sampleCount == 0) {
        m_isHealthy = false;
        return 0.0;
    }

    // Calculate RMS: I_rms = √(sum of I² / N)
    const double meanSquare = static_cast<double>(sumOfSquares) / sampleCount;
    const double rmsADC = sqrt(meanSquare);

    // Convert ADC counts to actual current
    const double rmsCurrent = (rmsADC / ADC_SCALE) * ADC_REFERENCE_VOLTAGE / m_sensitivity;

    // Store last instantaneous reading for quick access
    m_lastInstantaneous = (static_cast<double>(lastSample) / ADC_SCALE) *
                          ADC_REFERENCE_VOLTAGE / m_sensitivity;

    // Apply noise filter before returning
    const double filteredCurrent = applyNoiseFilter(rmsCurrent);

    return filteredCurrent;
}

/**
 * @brief Get instantaneous current reading
 *
 * Returns the last sample from the most recent AC or DC measurement.
 * Provides quick access without performing a new measurement.
 *
 * @return Current in Amperes at the last sample moment
 */
double ACS723::getInstantaneousCurrent() const {
    return m_lastInstantaneous;
}
