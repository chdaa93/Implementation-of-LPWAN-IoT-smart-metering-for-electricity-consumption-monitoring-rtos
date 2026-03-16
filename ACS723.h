/**
 * @file    ACS723.h
 * @brief   ACS723 Hall-Effect Current Sensor Library
 * @author  Smart Meter Team
 * @version 2.0
 *
 * High-precision linear current measurement using Hall-effect technology.
 * Supports both AC and DC current measurement with noise filtering.
 */

#ifndef ACS723_H
#define ACS723_H

#include <Arduino.h>
#include "config.h"

/**
 * @class ACS723
 * @brief Driver for ACS723 Hall-effect current sensor
 *
 * The ACS723 is a linear Hall-effect current sensor that outputs a voltage
 * proportional to the measured current. Output is centered at VCC/2.
 *
 * Features:
 * - Auto-calibration for zero-current offset
 * - DC current measurement (averaged)
 * - AC RMS current calculation
 * - Instantaneous current reading
 * - Configurable noise filtering
 * - Health monitoring
 */
class ACS723 {
public:
    /**
     * @brief Constructor - Initialize sensor on specified pin
     * @param pin Analog pin connected to sensor output
     */
    explicit ACS723(uint8_t pin);

    /**
     * @brief Calibrate sensor to find zero-current ADC value
     * @return Zero-current ADC value (typically ~2047 for 12-bit)
     * @note Must be called during setup when no current is flowing
     */
    uint16_t calibrate();

    /**
     * @brief Manually set zero-current calibration value
     * @param zeroPoint ADC value representing zero current
     */
    void setZeroPoint(uint16_t zeroPoint);

    /**
     * @brief Set current sensitivity calibration
     * @param sensitivity Sensor sensitivity in mV/A
     */
    void setSensitivity(double sensitivity);

    /**
     * @brief Get sensitivity value
     * @return Current sensitivity in mV/A
     */
    double getSensitivity() const { return m_sensitivity; }

    /**
     * @brief Enable/disable noise filtering
     * @param enable true to enable noise filter
     */
    void setNoiseFilterEnabled(bool enable) { m_noiseFilterEnabled = enable; }

    /**
     * @brief Set noise filter range
     * @param lowThreshold Lower bound in Amperes
     * @param highThreshold Upper bound in Amperes
     */
    void setNoiseFilterRange(double lowThreshold, double highThreshold);

    /**
     * @brief Measure DC current (averaged over multiple samples)
     * @return DC current in Amperes
     */
    double getCurrentDC();

    /**
     * @brief Measure AC RMS current over one complete cycle
     * @param frequency AC line frequency in Hz (default 50)
     * @return RMS current in Amperes
     */
    double getCurrentAC(uint16_t frequency = SensorConfig::DEFAULT_AC_FREQUENCY_HZ);

    /**
     * @brief Get instantaneous current reading
     * @return Current in Amperes at this moment
     */
    double getInstantaneousCurrent() const;

    /**
     * @brief Check if sensor readings are valid
     * @return true if sensor is operating normally
     */
    bool isHealthy() const { return m_isHealthy; }

private:
    /**
     * @brief Apply noise filter to current reading
     * @param current Raw current measurement
     * @return Filtered current (0 if in noise range)
     */
    double applyNoiseFilter(double current) const;

    uint16_t m_zeroPoint;           ///< ADC value at zero current
    double m_sensitivity;           ///< Sensor sensitivity (mV/A)
    uint8_t m_pin;                  ///< Analog input pin
    double m_lastInstantaneous;     ///< Last instantaneous reading
    bool m_isHealthy;               ///< Sensor health status
    bool m_noiseFilterEnabled;      ///< Noise filter enable flag
    double m_noiseFilterLow;        ///< Noise filter lower threshold
    double m_noiseFilterHigh;       ///< Noise filter upper threshold
};

#endif // ACS723_H
