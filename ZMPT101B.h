/**
 * @file    ZMPT101B.h
 * @brief   ZMPT101B AC Voltage Sensor Library
 * @author  Smart Meter Team
 * @version 2.0
 *
 * High-precision AC voltage measurement using ZMPT101B transformer sensor.
 * Provides calibration, DC/AC voltage measurement, and instantaneous readings.
 */

#ifndef ZMPT101B_H
#define ZMPT101B_H

#include <Arduino.h>
#include "config.h"

/**
 * @class ZMPT101B
 * @brief Driver for ZMPT101B AC voltage sensor
 *
 * The ZMPT101B is a precision voltage transformer that outputs a scaled
 * AC signal proportional to the input voltage. It's centered at VCC/2.
 *
 * Features:
 * - Auto-calibration for zero-point offset
 * - DC voltage measurement (averaged)
 * - AC RMS voltage calculation
 * - Instantaneous voltage reading
 * - Configurable sensitivity
 */
class ZMPT101B {
public:
    /**
     * @brief Constructor - Initialize sensor on specified pin
     * @param pin Analog pin connected to sensor output
     */
    explicit ZMPT101B(uint8_t pin);

    /**
     * @brief Calibrate sensor to find zero-point offset
     * @return Zero-point ADC value (typically ~2047 for 12-bit)
     * @note Must be called during setup when no voltage is present
     */
    uint16_t calibrate();

    /**
     * @brief Manually set zero-point calibration value
     * @param zeroPoint ADC value representing zero voltage
     */
    void setZeroPoint(uint16_t zeroPoint);

    /**
     * @brief Set voltage sensitivity calibration
     * @param sensitivity Sensor sensitivity factor
     */
    void setSensitivity(double sensitivity);

    /**
     * @brief Get sensitivity value
     * @return Current sensitivity factor
     */
    double getSensitivity() const { return m_sensitivity; }

    /**
     * @brief Measure DC voltage (averaged over multiple samples)
     * @return DC voltage in Volts
     */
    double getVoltageDC();

    /**
     * @brief Measure AC RMS voltage over one complete cycle
     * @param frequency AC line frequency in Hz (default 50)
     * @return RMS voltage in Volts
     */
    double getVoltageAC(uint16_t frequency = SensorConfig::DEFAULT_AC_FREQUENCY_HZ);

    /**
     * @brief Get instantaneous voltage reading
     * @return Current voltage in Volts
     */
    double getInstantaneousVoltage();

    /**
     * @brief Check if sensor readings are valid
     * @return true if sensor is operating normally
     */
    bool isHealthy() const { return m_isHealthy; }

private:
    /**
     * @brief Read and cache a single ADC sample
     * @return Raw ADC value
     */
    uint16_t readADC();

    /**
     * @brief Check if voltage is near zero (idle detection)
     * @param voltage Voltage value to check
     * @return true if voltage is in idle range
     */
    bool isNearZero(double voltage) const;

    uint16_t m_zeroPoint;           ///< ADC value at zero voltage
    double m_sensitivity;           ///< Voltage sensitivity factor
    uint8_t m_pin;                  ///< Analog input pin
    double m_lastInstantaneous;     ///< Last instantaneous reading
    uint16_t m_cachedADC;           ///< Cached ADC value to avoid redundant reads
    bool m_isHealthy;               ///< Sensor health status
};

#endif // ZMPT101B_H
