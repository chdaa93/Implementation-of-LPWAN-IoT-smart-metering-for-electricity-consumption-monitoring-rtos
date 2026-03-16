#include "energy.h"
#include "Arduino.h"
#include <math.h>

namespace {
// Conversion factor: ADC counts to actual voltage
// Used to convert 12-bit ADC readings (0-4095) to voltage (0-3.3V)
constexpr double ADC_TO_VOLTS = VREF / ADC_SCALE;
}

/**
 * Constructor: Initialize energy monitoring object
 * @param _pin   Analog pin for voltage sensor (ZMPT101B)
 * @param _pin1  Analog pin for current sensor
 *
 * Default sensitivity values are calibrated for:
 * - Voltage: 471.163 (ZMPT101B scale factor)
 * - Current: 4.646 (current sensor scale factor)
 */
energy::energy(uint8_t _pin, uint8_t _pin1)
    : zeroV(0.0),
      zeroI(0.0),
      sensitivity(471.163),
      sensitivity1(4.646),
      phaseCalibration(0.0),
      pin(_pin),
      pin1(_pin1),
      realPower(0.0),
      apparentPower(0.0),
      powerFactor(0.0),
      Vrms(0.0),
      Irms(0.0) {}

void energy::setVoltageScale(double scale) {
    if (scale > 0.0) {
        sensitivity = scale;
    }
}

void energy::setCurrentScale(double scale) {
    if (scale > 0.0) {
        sensitivity1 = scale;
    }
}

void energy::setPhaseCalibration(double phase) {
    phaseCalibration = phase;
}

/**
 * Calibrate sensors to find ADC zero-point offsets
 *
 * This function must be called during setup when no load is connected.
 * It samples the voltage and current sensors to determine their DC offset
 * (the ADC value when V=0 and I=0). This compensates for sensor bias.
 *
 * Process:
 * 1. Take 10,000 samples from both sensors
 * 2. Calculate average ADC value = zero-point offset
 * 3. Reset all calculated values to zero
 *
 * Note: Device should be stationary and unloaded during calibration
 */
void energy::calibrate() {
    const uint16_t samples = 10000;  // Large sample size for accuracy
    double accV = 0.0;  // Voltage accumulator
    double accI = 0.0;  // Current accumulator

    // Accumulate samples
    for (uint16_t i = 0; i < samples; ++i) {
        int rawV = analogRead(pin);
        int rawI = analogRead(pin1);
        accV += rawV;
        accI += rawI;
    }

    // Calculate average = DC offset (zero-point)
    zeroV = accV / samples;
    zeroI = accI / samples;

    // Reset all measured values
    realPower = 0.0;
    apparentPower = 0.0;
    powerFactor = 0.0;
    Vrms = 0.0;
    Irms = 0.0;
}

/**
 * Main energy measurement function
 *
 * Measures AC power by sampling voltage and current over multiple AC cycles.
 * Uses zero-crossing detection to count complete cycles and ensure accurate
 * measurements. Calculates RMS values, real power, apparent power, and power factor.
 *
 * Algorithm:
 * 1. Sample V & I continuously at high speed
 * 2. Apply adaptive offset correction (exponential moving average)
 * 3. Convert ADC values to actual voltage/current
 * 4. Accumulate V², I², and V×I for power calculations
 * 5. Count zero-crossings to track complete AC cycles
 * 6. Calculate final values: Vrms, Irms, P, S, PF
 *
 * @param crossings      Number of zero-crossings to measure (0 = time-based only)
 * @param maxDurationMs  Maximum measurement time in milliseconds
 */
void energy::getEnergy(unsigned int crossings, unsigned int maxDurationMs) {
    const unsigned long startMillis = millis();

    // Measurement accumulators
    unsigned int crossCount = 0;      // Number of zero-crossings detected
    uint64_t measurements = 0;        // Total number of samples taken
    double sumV = 0.0;                // Sum of V² (for Vrms calculation)
    double sumI = 0.0;                // Sum of I² (for Irms calculation)
    double sumP = 0.0;                // Sum of V×I (for real power calculation)

    // Phase calibration variables
    double previousVoltage = 0.0;
    bool hasPreviousVoltage = false;

    // Zero-crossing detection state machine
    bool polarityKnown = false;       // Have we determined polarity yet?
    bool lastPolarity = false;        // Previous voltage polarity (+ or -)
    bool inZeroBand = true;           // Are we currently near zero voltage?

    // Main sampling loop: continues until we've seen enough crossings OR timeout
    while ((crossings == 0 || crossCount < crossings) &&
           (millis() - startMillis < maxDurationMs)) {

        // Read raw ADC values (12-bit: 0-4095)
        const int rawV = analogRead(pin);
        const int rawI = analogRead(pin1);

        // Adaptive zero-point correction using exponential moving average
        // This compensates for sensor drift over time and temperature changes
        // OFFSET_FILTER is typically 0.001 (slow adaptation)
        zeroV += (rawV - zeroV) * OFFSET_FILTER;
        zeroI += (rawI - zeroI) * OFFSET_FILTER;

        // Remove DC offset to get AC-centered values
        const double centredV = rawV - zeroV;
        const double centredI = rawI - zeroI;

        // Convert ADC counts to actual voltage and current values
        // Formula: (ADC_value × VREF / ADC_SCALE) × sensitivity_factor
        const double volts = centredV * ADC_TO_VOLTS * sensitivity;
        const double amps = centredI * ADC_TO_VOLTS * sensitivity1;

        // Phase calibration: compensates for phase shift between V and I sensors
        // This improves accuracy of power factor measurement
        double adjustedVoltage = volts;
        if (hasPreviousVoltage) {
            adjustedVoltage += phaseCalibration * (volts - previousVoltage);
        } else {
            hasPreviousVoltage = true;
        }
        previousVoltage = volts;

        // Accumulate squared values for RMS calculation
        // RMS = √(sum of squares / number of samples)
        sumV += volts * volts;
        sumI += amps * amps;

        // Accumulate instantaneous power (V×I) for real power calculation
        // Real Power = average of (V × I)
        sumP += adjustedVoltage * amps;
        ++measurements;

        // ==================== Zero-Crossing Detection ====================
        // Detects when AC voltage changes from positive to negative or vice versa
        // Uses hysteresis (ZERO_CROSS_THRESHOLD) to avoid noise-triggered crossings

        const double absVoltage = fabs(volts);

        if (absVoltage <= ZERO_CROSS_THRESHOLD) {
            // Voltage is near zero - enter "zero band"
            inZeroBand = true;
        } else {
            // Voltage is significant - determine polarity
            const bool polarity = volts > 0.0;

            if (inZeroBand) {
                // We just exited the zero band
                // Check if polarity changed (= zero crossing occurred)
                if (polarityKnown && polarity != lastPolarity) {
                    ++crossCount;  // Zero-crossing detected!
                }
                lastPolarity = polarity;
                polarityKnown = true;
                inZeroBand = false;
            }
        }

        // Exit early if we've measured enough zero-crossings
        if (crossings > 0 && crossCount >= crossings) {
            break;
        }
    }

    // ==================== Final Calculations ====================

    // Safety check: avoid division by zero if no samples were taken
    if (measurements == 0) {
        realPower = 0.0;
        apparentPower = 0.0;
        powerFactor = 0.0;
        Vrms = 0.0;
        Irms = 0.0;
        return;
    }

    // Calculate RMS (Root Mean Square) values
    // Vrms = √(average of V²) = √(sumV / N)
    // Irms = √(average of I²) = √(sumI / N)
    // RMS gives the equivalent DC value that would deliver the same power
    Vrms = sqrt(sumV / measurements);
    Irms = sqrt(sumI / measurements);

    // Real Power (Watts): Average of instantaneous power V×I
    // This is the actual power consumed by resistive loads
    realPower = sumP / measurements;

    // Apparent Power (VA): Product of RMS voltage and current
    // This is the total power including reactive power (inductors/capacitors)
    apparentPower = Vrms * Irms;

    // Power Factor: Ratio of real to apparent power
    // PF = 1.0 → purely resistive load (all power is consumed)
    // PF < 1.0 → reactive load (some power is returned to grid)
    // PF is constrained to [-1, 1] range to handle calculation errors
    if (apparentPower > 0.0) {
        powerFactor = realPower / apparentPower;
        powerFactor = constrain(powerFactor, -1.0, 1.0);
    } else {
        powerFactor = 0.0;  // No power flowing
    }
}

double energy::getrealPower() const {
    return realPower;
}

double energy::getapparentPower() const {
    return apparentPower;
}

double energy::getpowerFactor() const {
    return powerFactor;
}

double energy::getIrms() const {
    return Irms;
}

double energy::getVrms() const {
    return Vrms;
}
