#ifndef energy_h
#define energy_h

#include <Arduino.h>

#define ADC_SCALE 4096.0
#define VREF 3.3
#define DEFAULT_FREQUENCY 50

class energy {
public:
        energy(uint8_t _pin, uint8_t _pin1);
        void calibrate();

        void getEnergy(unsigned int crossings, unsigned int frequency);
        void setVoltageScale(double scale);
        void setCurrentScale(double scale);
        void setPhaseCalibration(double phase);

        double getrealPower() const;
        double getapparentPower() const;
        double getpowerFactor() const;
        double getIrms() const;
        double getVrms() const;

private:
        static constexpr double ZERO_CROSS_THRESHOLD = 1.0;    // volts
        static constexpr double OFFSET_FILTER = 0.0005;         // IIR filter coefficient

        double zeroV;
        double zeroI;
        double sensitivity;
        double sensitivity1;
        double phaseCalibration;
        uint8_t pin;
        uint8_t pin1;

        double realPower;
        double apparentPower;
        double powerFactor;
        double Vrms;
        double Irms;
};

#endif
