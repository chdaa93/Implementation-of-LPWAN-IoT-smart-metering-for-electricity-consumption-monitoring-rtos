/**
 * =====================================================================
 * Smart Meter Configuration File
 * =====================================================================
 *
 * Centralized configuration for all system parameters, thresholds,
 * and hardware settings. Modify these values to calibrate the system
 * for different hardware or operating conditions.
 *
 * @file    config.h
 * @author  Smart Meter Team
 * @version 2.0
 * @date    2025
 * =====================================================================
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

// ==================== Hardware Configuration ====================

namespace HardwareConfig {
    // ADC Configuration
    constexpr uint16_t ADC_RESOLUTION_BITS = 12;
    constexpr uint16_t ADC_MAX_VALUE = 4095;        // 2^12 - 1
    constexpr double ADC_SCALE = 4096.0;
    constexpr double ADC_REFERENCE_VOLTAGE = 3.3;   // Volts

    // I2C Configuration
    constexpr uint32_t I2C_CLOCK_SPEED = 400000;    // 400 kHz (fast mode)
    constexpr uint32_t SERIAL_BAUD_RATE = 9600;

    // Pin Assignments
    constexpr uint8_t PIN_VOLTAGE_SENSOR = A0;      // ZMPT101B voltage sensor
    constexpr uint8_t PIN_CURRENT_MAIN = A1;        // Primary ACS723 current sensor
    constexpr uint8_t PIN_CURRENT_SECONDARY = A2;   // Secondary ACS723 for theft detection
    constexpr uint8_t PIN_HALL_EFFECT = A5;         // KY-035 magnetic sensor
    constexpr uint8_t PIN_DOOR_SENSOR = PC13;       // Physical access sensor

    // LCD Pin Configuration (16x2 display)
    constexpr uint8_t PIN_LCD_RS = D8;
    constexpr uint8_t PIN_LCD_EN = D9;
    constexpr uint8_t PIN_LCD_D4 = D4;
    constexpr uint8_t PIN_LCD_D5 = D5;
    constexpr uint8_t PIN_LCD_D6 = D6;
    constexpr uint8_t PIN_LCD_D7 = D7;
    constexpr uint8_t LCD_COLUMNS = 16;
    constexpr uint8_t LCD_ROWS = 2;
}

// ==================== Sensor Configuration ====================

namespace SensorConfig {
    // ACS723 Current Sensor (±20A model)
    constexpr double ACS723_SENSITIVITY_MV_PER_A = 0.222;  // mV/A
    constexpr uint16_t ACS723_CALIBRATION_SAMPLES = 100;
    constexpr uint16_t ACS723_DC_AVERAGE_SAMPLES = 10;

    // ZMPT101B Voltage Sensor
    constexpr double ZMPT101B_SENSITIVITY = 0.002423;
    constexpr uint16_t ZMPT101B_CALIBRATION_SAMPLES = 1000;
    constexpr uint16_t ZMPT101B_DC_AVERAGE_SAMPLES = 10;

    // Energy Monitor
    constexpr double ENERGY_VOLTAGE_SCALE = 471.163;    // Calibrated scale factor
    constexpr double ENERGY_CURRENT_SCALE = 4.646;      // Calibrated scale factor
    constexpr uint16_t ENERGY_CALIBRATION_SAMPLES = 10000;
    constexpr double ENERGY_ZERO_CROSS_THRESHOLD = 1.0; // Volts
    constexpr double ENERGY_OFFSET_FILTER_COEF = 0.0005; // IIR filter coefficient

    // MPU6050 IMU Configuration
    constexpr uint8_t MPU6050_I2C_ADDRESS = 0x68;
    constexpr uint16_t MPU6050_GYRO_CALIBRATION_SAMPLES = 3000;
    constexpr uint32_t MPU6050_CALIBRATION_SETTLE_MS = 1000;
    constexpr uint32_t MPU6050_POST_CALIBRATION_DELAY_MS = 3000;
    constexpr double MPU6050_GYRO_SENSITIVITY = 65.5;      // LSB/(°/s) at ±500°/s
    constexpr double MPU6050_ACCEL_SENSITIVITY = 16384.0;  // LSB/g at ±2g
    constexpr double MPU6050_TEMP_OFFSET = 12412.0;
    constexpr double MPU6050_TEMP_SENSITIVITY = 340.0;

    // Complementary Filter Coefficients (must sum to 1.0)
    constexpr float COMP_FILTER_GYRO_WEIGHT = 0.98f;    // 98% gyroscope
    constexpr float COMP_FILTER_ACCEL_WEIGHT = 0.02f;   // 2% accelerometer
}

// ==================== Anti-Theft Thresholds ====================

namespace TheftDetection {
    // Current Comparison Threshold (Layer 2)
    // If dual current sensors differ by more than this, suspect bypass
    constexpr double CURRENT_DIFFERENCE_THRESHOLD_A = 2.0;  // Amperes

    // Magnetic Field Detection (Layer 3)
    // KY-035 Hall effect sensor normal range
    constexpr uint16_t MAGNETIC_FIELD_LOWER_LIMIT = 2000;   // ADC counts
    constexpr uint16_t MAGNETIC_FIELD_UPPER_LIMIT = 2150;   // ADC counts

    // Motion Detection (Layer 4)
    // Accelerometer threshold for movement detection
    constexpr double MOTION_THRESHOLD_G = 0.16;             // g-force units
    constexpr uint32_t MOTION_CHECK_INTERVAL_MS = 1000;     // Check every 1 second

    // Thermal Anomaly (Layer 5)
    // Temperature threshold indicating overheating or tampering
    constexpr double TEMPERATURE_THRESHOLD_C = 60.0;        // Celsius

    // Door Sensor (Layer 1)
    // Physical access detection - door open = LOW signal
    constexpr uint8_t DOOR_OPEN_STATE = LOW;
}

// ==================== Measurement Configuration ====================

namespace MeasurementConfig {
    // AC Power Measurement
    constexpr uint8_t DEFAULT_AC_FREQUENCY_HZ = 50;         // 50 Hz (Europe/Asia)
    constexpr uint16_t ZERO_CROSSINGS_PER_MEASUREMENT = 80; // ~1.3s @ 60Hz
    constexpr uint32_t MAX_MEASUREMENT_DURATION_MS = 2000;  // 2 second timeout

    // Energy Calculation
    // Conversion: (W × ms) / 3,600,000,000 = kWh
    constexpr double MS_TO_KWH_CONVERSION = 3600000000.0;

    // Noise Filtering
    // ACS723 noise filter range (hardware-specific)
    constexpr double ACS723_NOISE_FILTER_LOW_A = 20.0;
    constexpr double ACS723_NOISE_FILTER_HIGH_A = 33.0;

    // ZMPT101B zero detection range
    constexpr double ZMPT101B_ZERO_VOLTAGE_LOW = 1.64;      // Volts
    constexpr double ZMPT101B_ZERO_VOLTAGE_HIGH = 1.66;     // Volts
}

// ==================== Display Configuration ====================

namespace DisplayConfig {
    constexpr uint8_t ENERGY_DECIMAL_PLACES = 5;
    constexpr uint32_t DISPLAY_UPDATE_INTERVAL_MS = 100;

    // Display Messages
    constexpr char MSG_PHYSICAL_THEFT[] = "Physical Theft";
    constexpr char MSG_CASE_OPEN[] = "case is open";
    constexpr char MSG_ELECTRICAL_THEFT[] = "Electrical Theft";
    constexpr char MSG_MAGNETIC_THEFT[] = "Magnetic Theft";
    constexpr char MSG_MOTION_DETECTED[] = "Motion detected";
    constexpr char MSG_THERMAL_THEFT[] = "Thermal theft";
    constexpr char MSG_THERMAL_DETECTED[] = "detected";
    constexpr char MSG_ENERGY_LABEL[] = "Energie=";
    constexpr char MSG_ENERGY_UNIT[] = "kWh";
}

// ==================== System Configuration ====================

namespace SystemConfig {
    // Error Handling
    constexpr uint8_t MAX_SENSOR_RETRY_COUNT = 3;
    constexpr uint32_t SENSOR_TIMEOUT_MS = 5000;

    // Watchdog Configuration (if implemented)
    constexpr uint32_t WATCHDOG_TIMEOUT_MS = 8000;

    // Data Logging
    constexpr uint32_t LOG_INTERVAL_MS = 60000;             // Log every 60 seconds
    constexpr uint16_t MAX_LOG_ENTRIES = 1000;

    // Calibration
    constexpr uint32_t INITIAL_SETTLE_TIME_MS = 1000;

    // System Health Monitoring
    constexpr uint32_t HEALTH_CHECK_INTERVAL_MS = 30000;    // 30 seconds
}

// ==================== Error Codes ====================

namespace ErrorCodes {
    constexpr uint8_t SUCCESS = 0;
    constexpr uint8_t ERROR_SENSOR_INIT = 1;
    constexpr uint8_t ERROR_I2C_COMMUNICATION = 2;
    constexpr uint8_t ERROR_CALIBRATION_FAILED = 3;
    constexpr uint8_t ERROR_TIMEOUT = 4;
    constexpr uint8_t ERROR_INVALID_READING = 5;
    constexpr uint8_t ERROR_FLASH_STORAGE = 6;
}

// ==================== Validation Ranges ====================

namespace ValidationRanges {
    // Voltage validation (for household AC)
    constexpr double MIN_VALID_VOLTAGE_RMS = 180.0;         // Volts
    constexpr double MAX_VALID_VOLTAGE_RMS = 260.0;         // Volts

    // Current validation
    constexpr double MIN_VALID_CURRENT_RMS = 0.0;           // Amperes
    constexpr double MAX_VALID_CURRENT_RMS = 100.0;         // Amperes

    // Power factor range
    constexpr double MIN_VALID_POWER_FACTOR = -1.0;
    constexpr double MAX_VALID_POWER_FACTOR = 1.0;

    // Temperature range
    constexpr double MIN_VALID_TEMPERATURE_C = -40.0;
    constexpr double MAX_VALID_TEMPERATURE_C = 85.0;
}
// ==================== LoRa LPWAN Configuration ====================

namespace LoRaConfig {
    // SPI Pin Assignments (SPI1 on STM32F401RE)
    constexpr uint8_t PIN_LORA_NSS  = PB6;       // Chip select
    constexpr uint8_t PIN_LORA_RST  = PA10;       // Reset
    constexpr uint8_t PIN_LORA_DIO0 = PA9;        // TX Done interrupt

    // LoRa Radio Parameters
    constexpr uint32_t FREQUENCY_HZ    = 868000000UL;  // 868 MHz (EU ISM band)
    constexpr uint8_t  SPREADING_FACTOR = 7;            // SF7 (fastest, shortest range)
    constexpr uint32_t BANDWIDTH_HZ    = 125000;        // 125 kHz
    constexpr uint8_t  CODING_RATE     = 5;             // 4/5
    constexpr int      TX_POWER_DBM    = 14;            // 14 dBm
    constexpr uint16_t PREAMBLE_LENGTH = 8;             // 8 symbols

    // SPI Configuration
    constexpr uint32_t SPI_CLOCK_HZ = 1000000UL;       // 1 MHz SPI clock

    // TX Scheduling
    constexpr uint32_t TX_INTERVAL_MS       = 60000;    // Normal: every 60 seconds
    constexpr uint32_t TX_ALERT_INTERVAL_MS = 0;        // Alerts: immediate TX
    constexpr uint32_t TX_TIMEOUT_MS        = 5000;     // TX timeout (5 seconds)

    // Packet Configuration
    constexpr uint8_t PACKET_HEADER = 0xAA;             // Packet start marker
    constexpr uint8_t DEVICE_ID     = 0x01;             // Unique device identifier
}

// ==================== FreeRTOS Task Configuration ====================

namespace RTOSConfig {
    // Task Stack Sizes (in words, 1 word = 4 bytes on Cortex-M4)
    constexpr uint16_t STACK_ENERGY    = 1024;  // 4096 bytes - ADC + math
    constexpr uint16_t STACK_THEFT     = 1024;  // 4096 bytes - I2C + ADC + math
    constexpr uint16_t STACK_DISPLAY   = 512;   // 2048 bytes - LCD + Serial
    constexpr uint16_t STACK_LPWAN     = 512;   // 2048 bytes - SPI TX
    constexpr uint16_t STACK_WATCHDOG  = 256;   // 1024 bytes - minimal

    // Task Priorities (0 = Idle, 4 = Critical)
    constexpr uint8_t PRIORITY_WATCHDOG = 4;    // Critical: must always run
    constexpr uint8_t PRIORITY_THEFT    = 3;    // High: fast theft response
    constexpr uint8_t PRIORITY_ENERGY   = 2;    // Normal: energy measurement
    constexpr uint8_t PRIORITY_LPWAN    = 2;    // Normal: LoRa communication
    constexpr uint8_t PRIORITY_DISPLAY  = 1;    // Low: UI updates

    // Task Periods
    constexpr uint32_t PERIOD_THEFT_MS    = 200;    // 5 Hz theft checking
    constexpr uint32_t PERIOD_DISPLAY_MS  = 500;    // 2 Hz display refresh
    constexpr uint32_t PERIOD_WATCHDOG_MS = 500;    // 2 Hz watchdog feed

    // Watchdog Configuration
    constexpr uint32_t IWDG_TIMEOUT_MS  = 4000;    // 4 second IWDG timeout
    constexpr uint8_t  TASK_ALIVE_MASK  = 0x1F;    // 5 tasks = bits 0-4

    // Sensor Retry
    constexpr uint8_t SENSOR_MAX_RETRIES = 3;
}

// ==================== Alert Configuration ====================

namespace AlertConfig {
    constexpr uint8_t  ALERT_QUEUE_SIZE  = 10;       // Max pending alerts
    constexpr uint32_t ALERT_COOLDOWN_MS = 5000;     // 5s between same alert type
}

#endif // CONFIG_H
