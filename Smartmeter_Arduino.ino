/**
 * =====================================================================
 * LPWAN IoT Smart Electricity Meter with Anti-Theft Detection
 * FreeRTOS Multi-Task Architecture
 * =====================================================================
 *
 * @file    Smartmeter_Arduino.ino
 * @brief   FreeRTOS-based smart energy metering with 5-layer theft detection,
 *          LoRa LPWAN communication, and production-grade reliability
 * @author  Smart Meter Team
 * @version 3.0
 * @date    2025
 *
 * Hardware: STM32 Nucleo F401RE (ARM Cortex-M4 @ 84 MHz)
 *
 * FreeRTOS Task Architecture:
 * ┌──────────────────────────────────────────────────────────────────┐
 * │ Priority 4 (Critical): vWatchdogTask     - IWDG + health       │
 * │ Priority 3 (High):     vTheftDetectionTask - 5-layer anti-theft│
 * │ Priority 2 (Normal):   vEnergyMeasurementTask - power metering │
 * │ Priority 2 (Normal):   vLPWANTask        - LoRa communication  │
 * │ Priority 1 (Low):      vDisplayTask      - LCD + Serial output │
 * └──────────────────────────────────────────────────────────────────┘
 *
 * Shared Resources (Mutex-Protected):
 *   - I2C bus (Wire)     → xI2CMutex
 *   - ADC (analogRead)   → xADCMutex
 *   - LCD display        → xLCDMutex
 *   - Serial port        → xSerialMutex
 *   - SPI bus            → xSPIMutex
 *   - Meter data struct  → xDataMutex
 *
 * Inter-Task Communication:
 *   - Alert Queue (FreeRTOS Queue) → theft → display + LPWAN
 *   - Door Sensor ISR → Binary Semaphore → theft task (instant)
 * =====================================================================
 */

// ==================== Build Configuration ====================
// build-opt --DADC_CLOCK_DIV=ADC_CLOCK_DIV_4 -DADC_SAMPLETIME=ADC_SAMPLETIME_480CYCLES="Nucleo-64\ Nucleo F401RE"

/**
 * @brief STM32 System Clock Configuration
 * @details 84 MHz from HSI + PLL (unchanged from v2.0)
 */
extern "C" void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 8;
    RCC_OscInitStruct.PLL.PLLN = 84;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

// ==================== Library Includes ====================
#include <STM32FreeRTOS.h>        // FreeRTOS for STM32
#include "config.h"               // Centralized configuration
#include "ACS723.h"               // Current sensor library
#include "ZMPT101B.h"             // Voltage sensor library
#include "energy.h"               // Energy monitoring library
#include "MPU6050.h"              // 6-axis IMU library
#include "KY-035.h"               // Hall effect magnetic sensor
#include "AlertManager.h"         // Real-time alert system (FreeRTOS queue)
#include "LoRaComm.h"             // LoRa LPWAN communication
#include <LiquidCrystal.h>        // LCD display library
#include <Wire.h>                 // I2C communication
#include <SPI.h>                  // SPI communication (LoRa)
#include <math.h>                 // Mathematical functions
#include <FlashStorage_STM32.h>   // Non-volatile storage

using namespace HardwareConfig;
using namespace TheftDetection;
using namespace MeasurementConfig;
using namespace DisplayConfig;
using namespace RTOSConfig;

// ==================== Hardware Objects ====================

LiquidCrystal lcd(PIN_LCD_RS, PIN_LCD_EN, PIN_LCD_D4,
                  PIN_LCD_D5, PIN_LCD_D6, PIN_LCD_D7);

ACS723 primaryCurrentSensor(PIN_CURRENT_MAIN);
ACS723 secondaryCurrentSensor(PIN_CURRENT_SECONDARY);

energy energyMonitor(PIN_VOLTAGE_SENSOR, PIN_CURRENT_MAIN);

MPU6050 motionSensor(Wire);

AlertManager alertManager;
LoRaComm loraComm;

// ==================== Shared Meter Data ====================

/**
 * @struct MeterData
 * @brief Shared energy data structure (protected by xDataMutex)
 */
struct MeterData {
    double energy_kWh;
    double realPower_W;
    double apparentPower_VA;
    double powerFactor;
    double Vrms;
    double Irms;
};

volatile MeterData meterData = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

// ==================== FreeRTOS Synchronization ====================

// Mutexes for shared hardware resources
SemaphoreHandle_t xI2CMutex    = nullptr;
SemaphoreHandle_t xADCMutex    = nullptr;
SemaphoreHandle_t xLCDMutex    = nullptr;
SemaphoreHandle_t xSerialMutex = nullptr;
SemaphoreHandle_t xSPIMutex    = nullptr;
SemaphoreHandle_t xDataMutex   = nullptr;

// Binary semaphore for door sensor ISR → theft task
SemaphoreHandle_t xDoorAlertSemaphore = nullptr;

// Task handles
TaskHandle_t xEnergyTaskHandle   = nullptr;
TaskHandle_t xTheftTaskHandle    = nullptr;
TaskHandle_t xDisplayTaskHandle  = nullptr;
TaskHandle_t xLPWANTaskHandle    = nullptr;
TaskHandle_t xWatchdogTaskHandle = nullptr;

// Watchdog alive bitmask (each task sets its bit)
volatile uint8_t taskAliveBitmask = 0;
#define ALIVE_BIT_ENERGY    (1 << 0)
#define ALIVE_BIT_THEFT     (1 << 1)
#define ALIVE_BIT_DISPLAY   (1 << 2)
#define ALIVE_BIT_LPWAN     (1 << 3)
#define ALIVE_BIT_WATCHDOG  (1 << 4)

// ==================== Door Sensor ISR ====================

/**
 * @brief External interrupt ISR for door sensor (PC13)
 * @details Gives binary semaphore to wake theft detection task immediately.
 *          This provides ~0ms latency for physical access detection.
 */
void doorSensorISR() {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (xDoorAlertSemaphore != nullptr) {
        xSemaphoreGiveFromISR(xDoorAlertSemaphore, &xHigherPriorityTaskWoken);
    }

    // Also post alert from ISR
    if (&alertManager != nullptr) {
        alertManager.postAlertFromISR(AlertType::PHYSICAL_ACCESS,
                                       AlertSeverity::EMERGENCY,
                                       &xHigherPriorityTaskWoken);
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// ==================== Thread-Safe Serial Printing ====================

/**
 * @brief Thread-safe serial print with mutex
 */
void safePrint(const char* msg) {
    if (xSemaphoreTake(xSerialMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        Serial.print(msg);
        xSemaphoreGive(xSerialMutex);
    }
}

void safePrintln(const char* msg) {
    if (xSemaphoreTake(xSerialMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        Serial.println(msg);
        xSemaphoreGive(xSerialMutex);
    }
}

void safePrintValue(const char* label, double value, uint8_t decimals = 2) {
    if (xSemaphoreTake(xSerialMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        Serial.print(label);
        Serial.println(value, decimals);
        xSemaphoreGive(xSerialMutex);
    }
}

// ==================== FreeRTOS Task: Energy Measurement ====================

/**
 * @brief Energy measurement task (Priority: Normal)
 * @details Continuously measures AC energy using zero-crossing detection.
 *          Updates the shared MeterData struct protected by xDataMutex.
 *
 * Period: ~1.3 seconds (determined by 80 zero-crossings @ 50/60Hz)
 * Stack:  1024 words (4096 bytes)
 */
void vEnergyMeasurementTask(void* pvParameters) {
    (void)pvParameters;
    safePrintln("[TASK] Energy measurement started");

    TickType_t xLastWakeTime = xTaskGetTickCount();

    for (;;) {
        // Mark task alive for watchdog
        taskAliveBitmask |= ALIVE_BIT_ENERGY;

        // Take ADC mutex for energy measurement (blocking ~1.3s)
        if (xSemaphoreTake(xADCMutex, pdMS_TO_TICKS(3000)) == pdTRUE) {
            const uint32_t startTime = millis();

            // Perform energy measurement (80 zero-crossings, 2s timeout)
            energyMonitor.getEnergy(ZERO_CROSSINGS_PER_MEASUREMENT,
                                    MAX_MEASUREMENT_DURATION_MS);

            const uint32_t duration_ms = millis() - startTime;

            xSemaphoreGive(xADCMutex);

            // Update shared meter data
            if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                meterData.realPower_W     = energyMonitor.getrealPower();
                meterData.apparentPower_VA = energyMonitor.getapparentPower();
                meterData.powerFactor     = energyMonitor.getpowerFactor();
                meterData.Vrms            = energyMonitor.getVrms();
                meterData.Irms            = energyMonitor.getIrms();

                // Integrate energy: E = P × t / 3.6e9
                double increment = (meterData.realPower_W * duration_ms) /
                                   MS_TO_KWH_CONVERSION;
                meterData.energy_kWh += increment;

                xSemaphoreGive(xDataMutex);
            }
        } else {
            // ADC mutex timeout — post error alert
            alertManager.postAlert(AlertType::SYSTEM_ERROR,
                                    AlertSeverity::WARNING, 0.0f,
                                    "ADC mutex timeout");
        }

        // Yield briefly before next measurement cycle
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// ==================== FreeRTOS Task: Theft Detection ====================

/**
 * @brief Theft detection task (Priority: High)
 * @details Runs all 5 anti-theft detection layers every 200ms.
 *          Also listens for door sensor ISR via binary semaphore.
 *
 * Period: 200ms (5 Hz)
 * Stack:  1024 words (4096 bytes)
 */
void vTheftDetectionTask(void* pvParameters) {
    (void)pvParameters;
    safePrintln("[TASK] Theft detection started");

    uint32_t motionCheckTimer = 0;

    for (;;) {
        taskAliveBitmask |= ALIVE_BIT_THEFT;

        // ===== Layer 1: Physical Access (ISR-triggered + poll) =====
        // Check if door ISR fired (instant response, 0ms timeout)
        if (xSemaphoreTake(xDoorAlertSemaphore, 0) == pdTRUE) {
            safePrintln("[ALERT] DOOR ISR: Physical access detected!");
            alertManager.postAlert(AlertType::PHYSICAL_ACCESS,
                                    AlertSeverity::EMERGENCY, 0.0f,
                                    MSG_CASE_OPEN);
        }

        // Also poll door sensor (backup for missed interrupts)
        if (digitalRead(PIN_DOOR_SENSOR) == DOOR_OPEN_STATE) {
            alertManager.postAlert(AlertType::PHYSICAL_ACCESS,
                                    AlertSeverity::CRITICAL, 0.0f,
                                    MSG_CASE_OPEN);
        }

        // ===== Layer 2: Electrical Theft (dual current comparison) =====
        if (xSemaphoreTake(xADCMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
            double primaryCurrent = 0.0;

            if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                primaryCurrent = meterData.Irms;
                xSemaphoreGive(xDataMutex);
            }

            double secondaryCurrent = secondaryCurrentSensor.getCurrentAC();
            xSemaphoreGive(xADCMutex);

            double diff = fabs(primaryCurrent - secondaryCurrent);
            if (diff > CURRENT_DIFFERENCE_THRESHOLD_A) {
                alertManager.postAlert(AlertType::ELECTRICAL_THEFT,
                                        AlertSeverity::CRITICAL, (float)diff,
                                        MSG_ELECTRICAL_THEFT);
            }
        }

        // ===== Layer 3: Magnetic Tampering (Hall effect sensor) =====
        if (xSemaphoreTake(xADCMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            uint16_t magneticReading = analogRead(PIN_HALL_EFFECT);
            xSemaphoreGive(xADCMutex);

            if (magneticReading < MAGNETIC_FIELD_LOWER_LIMIT ||
                magneticReading > MAGNETIC_FIELD_UPPER_LIMIT) {
                alertManager.postAlert(AlertType::MAGNETIC_TAMPERING,
                                        AlertSeverity::CRITICAL,
                                        (float)magneticReading,
                                        MSG_MAGNETIC_THEFT);
            }
        }

        // ===== Layer 4: Motion Detection (accelerometer) =====
        uint32_t currentTime = millis();
        if (currentTime - motionCheckTimer > MOTION_CHECK_INTERVAL_MS) {
            if (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                motionSensor.update();
                motionSensor.getAccX();
                motionSensor.getAccY();
                motionSensor.getAccZ();
                motionSensor.savePosition();
                motionSensor.update();

                bool noMotion = motionSensor.evaluateMotionAlarm();
                xSemaphoreGive(xI2CMutex);

                if (!noMotion) {
                    alertManager.postAlert(AlertType::MOTION_DETECTED,
                                            AlertSeverity::WARNING, 0.0f,
                                            MSG_MOTION_DETECTED);
                }
            }
            motionCheckTimer = currentTime;
        }

        // ===== Layer 5: Thermal Anomaly (temperature) =====
        if (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            float temperature = motionSensor.getTemp();
            xSemaphoreGive(xI2CMutex);

            if (temperature > TEMPERATURE_THRESHOLD_C) {
                alertManager.postAlert(AlertType::THERMAL_ANOMALY,
                                        AlertSeverity::CRITICAL, temperature,
                                        MSG_THERMAL_THEFT);
            }
        }

        // Sleep until next detection cycle
        vTaskDelay(pdMS_TO_TICKS(PERIOD_THEFT_MS));
    }
}

// ==================== FreeRTOS Task: Display ====================

/**
 * @brief Display task (Priority: Low)
 * @details Updates LCD and serial output with energy data and alerts.
 *
 * Period: 500ms (2 Hz)
 * Stack:  512 words (2048 bytes)
 */
void vDisplayTask(void* pvParameters) {
    (void)pvParameters;
    safePrintln("[TASK] Display started");

    for (;;) {
        taskAliveBitmask |= ALIVE_BIT_DISPLAY;

        // Read shared meter data
        MeterData localData;
        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            localData.energy_kWh     = meterData.energy_kWh;
            localData.realPower_W    = meterData.realPower_W;
            localData.powerFactor    = meterData.powerFactor;
            localData.Vrms           = meterData.Vrms;
            localData.Irms           = meterData.Irms;
            xSemaphoreGive(xDataMutex);
        }

        // Check for pending alerts (non-blocking)
        AlertMessage alert;
        bool hasAlert = alertManager.getAlert(alert, 0);

        if (hasAlert) {
            // Display alert on LCD
            if (xSemaphoreTake(xLCDMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                lcd.clear();
                lcd.setCursor(0, 0);
                lcd.print(F("!! ALERT !!"));
                lcd.setCursor(0, 1);
                lcd.print(alert.details);
                xSemaphoreGive(xLCDMutex);
            }

            // Also log to serial
            if (xSemaphoreTake(xSerialMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                Serial.print(F("[ALERT] Type="));
                Serial.print(static_cast<uint8_t>(alert.type));
                Serial.print(F(" Sev="));
                Serial.print(static_cast<uint8_t>(alert.severity));
                Serial.print(F(" "));
                Serial.println(alert.details);
                xSemaphoreGive(xSerialMutex);
            }

            // Hold alert on LCD for 2 seconds
            vTaskDelay(pdMS_TO_TICKS(2000));
        } else {
            // Normal display: show energy consumption
            if (xSemaphoreTake(xLCDMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                lcd.clear();
                lcd.setCursor(0, 0);
                lcd.print(MSG_ENERGY_LABEL);
                lcd.setCursor(0, 1);
                lcd.print(localData.energy_kWh, ENERGY_DECIMAL_PLACES);
                lcd.setCursor(8, 1);
                lcd.print(MSG_ENERGY_UNIT);
                xSemaphoreGive(xLCDMutex);
            }

            // Serial output: detailed power data
            if (xSemaphoreTake(xSerialMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                Serial.print(F("E:"));
                Serial.print(localData.energy_kWh, 6);
                Serial.print(F(" kWh | P:"));
                Serial.print(localData.realPower_W, 2);
                Serial.print(F(" W | PF:"));
                Serial.println(localData.powerFactor, 3);
                xSemaphoreGive(xSerialMutex);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(PERIOD_DISPLAY_MS));
    }
}

// ==================== FreeRTOS Task: LPWAN Communication ====================

/**
 * @brief LoRa LPWAN communication task (Priority: Normal)
 * @details Periodically transmits metering data over LoRa.
 *          Immediately transmits when critical alerts are pending.
 *
 * Period: 60 seconds (normal) / immediate (on critical alerts)
 * Stack:  512 words (2048 bytes)
 */
void vLPWANTask(void* pvParameters) {
    (void)pvParameters;
    safePrintln("[TASK] LPWAN started");

    // Initialize LoRa module
    bool loraReady = false;
    if (xSemaphoreTake(xSPIMutex, pdMS_TO_TICKS(5000)) == pdTRUE) {
        loraReady = loraComm.begin();
        xSemaphoreGive(xSPIMutex);
    }

    if (!loraReady) {
        safePrintln("[LORA] Init failed - task continues without TX");
        alertManager.postAlert(AlertType::SENSOR_FAILURE,
                                AlertSeverity::WARNING, 0.0f,
                                "LoRa init fail");
    }

    uint32_t lastTxTime = 0;

    for (;;) {
        taskAliveBitmask |= ALIVE_BIT_LPWAN;

        bool shouldTransmit = false;
        uint32_t elapsed = millis() - lastTxTime;

        // Check if periodic TX is due
        if (elapsed >= LoRaConfig::TX_INTERVAL_MS) {
            shouldTransmit = true;
        }

        // Check if critical alert requires immediate TX
        uint8_t activeAlerts = alertManager.getActiveAlertsBitfield();
        if (activeAlerts != 0) {
            shouldTransmit = true;
        }

        if (shouldTransmit && loraReady) {
            // Read current meter data
            MeterData localData;
            if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                localData.energy_kWh  = meterData.energy_kWh;
                localData.Vrms        = meterData.Vrms;
                localData.Irms        = meterData.Irms;
                localData.powerFactor = meterData.powerFactor;
                xSemaphoreGive(xDataMutex);
            }

            // Build and send packet
            if (xSemaphoreTake(xSPIMutex, pdMS_TO_TICKS(2000)) == pdTRUE) {
                MeterPacket pkt = loraComm.buildPacket(
                    (float)localData.energy_kWh,
                    (float)localData.Vrms,
                    (float)localData.Irms,
                    (float)localData.powerFactor,
                    activeAlerts
                );

                bool txOk = loraComm.sendPacket(pkt);
                loraComm.sleep();  // Low power between TX
                xSemaphoreGive(xSPIMutex);

                if (txOk) {
                    safePrintln("[LORA] TX OK");
                    alertManager.clearActiveAlerts();
                } else {
                    safePrintln("[LORA] TX FAILED");
                }

                lastTxTime = millis();
            }
        }

        // Sleep until next check (1 second granularity)
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ==================== FreeRTOS Task: Watchdog ====================

/**
 * @brief Watchdog & health monitoring task (Priority: Critical)
 * @details Feeds the IWDG hardware watchdog and monitors task health.
 *          If any task stops reporting alive, the system resets.
 *
 * Period: 500ms (2 Hz)
 * Stack:  256 words (1024 bytes)
 */
void vWatchdogTask(void* pvParameters) {
    (void)pvParameters;
    safePrintln("[TASK] Watchdog started");

    // Initialize Independent Watchdog (IWDG)
    // IWDG clock = LSI (~32 kHz), prescaler /256 → ~8ms per tick
    // Reload = 500 → timeout ≈ 4 seconds
    IWDG->KR  = 0x5555;  // Enable register access
    IWDG->PR  = 6;       // Prescaler /256
    IWDG->RLR = 500;     // Reload value (~4s timeout)
    IWDG->KR  = 0xCCCC;  // Start IWDG

    safePrintln("[WDG] IWDG started (4s timeout)");

    uint8_t missedCount = 0;

    for (;;) {
        taskAliveBitmask |= ALIVE_BIT_WATCHDOG;

        // Check if all tasks reported alive
        uint8_t alive = taskAliveBitmask;

        if ((alive & TASK_ALIVE_MASK) == TASK_ALIVE_MASK) {
            // All tasks alive — feed watchdog
            IWDG->KR = 0xAAAA;  // Reload IWDG counter
            missedCount = 0;

            // Clear alive bits for next cycle
            taskAliveBitmask = 0;
        } else {
            missedCount++;

            // Log which tasks are not responding
            if (xSemaphoreTake(xSerialMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                Serial.print(F("[WDG] WARN: Alive mask=0x"));
                Serial.print(alive, HEX);
                Serial.print(F(" miss="));
                Serial.println(missedCount);
                xSemaphoreGive(xSerialMutex);
            }

            if (missedCount < 6) {
                // Still within grace period — feed watchdog but log warning
                IWDG->KR = 0xAAAA;
            }
            // If missedCount >= 6 (3 seconds), stop feeding → IWDG reset
        }

        vTaskDelay(pdMS_TO_TICKS(PERIOD_WATCHDOG_MS));
    }
}

// ==================== FreeRTOS Hooks ====================

/**
 * @brief Idle hook — runs when no other task is ready
 * @details Can be used for low-power mode or background work
 */
extern "C" void vApplicationIdleHook(void) {
    // Could enter low-power mode here if desired
    // __WFI();  // Wait For Interrupt (sleep until next tick)
}

/**
 * @brief Stack overflow hook — called on stack overflow detection
 * @details Logs the offending task and halts (IWDG will reset)
 */
extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask,
                                               char* pcTaskName) {
    Serial.print(F("[FATAL] Stack overflow in: "));
    Serial.println(pcTaskName);
    Serial.flush();

    // Halt — IWDG will trigger system reset in ~4 seconds
    taskDISABLE_INTERRUPTS();
    for (;;) {}
}

/**
 * @brief Malloc failed hook — called when pvPortMalloc fails
 */
extern "C" void vApplicationMallocFailedHook(void) {
    Serial.println(F("[FATAL] FreeRTOS malloc failed!"));
    Serial.flush();

    taskDISABLE_INTERRUPTS();
    for (;;) {}
}

// ==================== Setup Function ====================

/**
 * @brief System initialization and FreeRTOS task creation
 * @details Runs once at power-on. All sensor calibration happens here
 *          BEFORE the scheduler starts (single-threaded context).
 */
void setup() {
    // 1. Serial communication
    Serial.begin(SERIAL_BAUD_RATE);
    Serial.println(F("=============================================="));
    Serial.println(F("Smart Meter v3.0 - FreeRTOS Architecture"));
    Serial.println(F("=============================================="));

    // 2. ADC configuration
    analogReadResolution(ADC_RESOLUTION_BITS);
    Serial.println(F("[OK] ADC configured (12-bit)"));

    // 3. Sensor calibration (single-threaded, no mutexes needed)
    Serial.println(F("[...] Calibrating sensors..."));
    primaryCurrentSensor.calibrate();
    secondaryCurrentSensor.calibrate();
    energyMonitor.calibrate();
    Serial.println(F("[OK] Current & energy sensors calibrated"));

    // 4. Door sensor
    pinMode(PIN_DOOR_SENSOR, INPUT);
    Serial.println(F("[OK] Door sensor configured"));

    // 5. LCD display
    lcd.begin(LCD_COLUMNS, LCD_ROWS);
    lcd.clear();
    lcd.print(F("Smart Meter v3"));
    lcd.setCursor(0, 1);
    lcd.print(F("FreeRTOS Init.."));
    Serial.println(F("[OK] LCD initialized"));

    // 6. I2C + IMU
    Wire.begin();
    Wire.setClock(I2C_CLOCK_SPEED);
    Serial.println(F("[OK] I2C initialized (400 kHz)"));

    motionSensor.begin();
    Serial.println(F("[***] DO NOT MOVE THE DEVICE!"));
    motionSensor.calcGyroOffsets(true);
    Serial.println(F("[OK] IMU calibrated"));

    // 7. Settling time
    delay(SystemConfig::INITIAL_SETTLE_TIME_MS);

    // 8. Create FreeRTOS synchronization primitives
    Serial.println(F("[...] Creating FreeRTOS primitives..."));

    xI2CMutex    = xSemaphoreCreateMutex();
    xADCMutex    = xSemaphoreCreateMutex();
    xLCDMutex    = xSemaphoreCreateMutex();
    xSerialMutex = xSemaphoreCreateMutex();
    xSPIMutex    = xSemaphoreCreateMutex();
    xDataMutex   = xSemaphoreCreateMutex();
    xDoorAlertSemaphore = xSemaphoreCreateBinary();

    // Verify all created successfully
    configASSERT(xI2CMutex);
    configASSERT(xADCMutex);
    configASSERT(xLCDMutex);
    configASSERT(xSerialMutex);
    configASSERT(xSPIMutex);
    configASSERT(xDataMutex);
    configASSERT(xDoorAlertSemaphore);

    Serial.println(F("[OK] Mutexes and semaphores created"));

    // 9. Initialize alert manager
    configASSERT(alertManager.begin());
    Serial.println(F("[OK] Alert manager initialized"));

    // 10. Configure door sensor EXTI interrupt
    attachInterrupt(digitalPinToInterrupt(PIN_DOOR_SENSOR),
                    doorSensorISR, FALLING);
    Serial.println(F("[OK] Door ISR attached (EXTI falling edge)"));

    // 11. Create FreeRTOS tasks
    Serial.println(F("[...] Creating FreeRTOS tasks..."));

    BaseType_t result;

    result = xTaskCreate(vEnergyMeasurementTask, "Energy",
                         STACK_ENERGY, nullptr, PRIORITY_ENERGY,
                         &xEnergyTaskHandle);
    configASSERT(result == pdPASS);

    result = xTaskCreate(vTheftDetectionTask, "Theft",
                         STACK_THEFT, nullptr, PRIORITY_THEFT,
                         &xTheftTaskHandle);
    configASSERT(result == pdPASS);

    result = xTaskCreate(vDisplayTask, "Display",
                         STACK_DISPLAY, nullptr, PRIORITY_DISPLAY,
                         &xDisplayTaskHandle);
    configASSERT(result == pdPASS);

    result = xTaskCreate(vLPWANTask, "LPWAN",
                         STACK_LPWAN, nullptr, PRIORITY_LPWAN,
                         &xLPWANTaskHandle);
    configASSERT(result == pdPASS);

    result = xTaskCreate(vWatchdogTask, "Watchdog",
                         STACK_WATCHDOG, nullptr, PRIORITY_WATCHDOG,
                         &xWatchdogTaskHandle);
    configASSERT(result == pdPASS);

    Serial.println(F("[OK] All 5 tasks created"));

    // 12. Display ready
    lcd.clear();
    lcd.print(F("FreeRTOS Ready"));
    lcd.setCursor(0, 1);
    lcd.print(F("5 tasks running"));

    Serial.println(F("=============================================="));
    Serial.println(F("[OK] Starting FreeRTOS scheduler"));
    Serial.println(F("=============================================="));

    // 13. START SCHEDULER — this never returns!
    vTaskStartScheduler();

    // If we reach here, the scheduler failed (not enough heap)
    Serial.println(F("[FATAL] Scheduler failed to start!"));
    for (;;) {}
}

// ==================== Main Loop (Empty) ====================

/**
 * @brief Empty loop — FreeRTOS scheduler takes over after setup()
 * @details This function should never execute. If it does, the scheduler
 *          has failed or was stopped.
 */
void loop() {
    // Should never reach here — scheduler is running
}
