/**
 * =====================================================================
 * Alert Manager - Real-Time Theft Alert System
 * =====================================================================
 *
 * @file    AlertManager.h
 * @brief   Centralized alert queue using FreeRTOS for inter-task communication
 * @version 1.0
 *
 * Provides a thread-safe alert queue that allows the theft detection task
 * to post alerts, which are consumed by the display and LPWAN tasks.
 * Supports alert cooldown to prevent queue flooding.
 * =====================================================================
 */

#ifndef ALERT_MANAGER_H
#define ALERT_MANAGER_H

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include "config.h"

/**
 * @enum AlertType
 * @brief Types of alerts the system can generate
 */
enum class AlertType : uint8_t {
    NONE = 0,
    PHYSICAL_ACCESS,      // Layer 1: Door/enclosure opened
    ELECTRICAL_THEFT,     // Layer 2: Current sensor mismatch
    MAGNETIC_TAMPERING,   // Layer 3: External magnet detected
    MOTION_DETECTED,      // Layer 4: Device moved/tilted
    THERMAL_ANOMALY,      // Layer 5: Temperature exceeded threshold
    SYSTEM_ERROR,         // Sensor failure, watchdog warning
    SENSOR_FAILURE        // Specific sensor read failure
};

/**
 * @enum AlertSeverity
 * @brief Severity levels for prioritizing alert handling
 */
enum class AlertSeverity : uint8_t {
    INFO = 0,             // Informational (logged only)
    WARNING = 1,          // Warning (display + log)
    CRITICAL = 2,         // Critical (display + log + immediate LoRa TX)
    EMERGENCY = 3         // Emergency (all channels + system response)
};

/**
 * @struct AlertMessage
 * @brief Alert data structure passed through the FreeRTOS queue
 */
struct AlertMessage {
    AlertType    type;
    AlertSeverity severity;
    uint32_t     timestamp;       // millis() at alert time
    float        data;            // Optional: e.g., temperature value, current diff
    char         details[20];     // Short description for LCD
};

/**
 * @class AlertManager
 * @brief Thread-safe alert queue manager using FreeRTOS primitives
 *
 * Usage:
 *   AlertManager alerts;
 *   alerts.begin();
 *
 *   // From theft detection task:
 *   alerts.postAlert(AlertType::PHYSICAL_ACCESS, AlertSeverity::CRITICAL, 0.0f, "Case open");
 *
 *   // From display or LPWAN task:
 *   AlertMessage msg;
 *   if (alerts.getAlert(msg, pdMS_TO_TICKS(100))) { ... }
 */
class AlertManager {
public:
    AlertManager();

    /**
     * @brief Initialize the alert queue (call before scheduler starts)
     * @return true if queue created successfully
     */
    bool begin();

    /**
     * @brief Post an alert to the queue (thread-safe, non-blocking)
     * @param type    Alert type
     * @param severity Alert severity
     * @param data    Optional numeric data (default 0)
     * @param details Optional text details (max 19 chars)
     * @return true if alert was posted, false if queue full or cooldown active
     */
    bool postAlert(AlertType type, AlertSeverity severity,
                   float data = 0.0f, const char* details = nullptr);

    /**
     * @brief Post an alert from ISR context (uses FromISR variant)
     * @param type    Alert type
     * @param severity Alert severity
     * @param pxHigherPriorityTaskWoken Set to pdTRUE if context switch needed
     * @return true if alert was posted
     */
    bool postAlertFromISR(AlertType type, AlertSeverity severity,
                          BaseType_t* pxHigherPriorityTaskWoken);

    /**
     * @brief Get an alert from the queue (blocking with timeout)
     * @param msg     Output: received alert message
     * @param timeout Maximum ticks to wait (0 = non-blocking)
     * @return true if an alert was received
     */
    bool getAlert(AlertMessage& msg, TickType_t timeout = 0);

    /**
     * @brief Peek at the next alert without removing it
     * @param msg Output: peeked alert message
     * @return true if an alert is available
     */
    bool peekAlert(AlertMessage& msg);

    /**
     * @brief Get number of alerts currently in the queue
     * @return Number of pending alerts
     */
    uint8_t getAlertCount() const;

    /**
     * @brief Check if a specific alert type has active cooldown
     * @param type Alert type to check
     * @return true if cooldown is active (should not re-post)
     */
    bool isCooldownActive(AlertType type) const;

    /**
     * @brief Get the active alert bitfield (one bit per AlertType)
     * @return Bitfield of active alerts
     */
    uint8_t getActiveAlertsBitfield() const { return m_activeAlertsBitfield; }

    /**
     * @brief Clear the active alerts bitfield
     */
    void clearActiveAlerts() { m_activeAlertsBitfield = 0; }

private:
    QueueHandle_t m_alertQueue;
    uint32_t      m_lastAlertTime[8];    // Cooldown tracker per alert type
    uint8_t       m_activeAlertsBitfield; // Bit per AlertType for LoRa packet
};

#endif // ALERT_MANAGER_H
