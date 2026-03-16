/**
 * @file    AlertManager.cpp
 * @brief   Implementation of the real-time alert queue system
 * @version 1.0
 */

#include "AlertManager.h"
#include <string.h>

using namespace AlertConfig;

AlertManager::AlertManager()
    : m_alertQueue(nullptr),
      m_activeAlertsBitfield(0)
{
    memset(m_lastAlertTime, 0, sizeof(m_lastAlertTime));
}

bool AlertManager::begin() {
    m_alertQueue = xQueueCreate(ALERT_QUEUE_SIZE, sizeof(AlertMessage));
    return (m_alertQueue != nullptr);
}

bool AlertManager::postAlert(AlertType type, AlertSeverity severity,
                              float data, const char* details) {
    if (m_alertQueue == nullptr) return false;

    // Check cooldown to prevent flooding
    if (isCooldownActive(type)) return false;

    // Build alert message
    AlertMessage msg;
    msg.type      = type;
    msg.severity  = severity;
    msg.timestamp = millis();
    msg.data      = data;
    memset(msg.details, 0, sizeof(msg.details));

    if (details != nullptr) {
        strncpy(msg.details, details, sizeof(msg.details) - 1);
    }

    // Try to send to queue (non-blocking)
    BaseType_t result = xQueueSend(m_alertQueue, &msg, 0);

    if (result == pdTRUE) {
        // Update cooldown timer
        uint8_t idx = static_cast<uint8_t>(type);
        if (idx < 8) {
            m_lastAlertTime[idx] = millis();
        }
        // Set active alert bit
        m_activeAlertsBitfield |= (1 << idx);
        return true;
    }

    return false;
}

bool AlertManager::postAlertFromISR(AlertType type, AlertSeverity severity,
                                     BaseType_t* pxHigherPriorityTaskWoken) {
    if (m_alertQueue == nullptr) return false;

    AlertMessage msg;
    msg.type      = type;
    msg.severity  = severity;
    msg.timestamp = millis();  // Note: millis() may not be accurate in ISR
    msg.data      = 0.0f;
    memset(msg.details, 0, sizeof(msg.details));
    strncpy(msg.details, "ISR", sizeof(msg.details) - 1);

    BaseType_t result = xQueueSendFromISR(m_alertQueue, &msg,
                                           pxHigherPriorityTaskWoken);

    if (result == pdTRUE) {
        uint8_t idx = static_cast<uint8_t>(type);
        m_activeAlertsBitfield |= (1 << idx);
        return true;
    }

    return false;
}

bool AlertManager::getAlert(AlertMessage& msg, TickType_t timeout) {
    if (m_alertQueue == nullptr) return false;
    return (xQueueReceive(m_alertQueue, &msg, timeout) == pdTRUE);
}

bool AlertManager::peekAlert(AlertMessage& msg) {
    if (m_alertQueue == nullptr) return false;
    return (xQueuePeek(m_alertQueue, &msg, 0) == pdTRUE);
}

uint8_t AlertManager::getAlertCount() const {
    if (m_alertQueue == nullptr) return 0;
    return static_cast<uint8_t>(uxQueueMessagesWaiting(m_alertQueue));
}

bool AlertManager::isCooldownActive(AlertType type) const {
    uint8_t idx = static_cast<uint8_t>(type);
    if (idx >= 8) return false;

    uint32_t elapsed = millis() - m_lastAlertTime[idx];
    return (elapsed < ALERT_COOLDOWN_MS);
}
