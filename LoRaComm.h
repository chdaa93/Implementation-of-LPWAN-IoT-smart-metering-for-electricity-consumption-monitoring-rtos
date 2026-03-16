/**
 * =====================================================================
 * LoRa LPWAN Communication Module
 * =====================================================================
 *
 * @file    LoRaComm.h
 * @brief   SX1276/SX1278 LoRa driver for LPWAN smart meter communication
 * @version 1.0
 *
 * Provides SPI-based register-level access to the SX1276 LoRa transceiver.
 * Designed for one-way TX of metering data and theft alerts to a gateway.
 *
 * Hardware: SX1276/SX1278 module (e.g., RFM95W) on SPI1
 * =====================================================================
 */

#ifndef LORA_COMM_H
#define LORA_COMM_H

#include <Arduino.h>
#include <SPI.h>
#include "config.h"

/* ==================== SX1276 Register Definitions ==================== */

#define REG_FIFO                 0x00
#define REG_OP_MODE              0x01
#define REG_FRF_MSB              0x06
#define REG_FRF_MID              0x07
#define REG_FRF_LSB              0x08
#define REG_PA_CONFIG            0x09
#define REG_PA_RAMP              0x0A
#define REG_OCP                  0x0B
#define REG_LNA                  0x0C
#define REG_FIFO_ADDR_PTR       0x0D
#define REG_FIFO_TX_BASE_ADDR   0x0E
#define REG_FIFO_RX_BASE_ADDR   0x0F
#define REG_IRQ_FLAGS            0x12
#define REG_MODEM_CONFIG_1       0x1D
#define REG_MODEM_CONFIG_2       0x1E
#define REG_PREAMBLE_MSB         0x20
#define REG_PREAMBLE_LSB         0x21
#define REG_PAYLOAD_LENGTH       0x22
#define REG_MODEM_CONFIG_3       0x26
#define REG_DIO_MAPPING_1        0x40
#define REG_VERSION              0x42
#define REG_PA_DAC               0x4D

/* LoRa mode bits */
#define MODE_LONG_RANGE_MODE     0x80
#define MODE_SLEEP               0x00
#define MODE_STDBY               0x01
#define MODE_TX                  0x03

/* IRQ flags */
#define IRQ_TX_DONE_MASK         0x08

/**
 * @struct MeterPacket
 * @brief Data packet transmitted over LoRa
 *
 * Total size: 26 bytes (fits well within LoRa payload limits)
 */
struct __attribute__((packed)) MeterPacket {
    uint8_t  header;             // Packet identifier (0xAA)
    uint8_t  deviceId;           // Device ID (configurable)
    uint32_t timestamp;          // millis() timestamp
    float    energy_kWh;         // Accumulated energy
    float    voltage_Vrms;       // RMS voltage
    float    current_Arms;       // RMS current
    float    powerFactor;        // Power factor
    uint8_t  alertsBitfield;     // Active alerts (1 bit per type)
    uint8_t  checksum;           // Simple XOR checksum
};

/**
 * @class LoRaComm
 * @brief SX1276/SX1278 LoRa SPI driver
 *
 * Usage:
 *   LoRaComm lora;
 *   if (lora.begin()) {
 *       MeterPacket pkt = lora.buildPacket(energy, vrms, irms, pf, alerts);
 *       lora.sendPacket(pkt);
 *       lora.sleep();
 *   }
 */
class LoRaComm {
public:
    LoRaComm();

    /**
     * @brief Initialize LoRa module (SPI, reset, configure)
     * @return true if SX1276 detected and configured
     */
    bool begin();

    /**
     * @brief Send a meter data packet over LoRa
     * @param packet Meter packet to transmit
     * @return true if TX completed successfully
     */
    bool sendPacket(const MeterPacket& packet);

    /**
     * @brief Send raw bytes over LoRa
     * @param data Pointer to data buffer
     * @param length Number of bytes to send (max 255)
     * @return true if TX completed
     */
    bool sendRaw(const uint8_t* data, uint8_t length);

    /**
     * @brief Build a MeterPacket from current readings
     * @param energy  Accumulated energy in kWh
     * @param vrms    RMS voltage
     * @param irms    RMS current
     * @param pf      Power factor
     * @param alerts  Alert bitfield
     * @return Populated MeterPacket with checksum
     */
    MeterPacket buildPacket(float energy, float vrms, float irms,
                            float pf, uint8_t alerts);

    /**
     * @brief Put LoRa module into sleep mode (low power)
     */
    void sleep();

    /**
     * @brief Check if LoRa module is present and responding
     * @return true if module is healthy
     */
    bool isReady() const { return m_isReady; }

    /**
     * @brief Set LoRa TX power
     * @param level Power level in dBm (2-20)
     */
    void setTxPower(int level);

    /**
     * @brief Set LoRa carrier frequency
     * @param frequency Frequency in Hz (e.g., 868000000)
     */
    void setFrequency(uint32_t frequency);

private:
    /**
     * @brief Write a single register via SPI
     */
    void writeRegister(uint8_t reg, uint8_t value);

    /**
     * @brief Read a single register via SPI
     */
    uint8_t readRegister(uint8_t reg);

    /**
     * @brief Hardware reset the LoRa module
     */
    void resetModule();

    /**
     * @brief Set operating mode (sleep, standby, TX)
     */
    void setMode(uint8_t mode);

    /**
     * @brief Configure modem parameters (BW, SF, CR)
     */
    void configureModem();

    /**
     * @brief Calculate XOR checksum over packet bytes
     */
    uint8_t calculateChecksum(const uint8_t* data, uint8_t length);

    uint8_t  m_pinNSS;
    uint8_t  m_pinRST;
    uint8_t  m_pinDIO0;
    bool     m_isReady;
    uint8_t  m_deviceId;
};

#endif // LORA_COMM_H
