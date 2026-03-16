/**
 * @file    LoRaComm.cpp
 * @brief   SX1276/SX1278 LoRa SPI driver implementation
 * @version 1.0
 */

#include "LoRaComm.h"

using namespace LoRaConfig;

LoRaComm::LoRaComm()
    : m_pinNSS(PIN_LORA_NSS),
      m_pinRST(PIN_LORA_RST),
      m_pinDIO0(PIN_LORA_DIO0),
      m_isReady(false),
      m_deviceId(DEVICE_ID)
{}

/* ==================== SPI Helpers ==================== */

void LoRaComm::writeRegister(uint8_t reg, uint8_t value) {
    digitalWrite(m_pinNSS, LOW);
    SPI.transfer(reg | 0x80);  // Write bit = MSB set
    SPI.transfer(value);
    digitalWrite(m_pinNSS, HIGH);
}

uint8_t LoRaComm::readRegister(uint8_t reg) {
    digitalWrite(m_pinNSS, LOW);
    SPI.transfer(reg & 0x7F);  // Read bit = MSB clear
    uint8_t value = SPI.transfer(0x00);
    digitalWrite(m_pinNSS, HIGH);
    return value;
}

/* ==================== Hardware Control ==================== */

void LoRaComm::resetModule() {
    pinMode(m_pinRST, OUTPUT);
    digitalWrite(m_pinRST, LOW);
    delay(10);
    digitalWrite(m_pinRST, HIGH);
    delay(10);
}

void LoRaComm::setMode(uint8_t mode) {
    writeRegister(REG_OP_MODE, MODE_LONG_RANGE_MODE | mode);
}

/* ==================== Initialization ==================== */

bool LoRaComm::begin() {
    // Configure SPI pins
    pinMode(m_pinNSS, OUTPUT);
    digitalWrite(m_pinNSS, HIGH);

    // Initialize SPI bus
    SPI.begin();
    SPI.beginTransaction(SPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0));

    // Hardware reset
    resetModule();

    // Verify SX1276 is present (version register should return 0x12)
    uint8_t version = readRegister(REG_VERSION);
    if (version != 0x12) {
        Serial.print(F("[LORA] ERROR: SX1276 not found. Version=0x"));
        Serial.println(version, HEX);
        m_isReady = false;
        return false;
    }

    Serial.println(F("[LORA] SX1276 detected"));

    // Set sleep mode for configuration
    setMode(MODE_SLEEP);
    delay(10);

    // Configure carrier frequency
    setFrequency(FREQUENCY_HZ);

    // Configure TX power
    setTxPower(TX_POWER_DBM);

    // Configure modem parameters
    configureModem();

    // Set FIFO base addresses
    writeRegister(REG_FIFO_TX_BASE_ADDR, 0x00);
    writeRegister(REG_FIFO_RX_BASE_ADDR, 0x00);

    // Set preamble length
    writeRegister(REG_PREAMBLE_MSB, (PREAMBLE_LENGTH >> 8) & 0xFF);
    writeRegister(REG_PREAMBLE_LSB, PREAMBLE_LENGTH & 0xFF);

    // Enable LNA boost
    writeRegister(REG_LNA, readRegister(REG_LNA) | 0x03);

    // Set AGC auto on
    writeRegister(REG_MODEM_CONFIG_3, 0x04);

    // Go to standby mode
    setMode(MODE_STDBY);

    m_isReady = true;
    Serial.println(F("[LORA] Initialized successfully"));
    return true;
}

/* ==================== Modem Configuration ==================== */

void LoRaComm::configureModem() {
    // Modem Config 1: Bandwidth + Coding Rate + Implicit Header
    // BW=125kHz(0x70), CR=4/5(0x02), Explicit header(0x00)
    uint8_t config1 = 0x72;  // 125 kHz BW, CR 4/5, explicit header

    // Adjust bandwidth based on config
    switch (BANDWIDTH_HZ) {
        case 7800:   config1 = (config1 & 0x0F) | 0x00; break;
        case 10400:  config1 = (config1 & 0x0F) | 0x10; break;
        case 15600:  config1 = (config1 & 0x0F) | 0x20; break;
        case 20800:  config1 = (config1 & 0x0F) | 0x30; break;
        case 31250:  config1 = (config1 & 0x0F) | 0x40; break;
        case 41700:  config1 = (config1 & 0x0F) | 0x50; break;
        case 62500:  config1 = (config1 & 0x0F) | 0x60; break;
        case 125000: config1 = (config1 & 0x0F) | 0x70; break;
        case 250000: config1 = (config1 & 0x0F) | 0x80; break;
        case 500000: config1 = (config1 & 0x0F) | 0x90; break;
        default:     config1 = (config1 & 0x0F) | 0x70; break;  // Default 125 kHz
    }
    writeRegister(REG_MODEM_CONFIG_1, config1);

    // Modem Config 2: Spreading Factor + CRC
    // SF7(0x70) + CRC on(0x04)
    uint8_t config2 = ((SPREADING_FACTOR & 0x0F) << 4) | 0x04;
    writeRegister(REG_MODEM_CONFIG_2, config2);
}

/* ==================== Frequency & Power ==================== */

void LoRaComm::setFrequency(uint32_t frequency) {
    // Frequency register = frequency * 2^19 / 32 MHz
    uint64_t frf = ((uint64_t)frequency << 19) / 32000000UL;
    writeRegister(REG_FRF_MSB, (uint8_t)(frf >> 16));
    writeRegister(REG_FRF_MID, (uint8_t)(frf >> 8));
    writeRegister(REG_FRF_LSB, (uint8_t)(frf));
}

void LoRaComm::setTxPower(int level) {
    // Use PA_BOOST pin (for RFM95W and similar modules)
    if (level < 2) level = 2;
    if (level > 20) level = 20;

    if (level > 17) {
        // Enable high power mode (+20 dBm)
        writeRegister(REG_PA_DAC, 0x87);
        writeRegister(REG_PA_CONFIG, 0x80 | (level - 5));
    } else {
        // Normal power mode
        writeRegister(REG_PA_DAC, 0x84);
        writeRegister(REG_PA_CONFIG, 0x80 | (level - 2));
    }

    // Set OCP (Over Current Protection) to 140 mA
    writeRegister(REG_OCP, 0x20 | 0x0F);
}

/* ==================== Packet Transmission ==================== */

bool LoRaComm::sendPacket(const MeterPacket& packet) {
    return sendRaw(reinterpret_cast<const uint8_t*>(&packet), sizeof(MeterPacket));
}

bool LoRaComm::sendRaw(const uint8_t* data, uint8_t length) {
    if (!m_isReady || data == nullptr || length == 0) return false;

    // Go to standby for FIFO access
    setMode(MODE_STDBY);

    // Reset FIFO pointer to TX base
    writeRegister(REG_FIFO_ADDR_PTR, 0x00);

    // Write data to FIFO
    digitalWrite(m_pinNSS, LOW);
    SPI.transfer(REG_FIFO | 0x80);  // Write to FIFO
    for (uint8_t i = 0; i < length; i++) {
        SPI.transfer(data[i]);
    }
    digitalWrite(m_pinNSS, HIGH);

    // Set payload length
    writeRegister(REG_PAYLOAD_LENGTH, length);

    // Start transmission
    setMode(MODE_TX);

    // Wait for TX done (with timeout)
    uint32_t startTime = millis();
    while ((readRegister(REG_IRQ_FLAGS) & IRQ_TX_DONE_MASK) == 0) {
        if (millis() - startTime > TX_TIMEOUT_MS) {
            Serial.println(F("[LORA] TX timeout!"));
            setMode(MODE_STDBY);
            return false;
        }
        // Small delay to avoid hammering SPI bus
        delay(1);
    }

    // Clear IRQ flags
    writeRegister(REG_IRQ_FLAGS, 0xFF);

    // Return to standby
    setMode(MODE_STDBY);

    return true;
}

MeterPacket LoRaComm::buildPacket(float energy, float vrms, float irms,
                                   float pf, uint8_t alerts) {
    MeterPacket pkt;
    pkt.header         = PACKET_HEADER;
    pkt.deviceId       = m_deviceId;
    pkt.timestamp      = millis();
    pkt.energy_kWh     = energy;
    pkt.voltage_Vrms   = vrms;
    pkt.current_Arms   = irms;
    pkt.powerFactor    = pf;
    pkt.alertsBitfield = alerts;

    // Calculate XOR checksum over all bytes except checksum field itself
    pkt.checksum = calculateChecksum(reinterpret_cast<uint8_t*>(&pkt),
                                      sizeof(MeterPacket) - 1);
    return pkt;
}

uint8_t LoRaComm::calculateChecksum(const uint8_t* data, uint8_t length) {
    uint8_t cs = 0;
    for (uint8_t i = 0; i < length; i++) {
        cs ^= data[i];
    }
    return cs;
}

void LoRaComm::sleep() {
    setMode(MODE_SLEEP);
}
