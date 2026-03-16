# LPWAN IoT Smart Metering System
![Smartmeter2](https://user-images.githubusercontent.com/92305062/172254009-3651fe79-f354-4a6d-8f2c-f90a2c5a26e2.png)

## Overview
An intelligent electricity consumption monitoring system built on STM32 Nucleo F401RE with advanced anti-theft detection capabilities, **FreeRTOS real-time multitasking**, and **LoRa LPWAN communication**. This smart meter measures electrical parameters with high precision, implements a 5-layer security system, and transmits metering data wirelessly to a gateway.

## Features

### Power Monitoring
- Real-time energy consumption tracking (kWh)
- AC voltage and current measurement (RMS values)
- Real and apparent power calculation
- Power factor analysis
- 16x2 LCD display for live metrics

### Anti-Theft Detection (5 Layers)
1. **Physical Theft Detection** - Enclosure door sensor (ISR-driven, ~0ms response)
2. **Electrical Theft Detection** - Dual current sensor comparison
3. **Magnetic Tampering Detection** - Hall effect sensor monitoring
4. **Motion Detection** - 6-axis IMU accelerometer monitoring
5. **Thermal Theft Detection** - Temperature monitoring (>60°C alert)

### FreeRTOS Multi-Task Architecture
- 5 concurrent tasks with priority-based preemptive scheduling
- Mutex-protected shared resources (I2C, ADC, LCD, SPI, Serial)
- Real-time alert queue for inter-task communication
- Independent Watchdog (IWDG) with 4-second timeout
- Stack overflow detection and automatic recovery

### LoRa LPWAN Communication
- SX1276/SX1278 LoRa transceiver (SPI interface)
- 868 MHz EU ISM band (configurable for 915 MHz US)
- Periodic metering data transmission (every 60s)
- Immediate alert transmission on theft detection
- 26-byte packed packet with XOR checksum

---

## System Architecture

```
┌─────────────────────────────────────────────────────────────────────┐
│                  FreeRTOS Scheduler (STM32 F401RE @ 84 MHz)        │
│                                                                     │
│  Priority 4 ┌─────────────────────────────────────────────────┐    │
│  (Critical) │ vWatchdogTask: IWDG feed + task health monitor  │    │
│             └──────────────────┬──────────────────────────────┘    │
│                                │                                    │
│  Priority 3 ┌──────────────────▼──────────────────────────────┐    │
│  (High)     │ vTheftDetectionTask: 5-layer anti-theft (200ms) │    │
│             │  ← Door ISR (xDoorAlertSemaphore)               │    │
│             └──────────────────┬──────────────────────────────┘    │
│                                │ AlertQueue                         │
│  Priority 2 ┌──────────────────▼──┐  ┌───────────────────────┐    │
│  (Normal)   │ vEnergyMeasurement  │  │ vLPWANTask            │    │
│             │ Task (~1.3s cycles) │  │ LoRa TX (60s/instant) │    │
│             └──────────┬──────────┘  └───────────────────────┘    │
│                        │ xDataMutex                                 │
│  Priority 1 ┌──────────▼──────────────────────────────────────┐    │
│  (Low)      │ vDisplayTask: LCD + Serial output (500ms)       │    │
│             └─────────────────────────────────────────────────┘    │
│                                                                     │
│  Mutexes: xI2C | xADC | xLCD | xSerial | xSPI | xData            │
└─────────────────────────────────────────────────────────────────────┘
```

---

## Hardware Components

| Component | Model | Purpose |
|-----------|-------|---------| 
| Microcontroller | STM32 Nucleo F401RE | Main processing unit (84 MHz, 12-bit ADC) |
| Current Sensor (Primary) | ACS723 | High-precision current measurement (0.222 mV/A) |
| Current Sensor (Secondary) | Energy Module | Backup current sensing for theft detection |
| Voltage Sensor | ZMPT101B | AC/DC voltage measurement |
| Motion Sensor | MPU6050 | 6-axis accelerometer + gyroscope + temperature |
| Magnetic Sensor | KY-035 | Hall effect sensor for magnet detection |
| LoRa Module | SX1276/RFM95W | LPWAN communication (SPI) |
| Display | 16x2 LCD | Real-time parameter display |
| Door Sensor | Digital switch (PC13) | Physical access detection (EXTI interrupt) |

### Pin Configuration
```
Analog Inputs:
  A0 - Voltage sensor (ZMPT101B)
  A1 - Current sensor (Energy module)
  A2 - Current sensor (ACS723)
  A5 - Magnetic sensor (KY-035)

Digital I/O:
  PC13 - Door sensor input (EXTI interrupt)
  D4-D9 - LCD display

I2C (Wire):
  SDA/SCL - MPU6050 motion sensor (400 kHz)

SPI (SPI1) - LoRa Module:
  PA5  - SCK
  PA6  - MISO
  PA7  - MOSI
  PB6  - NSS (Chip Select)
  PA10 - RST (Reset)
  PA9  - DIO0 (TX Done)
```

---

## FreeRTOS Task Details

| Task | Priority | Stack | Period | Description |
|------|----------|-------|--------|-------------|
| `vWatchdogTask` | 4 (Critical) | 1024 B | 500ms | IWDG feed + task health monitoring |
| `vTheftDetectionTask` | 3 (High) | 4096 B | 200ms | All 5 theft layers + door ISR |
| `vEnergyMeasurementTask` | 2 (Normal) | 4096 B | ~1.3s | Zero-crossing energy measurement |
| `vLPWANTask` | 2 (Normal) | 2048 B | 60s/imm | LoRa TX of metering + alerts |
| `vDisplayTask` | 1 (Low) | 2048 B | 500ms | LCD and serial output |

### Inter-Task Communication
- **Alert Queue** (FreeRTOS xQueue): Theft detection → Display + LPWAN
- **Binary Semaphore**: Door ISR → Theft task (instant wakeup)
- **Shared MeterData**: Energy task → Display + LPWAN (xDataMutex)

### Watchdog System
- **IWDG**: 4-second hardware timeout
- Each task sets a bit in `taskAliveBitmask`
- Watchdog task verifies all bits set before feeding IWDG
- 3-second grace period before allowing reset

---

## File Structure

```
.
├── Smartmeter_Arduino.ino    # Main application (FreeRTOS tasks)
├── FreeRTOSConfig.h          # FreeRTOS kernel configuration
├── config.h                  # Centralized configuration
├── build.opt.h               # STM32 ADC build options
│
├── Energy Monitoring
│   ├── energy.h/cpp          # Core power calculation engine
│   ├── ACS723.h/cpp          # Current sensor (0.222 mV/A)
│   └── ZMPT101B.h/cpp        # Voltage sensor
│
├── Anti-Theft Sensors
│   ├── MPU6050.h/cpp         # 6-axis IMU (motion + temperature)
│   └── KY-035.h/cpp          # Hall effect sensor
│
├── Communication
│   ├── LoRaComm.h/cpp        # SX1276 LoRa SPI driver
│   └── AlertManager.h/cpp    # FreeRTOS alert queue system
│
└── README.md                 # This file
```

---

## Setup Instructions

### 1. Arduino IDE Libraries
Install the following libraries via Library Manager or manually:
- **STM32FreeRTOS** — FreeRTOS port for STM32 (by STMicroelectronics)
- **Wire** — I2C communication (built-in)
- **LiquidCrystal** — LCD display (built-in)
- **SPI** — SPI communication (built-in)
- **FlashStorage_STM32** — Persistent storage

### 2. Hardware Setup
1. Connect STM32 Nucleo F401RE to your computer
2. Wire sensors according to pin configuration above
3. Connect 16x2 LCD display to digital pins D4-D9
4. Install door sensor on PC13
5. Connect SX1276/RFM95W LoRa module to SPI1 pins

### 3. Compilation
1. Open `Smartmeter_Arduino.ino` in Arduino IDE
2. Select board: **"Nucleo-64 / Nucleo F401RE"**
3. Compile and upload
4. Open Serial Monitor at **9600 baud** to verify task startup

### 4. Calibration
The system auto-calibrates on startup (before scheduler starts):
- **Current sensors**: 100 samples for zero-point
- **Energy monitor**: 10,000 samples for V/I offset
- **Gyroscope**: 3000 samples for drift compensation

**Do not move the device during calibration (first 3-5 seconds).**

---

## LoRa Packet Format

| Byte | Field | Type | Description |
|------|-------|------|-------------|
| 0 | Header | uint8 | 0xAA packet marker |
| 1 | Device ID | uint8 | Unique meter ID |
| 2-5 | Timestamp | uint32 | millis() value |
| 6-9 | Energy | float | Accumulated kWh |
| 10-13 | Voltage | float | RMS voltage |
| 14-17 | Current | float | RMS current |
| 18-21 | Power Factor | float | PF value |
| 22 | Alerts | uint8 | Active alerts bitfield |
| 23 | Checksum | uint8 | XOR checksum |

**Total: 24 bytes** per packet (well within LoRa payload limits)

---

## Configuration

All parameters are centralized in `config.h`:

| Namespace | Parameters |
|-----------|------------|
| `HardwareConfig` | Pin assignments, ADC settings, I2C/SPI speeds |
| `SensorConfig` | Sensor sensitivities, calibration samples |
| `TheftDetection` | Thresholds for all 5 detection layers |
| `MeasurementConfig` | AC frequency, zero-crossings, energy conversion |
| `DisplayConfig` | LCD messages, decimal places |
| `LoRaConfig` | Frequency, SF, BW, TX power, intervals, SPI pins |
| `RTOSConfig` | Stack sizes, priorities, periods, watchdog timeout |
| `AlertConfig` | Queue size, cooldown period |

---

## Troubleshooting

| Issue | Possible Cause | Solution |
|-------|----------------|----------|
| Scheduler won't start | Insufficient heap | Increase `configTOTAL_HEAP_SIZE` in FreeRTOSConfig.h |
| Stack overflow reset | Task stack too small | Increase stack size in RTOSConfig |
| LoRa TX fails | SPI wiring / no module | Check SPI connections; system continues without LoRa |
| False motion alarms | Vibration environment | Increase threshold (0.16 → 0.25) |
| Watchdog resets | Task stuck / deadlock | Check serial log for "WARN: Alive mask" messages |
| LCD shows nothing | Wiring / contrast | Check LCD connections and contrast pot |

---

## References
- ACS723 Datasheet: Allegro Hall-Effect Current Sensor
- ZMPT101B: Voltage Transformer Module
- MPU6050: InvenSense 6-axis IMU
- STM32F401RE: ARM Cortex-M4 Microcontroller
- SX1276: Semtech LoRa Transceiver
- FreeRTOS: Real-Time Operating System for Microcontrollers

---

**Project Status**: FreeRTOS-based smart meter with 5-layer anti-theft, LoRa LPWAN, and production-grade watchdog system.
