# Kneetwork POC — Hardware Wiring & Breadboard Guide

This guide documents the exact physical connections for the **DOIT ESP32 DEVKIT V1** setup.\
*(Note: `(R)` and `(B)` denote the respective sides/rails of the breadboard)*

---

## 1. BNO055 (IMU Orientation Sensor)

| BNO055 Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **VIN** | `3V3` | 3.3 V power supply |
| **GND** | `GND` | Common ground |
| **SCL / RX** | `D22` | I2C Clock (`GPIO 22`) |
| **SDA / TX** | `D21` | I2C Data (`GPIO 21`) |

---

## 2. Speaker (MAX98357A I2S Amplifier)

| Amplifier Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **VIN** | `VIN` `(R)` | 5 V USB power input |
| **GND** | `GND` `(R)` | Common ground |
| **SD** | *Not connected (`X`)* | Left floating (default stereo mix) |
| **GAIN** | *Not connected (`X`)* | Left floating (default 9 dB gain) |
| **DIN** | `D25` | I2S Data Input (`GPIO 25`) |
| **BCLK** | `D26` | I2S Bit Clock (`GPIO 26`) |
| **LRC** | `D27` | I2S Left/Right Clock (`GPIO 27`) |

---

## 3. Vibration Motor Module

| Module Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **IN** | `D33` | Control signal (`GPIO 33`) |
| **VCC** | `3V3` | 3.3 V power supply |
| **GND** | `GND` | Common ground |

---

## 4. Yellow LED & Current-Limiting Resistor

* **LED Orientation:**
  * Long leg (`+`) $\rightarrow$ **Row 29**
  * Short leg (`-`) $\rightarrow$ **Row 30**
* **Resistor Placement:**
  * Spanning **Rows 28–29**
* **Jumper Connections:**
  * **Row 28** `(R)` $\leftrightarrow$ ESP32 **`D32`** (`GPIO 32`)
  * **Row 30** `(B)` $\leftrightarrow$ **`GND`**

---

## 5. Flex / Stretch Sensor & Resistor Divider

* **Sensor Placement:**
  * Spanning **Rows 20 + 21** on matrix `(R)` side
* **Resistor Placement:**
  * Spanning **Rows 17–20** on `(R)` side
* **Jumper Connections:**
  * **Row 17** `(R)` $\rightarrow$ **`3V3`** `(B)`
  * **Row 21** `(R)` $\rightarrow$ **`GND`**
  * **Row 20** `(R)` $\rightarrow$ **Row 12** `(R)` *(ADC sense node routed to ESP32 `D34` / `GPIO 34`)*

---

## Quick Verification Checklist

* \[ \] Confirm **DOIT ESP32 DEVKIT V1** is selected in Arduino IDE (`115200` baud Serial Monitor).
* \[ \] Confirm `BNO055` is powered from `3V3` (not `VIN`) and `D21`/`D22` are firmly seated.
* \[ \] Confirm the `Flex & Resistor` jumper at **Row 20 `(R)` $\rightarrow$ Row 12 `(R)`** connects cleanly to **`D34`**.
* \[ \] Keep both sensors stationary on the table for \~6 seconds after reset until `===== SYSTEM READY =====` prints.