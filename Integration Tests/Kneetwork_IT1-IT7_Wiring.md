# Kneetwork – Integration Tests IT-1 to IT-7: Wiring

## IT-1 – IMU and Stretch Sensor (Stationary Test)

### BNO055 IMU

| BNO055 pin | ESP32 pin |
|---|---|
| VIN | 3V3 |
| GND | GND |
| SDA | D21 |
| SCL | D22 |

### Stretch sensor

| Component | Connection |
|---|---|
| Orange wire | 3V3 |
| Black wire | D34 |
| 220 Ω resistor | Between D34 and GND |

Voltage divider:

```text
3V3 ── Stretch sensor ──┬── D34
                        │
                       220 Ω
                        │
                       GND
```

## IT-2 – IMU and Stretch Sensor (Dynamic Test)

Same wiring as IT-1. No additional components were connected. The sensors were tested during movement rather than while stationary.

## IT-3 – Vibration Warning Integration

Keep the IT-2 wiring and add the vibration module:

| Vibration module pin | ESP32 pin |
|---|---|
| VCC | 3V3 |
| GND | GND |
| IN | D25 |

Connected components: BNO055, stretch sensor with 220 Ω resistor, and vibration module.

## IT-4 – Vibration Interference Test

Same wiring as IT-3. The vibration module was switched ON and OFF to measure its influence on the stationary IMU and stretch sensor readings.

### IT-4.1 – Isolated Stretch Sensor Interference Test

Disconnect the BNO055 and retain the stretch sensor, 220 Ω resistor, and vibration module. No capacitor was used in this isolated test.

## IT-5 – Audio Integration Test

Keep the BNO055 and stretch sensor. Disconnect the vibration module and connect the MAX98357A audio amplifier.

| MAX98357A pin | ESP32 pin |
|---|---|
| VIN | VIN (5V) |
| GND | GND |
| BCLK | D26 |
| LRC | D27 |
| DIN | D33 |
| SD | 3V3 |
| GAIN | Not connected |

Connect the speaker positive wire to OUT+ and the negative wire to OUT− on the amplifier.

## IT-6 – Vibration and Light Feedback Integration

Disconnect the audio module, reconnect the vibration module, and add the yellow LED.

| Component | Connection |
|---|---|
| LED long leg (anode) | D23 through a 470 Ω resistor |
| LED short leg (cathode) | GND |

```text
D23 ── 470 Ω ── LED anode (+)
                LED cathode (−) ── GND
```

Connected components: BNO055, stretch sensor, vibration module, and yellow LED.

## IT-7 – Full Hardware Integration

Keep all IT-6 connections and reconnect the audio module using the IT-5 wiring. All five components are integrated.

### Complete final wiring

| Component | Component pin | ESP32 pin / connection |
|---|---|---|
| BNO055 | VIN | 3V3 |
| BNO055 | GND | GND |
| BNO055 | SDA | D21 |
| BNO055 | SCL | D22 |
| Stretch sensor | Orange wire | 3V3 |
| Stretch sensor | Black wire | D34 |
| 220 Ω resistor | Both ends | Between D34 and GND |
| Vibration module | VCC | 3V3 |
| Vibration module | GND | GND |
| Vibration module | IN | D25 |
| Yellow LED | Long leg | D23 via 470 Ω resistor |
| Yellow LED | Short leg | GND |
| MAX98357A | VIN | VIN (5V) |
| MAX98357A | GND | GND |
| MAX98357A | BCLK | D26 |
| MAX98357A | LRC | D27 |
| MAX98357A | DIN | D33 |
| MAX98357A | SD | 3V3 |
| MAX98357A | GAIN | Not connected |
| Speaker | Positive wire | MAX98357A OUT+ |
| Speaker | Negative wire | MAX98357A OUT− |

## Summary

| Test | IMU | Stretch | Vibration | Audio | LED |
|---|:---:|:---:|:---:|:---:|:---:|
| IT-1 | ✓ | ✓ | — | — | — |
| IT-2 | ✓ | ✓ | — | — | — |
| IT-3 | ✓ | ✓ | ✓ | — | — |
| IT-4 | ✓ | ✓ | ✓ | — | — |
| IT-4.1 | — | ✓ | ✓ | — | — |
| IT-5 | ✓ | ✓ | — | ✓ | — |
| IT-6 | ✓ | ✓ | ✓ | — | ✓ |
| IT-7 | ✓ | ✓ | ✓ | ✓ | ✓ |

## Notes

- Stretch sensor resistor: 220 Ω.
- LED resistor: 470 Ω.
- Working BNO055 I2C address in the later tests: 0x29.
- All modules share a common ground.
- The light component is a yellow LED output, not a light sensor.
- IT-8 was excluded from the final test suite.
- The wiring is reconstructed from previous test discussions and records, not independently verified against the physical circuit.
