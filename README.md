# Speed Trap

An ESP32-based roadside speed detection system using dual infrared break-beam sensors and an OLED display.

## How It Works

Two IR beam pairs are placed exactly 1 meter apart across the road. When a vehicle breaks the first beam, a microsecond-precision timer starts. When it breaks the second beam, the timer stops and speed is calculated:

```
speed (MPH) = (1 meter / elapsed time in microseconds) × 1,000,000 × 2.23694
```

The result is shown on a 128×64 OLED screen for 3 seconds, then the system resets.

## Hardware

| Component | Details |
|-----------|---------|
| Microcontroller | ESP32 DevKit V1 (WROOM-32) |
| IR Sensors | 2× break-beam sensors (e.g., Adafruit #2167 or E18-D80NK) |
| Display | SSD1306 OLED 128×64 (I2C) |
| Power | Solar panel + TP4056 LiPo charger + MT3608 boost converter + 3.7V LiPo (≥1000mAh) |

### Pin Connections

| GPIO | Function |
|------|----------|
| 4 | IR Receiver 1 |
| 5 | IR Receiver 2 |
| 21 | OLED SDA |
| 22 | OLED SCL |
| VIN | 5V from boost converter |
| 3.3V | Powers OLED and sensors |

See `WIRING.txt` for the full wiring diagram.

## Software

Built with Arduino IDE + ESP32 board support.

**Required libraries:**
- `Adafruit_GFX`
- `Adafruit_SSD1306`
- `Wire` (built-in)

## Setup

1. Install ESP32 board support in Arduino IDE
2. Install the Adafruit libraries via Library Manager
3. Set sensor spacing to exactly **1 meter**
4. Flash `speed_trap.ino` to the ESP32
5. Open Serial Monitor at 115200 baud to see debug output

## Features

- Microsecond-precision timing via ESP32 hardware timer
- Interrupt-driven sensor reads (no polling delay)
- Debouncing and speed range validation (1–200 MPH) to reject false triggers
- 10-second timeout if second beam never triggers
- Adaptive font sizing on display (larger text for triple-digit speeds)
- Solar-powered for permanent outdoor installation
