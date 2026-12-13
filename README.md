# Viadrus U22 ESP32 controller

Monitoring and air flap control for a Viadrus U22 wood boiler, on one ESP32.
Rewrite of an older ATmega2560 controller. Article: ESP32 Lab, "Viadrus U22 wood boiler controller on an ESP32" (link to be added when published).

> **Status: the sketch is written but not tested on the boiler yet.** Read the test plan in the article before connecting the motor to the real flap.

The ESP32 only watches, warns and moves the air flap. The circulation pumps are switched by separate contact thermostats, and the boiler's own protections are not replaced by this controller.

## Features

- 5 x DS18B20 (CAZ, TUR, RTR, TIT, TIR) and a K thermocouple on a MAX6675 (FUM, flue gas)
- 5 alarms (flow/return difference, flue gas, probe fault, flap blocked, flue thermocouple no data) with buzzer; the encoder button silences the current alarm
- Main air flap moved by a stepper motor (L298N) between MIN, MID and MAX, by flue gas temperature, with 3 position switches
- 20x4 LCD (I2C), 2 pages, rotary encoder, PIR backlight
- NTP time, ThingSpeak upload from a separate task, watchdog, I2C bus recovery

## Build

Arduino IDE, board **ESP32 Dev Module**, Arduino-ESP32 core 3.x (2.x also works).

Libraries (Library Manager): `hd44780` (Bill Perry), `OneWire` >= 2.3.8, `DallasTemperature` (Miles Burton), `MAX6675 library` (Adafruit).

1. Open `viadrus_esp32/viadrus_esp32.ino`.
2. Copy `secrets.h.example` to `secrets.h` and fill in WiFi and ThingSpeak values. `secrets.h` is ignored by Git.
3. Set `LCD_ADDR` (0x27 for most PCF8574 backpacks, 0x3F for PCF8574A).
4. Adjust the thresholds and flap constants at the top of the sketch (`FLAP_MAX_STEPS` from the real travel, `FLAP_INVERT_DIR` if the motor turns the wrong way).

## Pins (ESP32-WROOM-32, 38 pins)

| Function | GPIO | Notes |
|---|---|---|
| LCD SDA / SCL | 21 / 22 | I2C, LCD only |
| DS18B20 data | 4 | 4.7 kohm to 3.3 V |
| MAX6675 SCK / CS / SO | 25 / 26 / 36 | software SPI |
| Encoder A / B / button | 32 / 33 / 13 | internal pull-ups |
| PIR | 34 | input only |
| Buzzer | 15 | active, ON = LOW |
| L298N IN1..IN4 | 16, 17, 18, 19 | not usable on WROVER (PSRAM) |
| L298N ENA + ENB | 23 | jumpers removed; 10 kohm to GND |
| Flap switch MIN / MID / MAX | 14 / 27 / 35 | active HIGH, wired to 3.3 V; GPIO35 needs an external 10 kohm to GND |

Free: GPIO5, GPIO39 (input only). Strapping pins 0, 2, 12: use with care.

**The pins are not 5 V tolerant** (position switches, LCD backpack pull-ups).

## ThingSpeak fields

1 FUM, 2 CAZ, 3 TUR, 4 RTR, 5 TIT, 6 TIR, 7 flap position (0 unknown, 1 MIN, 2 MID, 3 MAX), 8 alarm mask (1 flow/return, 2 flue, 4 probe, 8 flap, 16 flue thermocouple no data).

## Safety

No relay or pump control. With no valid flue thermocouple reading for 15 s the flap closes to MIN (and the probe alarm sounds). The motor is switched off after each move on purpose (the L298N heated up when the coils stayed energised); the flap holds its position by construction.
