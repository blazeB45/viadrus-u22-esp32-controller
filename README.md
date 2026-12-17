# Viadrus U22 ESP32 controller

Monitoring and flap control for a Viadrus U22 wood boiler, on one ESP32.
Rewrite of an older ATmega2560 controller. Article: ESP32 Lab, "Viadrus U22 wood boiler controller on an ESP32" (link to be added when published).

> **Status: the sketch is written but not tested on the boiler yet.** Read the test plan in the article before connecting the motor to the real flap.

The ESP32 only watches, warns and moves the two flaps. The circulation pumps are switched by separate contact thermostats, and the boiler's own protections are not replaced by this controller.

## Naming

- **Flue flap** (*clapeta de fum*): the main flap at the back of the boiler, moved by a stepper motor (NEMA 17 + L298N).
- **Air flap** (*clapeta de aer*): the flap at the front of the boiler, moved by a 12 V solenoid ("0837" push-pull, self-holding) through a second L298N.

## Features

- 5 x DS18B20 (CAZ, TUR, RTR, TIT, TIR) and a K thermocouple on a MAX6675 (FUM, flue gas)
- 6 alarms (flow/return difference, flue gas, probe fault, flue flap blocked, flue thermocouple no data, air flap blocked) with buzzer; the encoder button silences the current alarm
- Flue flap moved by a stepper motor (L298N) between MIN, MID and MAX, by flue gas temperature, with 3 position switches
- Air flap (solenoid, 2 positions): opens when asked (push button, optional flue gas drop), closes when the flue gas goes above 150 °C and stays closed until the next request; with no flue gas reading it closes and refuses to open; a position switch on the closed position makes it correct missed pulses and flaps moved by hand, then alarm
- 20x4 LCD (I2C), 2 pages, rotary encoder, PIR backlight
- NTP time, ThingSpeak upload from a separate task, watchdog, I2C bus recovery

## Wiring

Full connection list, parts and resistors: [docs/wiring.md](docs/wiring.md) (Romanian version: [docs/conexiuni.md](docs/conexiuni.md)).
![Viadrus U22 ESP controller schematic 1](/sch/viadrus-schematic-1.svg)
![Viadrus U22 ESP controller schematic 2](/sch/viadrus-schematic-2.svg)
![Viadrus U22 ESP controller schematic 3](/sch/viadrus-schematic-3.svg)


## Build

Arduino IDE, board **ESP32 Dev Module**, Arduino-ESP32 core 3.x (2.x also works).

Libraries (Library Manager): `hd44780` (Bill Perry), `OneWire` >= 2.3.8, `DallasTemperature` (Miles Burton), `MAX6675 library` (Adafruit).

1. Open `viadrus_esp32/viadrus_esp32.ino`.
2. Copy `secrets.h.example` to `secrets.h` and fill in WiFi and ThingSpeak values. `secrets.h` is ignored by Git.
3. Set `LCD_ADDR` (0x27 for most PCF8574 backpacks, 0x3F for PCF8574A).
4. Adjust the constants at the top of the sketch: `FLUE_*` for the flue flap (`FLUE_MAX_STEPS` from the real travel, `FLUE_INVERT_DIR` if the motor turns the wrong way) and `AIR_*` / `SOL_*` for the air flap (the time and hysteresis values and `SOL_PULSE_MS` are provisional).

## Pins (ESP32-WROOM-32, 38 pins)

| Function | GPIO | Notes |
|---|---|---|
| LCD SDA / SCL | 21 / 22 | I2C, LCD only |
| DS18B20 data | 4 | 4.7 kohm to 3.3 V |
| MAX6675 SCK / CS / SO | 25 / 26 / 36 | software SPI |
| Encoder A / B / button | 32 / 33 / 13 | internal pull-ups |
| PIR | 34 | input only |
| Buzzer | 15 | active, ON = LOW |
| Flue flap L298N IN1..IN4 | 16, 17, 18, 19 | not usable on WROVER (PSRAM) |
| Flue flap L298N ENA + ENB | 23 | jumpers removed; 10 kohm to GND |
| Flue flap switch MIN / MID / MAX | 14 / 27 / 35 | active HIGH, wired to 3.3 V; GPIO35 needs an external 10 kohm to GND |

| Air flap L298N IN1 / IN2 | 12 / 2 | second L298N, ENA jumper stays; 10 kohm from each pin to GND (GPIO12 must be LOW at boot) |
| Air flap button | 5 | between pin and GND, internal pull-up |
| Air flap position switch | 39 | input only, 10 kohm to GND; normally open, closes to 3.3 V when the air flap is **closed** (`AIR_SW_CLOSED_LEVEL`) |

Only GPIO0 is left free (strapping pin).

**The pins are not 5 V tolerant** (position switches, LCD backpack pull-ups).

## ThingSpeak fields

1 FUM, 2 CAZ, 3 TUR, 4 RTR, 5 TIT, 6 TIR, 7 = 10 x air flap (0 unknown, 1 closed, 2 open) + flue flap position (0 unknown, 1 MIN, 2 MID, 3 MAX), 8 alarm mask (1 flow/return, 2 flue, 4 probe, 8 flue flap, 16 flue thermocouple no data, 32 air flap blocked).

## Safety

No relay or pump control. The air flap switch only tells closed from not closed, so a flap stuck halfway reads as open. With no valid flue thermocouple reading for 15 s the flue flap closes to MIN, the air flap closes and the `FUM - NO DATA` alarm sounds. The motor is switched off after each move on purpose (the L298N heated up when the coils stayed energised); the flap holds its position by construction.
