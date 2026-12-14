# Wiring: Viadrus U22 ESP32 controller

Status: the sketch is not tested. Check every connection with a multimeter before the first power-up (see section 6).
Names: the **flue flap** (*clapeta de fum*) is the one at the back of the boiler, moved by a stepper motor; the **air flap** (*clapeta de aer*) is the one at the front, moved by a solenoid.
A Romanian version of this document is in [conexiuni.md](conexiuni.md).

## 1. Parts

| Part | Qty | Notes |
|---|---|---|
| ESP32 DevKit, ESP32-WROOM-32, 38 pins | 1 | not a WROVER (GPIO16/17 are used by PSRAM) |
| 20x4 LCD with I2C backpack (PCF8574) | 1 | address 0x27 (PCF8574) or 0x3F (PCF8574A) |
| DS18B20, cable version | 5 | CAZ, TUR, RTR, TIT, TIR |
| MAX6675 module + K-type thermocouple | 1 | FUM |
| NEMA 17 stepper motor, 200 steps per revolution | 1 | flue flap |
| L298N module | 2 | one for the motor, one for the solenoid |
| Solenoid 12 V 24 W "0837" push-pull, self-holding | 1 | air flap |
| Normally open (NO) switch | 4 | 3 flue flap limit switches + 1 "closed" position switch on the air flap |
| Normally open push button | 1 | "I loaded wood" |
| Rotary encoder KY-040 | 1 | |
| PIR HC-SR501 | 1 | |
| Active buzzer, module with low-level trigger | 1 | a module with a transistor, not a bare 2-wire buzzer |
| 12 V DC power supply | 1 | at least 3 A, 5 A is comfortable (estimate: solenoid 2 A + motor up to 2 A) |
| 12 V to 5 V buck converter, at least 1 A | 1 | for the ESP32 and the PIR |
| 5 A fuse with holder | 1 | on the 12 V plus |
| Electrolytic capacitor 470 to 1000 µF / 25 V | 2 | one at each L298N |
| Resistors: 4.7 kohm x1 and 10 kohm x5 | | see section 5 |
| Optional: 4-channel I2C level shifter (BSS138) | 1 | only if the LCD runs from 5 V |
| Optional: 1 kohm x5 resistors, 100 nF x5 capacitors | | noise filters on the switch lines |
| Shielded cable, enclosure, terminals | | for probes, thermocouple and switches |

## 2. Power

```
12 V supply (+) --[5 A fuse]--+--> L298N #1 +12V terminal   (+ 470..1000 uF across +12V/GND)
                              +--> L298N #2 +12V terminal   (+ 470..1000 uF across +12V/GND)
                              +--> buck converter 12 -> 5 V, input +

12 V supply (-) = COMMON GROUND: L298N #1 GND, L298N #2 GND, buck GND, ESP32 GND, GND of all modules

buck 5 V (output +) --> ESP32 5V (VIN) pin, PIR VCC  (and LCD VCC, only in the 5 V variant)
ESP32 3V3 --> DS18B20, MAX6675, KY-040 (+), buzzer, the switches (limit switches, air flap), LCD (3.3 V variant)
```

- On each L298N the 5 V jumper (5V-EN) stays in place. The module's "5V" terminal is an **output**: do not connect it to the ESP32.
- All grounds are joined at a single point.

## 3. ESP32 pin table

| GPIO | Function | Connects to | Resistor / notes |
|---|---|---|---|
| 2 | L298N #2 IN2 (solenoid) | IN2 | 10 kohm to GND (strapping pin) |
| 4 | DS18B20 DATA | the 5 DATA wires in parallel | 4.7 kohm to 3V3 |
| 5 | Air flap button | one wire of the button | the other wire to GND; internal pull-up |
| 12 | L298N #2 IN1 (solenoid) | IN1 | 10 kohm to GND (must be LOW at boot) |
| 13 | Encoder SW | SW | internal pull-up |
| 14 | Flue flap limit switch MIN | switch to 3V3 | internal pull-down (optional 10 kohm to GND) |
| 15 | Buzzer | module I/O | sounds when the pin is LOW |
| 16 | L298N #1 IN1 (motor) | IN1 | |
| 17 | L298N #1 IN2 | IN2 | |
| 18 | L298N #1 IN3 | IN3 | |
| 19 | L298N #1 IN4 | IN4 | |
| 21 | LCD SDA | SDA | |
| 22 | LCD SCL | SCL | |
| 23 | L298N #1 ENA + ENB | ENA and ENB joined together | 10 kohm to GND |
| 25 | MAX6675 SCK | SCK | |
| 26 | MAX6675 CS | CS | |
| 27 | Flue flap limit switch MID | switch to 3V3 | internal pull-down (optional 10 kohm to GND) |
| 32 | Encoder CLK (A) | CLK | internal pull-up |
| 33 | Encoder DT (B) | DT | internal pull-up |
| 34 | PIR OUT | OUT | input only |
| 35 | Flue flap limit switch MAX | switch to 3V3 | **10 kohm to GND, required** (no internal pull) |
| 36 | MAX6675 SO | SO | input only |
| 39 | Air flap switch ("closed" position) | switch to 3V3 | **10 kohm to GND, required** (no internal pull) |
| 0 | free | | do not use (strapping pin) |

GPIO6 to GPIO11 belong to the flash memory and are not used.

## 4. Connections by module

### DS18B20 (5 probes, in parallel on one bus)
| Probe wire | Goes to |
|---|---|
| VDD (usually red) | 3V3 |
| GND (usually black) | GND |
| DATA (usually yellow) | GPIO4, plus **one** 4.7 kohm resistor between DATA and 3V3 |

Wire colours can differ, check the probes used. With long cables (over about 10 m) or unstable readings: use 2.2 kohm and shielded cable. The probes must be the ones whose addresses are in the sketch (the ones from the old program).

### MAX6675 + K thermocouple
| Module pin | Goes to |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SCK | GPIO25 |
| CS | GPIO26 |
| SO | GPIO36 |
| T+ / T- (terminals) | the thermocouple; follow the markings on the module (if the temperature goes down when it is heated, the polarity is reversed) |

Keep the thermocouple wires away from the motor and solenoid wires.

### 20x4 LCD with I2C backpack
Variant A, to try first (3.3 V):

| Backpack pin | Goes to |
|---|---|
| GND | GND |
| VCC | 3V3 |
| SDA | GPIO21 |
| SCL | GPIO22 |

Adjust the contrast trimmer on the backpack. If the text is not readable, go to variant B.

Variant B (LCD at 5 V, with a BSS138 level shifter): LV to 3V3, HV to 5V, common GND; ESP32 SDA/SCL on the LV side, LCD SDA/SCL on the HV side; LCD VCC to 5V. Do not connect SDA/SCL straight to the ESP32 with the backpack powered from 5 V.

The address is set in the sketch: `LCD_ADDR` (0x27 for PCF8574, 0x3F for PCF8574A).

### Rotary encoder KY-040
| Pin | Goes to |
|---|---|
| GND | GND |
| + | 3V3 (so that the module's pull-up resistors pull to 3.3 V) |
| CLK | GPIO32 |
| DT | GPIO33 |
| SW | GPIO13 |

### PIR HC-SR501
| Pin | Goes to |
|---|---|
| VCC | 5 V (from the buck converter) |
| GND | GND |
| OUT | GPIO34 (the output is 3.3 V) |

### Buzzer (module with low-level trigger)
| Pin | Goes to |
|---|---|
| VCC | 3V3 (at 5 V a module with a PNP transistor would not switch off completely at the 3.3 V HIGH level) |
| GND | GND |
| I/O | GPIO15 |

### L298N #1: flue flap motor
| Pin / terminal | Goes to |
|---|---|
| +12V | 12 V (after the fuse) |
| GND | common ground |
| 5V-EN jumper | stays |
| IN1, IN2, IN3, IN4 | GPIO16, GPIO17, GPIO18, GPIO19 |
| ENA, ENB | **remove both jumpers**; join ENA and ENB together to GPIO23; 10 kohm resistor from GPIO23 to GND |
| OUT1, OUT2 | motor coil A |
| OUT3, OUT4 | motor coil B |
| capacitor 470 to 1000 µF | across +12V and GND, next to the module |

Find the coils with a multimeter on ohms: two wires with a low resistance (a few ohms) form one coil. If the motor turns the wrong way compared with the limit switches, change `FLUE_INVERT_DIR` in the sketch (or swap the wires of one coil).

### Flue flap limit switches (3 NO switches)
| Switch | One wire | Other wire |
|---|---|---|
| MIN | 3V3 | GPIO14 |
| MID | 3V3 | GPIO27 |
| MAX | 3V3 | GPIO35, plus 10 kohm from GPIO35 to GND |

Optional noise filter, next to the ESP32, on each line: 1 kohm in series and 100 nF from the pin to GND.

### L298N #2: air flap solenoid
| Pin / terminal | Goes to |
|---|---|
| +12V | 12 V (after the fuse) |
| GND | common ground |
| 5V-EN jumper | stays |
| ENA and ENB jumpers | **stay in place** |
| IN1 | GPIO12, plus 10 kohm to GND |
| IN2 | GPIO2, plus 10 kohm to GND |
| IN3, IN4 | to GND (unused) |
| OUT1, OUT2 | the 2 wires of the solenoid |
| capacitor 470 to 1000 µF | across +12V and GND, next to the module |

The polarity of the wires decides which pulse opens the flap. If "open" does the opposite, change `SOL_OPEN_ON_IN1` in the sketch. Check that the module has the protection diodes next to the output terminals (most have 8).

### Button and air flap switch
| Element | Connection |
|---|---|
| "I loaded wood" button | between GPIO5 and GND |
| "Closed" position switch (NO) | one wire to 3V3, the other to GPIO39, plus 10 kohm from GPIO39 to GND; the contact is closed when the flap is **closed** |

## 5. Resistors and capacitors

| Value | Where | Qty |
|---|---|---|
| 4.7 kohm | GPIO4 (DS18B20 DATA) to 3V3 | 1 |
| 10 kohm | GPIO23 to GND | 1 |
| 10 kohm | GPIO12 to GND | 1 |
| 10 kohm | GPIO2 to GND | 1 |
| 10 kohm | GPIO35 to GND | 1 |
| 10 kohm | GPIO39 to GND | 1 |
| 470 to 1000 µF / 25 V | at +12V on each L298N | 2 |
| Optional: 10 kohm | GPIO14 and GPIO27 to GND | 2 |
| Optional: 1 kohm + 100 nF | on the switch and button lines, next to the ESP32 | 1 + 1 each |

## 6. Before the first power-up

1. **The motor on the L298N.** The L298N does not limit current, and the NEMA 17 is driven directly. This arrangement has worked for about two years in the old version: the module powers the motor only while a move lasts, and ENA is off (GPIO23 LOW) the rest of the time, so the dissipated power stays low. The sketch keeps the same logic. The L298N is not an ideal driver for a NEMA 17: it does not limit the coil current and it drops about 2 V across the bridge, which it dissipates as heat. Drivers with current limiting (for example A4988, DRV8825 or TMC2209) are probably a better solution, but they need STEP/DIR signals and changes in the code. The L298N is kept here because this arrangement has already worked for years.
2. **LCD:** try variant A (3.3 V) first.
3. **First power-up without loads:** 12 V with the motor and the solenoid disconnected. Measure 5 V on the ESP32 5V pin and 3.3 V on 3V3. Only then connect the motor and the solenoid.
4. **No shorts:** check with the multimeter that +12V has no continuity with any GPIO and that 3V3 has none with GND.
5. **USB:** when programming over USB, disconnect the 5 V from the buck converter, unless the board has protection between USB and the 5V pin.
6. **Cables:** shielded for the thermocouple, probes and switches, routed away from the 12 V wires of the motor and the solenoid.
7. Then follow the test plan in the article.

## 7. Missing data

The motor marking and coil resistance, the voltage and current of the supply, the type of the switches, the solenoid (2 or 3 wires, pulse time from its datasheet). To be completed.
