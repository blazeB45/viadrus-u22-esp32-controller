# Conexiuni: Viadrus U22 ESP32 controller

Stare: sketch-ul nu e testat. Verifică fiecare conexiune cu multimetrul înainte de prima alimentare (vezi secțiunea 6).
Denumiri: **clapeta de fum** = cea de pe spate, cu motor pas cu pas; **clapeta de aer** = cea din față, cu solenoid.

## 1. Materiale

| Componentă | Cant. | Observații |
|---|---|---|
| ESP32 DevKit, ESP32-WROOM-32, 38 pini | 1 | nu WROVER (GPIO16/17 sunt ocupate de PSRAM) |
| LCD 20x4 cu adaptor I2C PCF8574 | 1 | adresa 0x27 (PCF8574) sau 0x3F (PCF8574A) |
| DS18B20 (varianta cu cablu) | 5 | CAZ, TUR, RTR, TIT, TIR |
| Modul MAX6675 + termocuplu tip K | 1 | FUM |
| Motor NEMA 17, 200 pași/tură | 1 | clapeta de fum |
| Modul L298N | 2 | unul pentru motor, unul pentru solenoid |
| Solenoid 12 V 24 W "0837" push-pull, cu reținere | 1 | clapeta de aer |
| Comutator normal deschis (NO) | 4 | 3 limitatoare clapeta de fum + 1 poziția "închis" a clapetei de aer |
| Buton normal deschis | 1 | "am alimentat cu lemne" |
| Encoder rotativ KY-040 | 1 | |
| PIR HC-SR501 | 1 | |
| Buzzer activ, modul cu declanșare pe LOW | 1 | modul cu tranzistor, nu buzzer simplu cu 2 fire |
| Sursă 12 V DC | 1 | cel puțin 3 A, 5 A confortabil (estimare: solenoid 2 A + motor până la 2 A) |
| Modul coborâtor 12 V → 5 V (buck), min. 1 A | 1 | pentru ESP32 și PIR |
| Siguranță 5 A cu suport | 1 | pe plusul de 12 V |
| Condensator electrolitic 470 … 1000 µF / 25 V | 2 | câte unul la fiecare L298N |
| Rezistențe: 4,7 kΩ ×1 și 10 kΩ ×5 | | vezi secțiunea 5 |
| Opțional: convertor de nivel I2C 4 canale (BSS138) | 1 | doar dacă LCD-ul merge la 5 V |
| Opțional: rezistențe 1 kΩ ×5, condensatoare 100 nF ×5 | | antiparazitare pe liniile comutatoarelor |
| Cablu ecranat, cutie, cleme | | pentru sonde, termocuplu, comutatoare |

## 2. Alimentare

```
Sursa 12 V (+) --[siguranta 5 A]--+--> L298N #1 borna +12V   (+ 470..1000 uF la bornele +12V/GND)
                                  +--> L298N #2 borna +12V   (+ 470..1000 uF la bornele +12V/GND)
                                  +--> buck 12 -> 5 V, intrare +

Sursa 12 V (-) = MASA COMUNA: L298N #1 GND, L298N #2 GND, buck GND, ESP32 GND, toate GND-urile modulelor

buck 5 V (iesire +) --> ESP32 pin 5V (VIN), PIR VCC  (si LCD VCC, doar in varianta cu 5 V)
ESP32 3V3 --> DS18B20, MAX6675, KY-040 (+), buzzer, comutatoarele (limitatoare, clapeta de aer), LCD (varianta 3,3 V)
```

- La fiecare L298N jumperul de 5 V (5V-EN) rămâne montat. Borna "5V" a modulului este **ieșire**: nu o lega la ESP32.
- Toate masele se leagă împreună într-un singur punct.

## 3. Tabelul pinilor ESP32

| GPIO | Funcție | Se conectează la | Rezistență / observații |
|---|---|---|---|
| 2 | L298N #2 IN2 (solenoid) | IN2 | 10 kΩ la GND (pin de strapping) |
| 4 | DS18B20 DATA | cele 5 fire DATA în paralel | 4,7 kΩ la 3V3 |
| 5 | Buton clapeta de aer | un fir al butonului | celălalt fir la GND; pull-up intern |
| 12 | L298N #2 IN1 (solenoid) | IN1 | 10 kΩ la GND (trebuie să fie LOW la pornire) |
| 13 | Encoder SW | SW | pull-up intern |
| 14 | Limitator clapeta de fum MIN | comutator spre 3V3 | pull-down intern (opțional 10 kΩ la GND) |
| 15 | Buzzer | I/O al modulului | sună când pinul e LOW |
| 16 | L298N #1 IN1 (motor) | IN1 | |
| 17 | L298N #1 IN2 | IN2 | |
| 18 | L298N #1 IN3 | IN3 | |
| 19 | L298N #1 IN4 | IN4 | |
| 21 | LCD SDA | SDA | |
| 22 | LCD SCL | SCL | |
| 23 | L298N #1 ENA + ENB | ENA și ENB legate împreună | 10 kΩ la GND |
| 25 | MAX6675 SCK | SCK | |
| 26 | MAX6675 CS | CS | |
| 27 | Limitator clapeta de fum MID | comutator spre 3V3 | pull-down intern (opțional 10 kΩ la GND) |
| 32 | Encoder CLK (A) | CLK | pull-up intern |
| 33 | Encoder DT (B) | DT | pull-up intern |
| 34 | PIR OUT | OUT | doar intrare |
| 35 | Limitator clapeta de fum MAX | comutator spre 3V3 | **10 kΩ la GND, obligatoriu** (fără pull intern) |
| 36 | MAX6675 SO | SO | doar intrare |
| 39 | Switch clapeta de aer (poziția închis) | comutator spre 3V3 | **10 kΩ la GND, obligatoriu** (fără pull intern) |
| 0 | liber | | nu-l folosi (strapping) |

Pinii GPIO6 … GPIO11 sunt ai memoriei flash și nu se folosesc.

## 4. Conexiuni pe module

### DS18B20 (5 bucăți, în paralel pe aceeași magistrală)
| Fir sondă | Unde |
|---|---|
| VDD (de obicei roșu) | 3V3 |
| GND (de obicei negru) | GND |
| DATA (de obicei galben) | GPIO4, plus **o singură** rezistență de 4,7 kΩ între DATA și 3V3 |

Culorile pot diferi, verifică pe sondele folosite. Dacă cablurile sunt lungi (peste ~10 m) sau citirile sunt instabile: rezistență de 2,2 kΩ și cablu ecranat. Sondele trebuie să aibă adresele scrise în sketch (cele din programul vechi).

### MAX6675 + termocuplu K
| Pin modul | Unde |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SCK | GPIO25 |
| CS | GPIO26 |
| SO | GPIO36 |
| T+ / T− (borne) | termocuplul; respectă marcajele modulului (dacă temperatura scade când încălzești, polaritatea e inversă) |

Ține firele termocuplului departe de cele ale motorului și solenoidului.

### LCD 20x4 cu adaptor I2C
Varianta A, de încercat întâi (3,3 V):

| Pin adaptor | Unde |
|---|---|
| GND | GND |
| VCC | 3V3 |
| SDA | GPIO21 |
| SCL | GPIO22 |

Reglează trimmerul de contrast al adaptorului. Dacă textul nu se vede bine, treci la varianta B.

Varianta B (LCD la 5 V, cu convertor de nivel BSS138): LV la 3V3, HV la 5V, GND comun; ESP32 SDA/SCL pe partea LV, LCD SDA/SCL pe partea HV; LCD VCC la 5V. Nu lega SDA/SCL direct de ESP32 cu adaptorul alimentat la 5 V.

Adresa se setează în sketch: `LCD_ADDR` (0x27 pentru PCF8574, 0x3F pentru PCF8574A).

### Encoder KY-040
| Pin | Unde |
|---|---|
| GND | GND |
| + | 3V3 (ca rezistențele de pull-up ale modulului să tragă la 3,3 V) |
| CLK | GPIO32 |
| DT | GPIO33 |
| SW | GPIO13 |

### PIR HC-SR501
| Pin | Unde |
|---|---|
| VCC | 5 V (de la buck) |
| GND | GND |
| OUT | GPIO34 (ieșirea e de 3,3 V) |

### Buzzer (modul cu declanșare pe LOW)
| Pin | Unde |
|---|---|
| VCC | 3V3 (la 5 V un modul cu tranzistor PNP nu s-ar opri complet la nivelul HIGH de 3,3 V) |
| GND | GND |
| I/O | GPIO15 |

### L298N #1: motorul clapetei de fum
| Pin / bornă | Unde |
|---|---|
| +12V | 12 V (după siguranță) |
| GND | masa comună |
| jumper 5V-EN | rămâne |
| IN1, IN2, IN3, IN4 | GPIO16, GPIO17, GPIO18, GPIO19 |
| ENA, ENB | **scoate ambele jumpere**; leagă ENA și ENB împreună la GPIO23; rezistență 10 kΩ de la GPIO23 la GND |
| OUT1, OUT2 | bobina A a motorului |
| OUT3, OUT4 | bobina B a motorului |
| condensator 470 … 1000 µF | între +12V și GND, lângă modul |

Bobinele le găsești cu multimetrul pe ohmi: două fire cu rezistență mică (câțiva ohmi) formează o bobină. Dacă motorul se rotește în sens greșit față de limitatoare, schimbi `FLUE_INVERT_DIR` în sketch (sau inversezi firele unei bobine).

### Limitatoarele clapetei de fum (3 comutatoare NO)
| Comutator | Un fir | Celălalt fir |
|---|---|---|
| MIN | 3V3 | GPIO14 |
| MID | 3V3 | GPIO27 |
| MAX | 3V3 | GPIO35, plus 10 kΩ de la GPIO35 la GND |

Antiparazitare opțională, lângă ESP32, pe fiecare linie: 1 kΩ în serie și 100 nF de la pin la GND.

### L298N #2: solenoidul clapetei de aer
| Pin / bornă | Unde |
|---|---|
| +12V | 12 V (după siguranță) |
| GND | masa comună |
| jumper 5V-EN | rămâne |
| jumperele ENA și ENB | **rămân montate** |
| IN1 | GPIO12, plus 10 kΩ la GND |
| IN2 | GPIO2, plus 10 kΩ la GND |
| IN3, IN4 | la GND (neutilizate) |
| OUT1, OUT2 | cele 2 fire ale solenoidului |
| condensator 470 … 1000 µF | între +12V și GND, lângă modul |

Polaritatea firelor decide ce impuls deschide clapeta. Dacă "deschis" face invers, schimbi `SOL_OPEN_ON_IN1` în sketch. Verifică ca modulul să aibă diodele de protecție lângă bornele de ieșire (majoritatea au 8).

### Butonul și switch-ul clapetei de aer
| Element | Conectare |
|---|---|
| Buton "am alimentat" | între GPIO5 și GND |
| Switch poziția închis (NO) | un fir la 3V3, celălalt la GPIO39, plus 10 kΩ de la GPIO39 la GND; contactul e închis când clapeta e **închisă** |

## 5. Rezistențe și condensatoare

| Valoare | Unde | Cant. |
|---|---|---|
| 4,7 kΩ | GPIO4 (DATA DS18B20) la 3V3 | 1 |
| 10 kΩ | GPIO23 la GND | 1 |
| 10 kΩ | GPIO12 la GND | 1 |
| 10 kΩ | GPIO2 la GND | 1 |
| 10 kΩ | GPIO35 la GND | 1 |
| 10 kΩ | GPIO39 la GND | 1 |
| 470 … 1000 µF / 25 V | la +12V pe fiecare L298N | 2 |
| Opțional: 10 kΩ | GPIO14 și GPIO27 la GND | 2 |
| Opțional: 1 kΩ + 100 nF | pe liniile comutatoarelor și butonului, lângă ESP32 | câte 1 + 1 |

## 6. De verificat înainte de prima alimentare

1. **Motorul pe L298N.** L298N nu limitează curentul, iar motorul NEMA 17 e alimentat direct. Montajul funcționează așa de circa 2 ani în varianta veche: modulul alimentează motorul doar cât durează o mișcare, iar în rest ENA este oprit (GPIO23 pe LOW), deci puterea disipată rămâne mică. Aceeași logică este în sketch. L298N nu este un driver ideal pentru un NEMA 17: nu limitează curentul prin bobine și pierde circa 2 V pe punte, căldură pe care o disipă singur. Drivere cu limitare de curent (de exemplu A4988, DRV8825 sau TMC2209) sunt probabil o soluție mai bună, dar au nevoie de semnale STEP/DIR și de modificări în cod. Aici s-a păstrat L298N, pentru că montajul a funcționat deja ani de zile.
2. **LCD:** încearcă întâi varianta A (3,3 V).
3. **Prima alimentare fără sarcini:** 12 V cu motorul și solenoidul deconectate. Măsoară 5 V pe pinul 5V al ESP32 și 3,3 V pe 3V3. Abia apoi conectezi motorul și solenoidul.
4. **Fără scurtcircuite:** verifică cu multimetrul că +12V nu are continuitate cu niciun GPIO și că 3V3 nu are continuitate cu GND.
5. **USB:** când programezi pe USB, deconectează 5 V de la buck, dacă placa nu are protecție între USB și pinul 5V.
6. **Cabluri:** ecranate pentru termocuplu, sonde și comutatoare, trase separat de firele de 12 V ale motorului și solenoidului.
7. Apoi urmează planul de test din articol.

## 7. Date care mai lipsesc

Marcajul motorului și rezistența bobinei, tensiunea și curentul sursei, tipul comutatoarelor, solenoidul (2 sau 3 fire, durata impulsului din fișă). De completat.
