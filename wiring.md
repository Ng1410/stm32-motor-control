# Wiring Diagram — Jetson ↔ STM32 ↔ TB6600 ↔ NEMA17

## SPI (Jetson → STM32)

```
Jetson Orin Nano          STM32H750VBT6
─────────────────         ──────────────────────
SPI0_SCLK  (pin 23)  ──── PA5  (SPI1_SCK)  > სტაფილოსფერი
SPI0_MOSI  (pin 19)  ──── PA7  (SPI1_MOSI) > ნაცრიფერი
SPI0_MISO  (pin 21)  ──── PA6  (SPI1_MISO) > წითელი
SPI0_CS0   (pin 24)  ──── PA4  (SPI1_NSS)  > ყვითელი
GND        (pin 25)  ──── GND
```

> **3.3V (pin 17): არ დააერთო** — SPI სიგნალები GND-ს საფუძველზე მუშაობს.
> Jetson-ის 3.3V გამომავალი ძალიან სუსტია STM32-ის კვებისთვის; ცალკე კვება გამოიყენე.
> **Level shifting**: ორივე მხარე 3.3V — პირდაპირი კავშირი უსაფრთხოა.
> **NSS**: Hardware NSS (PA4), Active LOW.

---

## STM32 → TB6600 Stepper Driver

```
STM32H750                  TB6600
─────────────────          ────────────────────────
PA0  (TIM2_CH1)  ────────── PUL+   (STEP pulse)
GND              ────────── PUL-
PB1  (DIR)       ────────── DIR+
GND              ────────── DIR-
PB2  (ENA)       ────────── ENA+   (active LOW → HIGH = disabled)
GND              ────────── ENA-
5V / 3.3V        ──── (TB6600 logic supply if needed, check datasheet)
```

> TB6600 inputs are optocoupled. If signal voltage is 3.3V, connect PUL-, DIR-, ENA-
> to GND on STM32 side and PUL+/DIR+/ENA+ to STM32 GPIO (works for most TB6600 variants).
> If using 5V TB6600 logic: add 330Ω series resistors or a 3.3V→5V level shifter.

---

## TB6600 → NEMA17

```
TB6600              NEMA17 (4-wire bipolar)
────────            ──────────────────────
A+     ──────────── Coil A+  (typically Red)
A-     ──────────── Coil A-  (typically Blue)
B+     ──────────── Coil B+  (typically Green)
B-     ──────────── Coil B-  (typically Black)
```

> Check your motor datasheet for coil pairing. Swapping A+ and A- reverses direction.

---

## TB6600 Power Supply

```
PSU                TB6600
────               ──────────────────
+V (9–42V DC) ──── VCC+  (motor power)
GND           ──── GND
```

> NEMA17 typically 12V–24V. Use regulated supply ≥ 2A.

---

## TB6600 DIP Switch Settings (example: 1/8 microstepping, 1.5A)

| SW  | Position | Meaning           |
|-----|----------|-------------------|
| SW1 | ON       | Current 1.5A      |
| SW2 | OFF      |                   |
| SW3 | ON       |                   |
| SW4 | OFF      | 1/8 microstepping |
| SW5 | ON       |                   |
| SW6 | OFF      |                   |

> With 1/8 microstepping: STEPS_PER_REV = 200 × 8 = 1600 (update in motor_client.py)

---

## Gear Reducer (Cycloidal 1:15)

```
Motor shaft ──── Cycloidal input ──── [1:15 reduction] ──── Output shaft
                                                              └── Encoder (future)
```

Output shaft: 1 revolution = 15 motor revolutions = 15 × STEPS_PER_REV steps

---

## Power domains

```
┌─────────────────────────────────────────┐
│  12–24V DC supply                        │
│    ├── TB6600 VCC                        │
│    └── DC-DC 5V ── Jetson (USB or 5V)   │
│                                          │
│  Jetson 5V ── STM32 (via USB-C)          │
│  OR separate 3.3V / 5V for STM32         │
│                                          │
│  ⚠ Common GND between Jetson, STM32,    │
│     TB6600, and power supply             │
└─────────────────────────────────────────┘
```
