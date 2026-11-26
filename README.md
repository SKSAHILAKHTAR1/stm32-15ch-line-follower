## Credits & Acknowledgments

| Role | Creator | Profile |
| :--- | :--- | :--- |
| **Original Schematic Design** | **Dishan Dey** | [<img src="https://github.com/<DISHAN_USERNAME>.png" width="48" height="48" alt="Dishan Dey" /><br>@<DISHAN_USERNAME>]((https://github.com/DishanDey04/DishanDey04)) |

/*
 * 15-Channel High-Speed PID Line Follower (STM32F103C6 Blue Pill)
 *
 * CREDITS:
 *  - Original Schematic & Hardware Design : Dishan Dey [(<PROFILE_URL>)(https://github.com/DishanDey04)]
 *  - Firmware & High-Speed PID Control    : Sahil Akhtar# 15-Channel High-Speed PID Line Follower (STM32 Blue Pill)

A competition-grade, high-speed PID line-following robot built on the **STM32F103C6 Blue Pill** (`72 MHz` ARM Cortex-M3), featuring a **15-channel TCRT5000 IR sensor array**, a **CD74HC4067 analog multiplexer**, and a **DRV8833 dual H-bridge motor driver** integrated onto a **single zero-jumper PCB**.

---

## 1. Hardware & Mechanical Design Architecture

To achieve repeatable high-speed cornering (`BaseSpeed = 160`, `MaxSpeed = 240`) without erratic sensor glitches or mid-run disconnections, follow these core hardware guidelines:

* **Single-PCB, Zero-Jumper Construction:** Mount the STM32 Blue Pill, CD74HC4067 MUX, DRV8833 driver, buck converter, and sensor array onto a **single custom PCB** (or soldered motherboard with female pin headers). Avoid loose DuPont jumper wires—high-frequency vibration at top speed causes intermittent contact resistance and ADC spikes.
* **Single Under-Chassis Caster Wheel:** Mount **one low-friction ball caster wheel** underneath the chassis directly behind the front sensor bar. TCRT5000 sensors have a narrow optical sweet spot (`3.0–4.0 mm`); a front caster prevents chassis pitch during hard braking and keeps all 15 sensors locked at an identical height above the track.
* **Dual-Rail Power (`7.4 V` 2S LiPo + `5 V` Buck Converter):**
  * **Motor Power (`7.4 V` Raw):** Route the `7.4 V` 2S battery output directly to the DRV8833 `VM` pin (decoupled with a `470 µF` electrolytic capacitor) for maximum N20 motor torque and fast corner recovery.
  * **Logic & Sensor Power (`7.4 V` → `5 V` Buck Converter):** Use a dedicated DC-DC step-down buck converter to regulate `7.4 V` down to a clean **`5.0 V`** rail feeding the Blue Pill `5V` pin. This isolates the STM32's `3.3 V` regulator from motor startup surges so IR emitter brightness never dips under load.
* **Onboard 2S Charging Module:** Integrate a **2S (`7.4 V / 8.4 V`) USB-C BMS/charging module** directly onto the board so the battery pack can be recharged between runs without unplugging power leads or disassembling the robot.
* **Front White Illumination LEDs:** Mount **2–4 high-brightness white LEDs** along the front underside edge of the sensor PCB (with `220 Ω–330 Ω` current-limiting resistors). Flooding the floor beneath the array with constant white light stabilizes ambient reflections across different indoor venues and prevents shadows from overhead spotlights.

---

## 2. 10-Pin Sliding Switch Functions

A heavy-duty **10-pin multi-position sliding switch** (8 active pins + 2 chassis ground shield pins) provides tactile, bounce-free hardware mode selection without needing a laptop trackside:

| Slide Position | STM32 Pin | LED Indicator | Function & Behavior |
| :--- | :--- | :--- | :--- |
| **1. Extreme Left** | `PA5` (`LOW`) | Blinking Green | **Calibrate Line Width Only:** Sweep the sensor array across the black tape and white floor. Computes and saves *only* the physical line width to Flash—laptop-tuned PID and speed values remain untouched. |
| **2. Left / Off** | All Open (`HIGH`) | Off | **Idle Standby:** Motors are hardware-disabled (`PB5 = LOW`) for safe handling, battery charging, and Serial Monitor tuning. |
| **3. Right** | `PA6` (`LOW`) | Solid Red (Armed)<br>Solid Green (Safe) | **Run Mode:** Tracks the line at `333 Hz` when the `PB12` safety arm switch is active (`LOW`). |
| **4. Extreme Right** | `PA7` (`LOW`) | Red Flash (3×) | **Reset Line Width Only:** Resets *only* the stored line width back to `2.0` sensors in Flash without erasing your custom PID or speed settings. |

---

## 3. Sensor Calibration & Voltage Threshold Guide

Because floor reflectivity, ambient venue lighting, and sensor mounting height (`3–4 mm`) vary from track to track, **every builder should verify and adjust the detection voltage threshold manually** before racing:

1. **Connect & Stream Live Sensor Voltages:**
   * Keep the 10-pin switch in **Left / Off (Standby)**, connect the Blue Pill to your laptop, and open the Serial Monitor at **`115200` baud** (**Newline** ending).
   * Send **`i`** to start the **Static Voltage Stream** (motors remain off).
2. **Measure Your Surface Voltages (`C0`–`C14`):**
   * Place the robot flat on the **white surface** of your track and note the voltage of each sensor (`C0`–`C14`). On a properly leveled `3.5 mm` array, white floor readings sit around **`0.18 V – 0.32 V`**.
   * Slide the **black tape** under each sensor (`C0` through `C14`). Over black tape, readings jump to **`1.80 V – 3.15 V`**.
   * Verify that the visual map prints `.` (white) across all empty sensors and `#` (black) cleanly over the tape (`C6` is the zero-error center; `C8` is masked out as `x` if unused/damaged).
3. **Adjust the Threshold (`0.40 V` Default → `0.30 V` or `0.50 V`):**
   * **`0.40 V` (Default):** Works reliably on almost all standard PVC/flex tracks and white boards.
   * **Lower to `0.30 V` (`t 0.30`):** Use if your black tape is glossy/faded or your sensor bar sits slightly closer (`~2.5 mm`), causing valid black tape readings to hover near `0.35 V–0.45 V`.
   * **Raise to `0.50 V` (`t 0.50`):** Use if your track has a matte/off-white floor, high ambient sunlight, or slightly higher sensor clearance (`~4.5 mm`) where white floor readings creep up to `0.38 V–0.45 V`.
   * Send **`g`** to exit the voltage stream once every sensor switches cleanly between `.` on white and `#` on black.

---

## 4. Complete STM32F103C6 Pinout

| Subsystem | Signal | STM32 Pin | Details |
| :--- | :--- | :--- | :--- |
| **DRV8833 Motor Driver** | `IN1` / `IN2` | `PA0` / `PA1` | Left N20 Motor PWM (`TIM2 CH1 / CH2`) |
| **DRV8833 Motor Driver** | `IN3` / `IN4` | `PA2` / `PA3` | Right N20 Motor PWM (`TIM2 CH3 / CH4`) |
| **DRV8833 Motor Driver** | `nSLEEP` | `PB5` | `HIGH` = Motors Enabled, `LOW` = Hardware Cutoff |
| **CD74HC4067 MUX** | `S0` – `S3` | `PB6` – `PB9` | 4-bit sensor channel address lines |
| **CD74HC4067 MUX** | `SIG` | `PA4` | 12-bit Analog Input (`0–4095` @ `3.3 V`, 3-sample median filter) |
| **10-Pin Slide Switch** | Cal / Run / Reset | `PA5` / `PA6` / `PA7` | Active-LOW (`INPUT_PULLUP`) mode selection |
| **Safety Arm Switch** | Arm / Safe | `PB12` | `LOW` = Armed, `HIGH` = Safe Stop |
| **Status LEDs** | Red / Green | `PB0` / `PB1` | Run, calibration, and safety feedback |
| **USB-TTL Serial** | `TX` / `RX` | `PA9` / `PA10` | Laptop-only PID & threshold tuning (`115200` baud) |

---

## 5. Serial Tuning Commands & Speed Presets

All PID and speed parameters are **laptop-locked** (protected from hardware switch resets) and auto-save to STM32 Flash when sent via Serial Monitor (`115200` baud, Newline):

* `t <volts>` — Set black-line voltage threshold (e.g., `t 0.30`, `t 0.40`, `t 0.50`)
* `p <val>` / `d <val>` — Set Proportional (`Kp`) and Derivative (`Kd`) gains
* `b <val>` — Set `CurveBrake` corner speed reduction factor
* `v <val>` / `m <val>` — Set straightaway `BaseSpeed` and `MaxSpeed` PWM (`0–255`)
* `x <0-14>` — Toggle an individual sensor channel ON/OFF
* `i` / `w` / `g` — Static voltage stream (`i`), live run watch (`w`), or resume (`g`)

| Speed Tier | `v` (`BaseSpeed`) | `m` (`MaxSpeed`) | `p` (`Kp`) | `d` (`Kd`) | `b` (`CurveBrake`) | Best Track Profile |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Baseline** | `80` | `180` | `14.0` | `40.0` | `3.5` | Tight hairpins & initial testing |
| **Fast** | `125` | `215` | `17.5` | `65.0` | `6.5` | Mixed curves & medium straights |
| **High-Speed Anti-Swing** | `160` | `240` | `13.5` | `105.0` | `12.0` | Fast straights with zero post-turn swing |
| **Ultra-Fast** | `195` | `255` | `24.5` | `125.0` | `12.5` | Competition tracks (fresh `7.4 V` battery) |
