# 15-Channel High-Speed PID Line Follower (STM32 Blue Pill)

High-speed PID line-following robot firmware built on the **STM32F103C6 Blue Pill** using a 15-sensor TCRT5000 infrared array, a CD74HC4067 16-channel analog multiplexer, and a DRV8833 dual H-bridge motor driver.

## Hardware Architecture
* **Microcontroller:** STM32F103C6 Blue Pill (72 MHz ARM Cortex-M3, 12-bit ADC, TIM2 PWM)
* **Sensor Array:** 15× TCRT5000 IR reflective sensors (`C0`–`C14`, centered on `C6`, `C8` masked)
* **Multiplexer:** CD74HC4067 16-channel analog MUX with 3-sample median EMI filtering
* **Motor Driver:** DRV8833 driving N20 micro metal gear motors with hardware `nSLEEP` cutoff
* **Safety & Protection:** 300 ms Hardware Independent Watchdog (`IWDG`) + physical Arm/Safe switch

## Pinout Connections

| Module | Signal | STM32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **DRV8833 Driver** | `IN1` / `IN2` | `PA0` / `PA1` | Left Motor PWM (TIM2 CH1/CH2) |
| **DRV8833 Driver** | `IN3` / `IN4` | `PA2` / `PA3` | Right Motor PWM (TIM2 CH3/CH4) |
| **DRV8833 Driver** | `nSLEEP` | `PB5` | `HIGH` = Active, `LOW` = Sleep |
| **CD74HC4067 MUX** | `S0`–`S3` | `PB6`–`PB9` | Channel select lines |
| **CD74HC4067 MUX** | `SIG` | `PA4` | 12-bit Analog Input (`0–4095` @ `3.3V`) |
| **Mode Switch** | Extreme Left | `PA5` | Calibrate line width only |
| **Mode Switch** | Right | `PA6` | Run mode |
| **Mode Switch** | Extreme Right | `PA7` | Reset line width to `2.0` sensors |
| **Safety Switch** | Arm / Safe | `PB12` | `LOW` = Armed, `HIGH` = Safe Stop |
| **Status LEDs** | Red / Green | `PB0` / `PB1` | Mode and calibration feedback |
| **Serial Telemetry** | `TX` / `RX` | `PA9` / `PA10` | Live PID & speed tuning (`115200` baud) |

## Key Features
* **Fixed Voltage Threshold (`0.40 V`):** Readings `>= 0.40 V` are classified as black tape and `< 0.40 V` as white surface, adjustable live via serial command.
* **Isolated Switch Controls:** Hardware switches only calibrate or reset the physical line width in Flash memory, keeping laptop-tuned PID gains and motor speeds protected from accidental changes.
* **Dynamic Curve Braking:** Automatically scales down base forward speed proportionally to tracking error (`|Err|`) to prevent corner overshoot at high speeds (`BaseSpeed = 160`, `MaxSpeed = 240`).

## Serial Tuning Commands (`115200` Baud, Newline)
* `p <val>` — Set proportional gain (`Kp`)
* `d <val>` — Set derivative damping (`Kd`)
* `b <val>` — Set corner braking factor (`CurveBrake`)
* `v <val>` — Set straightaway `BaseSpeed` (`40–255`)
* `m <val>` — Set maximum wheel PWM (`60–255`)
* `t <volts>` — Set black-line detection voltage threshold
* `w` — Toggle live run telemetry stream
* `i` — Stream static sensor voltages (motors off)
