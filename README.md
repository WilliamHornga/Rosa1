# Rosa1 — Custom Fixed-Wing Flight Controller

**A custom C++ flight controller for a 1-meter windspan V-tail pusher RC aircraft, running on an STM32 Blackpill—because buying a pre-made flight controller would have been way too easy.**

> Built from scratch in **STM32CubeIDE** to control a home designed airframe. No open source flight controller, no off-the-shelf autopilot, just bare-metal C++, I2C register reads, PID controls for self stabilizing.

---

### Airframe & Electronics
| Component | Part |
| :--- | :--- |
| **Airframe** | Custom 1 m wingspan V-tail pusher (2.2 mm foam, carbon fiber spars, fiber-reinforced tape, LW-PLA 3D-printed parts) |
| **Flight Controller MCU** | WeAct Blackpill (`STM32F411CEU6`) |
| **IMU** | MPU-6050 (`GY-521`, I2C) |
| **Receiver** | FlySky / i-BUS serial receiver |
| **Propulsion** | Sunnysky A2216-8 KV1400 / Racerstar brushless motor |
| **Servos & Power** | SG90 servos + Mateksys power distribution board |

---

### Software & Toolchain
* **Language:** C++ (custom flight control firmware)
* **IDE / Framework:** STM32CubeIDE
  * **I2C** for raw MPU-6050 accelerometer & gyroscope reads
  * **UART (i-BUS)** for RC receiver channels
  * **PWM** for ESC throttle and V-tail servo mixing

---

### Current Status
* Hardware electronics assembled and powersupply works
* Software can control the servos and motor to try and reach desired state sent by the flysky controller
* Next up: flight tuning, stabilization loop refinement, and nhopefully not crashing on the first test flight

---
