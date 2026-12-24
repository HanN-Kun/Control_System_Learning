# Control-System-Learning

A hands-on learning repository for practical control systems. The goal is to connect control theory with measurement, modelling, and embedded implementation, then apply that experience to an ESP32-based quadcopter.

The projects are intentionally small and are completed one at a time. Embedded projects use C with ESP-IDF. The hardware-in-the-loop plant runs on an STM32.

## Development Setup

- **Controller board:** ESP32 DevKit V1 with ESP-WROOM-32, 30 pins
- **Plant emulator:** STM32F446RE
- **Embedded frameworks:** ESP-IDF v6.1.1, STM32 HAL
- **Embedded language:** C
- **IDEs:** Visual Studio Code with the ESP-IDF extension, STM32CubeIDE
- **Analysis:** Python for plots and model comparison

Each ESP32 experiment is a standalone ESP-IDF project.

## Roadmap

| Level | Focus | Status |
|---|---|---|
| 1 | Sampling, ADC input, and measurement | Complete |
| 2 | Sensor communication and measurement | Complete |
| 3 | Filtering and attitude estimation | Complete |
| 4 | Signal conditioning and thresholds | Complete |
| 5 | Event handling | Complete |
| 6 | Closed-loop control on an RC circuit | Complete |
| 7 | Plant dynamics and hardware-in-the-loop | In progress |
| 8 | Drone software foundations | Planned |
| 9 | Drone hardware and flight | Planned; requires new hardware |

## Level 1: Sampling

**Folder:** `Level-1_Sampling`

| Project | Description | Status |
|---|---|---|
| `Fixed_Rate_Sampling` | Run a periodic sampling loop and measure its actual interval and timing error. | Complete |
| `Potentiometer_Setpoint` | Read a potentiometer through the ESP32 ADC and map the reading to a setpoint. | Complete |
| `ADC_Multimeter_Check` | Compare the ESP32 ADC voltage estimate with a multimeter reading. | Complete |

## Level 2: Sensor Processing

**Folder:** `Level-2_Sensor_Processing`

| Project | Description | Status |
|---|---|---|
| `MPU6050_Gyro_Bias` | Measure stationary gyroscope bias and output variation. | Complete |
| `Accelerometer_Tilt_Angle` | Estimate roll and pitch from the accelerometer and gravity vector. | Complete |
| `BME280_Environment_Logger` | Read and log compensated temperature, pressure, and humidity. | Complete |

## Level 3: Filtering

**Folder:** `Level-3_Filtering`

| Project | Description | Status |
|---|---|---|
| `Moving_Average_Filter` | Compare raw MPU6050 gyroscope measurements with a moving average. | Complete |
| `Complementary_Filter` | Combine gyroscope integration and accelerometer angles to estimate roll and pitch. | Complete |

## Level 4: Signal Conditioning

**Folder:** `Level-4_Signal Conditioning`

| Project | Description | Status |
|---|---|---|
| `LDR_Hysteresis` | Use hysteresis to avoid rapid switching near a light threshold. | Complete |
| `Potentiometer_Mode_Selection` | Select a control range with a potentiometer. | Complete |

## Level 5: Event Handling

**Folder:** `Level-5_Event_Handling`

| Project | Description | Status |
|---|---|---|
| `PIR_Event_Timing` | Observe PIR trigger behavior and output timing. | Complete |

State-machine practice moved to Level 8, where it is used for arming and failsafe logic.

## Level 6: Closed-Loop Control

**Folder:** `Level-6_Closed_Loop_Control`

The plant is a real first-order circuit: `GPIO25 (DAC) -> 1 kOhm -> output node -> GPIO34 (ADC)`, with a 1000 uF capacitor from the output node to GND. From the anti-windup project onward, a 4.7 kOhm resistor from the output node to GND provides a discharge path. The control loop runs every 20 ms.

| Project | Description | Status |
|---|---|---|
| `RC_Step_Response` | Measure the step response and identify the time constant. | Complete |
| `RC_PID_Comparison` | Compare P, PI, and PID control on the real circuit. | Complete |
| `RC_Anti_Windup` | Compare no anti-windup, clamping, and back-calculation. | Complete |
| `RC_Derivative_Filtering` | Reduce noise amplification in the derivative term. | Complete |
| `RC_Disturbance_Rejection` | Measure recovery from a load disturbance. | Complete |

### Step response and controller comparison

Measured time constant: 0.78 s (nominal RC = 1 s).

| Controller | Steady-state error | Overshoot | Rise time |
|---|---|---|---|
| P | 631 mV | 0 mV | 0.54 s |
| PI | 0 mV | 41 mV | 0.88 s |
| PID | 2 mV | 31 mV | 1.54 s |

The PID rise time is not directly comparable: the PID run started from 1.9 V and suffered integral windup.

![PID run showing integral windup](Images/Image-1.png)

### Anti-windup

| Method | Time to leave saturation | Time to first reach the new reference | Undershoot |
|---|---|---|---|
| None | 3.18 s | 5.10 s | 30 mV |
| Clamping | 0.00 s | 1.84 s | 216 mV |
| Back-calculation | 0.00 s | 1.84 s | 243 mV |

Anti-windup removes the delay, but the slowly discharging plant then produces undershoot.

![Anti-windup comparison](Images/Image-2.png)

### Derivative filtering

| Controller | Control signal noise (std) | Rise time | Overshoot |
|---|---|---|---|
| PI | 13.3 mV | 0.76 s | 26 mV |
| PID, unfiltered | 126.0 mV | 0.78 s | 41 mV |
| PID, Tf = 50 ms | 29.2 mV | 0.84 s | 32 mV |
| PID, Tf = 200 ms | 18.6 mV | 0.86 s | 39 mV |

On this first-order plant the derivative term adds noise without a useful benefit.

![Derivative filtering results](Images/Image-3.png)

### Disturbance rejection

An extra 4.7 kOhm load is switched in through GPIO26.

| Controller | Peak deviation | Recovery time | Error under load |
|---|---|---|---|
| P | -94 mV | Does not recover | -88 mV |
| PI | -64 mV | 1.30 s | 0 mV |

![Disturbance rejection](Images/Image-4.png)

## Level 7: Plant Dynamics

**Folder:** `Level-7_Plant_Dynamics`

| Project | Description | Status |
|---|---|---|
| `LED_LDR_Light_Control` | PI light control with PWM and a nonlinear sensor. | Implemented |
| `HIL_Second_Order_Control` | Control an oscillatory plant emulated on the STM32. | Complete |
| `HIL_Cascade_Rate_Angle` | Cascaded rate and angle control of an emulated drone axis. | Next |

### HIL second-order control

The STM32 runs `y'' + 1.2 y' + 9 y = 9 u` at 1 kHz. Wiring: ESP32 GPIO25 to STM32 PA0, STM32 PA4 to ESP32 GPIO34, and a common GND. To rebuild the STM32 project, open the `.ioc` file in `stm32/` and generate the code to restore the HAL drivers.

| Controller | Steady-state error | Overshoot | Settling time (+/-50 mV) |
|---|---|---|---|
| Open loop | 13 mV | 503 mV | 4.5 s |
| P | 667 mV | 479 mV | 4.4 s |
| PI | 12 mV | 125 mV | 6.4 s |
| PID | 0 mV | 123 mV | 0.9 s |

Settling times are computed from the log using a 0.5 s moving average. The P controller error matches the theoretical value of 667 mV.

![HIL second-order plant response](Images/Image-5.png)

## Level 8: Drone Software Foundations

| Project | Description |
|---|---|
| `MPU6050_Fast_Loop` | 500 Hz loop timing, jitter, and filter delay. |
| `DualShock4_Setpoint` | Deadzone, rate limiting, and link loss. |
| `Arming_Failsafe` | Arming state machine and safe state. |
| `Quad_Mixer_Simulation` | Map roll, pitch, yaw, and throttle to four motor commands. |

## Level 9: Drone Hardware and Flight

ESC and motor characterization, a single-axis test rig, then a 3-inch quadcopter with a 3D-printed frame, an ESP32 flight controller, and a dedicated RC transmitter and receiver.

## Hardware

**Used so far:** ESP32 DevKit V1, STM32F446RE, MPU6050, BME280, HC-SR501 PIR, LDRs, potentiometer, resistors, 1000 uF capacitor, breadboard, multimeter.

**Also available:** buzzers, switch, FC-22 MQ sensor board, PS4 DualShock 4, water pump, brushless fan. The pump and fan need suitable drivers and power supplies and must not be connected to a GPIO.

**To be obtained:** brushless motors, propellers, ESC, battery, power distribution, test rig parts, RC transmitter and receiver.

The **MG90S servo** and **INA219 sensor** are faulty and excluded. The battery in the current inventory has unknown specifications and is not assumed suitable for motors.

## Project Workflow

1. Connect the hardware according to the project instructions.
2. Open the project folder in VS Code with the ESP-IDF extension.
3. Select the ESP32 target and serial port.
4. Run **Build**, then **Flash**, then **Monitor**.
5. Record the output before moving to the next experiment.
