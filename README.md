# Control-System-Learning

A hands-on learning repository for practical control systems. The goal is to connect control theory with measurement, modelling, and embedded implementation, then apply that experience to an ESP32-based quadcopter.

The projects are intentionally small and are completed one at a time. Embedded projects use C with ESP-IDF.

## Development Setup

- **Board:** ESP32 DevKit V1 with ESP-WROOM-32, 30 pins
- **Embedded framework:** ESP-IDF v6.1.1
- **Embedded language:** C
- **IDE:** Visual Studio Code with the ESP-IDF extension
- **Typical workflow:** Build, Flash, and Monitor
- **Analysis:** Python for plots and model comparison

Each embedded experiment is a standalone ESP-IDF project.

## Roadmap

| Level | Focus | Status |
|---|---|---|
| 1 | Sampling, ADC input, and measurement | Complete |
| 2 | Sensor communication and measurement | Complete |
| 3 | Filtering and attitude estimation | Complete |
| 4 | Signal conditioning and thresholds | Complete |
| 5 | Event handling | Complete |
| 6 | Closed-loop control on an RC circuit | In progress |
| 7 | BLDC motor and ESC actuation | Planned; requires new hardware |
| 8 | Single-axis test rig | Planned; requires new hardware |
| 9 | Pilot input and safety | Planned |
| 10 | Quadcopter | Planned |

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

State-machine practice moved to Level 9, where it is used for arming and failsafe logic.

## Level 6: Closed-Loop Control

**Folder:** `Level-6_Closed_Loop_Control`

The plant is a real first-order system: `GPIO25 (DAC) -> 1 kOhm -> output node -> GPIO34 (ADC)`, with a 1000 uF capacitor from the output node to GND. The control loop runs every 20 ms.

| Project | Description | Status |
|---|---|---|
| `RC_Step_Response` | Measure the step response and identify the time constant. | Complete |
| `RC_PID_Comparison` | Compare P, PI, and PID control on the real circuit. | Complete |
| `RC_Anti_Windup` | Study actuator limits and integral windup. | Next |
| `RC_Derivative_Filtering` | Reduce noise amplification in the derivative term. | Planned |
| `RC_Disturbance_Rejection` | Measure recovery from a load disturbance. | Planned |

### Results

Step response: measured time constant of 0.78 s (nominal RC = 1 s), with no missed samples.

| Controller | Steady-state error | Overshoot | Rise time |
|---|---|---|---|
| P | 631 mV | 0 mV | 0.54 s |
| PI | 0 mV | 41 mV | 0.88 s |
| PID | 2 mV | 31 mV | 1.54 s |

The PID rise time is not directly comparable: the PID run started from 1.9 V and suffered integral windup.

![PID run showing integral windup](Images/Image-1.png)

Observations:

- The control signal stays at 0 while the capacitor discharges slowly, so the integrator winds up. The response to the next reference step is delayed by about 2 s.
- The circuit charges much faster than it discharges. The likely cause is that the DAC output can barely sink current.
- The derivative term amplifies measurement noise: the steady-state control signal deviation is about 148 mV with PID and 31 mV with PI.

## Level 7: BLDC Motor and ESC Actuation

Drive a brushless motor through an ESC and measure the command-to-thrust characteristic.

## Level 8: Single-Axis Test Rig

Tune the inner rate loop first, then the outer angle loop, on real motors and an IMU.

## Level 9: Pilot Input and Safety

DualShock 4 or RC input, deadzone, rate limiting, arming state machine, and failsafe. The DualShock 4 is for bench experiments only, not the flight radio link.

## Level 10: Quadcopter

Motor mixer, three-axis control, and flight tests. The target is a 3-inch quadcopter with a 3D-printed frame, an ESP32 flight controller, and a dedicated RC transmitter and receiver.

## Hardware

**In use:** ESP32 DevKit V1, MPU6050, BME280, HC-SR501 PIR, LDRs, potentiometer, resistors, 1000 uF capacitor, breadboard, multimeter.

**Also available:** STM32F446RE, buzzers, switch, FC-22 MQ sensor board, PS4 DualShock 4, water pump, brushless fan. The pump and fan need suitable drivers and power supplies and must not be connected to a GPIO.

**To be obtained:** brushless motors, propellers, ESC, battery, power distribution, test rig parts, RC transmitter and receiver.

The **MG90S servo** and **INA219 sensor** are faulty and excluded. The battery in the current inventory has unknown specifications and is not assumed suitable for motors.

## Project Workflow

1. Connect the hardware according to the project instructions.
2. Open the project folder in VS Code with the ESP-IDF extension.
3. Select the ESP32 target and serial port.
4. Run **Build**, then **Flash**, then **Monitor**.
5. Record the output before moving to the next experiment.
