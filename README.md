# Control-System-Learning

A hands-on learning repository for practical control systems. The goal is to connect control theory with measurement, estimation, filtering, simulation, and embedded implementation, then apply that experience to an ESP32-based quadcopter.

The projects are intentionally small and are completed one at a time. Embedded projects use C with ESP-IDF. Control algorithms will first be explored in software simulation, then moved to hardware when suitable components are available.

## Development Setup

- **Board:** ESP32 DevKit V1 with ESP-WROOM-32, 30 pins
- **Embedded framework:** ESP-IDF
- **Embedded language:** C
- **IDE:** Visual Studio Code with the ESP-IDF extension
- **Typical workflow:** Build, Flash, and Monitor
- **Simulation:** Python for control-system models and plots

Each embedded experiment is intended to be a standalone ESP-IDF project.

## Roadmap

| Level | Focus | Status |
|---|---|---|
| 1 | Sampling, ADC input, and measurement | Complete |
| 2 | Sensor communication and measurement | Complete |
| 3 | Filtering and attitude estimation | Complete |
| 4 | Signal conditioning and thresholds | Planned |
| 5 | Event handling and state machines | Planned |
| 6 | PID design and simulation | Planned |
| 7 | DualShock 4 setpoint input | Planned |
| 8 | Encoder-based motor control | Planned; requires new hardware |
| 9 | Quadcopter control simulation | Planned |
| Final | ESP32 quadcopter | Planned |

## Level 1: Sampling

**Folder:** `Level-1_Sampling`

| Project | Description | Status |
|---|---|---|
| `Fixed_Rate_Sampling` | Run a periodic sampling loop and measure its actual interval and timing error. | Complete |
| `Potentiometer_Setpoint` | Read a potentiometer through the ESP32 ADC and map the reading to a setpoint. | Complete |
| `ADC_Multimeter_Check` | Compare the ESP32 ADC voltage estimate with a multimeter reading. | Complete |

Basic buzzer GPIO exercises are omitted because they do not add control-system practice to this learning path.

## Level 2: Sensor Processing

**Folder:** `Level-2_Sensor_Processing`

| Project | Description | Status |
|---|---|---|
| `MPU6050_Gyro_Bias` | Measure stationary gyroscope bias and output variation. | Complete |
| `Accelerometer_Tilt_Angle` | Estimate roll and pitch from the accelerometer and gravity vector. | Complete |
| `BME280_Environment_Logger` | Read and log compensated temperature, pressure, and humidity measurements. | Complete |

I²C communication was verified as part of the MPU6050 and BME280 projects, so a separate I²C scan project is not included.

## Level 3: Filtering

**Folder:** `Level-3_Filtering`

| Project | Description | Status |
|---|---|---|
| `Moving_Average_Filter` | Compare raw MPU6050 gyroscope measurements with a moving average. | Complete |
| `Complementary_Filter` | Combine gyroscope integration and accelerometer angles to estimate roll and pitch. | Complete |

The accelerometer can estimate roll and pitch from gravity, but it cannot determine yaw on its own.

## Level 4: Signal Conditioning

**Folder:** `Level-4_Signal_Conditioning`

| Project | Description |
|---|---|
| `LDR_Hysteresis` | Read an LDR and use hysteresis to avoid rapid switching near a light threshold. |
| `Potentiometer_Mode_Selection` | Use a potentiometer to set a reference or select a control range. |

## Level 5: Event Handling

**Folder:** `Level-5_Event_Handling`

| Project | Description |
|---|---|
| `PIR_Event_Timing` | Observe PIR trigger behavior, timing, and event handling. |
| `Sensor_State_Machine` | Combine sensor events, a switch, and buzzer status into a simple state machine. |
| `MQ_Sensor_Threshold_Logger` | Log the FC-22 gas sensor output and explore slow response and threshold behavior. |

These projects focus on event and threshold logic rather than PID control. The MQ module’s analog output must be checked before connection to an ESP32 ADC input.

## Level 6: PID Simulation

**Folder:** `Level-6_PID_Simulation`

| Project | Description |
|---|---|
| `First_Order_Step_Response` | Model a simple plant and inspect its response to a step reference. |
| `PID_Comparison` | Compare P, PI, PD, and PID responses using simulation plots. |
| `PID_Anti_Windup` | Explore output saturation, integral windup, and recovery. |
| `Derivative_Filtering` | Study the effect of noise on the derivative term and apply filtering. |
| `Fixed_Dt_PID` | Run the controller at a fixed time step and inspect timing behavior. |

Simulation lets us study controller behavior before applying an algorithm to physical hardware.

## Level 7: DualShock 4 Input

**Folder:** `Level-7_Gamepad_Control`

| Project | Description |
|---|---|
| `DualShock4_Input` | Read buttons and joystick values from the PS4 controller using the ESP32. |
| `Stick_Setpoint_Mapping` | Normalize joystick input and map it to a bounded reference. |
| `Deadzone_And_Rate_Limit` | Reduce stick drift and limit abrupt command changes. |
| `Controller_Link_Failsafe` | Detect lost input and return the system to a safe state. |

The DualShock 4 is intended for bench experiments and simulation input. It is not the planned flight-critical radio link.

## Level 8: Motor Control

**Folder:** `Level-8_Motor_Control`

| Project | Description | Additional hardware |
|---|---|---|
| `Encoder_RPM_Measurement` | Measure motor speed from encoder pulses. | Encoder-equipped DC motor and suitable driver |
| `Open_Loop_Motor_Test` | Characterize motor command versus measured speed. | Same motor, driver, and suitable power source |
| `Encoder_Motor_Speed_PID` | Build and tune a closed-loop motor speed controller. | Same |

The listed brushless fan has no documented encoder feedback, so it is not a substitute for the encoder motor project. The water pump and fan require suitable external drivers and power supplies; neither should be connected directly to an ESP32 GPIO.

## Level 9: Quadcopter Control

**Folder:** `Level-9_Drone_Control`

| Project | Description |
|---|---|
| `Quadcopter_Mixer_Simulation` | Map roll, pitch, yaw, and throttle commands to four motor outputs in simulation. |
| `Rate_And_Angle_Loops` | Explore inner rate and outer attitude loops in simulation. |
| `Arming_And_Output_Limits` | Define startup states, motor output limits, and arming behavior. |
| `Timing_And_Failsafe` | Simulate loop timing and loss-of-control-input behavior. |

## Final Project: ESP32 Quadcopter

**Folder:** `Final_ESP32_Drone`

The final goal is a small quadcopter with a 3D-printed frame and an ESP32-based flight-control implementation. The target design is a 3-inch micro quadcopter.

The flight hardware will be selected as a compatible set when the learning stages are complete. This includes motors, propellers, ESC, power distribution, battery, required voltage regulation, and a dedicated RC transmitter and receiver.

The battery currently listed in the inventory has unknown specifications and is not assumed suitable for powering a motor or drone.

## Available Hardware

| Item | Learning use |
|---|---|
| ESP32 DevKit V1 | Main embedded development board |
| STM32F446RE | Optional microcontroller comparison |
| MPU6050 / GY-521 | Gyroscope and accelerometer experiments |
| BME280 | Temperature, pressure, and humidity logging |
| Potentiometer | ADC input and setpoint |
| Multimeter | Voltage measurement and ADC comparison |
| LDRs | Analog light sensing and threshold experiments |
| HC-SR501 PIR | Motion event detection |
| FC-22 MQ sensor board | Slow sensor response and threshold logging |
| Buzzer | Status and event notification |
| Breadboard and jumper wires | Prototyping |
| Switch | Input and mode selection |
| Resistors | Signal conditioning and sensor circuits |
| 1000 µF capacitor | Future low-voltage supply experiments after checking polarity and rating |
| Water pump and brushless fan | Load observation after obtaining suitable driver and power hardware |
| PS4 DualShock 4 | Bench setpoint and simulation input |

The **MG90S servo** and **INA219 sensor** are faulty and are excluded from active projects.

## Project Workflow

For each project:

1. Connect the hardware according to the project instructions.
2. Open the project folder in VS Code with the ESP-IDF extension.
3. Select the ESP32 target and serial port.
4. Run **Build**, then **Flash**, then **Monitor**.
5. Observe and record the output before moving to the next experiment.
