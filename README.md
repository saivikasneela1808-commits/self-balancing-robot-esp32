# Two-wheeled self-balancing robot (ESP32, PID, FreeRTOS)

A two-wheeled inverted-pendulum robot that balances itself using an MPU6050 IMU, a PID controller and two
NEMA 17 stepper motors, running on an ESP32. Group project (Group 2, 6 students) for the Mechatronics course,
Department of Mechanical Engineering, NIT Warangal.

## How it works

1. **Sense.** The MPU6050 measures the tilt angle (Y axis). On every boot the robot calibrates the sensor
   offsets itself (`mpu.calcOffsets`, about 4 s with the robot held still) instead of using fixed offsets.
2. **Filter.** An exponential moving average smooths the angle: `smoothedAngle += 0.3 * (angleY - smoothedAngle)`.
3. **Control.** A PID controller (`PID_v1`) drives the tilt towards a setpoint of 0 degrees.
4. **Act.** The PID output sets the direction and the step frequency of the two stepper motors
   (`interval = 1,000,000 / |motorSpeed|` microseconds).

### Two cores, so the sensor loop never waits for the motors

| ESP32 core | Job |
|---|---|
| Core 0 (FreeRTOS task `pidLoop`) | I2C sensor reads, filtering, PID computation every 15 ms |
| Core 1 (Arduino `loop`) | Non-blocking, `micros()`-timed step pulses to the A4988 drivers |

Stepper motors were chosen over DC motors for their torque and microstepping. Both drivers share one step rate.

### PID settings

| Gain | Value | Why |
|---|---|---|
| Kp | 550 | Strong, fast reaction to small tilt |
| Ki | 0 | Steady-state error was small after the boot calibration |
| Kd | 10 | Damps oscillation near the setpoint |

Output limits are -25000 to 25000 steps/s, to leave headroom for fast recoveries.

## Hardware

- ESP32 development board
- MPU6050 IMU
- 2 x NEMA 17 stepper motors with 2 x A4988 drivers
- 3S LiPo battery (12 V to the motors, 3.3 V logic)
- Laser-cut acrylic chassis with spacers, metal L-brackets for the motors, hand-soldered perfboard

| Component | Function | ESP32 GPIO |
|---|---|---|
| MPU6050 | I2C data (SDA) | 21 |
| MPU6050 | I2C clock (SCL) | 22 |
| MPU6050 | Interrupt (INT) | 15 |
| Left motor | Direction | 26 |
| Left motor | Step | 27 |
| Right motor | Direction | 14 |
| Right motor | Step | 12 |

The 12 V motor wiring is kept physically apart from the 3.3 V logic and I2C lines to avoid electromagnetic
interference.

## Build and flash

1. Install the Arduino IDE with ESP32 board support.
2. Install the libraries **MPU6050_light** and **PID_v1** (Library Manager).
3. Open `firmware/PID_Code/PID_Code.ino` (the sketch must stay in a folder with the same name).
4. Select your ESP32 board, upload, then place the robot upright and **keep it still for about 4 s** while it calibrates.

## Team and contributions

Lakshmi Prasanna, Sai Vikas, Rohan, Sreeshanth, Wafiyyah EK, Sakshi.

| Member | Part |
|---|---|
| Lakshmi Prasanna | CAD modelling and chassis fabrication; placement of the IMU and battery |
| **Sai Vikas** | **Dual-core FreeRTOS structure, dynamic MPU6050 boot calibration, EMA filter, non-blocking stepper code on Core 1** |
| Rohan | Physical assembly; fixed EMI problems by redesigning the wiring harness |
| Sreeshanth | Report, circuit diagrams, demonstration videos |
| Wafiyyah EK | Inverted-pendulum modelling; tuning of Kp and Kd |
| Sakshi | Perfboard layout and soldering; power distribution; A4988 current (VREF) tuning |

## Known limitations and next steps

- `PID_v1` runs `Compute()` at most once per `SampleTime`, which defaults to 100 ms, and the sketch does not call
  `myPID.SetSampleTime(...)`. So the PID output is currently refreshed at about 10 Hz even though the loop runs
  every 15 ms. The gains (especially Kd, which the library scales by the sample time) were tuned with this behaviour.
- The sketch calls `Compute()` once on the raw angle and again on the smoothed angle. Because the first call
  uses up the sample interval, the second call returns without computing, so the smoothed angle does not yet reach the
  controller. A clean fix is to remove the first call, call `SetSampleTime(15)`, then retune Kp and Kd.
- `motorSpeed` is shared between the two cores and is not declared `volatile`.
- No encoders: the robot balances but does not hold its position.
