# ESP32 joystick control

## Upload and connect

1. Open GaitControlGPT.ino in Arduino IDE. Select your ESP32 board, port and a partition scheme with a filesystem partition. Upload the sketch.
2. Keep data/index.html inside the sketch folder. Close Serial Monitor, open the IDE command palette (Ctrl+Shift+P on Windows), and run **Upload LittleFS to Pico/ESP8266/ESP32**. Use the same board and partition scheme for both uploads. Reset the ESP32 when finished.
3. Connect your phone or computer using WIFI_NAME and PASS_WORD from config.h. Open **http://192.168.4.1/**. The sketch also prints the access point IP at 115200 baud.
4. Open the controller and choose a mode. Each joystick accepts its own touch. A focused joystick also accepts arrow keys.

| Mode | Left stick | Right stick |
| --- | --- | --- |
| Walk | Body-relative walking direction | Turn left/right, alone or while walking |
| Body control, XY axes | Forward/back and sideways translation | Roll and pitch |
| Body control, height/yaw axes | Up/down height | Left/right yaw |
| Auto balance | Sticks inactive | MPU6050 controls standing roll and pitch |

Body inputs are relative to neutral and spring back when released. Limits are 15 mm and 8 degrees. Changing the axis selector centers both sticks. Walk blends translation and turn demand to limit foot travel. TURN_STRIDE_DEG sets the total turning arc during stance.

**WebControl.cpp** receives mode and all axes together every 150 ms. After 700 ms without valid input, it requests centered Walk. **GaitControlGPT.ino** calls updateRobot once per tick. Before changing modes it stops the gait at a neutral landing or smoothly centers the current body pose. Auto balance uses the existing bodyBalance feedback while standing. A failed IMU initialization disables that mode.

**Gait.cpp** uses walkTick as the single source of walking phase. A 200-tick cycle has four 50-tick swings, in front-right, front-left, back-left, back-right order. Each swing ends with all feet at ground height. A new joystick direction takes effect during a grounded balance shift. A command received mid-swing waits for touchdown. Direction is sampled at the beginning of each shift, so a drag during a shift can take effect at the next landing.

At a landing, the controller holds walkTick for 50 ticks (nominally 0.75 s). It blends the old stride vector into the requested vector. It blends the body balance shift over the same interval. Both use smoothstep, s = t²(3 − 2t), which starts and ends with zero slope. Starting blends from zero, stopping blends to zero, and steering blends between headings. For a reversal the stride passes through zero. Once stopped, the robot holds the neutral stance until the stick moves. The next swing always continues from the held phase.

For each leg, the gait adds the forward step offset times the stride vector to the foot's standing X/Y position. The original swing curve sets foot height. After the balance correction, inverse kinematics solves all four legs before writing servos. If any target fails, updates stop and the servos hold their last commands.

## Timing and physical limits

Change SHIFT_TICKS in Gait.cpp to adjust how long both steering transitions and ordinary balance shifts take. STEP_LENGTH and STEP_HEIGHT in config.h set the step dimensions. All timings assume the loop keeps up. A stop request allows the airborne foot to land, so the robot can keep moving briefly after release.

Grounded steering changes the feet's horizontal targets. On hardware, feet may slide or load the chassis, particularly during reversals. The support shift uses planned foot positions and has no contact feedback. Test supported before evaluating floor traction.

The host check in _gait_check/direction_test.cpp exercises production gait and IK code with mocked servo output. It checks eight directions, phase continuity, return to neutral and restart. The ESP32 build, Wi-Fi connection and servo behavior still require validation on the target board.

## Record attitude to a laptop CSV

Upload the firmware, wait for standing startup and gyro calibration, and connect the laptop to the robot access point. Run this from GPT_workspace/Experiments/Experiment1 with Python 3:

```powershell
python ../../tools/log_attitude.py --output standing-01.csv
```

Use Ctrl+C to finish. An existing file is protected from overwrite. Without --output the recorder creates a dated CSV in the current directory. Use --url http://DEVICE_IP if the robot uses another address. The logger can run alongside a browser controller and sends no drive commands.

time_ms is elapsed ESP32 tick time from the first recorded measurement. roll_deg and pitch_deg are filtered MPU6050 estimates in body coordinates. Mode labels are standing (Walk at rest), walking (includes shifts and turning), body, balance and fault. Labels describe the controller at measurement time, before that tick's motion update. Standing in Body control still reads body. The filter keeps its baseline nominal 15 ms timestep; timestamps show actual spacing. Failed sensor reads are omitted. Standing balance shares the same filtered sample; walking uses the IMU for observation only.

GET /telemetry returns up to 64 samples per request from a 1,024-sample RAM buffer (about 15.4 s nominal). The laptop retries short Wi-Fi gaps. A buffer overrun, robot reboot or five seconds without new samples ends the recording with the partial file preserved. Keep trial conditions and calibration consistent when comparing runs.
