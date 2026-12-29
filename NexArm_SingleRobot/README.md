# NexArm | Left cart control

This package implements item 1 on a copy of the uploaded Arduino project. It controls one robot. The page has six pose sliders, a chassis pad, jog and claw buttons, the original bed-target workflow and a text console. The proposed shared network, two-robot dashboard and Bionic tool calibration are in [NEXT_STEPS.md](NEXT_STEPS.md). Item 3 is reserved.

**Use an empty gripper and a clear, supervised bench for commissioning. Power-up automatically commands home and opens the claw. Home and BOOT do the same when idle. STOP CART, Escape, `stop` and USER request zero wheel speed and cancel an unsent GO arm step. An arm command already sent to the AT32 can continue.** Keep a separate physical cutoff accessible. The project lacks a verified arm halt, collision avoidance, drop protection, force monitoring and patient separation control. Keep people, the infrared head and cables out of the motion area during these checks.

## Open and build

1. Extract the whole archive. Open `Nex_Arm/Nex_Arm.ino` in Arduino IDE. Keep `optional_modules` and `tests` outside the sketch directory. Replace the whole sketch folder if copying into another location. Mixing old and new source files can retain the previous build-size problem.
2. The build verified here uses **ESP32 Dev Module**, Espressif Arduino-ESP32 **2.0.17**, default partition, **MultiButton 1.3.0** by Martin Poelstra (provides `PinButton.h`) and **U8g2 2.36.19**. Check the board against your hardware. The vendor board code uses `ledcAttachPin` from the 2.x core.
3. Verify the sketch before connecting motor power. Use the original board and port settings for upload after clearing the motion area. No separate HTML upload is needed.
4. Join the single robot's **NexArm** Wi-Fi with the password configured near the top of `system_task_handle.cpp`. The supplied credentials are unchanged. Use a private bench network, change the default password before shared use and power only one cart with this configuration. Open [the controller](http://192.168.4.1/) after startup. Reload if the old page is cached.
5. For USB commands, open Serial Monitor at **115200 baud** with **New Line**. Use a single operator and one command source at a time.

The final Arduino CLI build used **878,241 / 1,310,720 bytes** of program storage and **48,352 / 327,680 bytes** of static RAM. Optional BLE, PS3, ESP-NOW, AI, tracking and grabber code is preserved outside the active sketch. The Wi-Fi control loop never initialized those modules. Moving them also avoids pulling unneeded dependencies into the Arduino build.

## What the uploaded program does

The browser and USB interface both pass text to `handle_command`. The arm and the cart then take separate paths.

| Control or command | Original behavior | What to expect in this revision |
|---|---|---|
| `go X Y` | Targets the claw in **bed cm**. The cart handles large Y changes. The arm reaches across X at fixed floor height, with pitch and roll zero and the last commanded claw setting. | Same bed transform and wheel calibration. GO shows its lock reason. A web GO waits for a poll from its own page after the strafe stops. |
| `by` or `by Y` | Shows or sets the arm-box center along the bed, in cm. Changes the stored reference without moving anything. | Measure first. Set By accepts 0–203 cm. The reference resets to 19.69 cm at power-up. |
| `where` | Prints placement constants, target limits and calibration. | Available in the Bed target section and console. |
| `arm X Y Z [P R C MS]` or `move` | Absolute target relative to the arm box. XYZ use **mm**, pitch, roll and claw use degrees. Omitted angles retain the last command. Default time is 1,500 ms. | Edit sliders or number boxes, then press Move. Dragging alone sends nothing. XYZ bounds are 100…480, −450…450 and 20…500 mm. |
| Read pose | Copied the displayed values, which could include a locally commanded target. | Copies a recent AT32 report into the controls without moving. Pitch retains tenths of a degree. |
| `jog DX DY DZ [MS]` | Added XYZ offsets in mm to the last command. Default time is 500 ms. | Adds offsets to a recent, in-range controller report. Signed buttons use Step, initially 5 mm. |
| `claw C [MS]` | Sent another full pose with the requested claw angle. Default time is 800 ms. | Reuses the reported arm pose. Open is 0°, close is 60°. Grasp force is unknown. |
| `home` | Sends (200, 0, 200) mm with pitch, roll and claw zero. | The page requests confirmation. Home opens the gripper. USB executes the command directly when idle. |
| `drive VX VY WZ MS` | Integer speed commands. Positive VX moves toward the bed, positive VY strafes left toward decreasing bed Y, positive WZ turns counterclockwise. Missing or zero duration could run for 10 s. | Each speed is −100…100. Enter an explicit 1…10,000 ms for text commands. The pad offers distinct Hold and Timed modes. |
| `left SPEED MS` and `right SPEED MS` | Pure strafes. Left decreases By. Right increases By. | Speed 1…100. Only pure strafes at 30 preserve an existing By estimate. |
| `stop` | Stops the chassis and cancels pending GO. | Remains available during motion. Also available by Escape, USER and both red buttons. An I²C failure triggers a warning and repeated attempts to write zero. |
| `pos` | Printed the arm and calculated bed coordinates. | Shows the last target separately from the controller report. The page shows any difference in XYZ. |
| `help` or `?` | Lists command syntax. | Includes the new duration requirement. |
| USER / BOOT | USER requested a chassis stop **and an arm return home**, which could open the gripper. BOOT requested home. | USER now only requests cart stop and cancels pending GO. BOOT still requests home when idle. The original startup button guard remains. |

### How GO calculates a target

The software assumes a left cart flush and aligned to the bed. Its arm origin is 127 mm outside the bed edge, with the bottom of the box 171.5 mm above the floor. For inputs in cm, the arm coordinates in mm are

- `x = 10 × X + 127`
- `y = 10 × Y − current By in mm`
- `z = 300 − 171.5 = 128.5`

For `by 19.7` and `go 15 20`, the Y difference is 3 mm. The arm alone gets (277, 3, 128.5) mm. The vendor packet casts XYZ to whole millimetres, so Z is transmitted as 128 mm. The 30 cm setting refers to nominal claw height above the floor. It says nothing about clearance over a surface or the light head.

For `by 19.7` and `go 15 43.8`, the Y difference is 241 mm. It exceeds the 20 mm threshold. The firmware commands a right strafe at speed 30 for about 1,000 ms, uses elapsed time to update By, waits at least 300 ms, then sends the arm target with the residual Y offset. On the page, the same tab must also poll after the cart stops.

The X input interval is −2.7 to 35.3 cm. A negative X is outside the left edge. Y spans 0 to 203 cm. These are software coordinate bounds. They do not guarantee a feasible joint configuration, physical reach under load, room for the cart footprint or a clear swept path.

## Bench checks

First secure the unloaded robot so wheel motion cannot carry it off a bench. Keep the arm clear at reset. Verify an independent physical cutoff before trials. Use a marked, empty area for any later rolling tests.

| Check | Action | Expected result |
|---|---|---|
| Link | Run `where`, then `pos` in the page and compare the serial replies. | The page shows the correct limits. A current AT32 report is distinct from the last target. |
| Arm | With a clear home pose and a recent report, press Read pose, change X by 5 mm, then Move. | Dragging alone causes no motion. One full target is sent on Move. Wait for the new report and compare physical motion. |
| Relative control | Check one 5 mm jog. Check the empty gripper while keeping it clear. | The unchanged coordinates come from the latest reported pose. Read, jog and claw wait for fresh feedback. |
| Chassis | With wheels safely clear, check Hold and release. Then use Timed at speed 30 for 300 ms, left and right separately. | Release ends Hold. Timed runs for the selected duration. Verify wheel directions and stop behavior physically. |
| Recovery | Check a short forward command with wheels clear. | GO locks. Before using GO on the floor, realign the cart to the bed and enter the measured By. Wheel tests in the air also invalidate the physical estimate. |
| GO | Once physically aligned, choose a point within 2 cm of measured By, then a short, clear strafe target. | First test uses the arm alone. Second shows strafing, settling and an arm target. Check both axes with an independent ruler or reference mark. |
| Cancellation | Under controlled conditions with the wheels clear, cancel a pending strafe with STOP CART. | No second arm command should follow. Re-establish the actual cart reference before rolling. |

### If a control still appears unresponsive

- **GO locked after driving** — Forward, reverse, turning or a speed other than 30 breaks the bed reference. Restore both alignment and the measured By. A tracked strafe cannot restore a lost reference.
- **No fresh AT32 report** — Compare `pos` with the last target. Check board power and the original Serial1 wiring with power removed. The vendor driver uses TX 16, RX 17 and 1,000,000 baud. Movement requests can be sent even when return telemetry is missing. Jog, claw and Read deliberately wait for feedback.
- **Target sent, pose does not change** — Compare the displayed differences and the physical pose. A rectangular XYZ range check cannot detect every inverse-kinematics failure. The AT32 firmware is outside the upload, and a report may itself reflect controller state rather than independent metrology.
- **Motor I²C fault** — If motion continues, use the independent cutoff. With power removed check motor-board supply and connections. The original driver uses Wire1, SDA 21, SCL 22, address `0x34`. A failed initialization requires a restart after correction. Even an acknowledged write cannot verify wheel motion.
- **Wrong direction or distance** — Keep the original wheel mapping until you compare each unloaded wheel against the command. Recheck wheel mounting, floor slip, battery and cable drag. Measure left and right performance separately. The 241 mm/s value comes from one calibration in the upload.
- **No page response** — Verify the Wi-Fi network, refresh the page and compare the exact same text command over USB. Collect the command, reply, `where`, `pos` and observed motion for troubleshooting.

## Implementation and compatibility

- `web_page.h` contains the self-contained HTML, CSS and JavaScript. The previous page had number boxes and no range inputs. It suppressed replies for held drives. The new page shows warnings beside the controls and keeps a command log.
- `system_task_handle.cpp` contains the placement constants, command parser, HTTP handlers, packet callback and motion state. Arm moves are serialized using their requested duration. This timer cannot prove arrival. After a move, relative controls require a subsequent AT32 coordinate report at most 1.5 seconds old.
- Initial manual angle limits are ±90° pitch and roll and 0–60° claw. These are editable software choices for an unloaded bench. Verify the installed hardware separately. Time for arm, jog and claw is 300–65,535 ms. The underlying packet uses 16-bit time.
- `Mecanum_Chassis.h` and `Motor_I2C.*` propagate write errors. Wheel mixing and signs are unchanged. `Stepper_Strip.*` uses a distinct register name to avoid a conflicting servo macro. The physical rail has no new commands.
- `GET /status?client=<page-id>` supplies a revision, board timestamp, command target, feedback age, tracking state and motion flags. Only polls from the initiating page renew its timed drive. For scripted motion, use `POST /cmd` with URL-encoded fields `c`, `client`, `rev` and `stamp` from the latest status. Send the same client ID and keep polling during cart motion. Read-only queries and `stop` also accept the original GET format. Old motion URLs require migration. These identifiers prevent stale commands and are not user authentication.
- Hold uses a 550 ms renewable command, with a 10 s ceiling per press. Release requests a stop immediately. A silent web session triggers a stop request after 1.5 s for longer drives. These checks share the main loop with HTTP, UART and I²C. Delays or failures can extend stopping time.
- The original `offset_config.json` is present. The current control loop never reads it. Its values have no verified relationship to the Bionic head.

## Validation performed

Arduino compilation passed for the configuration above. The native tests exercise the actual controller and motor/arm packet code with simulated peripherals. Chromium desktop and touch tests route the embedded page to that test process. They check command generation, replies, timing, stop and recovery. Browser tests use synthetic reports, with layout checks from 320 to 1,360 pixels. No sketch was flashed. Actual movement, sensor accuracy, physical stops and payload performance remain untested.

To rerun the native tests from this package on macOS or Linux with a C++ compiler, run `sh tests/build.sh /tmp/nexarm-test && /tmp/nexarm-test`. For the browser tests with Python, Playwright and Chromium installed, run `python3 tests/browser_test.py`. The tests never send requests to the robot.
