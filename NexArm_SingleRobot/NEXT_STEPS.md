# Design proposals for the two-robot system

These are planning notes. The included firmware controls one left cart and the claw. No networking change, second arm, device offset or infrared-device control has been enabled.

## 2 · Put both ESP32 boards and the laptop on one Wi-Fi network

Use a dedicated private 2.4 GHz router with local client-to-client traffic enabled. Both ESP32 boards would join as stations. Give them distinct IDs, for example LEFT and RIGHT, and reserve distinct addresses on the router. The laptop joins that same network once. A laptop application would talk to both boards over the existing HTTP command model and serve a single local page.

The current sketch starts a separate access point on each robot with the same credentials and typical gateway address. The setting for two Wi-Fi clients means two clients can join one robot. It cannot make the laptop address the second independent access point.

| Option | What it requires | Recommendation |
|---|---|---|
| Shared private router | Station-mode startup on both boards, unique IDs, connection checks, a router | First choice. Retains the existing command model and lets the camera application share the laptop controller. |
| One ESP32 creates the network | The second cart and laptop join the first cart. The first cart must relay traffic or the network must permit direct client communication. | Backup if an external router is unavailable. Power cycling the first cart disrupts the second connection. |
| Bluetooth Low Energy | Two BLE connections, a defined command and feedback service, device selection and reconnection logic | Consider if Wi-Fi is prohibited. The vendor BLE files are inactive in this sketch. Their existence alone does not connect the web UI. |

Before motion, verify that selecting LEFT identifies the correct physical cart, including after a restart. Reject swapped IDs or duplicate connections. Keep the network private and add controller authorization before allowing multiple clients. A page ID alone does not authorize an operator.

## 3 · Reserved

Leave this item open until the team defines it.

## 4 · Coordinate two arms from one page

Show one bed coordinate system in cm, the measured work envelope for each cart and separate connection, By, arm report, target and fault indicators. Start with independent one-at-a-time moves from a common dashboard. Add simultaneous motion only after checking both swept volumes, the devices and the cables.

1. Calibrate a separate bed-to-base transform for each robot. For a symmetric layout facing inward, distance from the right edge is `91 − X` cm. Check both Y direction and yaw using marked reference points. Mirroring X alone does not establish a correct right-hand transform.
2. Ask the operator to preview each assigned target. Reject targets with no verified solution. Reserve overlapping areas for only one robot at a time, including the approach and withdrawal paths.
3. A laptop coordinator should validate both plans, verify readiness and issue uniquely numbered steps. Use each robot's response and position checks to advance. Sending two HTTP requests together does not guarantee synchronized starts.
4. If one unit faults or loses connection, cancel both queues, request both carts to stop and prevent automatic restart. An independent hardware stop for both arms and bases is a prerequisite for relying on a whole-system stop. The current software cannot interrupt an arm command already in progress.

**Coverage check.** The existing left-cart command cap reaches `480 − 127 = 353 mm` inside the bed edge. With two mirrored carts at that same limit, the left side reaches X = 35.3 cm and the right side starts at X = 55.7 cm. That leaves **20.4 cm** between the nominal claw limits. If the actual face-down reach is 30 cm inward from each edge, the gap is **31 cm**. Each device face must reach 45.5 cm from its own bed edge merely to meet at center. Measure reach from the edge, with the intended orientation, on a marked dummy setup. A different mounting geometry or lateral base placement may be necessary. Raising a numeric limit alone cannot establish reach or stability.

## 5 · Aim the Bionic light face at the target

Use the center of the emitting face as the tool center point (TCP). The mounting profile would describe the rigid **抓取位置与方向**. Keep device timing and frequency control outside this positioning feature.

| Profile field | Measurement needed |
|---|---|
| Reference point | Find the physical point represented by the AT32 claw coordinates. Mark it and the center of the emitting face. |
| Offset `dx, dy, dz` in mm | Signed displacement from that claw reference to the emitting center, expressed in the gripper's local axes. |
| Mount rotation | Record which way the emitting face points relative to the gripper, using a documented axis convention. Include a photo or sketch with the axes marked. |
| Grasp and mounting | Record the grip location, jaw setting, any bracket, anti-slip feature and cable exit. Check whether regripping changes the offset. |
| Load and workspace | Measure total payload, center of mass, clearance, any position-dependent deflection and reachable face orientations on each cart. |

For a rigid attachment, use `T_bed,grip = T_bed,face_target × inverse(T_grip,face)`. Convert the resulting gripper pose into the selected robot's base frame. With position alone and a known gripper orientation, this is `p_grip = p_face_target − R_bed,grip × offset_grip_to_face`. All lengths must use the same units. If the offset rotates with the wrist, a constant subtraction in bed coordinates gives the wrong answer.

For example, suppose that at a particular orientation the face center lies 40 mm farther across the bed and 60 mm below the claw reference. To put the face at (250, 500, 300) mm in the bed frame, the claw reference should be at (210, 500, 360) mm. Those are illustrative measurements. They are not calibration for the Bionic 880.

The existing `go` fixes claw height, pitch and roll. The camera's X and Y alone do not supply the target surface height or local surface normal. The controller must check whether this arm can produce each requested orientation before moving either the cart or the arm. Verify an unpowered dummy tool on a marked fixture at multiple positions and angles. Measure device-center error independently and repeat after regripping. A 2D bed target cannot certify skin clearance or contact safety.

## Technical references

- [Espressif Arduino-ESP32 Wi-Fi API](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/wifi.html) covers the difference between access point and station mode.
- [Espressif migration from 2.x to 3.x](https://docs.espressif.com/projects/arduino-esp32/en/latest/migration_guides/2.x_to_3.0.html) documents the LEDC API change relevant to the original board code.
- [Universal Robots tool integration](https://www.universal-robots.com/developer/integrating-end-of-arm-tools/) explains the TCP concept. NexArm orientation and hardware limits must be measured separately.
- [OSHA robotics overview](https://www.osha.gov/robotics) discusses unintended motion during programming and testing. It is general background for bench precautions, not a medical-device validation standard.
