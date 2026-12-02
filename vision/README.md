# First camera test: ArUco marker tracking

This runs on your laptop and does not connect to or move Nex Arm.
It generates and detects marker ID 0 from OpenCV's DICT_4X4_50 dictionary.

## Setup on macOS

Open Terminal and run:

```sh
cd /Users/cindy/Downloads/Nex_Arm/vision
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

Use this fresh environment to avoid conflicts with other OpenCV installations.
In each new terminal, run the cd and source commands again.
If using the downloaded ZIP, extract it and cd into its ArucoStarter folder instead.

## Print the marker

Generate marker_0.png with:

```sh
python aruco_tracker.py --generate
```

Print on matte white paper with the BLACK SQUARE approximately 5-8 cm wide
to start. Leave the surrounding white margin intact and keep it square.
Exact physical size is not used by this pixel-only test. Tape it flat on the
table under the camera. Increase size if it is too small in the overhead view.
Use this generated pattern, not an arbitrary QR code or another marker dictionary.

## Start tracking

Close Photo Booth and any other app using the camera, then run:

```sh
python aruco_tracker.py --camera 0
```

If that opens the laptop's built-in camera, press q in the video window and try:

```sh
python aruco_tracker.py --camera 1
```

Try 2 if necessary. On macOS, allow camera access for the app launching Python
(for example Terminal or VS Code) in System Settings > Privacy & Security > Camera.

The window draws detected marker borders and IDs, a red dot at target ID 0's
centre, and its (u,v) coordinates in pixels. u increases to the right, v increases
downward, and the origin is the top-left of the captured image. These are NOT
arm coordinates or distances in millimetres. Camera images are not mirrored
by the script. The target becomes LOST immediately if it is not detected in
the current frame; old coordinates are not retained. Terminal output is
limited to four reports per second.

Move the marker slowly around the table and confirm the dot follows it. Cover
the marker to check that LOST appears, then uncover it. Press q in the video
window or Ctrl+C in Terminal to stop.

If detection fails: keep all four borders visible, improve lighting, remove
glare, focus the camera, bring the marker closer or print it larger. It must
be ID 0 in DICT_4X4_50 unless you intentionally change --id.

An offline check without camera access:

```sh
python aruco_tracker.py --image marker_0.png
```

Expected centre is approximately (399.5, 399.5) in the generated 800x800 PNG.

## After this works

Next collect corresponding camera pixel and arm X/Y points on the same flat
plane to calibrate the mapping. Keep the camera mounting, focus and capture
resolution fixed for calibration and later use. This test performs detection
only, not camera calibration, depth estimation, therapeutic-point detection,
or robot control.

OpenCV reference: https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html
