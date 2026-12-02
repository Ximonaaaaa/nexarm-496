"""Generate and track DICT_4X4_50 markers. Camera-only: no arm commands."""
import argparse
from pathlib import Path
import sys
import time

try:
    import cv2
    import numpy as np
except ImportError:
    raise SystemExit("Install dependencies: python -m pip install -r requirements.txt")


def make_detector():
    if not hasattr(cv2, "aruco") or not hasattr(cv2.aruco, "ArucoDetector"):
        raise RuntimeError("OpenCV >= 4.7 with ArUco is required. Use the supplied requirements.txt in a fresh environment.")
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return dictionary, cv2.aruco.ArucoDetector(dictionary, parameters)


def generate_marker(dictionary, marker_id, output):
    marker = cv2.aruco.generateImageMarker(dictionary, marker_id, 600)
    # Keep a white margin outside the required black marker border.
    page = cv2.copyMakeBorder(marker, 100, 100, 100, 100,
                              cv2.BORDER_CONSTANT, value=255)
    if not cv2.imwrite(str(output), page):
        raise RuntimeError(f"Could not save {output}")
    print(f"Saved {output.resolve()} (DICT_4X4_50, ID {marker_id}).")
    print("Print on white paper; keep the entire black square and white margin.")


def annotate(frame, detector, target_id):
    """Return a fresh target centre or None; never reuse a lost position."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    centre = None
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        for marker_corners, marker_id in zip(corners, ids.flatten()):
            if int(marker_id) != target_id:
                continue
            # Project the square's true centre through its four image corners.
            # Unlike averaging image corners, this accounts for perspective.
            unit = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], np.float32)
            transform = cv2.getPerspectiveTransform(unit, marker_corners.reshape(4, 2))
            centre = tuple(float(v) for v in cv2.perspectiveTransform(
                np.array([[[0.5, 0.5]]], np.float32), transform)[0, 0])
            cv2.circle(frame, tuple(round(v) for v in centre), 6, (0, 0, 255), -1)
            break
    if centre is None:
        text, color = f"TARGET {target_id} LOST", (0, 0, 255)
    else:
        text = f"ID {target_id}: u={centre[0]:.1f}, v={centre[1]:.1f} pixels"
        color = (0, 255, 0)
    cv2.putText(frame, text, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)
    cv2.putText(frame, "Pixels only | q: quit | no arm control", (15, 58),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 200, 0), 1)
    return centre


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--generate", action="store_true", help="Save a printable PNG and exit")
    parser.add_argument("--output", type=Path, default=Path("marker_0.png"))
    parser.add_argument("--id", type=int, default=0, choices=range(50), metavar="0-49")
    parser.add_argument("--camera", type=int, default=0, help="Camera index; try 1 or 2 for USB")
    parser.add_argument("--image", type=Path, help="Detect in a saved image instead of opening a camera")
    args = parser.parse_args()
    dictionary, detector = make_detector()
    if args.generate:
        generate_marker(dictionary, args.id, args.output)
        return
    if args.image:
        frame = cv2.imread(str(args.image))
        if frame is None:
            raise RuntimeError(f"Could not read {args.image}")
        centre = annotate(frame, detector, args.id)
        print(f"ID {args.id}: {centre if centre is not None else 'LOST'}")
        return

    cap = cv2.VideoCapture(args.camera)
    try:
        if not cap.isOpened():
            raise RuntimeError("Cannot open camera. Try --camera 1 or 2, close other camera apps, and check camera permissions.")
        # Requested resolution; read-back frame dimensions are authoritative.
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        last_print = 0.0
        first_frame = True
        while True:
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("Camera frame read failed; tracking stopped.")
            if first_frame:
                print(f"Camera {args.camera}: {frame.shape[1]} x {frame.shape[0]}. Press q in the video window to quit.")
                first_frame = False
            centre = annotate(frame, detector, args.id)
            now = time.monotonic()
            if now - last_print >= 0.25:
                print(f"ID {args.id}: u={centre[0]:.1f}, v={centre[1]:.1f}" if centre else f"ID {args.id}: LOST")
                last_print = now
            cv2.imshow("Nex Arm - ArUco camera test", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, cv2.error) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        pass
