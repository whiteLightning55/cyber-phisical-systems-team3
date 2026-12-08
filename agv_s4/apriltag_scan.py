#!/usr/bin/env python3
"""AprilTag (tag36h11) scanner for the AGV (Rubik Pi 3).

Uses OpenCV's aruco module (DICT_APRILTAG_36h11), so no extra packages are needed
beyond python3-opencv. For every tag it prints the ID and, if camera intrinsics are
given, the 3D pose of the tag in the camera frame (x right, y down, z forward, metres).

Usage:
  python3 apriltag_scan.py --cam 0 --tag-size 0.10 --calib calib.npz
  python3 apriltag_scan.py --image test.png --tag-size 0.10 --no-gui
"""
import argparse
import faulthandler
import time

import cv2
import numpy as np


def load_intrinsics(path, width, height):
    if path:
        d = np.load(path)
        return d["K"], d["dist"]
    # Fallback guess (~60 deg HFOV). Good enough to see IDs, NOT for accurate distances.
    f = 0.9 * width
    K = np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]], dtype=np.float64)
    return K, np.zeros(5)


class Detector:
    """Compatible con OpenCV 4.6 (API vieja) y >= 4.7 (ArucoDetector)."""

    def __init__(self):
        self.dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        # En 4.6, DetectorParameters() sin _create() queda sin inicializar y provoca segfault.
        if hasattr(cv2.aruco, "DetectorParameters_create"):
            self.p = cv2.aruco.DetectorParameters_create()
        else:
            self.p = cv2.aruco.DetectorParameters()
        self.p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.p.adaptiveThreshWinSizeMax = 53
        self.new_api = hasattr(cv2.aruco, "ArucoDetector")
        if self.new_api:
            self.det = cv2.aruco.ArucoDetector(self.dic, self.p)

    def detectMarkers(self, gray):
        if self.new_api:
            return self.det.detectMarkers(gray)
        return cv2.aruco.detectMarkers(gray, self.dic, parameters=self.p)


def make_detector():
    return Detector()


def tag_pose(corners, tag_size, K, dist):
    """corners: 4x2 (TL, TR, BR, BL). IPPE_SQUARE needs this exact
    point order (y up, z toward camera)."""
    s = tag_size / 2.0
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, corners.astype(np.float64), K, dist,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return (rvec, tvec) if ok else (None, None)


def process(frame, detector, tag_size, K, dist):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    out = []
    if ids is None:
        return out, corners, ids
    for c, i in zip(corners, ids.flatten()):
        c = c.reshape(4, 2)
        rvec, tvec = tag_pose(c, tag_size, K, dist)
        if rvec is None:
            continue
        R, _ = cv2.Rodrigues(rvec)
        tvec = tvec.reshape(3)
        rvec = rvec.reshape(3)
        R = R @ np.diag([1.0, -1.0, -1.0])  # tag frame: x right, y down, z into tag -> yaw=0 when facing camera
        yaw = float(np.arctan2(R[0, 2], R[2, 2]))  # rotation about camera Y (heading error)
        out.append(dict(id=int(i), x=float(tvec[0]), y=float(tvec[1]), z=float(tvec[2]),
                        yaw=yaw, rvec=rvec, tvec=tvec))
    return out, corners, ids


def main():
    faulthandler.enable()
    print("OpenCV", cv2.__version__, flush=True)
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0, help="V4L2 device index")
    ap.add_argument("--image", help="process a single image instead of the camera")
    ap.add_argument("--tag-size", type=float, required=True,
                    help="side length of the BLACK square, in metres")
    ap.add_argument("--calib", help="npz with K (3x3) and dist")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--no-gui", action="store_true")
    a = ap.parse_args()

    det = make_detector()
    print("detector listo", flush=True)

    if a.image:
        frames = [cv2.imread(a.image)]
        cap = None
    else:
        cap = cv2.VideoCapture(a.cam, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
        frames = None
        print("camara abierta:", cap.isOpened(), flush=True)

    K = dist = None
    while True:
        if cap is not None:
            ok, frame = cap.read()
            if not ok:
                print("camera read failed")
                break
        else:
            frame = frames[0]
        if K is None:
            h, w = frame.shape[:2]
            K, dist = load_intrinsics(a.calib, w, h)

        tags, corners, ids = process(frame, det, a.tag_size, K, dist)
        for t in tags:
            print(f"tag {t['id']:3d}  x={t['x']:+.3f} y={t['y']:+.3f} z={t['z']:.3f} m  "
                  f"yaw={np.degrees(t['yaw']):+.1f} deg")

        if not a.no_gui:
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                for t in tags:
                    cv2.drawFrameAxes(frame, K, dist, t["rvec"], t["tvec"], a.tag_size / 2)
            cv2.imshow("apriltags", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        if cap is None:
            break
        time.sleep(0.01)

    if cap is not None:
        cap.release()
    if not a.no_gui:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
