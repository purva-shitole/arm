#!/usr/bin/env python3
"""Capture stereo calibration pairs.

Keys:  s = save pair (only saved when the board is found in BOTH cameras
           with the same corner ordering)
       q = quit
"""
import os
import sys
import time
import glob
import shutil
import cv2
import numpy as np

# --- CONFIGURATION ---
CHECKERBOARD = (7, 4)      # inner corners (cols, rows) -> a board with 9x7 squares
LEFT_INDEX = 2             # Lenovo FHD webcam
RIGHT_INDEX = 0            # Integrated camera
WIDTH, HEIGHT = 640, 480

script_dir = os.path.dirname(os.path.abspath(__file__))
output_folder = os.path.join(script_dir, 'stereo_calib')

# Archive old images so bad/old pairs never mix with the new set
if glob.glob(os.path.join(output_folder, '*.png')) or glob.glob(os.path.join(output_folder, '*.jpg')):
    archive = output_folder + '_old_' + time.strftime('%Y%m%d_%H%M%S')
    shutil.move(output_folder, archive)
    print(f"Moved previous images to {archive}")
os.makedirs(output_folder, exist_ok=True)


def open_camera(index):
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)      # lock focus: focus changes alter focal length
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)     # keep frames fresh
    return cap


def same_orientation(cL, cR):
    """True if the detector numbered the corners in the same direction in both views."""
    cL = np.asarray(cL).reshape(-1, 2)   # shape differs between OpenCV versions
    cR = np.asarray(cR).reshape(-1, 2)
    dL = cL[-1] - cL[0]   # first-to-last corner vector, left view
    dR = cR[-1] - cR[0]   # right view
    return bool(dL[0] * dR[0] > 0 and dL[1] * dR[1] > 0)


cam_left = open_camera(LEFT_INDEX)
cam_right = open_camera(RIGHT_INDEX)

if not cam_left.isOpened() or not cam_right.isOpened():
    print("Error: could not open both cameras. Check indices with: v4l2-ctl --list-devices")
    sys.exit(1)

# Warm up and verify the real resolution
for _ in range(10):
    cam_left.grab()
    cam_right.grab()
okL, fL = cam_left.read()
okR, fR = cam_right.read()
if not (okL and okR):
    print("Error: could not read frames.")
    sys.exit(1)
print("Left frame shape :", fL.shape, " Right frame shape:", fR.shape)
if fL.shape[:2] != (HEIGHT, WIDTH) or fR.shape[:2] != (HEIGHT, WIDTH):
    print(f"Error: cameras are not running at {WIDTH}x{HEIGHT}. Fix this before calibrating.")
    sys.exit(1)

FLAGS = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
count = 0
print("--- Calibration Capture Mode ---")
print("Hold the board still for 1-2 s, vary distance/tilt, cover all image regions.")
print("Press 's' to save a pair (only when status is OK). 'q' to quit.")

while True:
    if not cam_left.grab() or not cam_right.grab():
        print("Error: could not grab frames.")
        break
    ret1, frame_left = cam_left.retrieve()
    ret2, frame_right = cam_right.retrieve()
    if not ret1 or not ret2:
        break

    grayL = cv2.cvtColor(frame_left, cv2.COLOR_BGR2GRAY)
    grayR = cv2.cvtColor(frame_right, cv2.COLOR_BGR2GRAY)
    foundL, cornersL = cv2.findChessboardCorners(grayL, CHECKERBOARD, FLAGS)
    foundR, cornersR = cv2.findChessboardCorners(grayR, CHECKERBOARD, FLAGS)

    viewL, viewR = frame_left.copy(), frame_right.copy()
    cv2.drawChessboardCorners(viewL, CHECKERBOARD, cornersL, foundL)
    cv2.drawChessboardCorners(viewR, CHECKERBOARD, cornersR, foundR)

    if foundL and foundR:
        orient_ok = same_orientation(cornersL, cornersR)
        status = "OK" if orient_ok else "corner order differs - rotate/move board"
    else:
        orient_ok = False
        status = "board not in both views"
    ready = foundL and foundR and orient_ok

    combined = np.hstack((viewL, viewR))
    cv2.putText(combined, f"saved: {count}   status: {status}",
                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                (0, 255, 0) if ready else (0, 0, 255), 2)
    cv2.imshow('Stereo Capture - s=save q=quit', combined)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('s'):
        if ready:
            cv2.imwrite(os.path.join(output_folder, f'left_{count}.png'), frame_left)
            cv2.imwrite(os.path.join(output_folder, f'right_{count}.png'), frame_right)
            print(f"Captured pair {count}")
            count += 1
        else:
            print(f"Not saved: {status}")
    elif key == ord('q'):
        break

cam_left.release()
cam_right.release()
cv2.destroyAllWindows()
print(f"Done! Saved {count} pairs in {output_folder}")