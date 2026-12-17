#!/usr/bin/env python3
"""Stereo calibration.

Usage:  python3 calibrate_stereo.py [image_folder]
Default image folder: ./stereo_calib
"""
import os
import sys
import glob
import cv2
import numpy as np
from stereo_config_2 import CHECKERBOARD, require_square_size, board_gray

SQUARE_SIZE = require_square_size()   
RMS_TARGET = 0.7          
MIN_PAIRS = 12            

script_dir = os.path.dirname(os.path.abspath(__file__))
image_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(script_dir, 'stereo_calib')
image_dir = os.path.abspath(image_dir)

imagesL = sorted(glob.glob(os.path.join(image_dir, 'left_*.png')) +
                 glob.glob(os.path.join(image_dir, 'left_*.jpg')))
imagesR = sorted(glob.glob(os.path.join(image_dir, 'right_*.png')) +
                 glob.glob(os.path.join(image_dir, 'right_*.jpg')))
print(f"Found {len(imagesL)} left images and {len(imagesR)} right images in {image_dir}")
print(f"Pattern: {CHECKERBOARD[0]}x{CHECKERBOARD[1]} inner corners, square = {SQUARE_SIZE} mm")

if len(imagesL) == 0 or len(imagesL) != len(imagesR):
    print("Error: no images, or left/right counts differ. Run capture_stereo.py first.")
    sys.exit(1)


criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)
sub_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
cb_flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE

objp = np.zeros((CHECKERBOARD[0] * CHECKERBOARD[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:CHECKERBOARD[0], 0:CHECKERBOARD[1]].T.reshape(-1, 2)
objp *= SQUARE_SIZE


def same_orientation(cL, cR):
    """True if the detector numbered the corners in the same direction in both views."""
    cL = np.asarray(cL).reshape(-1, 2)
    cR = np.asarray(cR).reshape(-1, 2)
    dL = cL[-1] - cL[0]
    dR = cR[-1] - cR[0]
    return bool(dL[0] * dR[0] > 0 and dL[1] * dR[1] > 0)


objpoints, imgpointsL, imgpointsR, names = [], [], [], []
gray_shape = None

print("Finding checkerboard corners...")
for pathL, pathR in zip(imagesL, imagesR):
    imgL = cv2.imread(pathL)
    imgR = cv2.imread(pathR)
    if imgL is None or imgR is None:
        continue
    grayL = board_gray(imgL)       
    grayR = board_gray(imgR)
    gray_shape = grayL.shape

    retL, cornersL = cv2.findChessboardCorners(grayL, CHECKERBOARD, cb_flags)
    retR, cornersR = cv2.findChessboardCorners(grayR, CHECKERBOARD, cb_flags)
    name = os.path.basename(pathL)

    if not (retL and retR):
        print(f"Skipped: {name} (corners not found in both)")
        continue
    if not same_orientation(cornersL, cornersR):
        print(f"Skipped: {name} (corner order differs between cameras)")
        continue

    cornersL = cv2.cornerSubPix(grayL, cornersL, (11, 11), (-1, -1), sub_criteria)
    cornersR = cv2.cornerSubPix(grayR, cornersR, (11, 11), (-1, -1), sub_criteria)
    objpoints.append(objp)
    imgpointsL.append(cornersL)
    imgpointsR.append(cornersR)
    names.append(name)
    print(f"Accepted: {name}")

if len(objpoints) < 10:
    print(f"\nOnly {len(objpoints)} usable pairs. Need 10+, ideally 25+. Capture more.")
    sys.exit(1)

image_size = (gray_shape[1], gray_shape[0])   
print(f"\nImage size: {image_size}")


def rms_per_image(objps, imgps, rvecs, tvecs, mtx, dist):
    errs = []
    for o, p, r, t in zip(objps, imgps, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, mtx, dist)
        errs.append(np.sqrt(np.mean(np.sum((p - proj) ** 2, axis=2))))
    return np.array(errs)


print("Calibrating (pruning worst pairs)...")
while True:
    retL, mtxL, distL, rvL, tvL = cv2.calibrateCamera(objpoints, imgpointsL, image_size, None, None)
    retR, mtxR, distR, rvR, tvR = cv2.calibrateCamera(objpoints, imgpointsR, image_size, None, None)
    eL = rms_per_image(objpoints, imgpointsL, rvL, tvL, mtxL, distL)
    eR = rms_per_image(objpoints, imgpointsR, rvR, tvR, mtxR, distR)

    
    res = cv2.stereoCalibrateExtended(
        objpoints, imgpointsL, imgpointsR, mtxL, distL, mtxR, distR, image_size,
        np.eye(3), np.zeros((3, 1)), flags=cv2.CALIB_FIX_INTRINSIC, criteria=criteria)
    ret = res[0]
    mtxL, distL, mtxR, distR = res[1], res[2], res[3], res[4]
    R, T = res[5], res[6]
    perView = np.asarray(res[-1]).reshape(len(objpoints), -1)

    print(f"  {len(objpoints)} pairs -> RMS left={retL:.3f}  right={retR:.3f}  stereo={ret:.3f}")
    if max(retL, retR, ret) < RMS_TARGET or len(objpoints) <= MIN_PAIRS:
        break

    score = np.maximum(np.maximum(eL, eR), perView.max(axis=1))
    worst = int(np.argmax(score))
    print(f"  Dropping {names[worst]} (left={eL[worst]:.2f}, right={eR[worst]:.2f}, "
          f"stereo={perView[worst].max():.2f})")
    for lst in (objpoints, imgpointsL, imgpointsR, names):
        lst.pop(worst)

baseline_mm = float(np.linalg.norm(T))
print(f"\nLeft camera RMS (px):  {retL:.4f}")
print(f"Right camera RMS (px): {retR:.4f}")
print(f"Stereo RMS (px):       {ret:.4f}   (good < 0.5, usable < 1.0)")
print(f"Pairs used: {len(objpoints)}")
print(f"Baseline (mm): {baseline_mm:.2f}   <- compare with a ruler (~90 mm expected)")
verdict = "GOOD" if ret < 0.5 else "USABLE" if ret < 1.0 else "POOR - recapture"
print(f"Verdict: {verdict}")

R1, R2, P1, P2, Q, roi_left, roi_right = cv2.stereoRectify(
    mtxL, distL, mtxR, distR, image_size, R, T,
    flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)

f = Q[2, 3]
B = abs(1.0 / Q[3, 2])
print(f"Rectified focal length (px): {f:.2f}   baseline from Q (mm): {B:.2f}")

output_file = os.path.join(script_dir, 'stereo_calibration_data.npz')
np.savez(output_file, mtxL=mtxL, distL=distL, mtxR=mtxR, distR=distR,
         R=R, T=T, R1=R1, R2=R2, P1=P1, P2=P2, Q=Q,
         image_size=np.array(image_size))
print(f"\nCalibration complete! Data saved to: {output_file}")