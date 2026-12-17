#!/usr/bin/env python3
import os
import sys
import cv2
import numpy as np

LEFT_INDEX = 2             
RIGHT_INDEX = 0            
WIDTH, HEIGHT = 640, 480
PATCH = 5             

script_dir = os.path.dirname(os.path.abspath(__file__))
calib_file = os.path.join(script_dir, 'stereo_calibration_data.npz')
if not os.path.exists(calib_file):
    sys.exit(1)

data = np.load(calib_file)
mtxL, distL = data['mtxL'], data['distL']
mtxR, distR = data['mtxR'], data['distR']
R1, P1, R2, P2, Q = data['R1'], data['P1'], data['R2'], data['P2'], data['Q']

f_px = Q[2, 3]
baseline = abs(1.0 / Q[3, 2])  
print(f"Calibration: focal = {f_px:.1f} px, baseline = {baseline:.1f} mm")
print("Expected depth: Z = f*B/d  (mm)")

mapLx, mapLy = cv2.initUndistortRectifyMap(mtxL, distL, R1, P1, (WIDTH, HEIGHT), cv2.CV_32FC1)
mapRx, mapRy = cv2.initUndistortRectifyMap(mtxR, distR, R2, P2, (WIDTH, HEIGHT), cv2.CV_32FC1)

points_3d = None
disparity = None

def open_camera(index):
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


cam_left = open_camera(LEFT_INDEX)
cam_right = open_camera(RIGHT_INDEX)
if not cam_left.isOpened() or not cam_right.isOpened():
    print('could not open both cameras')
    sys.exit(1)

for _ in range(10):  
    cam_left.grab()
    cam_right.grab()

def nothing(x):
    pass


cv2.namedWindow('Disp_Tuner')
cv2.createTrackbar('numDisparities', 'Disp_Tuner', 4, 20, nothing)   
cv2.createTrackbar('blockSize', 'Disp_Tuner', 5, 21, nothing)
cv2.createTrackbar('uniquenessRatio', 'Disp_Tuner', 15, 100, nothing)
cv2.createTrackbar('speckleWindowSize', 'Disp_Tuner', 100, 200, nothing)
cv2.createTrackbar('speckleRange', 'Disp_Tuner', 2, 5, nothing)

def get_depth(event, x, y, flags, param):
    if event != cv2.EVENT_LBUTTONDOWN:
        return
    if points_3d is None or disparity is None:
        print('No frame processed yet')
        return
    y0, y1 = max(0, y - PATCH), min(HEIGHT, y + PATCH + 1)
    x0, x1 = max(0, x - PATCH), min(WIDTH, x + PATCH + 1)
    d_patch = disparity[y0:y1, x0:x1]
    z_patch = points_3d[y0:y1, x0:x1, 2]
    mask = d_patch > 0
    print(f'Pixel:({x}, {y}) raw disparity at pixel:{disparity[y, x]:.2f}')
    if mask.sum() < 3:
        print('no valid disparity around this point (texture-less or out of range)')
    else:
        d_med = float(np.median(d_patch[mask]))
        z_med = float(np.median(z_patch[mask]))
        z_formula = f_px * baseline / d_med
        print(f"Median disparity: {d_med:.2f} px  (valid pixels: {int(mask.sum())})")
        print(f"Distance from Q-matrix: {z_med / 10.0:.1f} cm")
        print(f"Distance from f*B/d  : {z_formula / 10.0:.1f} cm")

cv2.namedWindow('Depth Map')
cv2.setMouseCallback('Depth Map', get_depth)

print("Click the Depth Map for distance. 'e' = epipolar check, 'q' = quit.")
show_epipolar = False

while True:
    if not cam_left.grab() or not cam_right.grab():
        print("Error: could not grab frames.")
        break
    retL, frameL = cam_left.retrieve()
    retR, frameR = cam_right.retrieve()
    if not retL or not retR:
        print("Error: could not retrieve frames.")
        break
    if frameL.shape[:2] != (HEIGHT, WIDTH) or frameR.shape[:2] != (HEIGHT, WIDTH):
        print(f"Error: frames are {frameL.shape[:2]} / {frameR.shape[:2]}, expected {(HEIGHT, WIDTH)}")
        break

    numD = cv2.getTrackbarPos('numDisparities', 'Disp_Tuner') * 16
    if numD == 0:
        numD = 16
    bs = cv2.getTrackbarPos('blockSize', 'Disp_Tuner')
    if bs % 2 == 0:
        bs += 1
    if bs < 5:
        bs = 5
    unq = cv2.getTrackbarPos('uniquenessRatio', 'Disp_Tuner')
    sws = cv2.getTrackbarPos('speckleWindowSize', 'Disp_Tuner')
    sr = cv2.getTrackbarPos('speckleRange', 'Disp_Tuner')

    stereo = cv2.StereoSGBM_create(
        minDisparity=0,
        numDisparities=numD,
        blockSize=bs,
        uniquenessRatio=unq,
        speckleWindowSize=sws,
        speckleRange=sr,
        disp12MaxDiff=1,
        P1=8 * 3 * bs ** 2,
        P2=32 * 3 * bs ** 2,
    )

    rectL = cv2.remap(frameL, mapLx, mapLy, cv2.INTER_LINEAR)
    rectR = cv2.remap(frameR, mapRx, mapRy, cv2.INTER_LINEAR)

    grayL = cv2.cvtColor(rectL, cv2.COLOR_BGR2GRAY)
    grayR = cv2.cvtColor(rectR, cv2.COLOR_BGR2GRAY)
    disparity = stereo.compute(grayL, grayR).astype(np.float32) / 16.0
    points_3d = cv2.reprojectImageTo3D(disparity, Q)   # units = calibration units (mm)

    valid = disparity > 0
    disp_vis = np.clip(disparity / numD * 255.0, 0, 255).astype(np.uint8)
    disp_color = cv2.applyColorMap(disp_vis, cv2.COLORMAP_JET)
    disp_color[~valid] = 0

    if show_epipolar:
        pair = np.hstack((rectL, rectR))
        for yy in range(0, HEIGHT, 30):
            cv2.line(pair, (0, yy), (2 * WIDTH, yy), (0, 255, 0), 1)
        cv2.imshow('Epipolar check (features must lie on the same line)', pair)
    else:
        cv2.imshow('Rectified Left', rectL)
    cv2.imshow('Depth Map', disp_color)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        break
    elif key == ord('e'):
        show_epipolar = not show_epipolar
        cv2.destroyAllWindows()
        cv2.namedWindow('Disp_Tuner')
        cv2.createTrackbar('numDisparities', 'Disp_Tuner', numD // 16, 20, nothing)
        cv2.createTrackbar('blockSize', 'Disp_Tuner', bs, 21, nothing)
        cv2.createTrackbar('uniquenessRatio', 'Disp_Tuner', unq, 100, nothing)
        cv2.createTrackbar('speckleWindowSize', 'Disp_Tuner', sws, 200, nothing)
        cv2.createTrackbar('speckleRange', 'Disp_Tuner', sr, 5, nothing)
        cv2.namedWindow('Depth Map')
        cv2.setMouseCallback('Depth Map', get_depth)

cam_left.release()
cam_right.release()
cv2.destroyAllWindows()