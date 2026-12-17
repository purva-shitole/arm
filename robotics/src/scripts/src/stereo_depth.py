#!/usr/bin/env python3
import cv2
import numpy as np
import os

# --- 1. LOAD CALIBRATION DATA ---
script_dir = os.path.dirname(os.path.abspath(__file__))
calib_file = os.path.join(script_dir, 'stereo_calibration_data.npz')

if not os.path.exists(calib_file):
    print("Error: Calibration file not found! Run calibrate_stereo.py first.")
    exit()

data = np.load(calib_file)
mtxL, distL = data['mtxL'], data['distL']
mtxR, distR = data['mtxR'], data['distR']
R1, P1, R2, P2, Q = data['R1'], data['P1'], data['R2'], data['P2'], data['Q']

# Create mapping for rectification
mapLx, mapLy = cv2.initUndistortRectifyMap(mtxL, distL, R1, P1, (640, 480), cv2.CV_32FC1)
mapRx, mapRy = cv2.initUndistortRectifyMap(mtxR, distR, R2, P2, (640, 480), cv2.CV_32FC1)

points_3d = None

# --- 2. TUNER GUI SETUP ---
def nothing(x): pass

cv2.namedWindow('Disp_Tuner')
cv2.createTrackbar('numDisparities', 'Disp_Tuner', 4, 20, nothing) # x16
cv2.createTrackbar('blockSize', 'Disp_Tuner', 5, 21, nothing)
cv2.createTrackbar('uniquenessRatio', 'Disp_Tuner', 15, 100, nothing)
cv2.createTrackbar('speckleWindowSize', 'Disp_Tuner', 100, 200, nothing)
cv2.createTrackbar('speckleRange', 'Disp_Tuner', 2, 5, nothing)

# --- 3. MOUSE CLICK FOR DISTANCE ---
# --- 3. MOUSE CLICK FOR DISTANCE ---
def get_depth(event, x, y, flags, param):
    global points_3d, disparity # Add disparity here to read raw values
    if event == cv2.EVENT_LBUTTONDOWN:
        if points_3d is not None and disparity is not None:
            raw_disp = disparity[y, x] # Read the actual pixel shift value
            z = points_3d[y, x][2]
            
            print(f"--- Click Debug Log ---")
            print(f"Pixel Coordinates: ({x}, {y})")
            print(f"Raw Calculated Disparity: {raw_disp}") # IF THIS IS 0 OR NEGATIVE, IT IS INVALID
            print(f"Interpreted Distance: {round(z/10.0, 2)} cm")
            print(f"----------------------")


cv2.namedWindow('Depth Map')
cv2.setMouseCallback('Depth Map', get_depth)

# --- 4. MAIN LOOP ---
cam_left = cv2.VideoCapture(2)  # Logitech
cam_right = cv2.VideoCapture(0) # Lenovo

print("Tuning Instructions:")
print("- Increase blockSize for smoother depth.")
print("- Ensure numDisparities covers the range of your object.")
print("- Click on the Depth Map to see distance in cm!")

while True:
    
    if not cam_left.grab() or not cam_right.grab(): break
    retL, frameL = cam_left.retrieve()
    retR, frameR = cam_right.retrieve()

    # Get trackbar positions
    numD = cv2.getTrackbarPos('numDisparities', 'Disp_Tuner') * 16
    if numD == 0: numD = 16
    bs = cv2.getTrackbarPos('blockSize', 'Disp_Tuner')
    if bs % 2 == 0: bs += 1
    if bs < 5: bs = 5
    unq = cv2.getTrackbarPos('uniquenessRatio', 'Disp_Tuner')
    sws = cv2.getTrackbarPos('speckleWindowSize', 'Disp_Tuner')
    sr = cv2.getTrackbarPos('speckleRange', 'Disp_Tuner')

    # Update Matcher
    stereo = cv2.StereoSGBM_create(
        minDisparity=0,
        numDisparities=numD,
        blockSize=bs,
        uniquenessRatio=unq,
        speckleWindowSize=sws,
        speckleRange=sr,
        disp12MaxDiff=1,
        P1=8 * 3 * bs**2,
        P2=32 * 3 * bs**2
    )

    # Rectify images
    rectL = cv2.remap(frameL, mapLx, mapLy, cv2.INTER_LINEAR)
    rectR = cv2.remap(frameR, mapRx, mapRy, cv2.INTER_LINEAR)

    # Compute Disparity
    grayL = cv2.cvtColor(rectL, cv2.COLOR_BGR2GRAY)
    grayR = cv2.cvtColor(rectR, cv2.COLOR_BGR2GRAY)
    disparity = stereo.compute(grayL, grayR).astype(np.float32) / 16.0
    #Calculate the 3D Point Cloud array continuously using the scaled float disparity map
    points_3d = cv2.reprojectImageTo3D(disparity, Q)
    # Normalize for visualization
    disp_vis = cv2.normalize(disparity, None, alpha=0, beta=255, norm_type=cv2.NORM_MINMAX, dtype=cv2.CV_8U)
    disp_color = cv2.applyColorMap(disp_vis, cv2.COLORMAP_JET)

    # Show results
    cv2.imshow('Rectified Left', rectL)
    cv2.imshow('Depth Map', disp_color)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cam_left.release()
cam_right.release()
cv2.destroyAllWindows()
