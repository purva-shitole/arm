#!/usr/bin/env python3
import cv2
import numpy as np
import os

# Create a folder to save images if it doesn't exist
output_folder = 'stereo_calib'
if not os.path.exists(output_folder):
    os.makedirs(output_folder)

# Note: Based on your previous terminal test, cam 2 and 4 are correct
cam_lenovo = cv2.VideoCapture(2) 
cam_logi = cv2.VideoCapture(0)

def set_camera_params(cap, width, height):
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_AUTO_WHITE_BALANCE, 0)
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)   # 1 = manual on V4L2

set_camera_params(cam_lenovo, 640, 480)
set_camera_params(cam_logi, 640, 480)

count = 0
print("--- Calibration Capture Mode ---")
print("Press 's' to save a pair of images.")
print("Press 'q' to quit.")

while True:
    # Grab frames simultaneously to reduce sync lag
    if not cam_lenovo.grab() or not cam_logi.grab():
        print("Error: Could not grab frames.")
        break

    # Retrieve the actual images
    ret1, frame_left = cam_lenovo.retrieve()
    ret2, frame_right = cam_logi.retrieve()

    if not ret1 or not ret2:
        break

    # Show the live side-by-side preview
    combined_view = np.hstack((frame_left, frame_right))
    cv2.imshow('Stereo Capture - Press S to Save', combined_view)

    key = cv2.waitKey(1) & 0xFF
    
    # Save images when 's' is pressed
    if key == ord('s'):
        left_name = os.path.join(output_folder, f'left_{count}.jpg')
        right_name = os.path.join(output_folder, f'right_{count}.jpg')
        
        cv2.imwrite(left_name, frame_left)
        cv2.imwrite(right_name, frame_right)
        
        print(f"Captured pair {count} successfully!")
        count += 1

    elif key == ord('q'):
        break

cam_lenovo.release()
cam_logi.release()
cv2.destroyAllWindows()
print(f"Done! You saved {count} image pairs in /{output_folder}")