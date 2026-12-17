import cv2
import numpy as np
import glob
import os


CHECKERBOARD = (8, 6) 
SQUARE_SIZE = 24  

script_dir = os.path.dirname(os.path.abspath(__file__))
image_dir = os.path.join(script_dir, 'stereo_calib_old')

imagesL = sorted(glob.glob(os.path.join(image_dir, 'left_*.jpg')))
imagesR = sorted(glob.glob(os.path.join(image_dir, 'right_*.jpg')))

print(f"Found {len(imagesL)} left images and {len(imagesR)} right images in {image_dir}")

if len(imagesL) == 0:
    print("Error: No images found! Ensure your 'stereo_calib' folder is in the same directory as this script.")
    exit()

criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

objp = np.zeros((CHECKERBOARD[0] * CHECKERBOARD[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:CHECKERBOARD[0], 0:CHECKERBOARD[1]].T.reshape(-1, 2)
objp *= SQUARE_SIZE

objpoints = [] 
imgpointsL = [] 
imgpointsR = [] 

print("Finding checkerboard corners...")

for imgL_path, imgR_path in zip(imagesL, imagesR):
    imgL = cv2.imread(imgL_path)
    imgR = cv2.imread(imgR_path)
    
    if imgL is None or imgR is None:
        continue
        
    grayL = cv2.cvtColor(imgL, cv2.COLOR_BGR2GRAY)
    grayR = cv2.cvtColor(imgR, cv2.COLOR_BGR2GRAY)

    retL, cornersL = cv2.findChessboardCorners(grayL, CHECKERBOARD, None)
    retR, cornersR = cv2.findChessboardCorners(grayR, CHECKERBOARD, None)

    if retL and retR:
        objpoints.append(objp)
        cornersL = cv2.cornerSubPix(grayL, cornersL, (11, 11), (-1, -1), criteria)
        imgpointsL.append(cornersL)
        cornersR = cv2.cornerSubPix(grayR, cornersR, (11, 11), (-1, -1), criteria)
        imgpointsR.append(cornersR)
        print(f"Accepted: {os.path.basename(imgL_path)}")
    else:
        print(f"Skipped: {os.path.basename(imgL_path)} (Corners not found in both)")

if len(objpoints) < 10:
    print("\nWarning: Only found corners in few images. For good results, you need 10+ successful pairs.")

print("\nCalibrating... this may take a minute.")
image_size = grayL.shape[::-1]

retL, mtxL, distL, rvecsL, tvecsL = cv2.calibrateCamera(objpoints, imgpointsL, image_size, None, None)
retR, mtxR, distR, rvecsR, tvecsR = cv2.calibrateCamera(objpoints, imgpointsR, image_size, None, None)
print("Left camera RMS (px): ", retL)
print("Right camera RMS (px):", retR)

def per_image_errors(objp, imgp, rvecs, tvecs, mtx, dist, name):
    for i in range(len(objp)):
        proj, _ = cv2.projectPoints(objp[i], rvecs[i], tvecs[i], mtx, dist)
        err = cv2.norm(imgp[i], proj, cv2.NORM_L2) / len(proj)
        print(f"{name} pair {i}: {err:.3f} px")

per_image_errors(objpoints, imgpointsL, rvecsL, tvecsL, mtxL, distL, "Left")
per_image_errors(objpoints, imgpointsR, rvecsR, tvecsR, mtxR, distR, "Right")

flags = cv2.CALIB_FIX_INTRINSIC
ret, mtxL, distL, mtxR, distR, R, T, E, F = cv2.stereoCalibrate(
    objpoints, imgpointsL, imgpointsR, mtxL, distL, mtxR, distR, image_size, criteria=criteria, flags=flags)

R1, R2, P1, P2, Q, roi_left, roi_right = cv2.stereoRectify(mtxL, distL, mtxR, distR, image_size, R, T)

output_file = os.path.join(script_dir, 'stereo_calibration_data.npz')
np.savez(output_file, mtxL=mtxL, distL=distL, mtxR=mtxR, distR=distR, R1=R1, R2=R2, P1=P1, P2=P2, Q=Q)

print(f"\nCalibration complete! Data saved to: {output_file}")
