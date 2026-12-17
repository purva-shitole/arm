import glob
import os
import cv2
from stereo_config_2 import CHECKERBOARD, board_gray

image_dir="stereo_calib"
imagesL=sorted(glob.glob(os.path.join(image_dir,"left_*.png"))+glob.glob(os.path.join(image_dir,"left_*.jpg")))
cb_flags=cv2.CALIB_CB_ADAPTIVE_THRESH+cv2.CALIB_CB_NORMALIZE_IMAGE

for pathL in imagesL:
  imgL=cv2.imread(pathL)
  if imgL is None:
    print(f"Could not read {pathL}")
    continue

  grayL=board_gray(imgL)
  retL,cornersL=cv2.findChessboardCorners(grayL,CHECKERBOARD,cb_flags)

  name=os.path.basename(pathL)
  if retL:
    print(f'{name}:Corners found')
  else:
    print(f'{name}:Corners not found')