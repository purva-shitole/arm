import os
import cv2

os.makedirs("stereo_calib", exist_ok=True)
screenshot_files = sorted([f for f in os.listdir(".") if "Stereo" in f or f.endswith(".jpg") or f.endswith(".png")])

for i,filename in enumerate(screenshot_files):
  img=cv2.imread(filename)
  if img is None:
    continue

  height,width,_=img.shape
  mid=width//2

  img=img[30:,:] 
  left_img=img[:,:mid]
  right_img=img[:,mid:]

  cv2.imwrite(f"stereo_calib/left_{i:02d}.jpg",left_img)
  cv2.imwrite(f"stereo_calib/right_{i:02d}.jpg",right_img)
  print(f"Processed and saved pair {i:02d}")
