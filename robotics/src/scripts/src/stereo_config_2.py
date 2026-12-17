
import sys

CHECKERBOARD=(7,6)          
SQUARE_SIZE_MM=50         
LEFT_INDEX=2                 
RIGHT_INDEX=0                
WIDTH,HEIGHT=640,480

def require_square_size():
    if SQUARE_SIZE_MM is None or SQUARE_SIZE_MM<=0:
        sys.exit(1)
    return float(SQUARE_SIZE_MM)


def board_gray(img_bgr):
    return img_bgr[:,:,2].copy()