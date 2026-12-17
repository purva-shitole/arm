import cv2
import numpy as np

cap_lenevo = cv2.VideoCapture(2)
cap_logi = cv2.VideoCapture(0)

if not cap_lenevo.isOpened():
    print("Cannot open lenovo camera")
    exit()

if not cap_logi.isOpened():
    print("Cannot open logi camera")
    exit()

while True:

    # Read frames from both cameras
    ret1, frame_len = cap_lenevo.read()
    ret2, frame_logi = cap_logi.read()

    if not ret1 or not ret2:
        print("Can't receive frame")
        break

    # Resize frames
    frame_len = cv2.resize(frame_len, (800, 800))
    frame_logi = cv2.resize(frame_logi, (800, 800))

    # ----- Lenovo camera processing -----
    hsv = cv2.cvtColor(frame_len, cv2.COLOR_BGR2HSV)

    lower = np.array([0, 100, 100])
    upper = np.array([10, 255, 255])

    mask = cv2.inRange(hsv, lower, upper)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    for cnt in contours:
        area = cv2.contourArea(cnt)

        if area > 500:
            x, y, w, h = cv2.boundingRect(cnt)

            cv2.rectangle(frame_len, (x, y), (x+w, y+h), (255, 0, 255), 2)

            X = x + w//2
            Y = y + h//2

            if X > 410 and Y > 188:
                X = X - 410
                Y = Y - 188
            elif X > 410 and Y < 188:
                X = X - 410
                Y = -(188 - Y)
            elif X < 410 and Y > 188:
                X = -(410 - X)
                Y = Y - 188
            elif X == 410 and Y == 188:
                X = 0
                Y = 0
            else:
                X = -(410 - X)
                Y = -(188 - Y)

            xf = X / 800
            yf = Y / 800

            centre = (yf, xf)
            print(f"centre={centre}")

            cv2.putText(frame_len, "Red", (x, y-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,0,255), 2)

    # Show both camera feeds
    cv2.imshow("Lenovo Camera - Detection", frame_len)
    cv2.imshow("Logitech Camera", frame_logi)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap_lenevo.release()
cap_logi.release()
cv2.destroyAllWindows()