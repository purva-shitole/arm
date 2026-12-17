#!/usr/bin/env python3
import cv2
import numpy as np

cap = cv2.VideoCapture(2)


if not cap.isOpened():
    print("Cannot open camera")
    exit()

while True:
    ret, frame = cap.read()
    frame = cv2.resize(frame, (800, 800))
    if not ret:
        print("Can't receive frame")
        break

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    lower = np.array([0, 100, 100])
    upper = np.array([10, 255, 255])

    mask = cv2.inRange(hsv, lower, upper)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    for cnt in contours:
        area = cv2.contourArea(cnt)

        if area > 500:
            x, y, w, h = cv2.boundingRect(cnt)

            cv2.rectangle(frame, (x, y), (x+w, y+h), (255, 0, 255), 2)
            print(f"x={x}, y={y}, width={w}, height={h}")
            X = x + w//2
            Y = y + h//2

            if X > 410 and Y > 188:
                X = X - 410
                Y = Y - 188
            elif X > 410 and Y < 188:
                X = X - 410
                Y = 188 - Y
                Y = -Y
            elif X < 410 and Y > 188:
                X = 410 - X
                X = -X
                Y = Y - 188
            elif X == 410 and Y == 188:
                X = 0
                Y = 0
            else:
                X = 410 - X
                X = -X
                Y = 188 - Y
                Y = -Y
            xf = X / 800
            yf = Y / 800
            centre = (yf, xf)
            print(f"centre={centre}")

            cv2.putText(frame, "Red", (x, y-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,0,255), 2)

    cv2.imshow("Red Detection", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()