import cv2, numpy as np
cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
for _ in range(10): cap.read()          
ok, f = cap.read(); cap.release()
cv2.imwrite("probe.jpg", f)
hsv = cv2.cvtColor(f, cv2.COLOR_BGR2HSV)

x, y, w, h = 300, 350, 30, 30
patch = hsv[y:y+h, x:x+w].reshape(-1, 3)
print("H p5-p95:", np.percentile(patch[:,0], [5,95]))
print("S p5-p95:", np.percentile(patch[:,1], [5,95]))
print("V p5-p95:", np.percentile(patch[:,2], [5,95]))
