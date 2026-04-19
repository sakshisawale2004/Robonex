from picamera2 import Picamera2
import cv2
import numpy as np
import time
import serial
from collections import deque
from ultralytics import YOLO

# ================= SERIAL SETUP =================
try:
    ser = serial.Serial('/dev/ttyACM0', 9600, timeout=0.1)
    time.sleep(2)
    ser.reset_input_buffer()
    print("[SERIAL] Connected to Arduino")
except Exception as e:
    print(f"[SERIAL] Connection Error: {e}")
    exit()

# ================= AI & VISION SETUP =================
model = YOLO('/home/sakshi/rpi_detection_cube_bin/yolov8n.pt')
print("[YOLO] Model Loaded")

# Adjusted Pink Cube Color Range (Widened slightly for lighting)
LOWER_PINK = np.array([140, 100, 100])
UPPER_PINK = np.array([175, 255, 255])

# Homography (Pixel to CM)
PIXEL_POINTS = np.array([[383, 616], [83, 586], [98, 494], [348, 523]], dtype="float32")
WORLD_POINTS = np.array([[-5, 20], [0, 20], [0, 25], [-5, 25]], dtype="float32")
H, _ = cv2.findHomography(PIXEL_POINTS, WORLD_POINTS)

def get_real_world_cm(px, py):
    pt = np.array([px, py, 1], dtype="float32")
    t = H.dot(pt)
    return round(t[0]/t[2], 2), round(t[1]/t[2], 2)

# ================= CONSTANTS & IK =================
L1, L2, L3, LG = 3.0, 14.0, 12.0, 3.0 
PICKUP_Z = 5.0
SEND_INTERVAL = 0.1  
BIN_CLASSES = ['cup', 'bowl', 'basket', 'box', 'handbag', 'vase']

def solve_ik(tx, tz):
    target_x = tx - LG
    target_z = tz - L1
    S = np.sqrt(target_x**2 + target_z**2)
    
    if S > (L2 + L3) or S < abs(L2 - L3) or tx < 0:
        return None

    cos_q3 = (target_x**2 + target_z**2 - L2**2 - L3**2) / (2 * L2 * L3)
    q3 = np.arccos(np.clip(cos_q3, -1.0, 1.0))
    alpha = np.arctan2(target_z, target_x)
    beta = np.arccos(np.clip((L2**2 + S**2 - L3**2) / (2 * L2 * S), -1.0, 1.0))
    
    q2_deg = np.degrees(alpha + beta)
    q3_deg = np.degrees(q3) + 60 

    s_angle = max(10, min(170, q2_deg)) 
    e_angle = max(10, min(180, q3_deg))
    return round(s_angle, 1), round(e_angle, 1)

# ================= STATE MACHINE =================
STATE_SEARCHING_CUBE = 0
STATE_ROBOT_PICKING  = 1
STATE_SEARCHING_BIN  = 2
STATE_ROBOT_RELEASE  = 3
STATE_MISSION_DONE   = 4

state = STATE_SEARCHING_CUBE
x_buf = deque(maxlen=10)
y_buf = deque(maxlen=10)
last_send_time = 0

# ================= CAMERA SETUP =================
picam2 = Picamera2()
config = picam2.create_preview_configuration(main={"size": (640, 480)})
picam2.configure(config)

# Preventing the "Pink Wash" by setting White Balance and Exposure
# Note: These may need tuning based on your specific room lights
picam2.set_controls({"AwbMode": 1, "AeExposureMode": 0}) 
picam2.start()

# ================= MAIN LOOP =================
try:
    while True:
        # 1. Capture Frame
        frame = picam2.capture_array()
        frame = cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
        frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)

        # 2. Check Serial for Handshake
        if ser.in_waiting:
            line = ser.readline().decode(errors='ignore').strip()
            if "DONE" in line:
                if state == STATE_ROBOT_PICKING:
                    print("[STATE] Pick Done. Searching for Bin...")
                    ser.write(b"RESUME\n")
                    state = STATE_SEARCHING_BIN
                elif state == STATE_ROBOT_RELEASE:
                    print("[STATE] Mission Complete.")
                    state = STATE_MISSION_DONE

        # 3. Process Logic based on State
        if state == STATE_SEARCHING_CUBE:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, LOWER_PINK, UPPER_PINK)
            
            # Clean up mask noise
            mask = cv2.erode(mask, None, iterations=2)
            mask = cv2.dilate(mask, None, iterations=2)
            
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            if contours:
                c = max(contours, key=cv2.contourArea)
                if cv2.contourArea(c) > 1000:
                    x, y, w, h = cv2.boundingRect(c)
                    
                    # DRAWING: Green box and label
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                    cv2.putText(frame, "Target Cube", (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                    rx, ry = get_real_world_cm(x + w//2, y + h//2)
                    x_buf.append(rx); y_buf.append(ry)
                    
                    # Display real world coords on screen
                    cv2.putText(frame, f"X:{rx} Y:{ry}", (x, y + h + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

                    if time.time() - last_send_time > SEND_INTERVAL:
                        ser.write(f"{rx},{ry}\n".encode())
                        last_send_time = time.time()

                    if ry <= 25.0 and abs(rx) < 2.5:
                        if len(x_buf) == x_buf.maxlen:
                            jitter = max(max(x_buf)-min(x_buf), max(y_buf)-min(y_buf))
                            if jitter < 2.0:
                                angles = solve_ik(ry, PICKUP_Z)
                                if angles:
                                    s, e = angles
                                    ser.write(f"A{s},{e}\n".encode())
                                    state = STATE_ROBOT_PICKING

        elif state == STATE_SEARCHING_BIN:
            results = model(frame, verbose=False)
            for r in results:
                for box in r.boxes:
                    cls = int(box.cls[0])
                    label = model.names[cls]
                    conf = float(box.conf[0])

                    if label in BIN_CLASSES and conf > 0.45:
                        x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
                        
                        # DRAWING: Blue box for Bin
                        cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 0, 0), 2)
                        cv2.putText(frame, f"Bin: {label}", (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
                      
                        rx, ry = get_real_world_cm(int((x1+x2)/2), int(y2))

                        if time.time() - last_send_time > SEND_INTERVAL:
                            ser.write(f"B{rx},{ry}\n".encode())
                            last_send_time = time.time()

                        if ry <= 22.0:
                            ser.write(b"RELEASE\n")
                            state = STATE_ROBOT_RELEASE

        elif state == STATE_MISSION_DONE:
            cv2.putText(frame, "MISSION COMPLETE", (50, 240), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 3)

        # 4. Display
        cv2.imshow("Robot Vision", frame)
        if cv2.waitKey(1) == ord('q'):
            break

finally:
    picam2.stop()
    ser.close()
    cv2.destroyAllWindows()