from picamera2 import Picamera2
import cv2
import numpy as np
import time
import serial
from collections import deque
from ultralytics import YOLO

# ================= SERIAL =================
ser = serial.Serial('/dev/ttyACM0', 9600, timeout=0.5)
time.sleep(2)
ser.reset_input_buffer()
print("[SERIAL] Connected")

# ================= YOLO =================
model = YOLO('/home/sakshi/rpi_detection_cube_bin/yolov8n.pt')
print("[YOLO] Loaded")

# ================= CONSTANTS =================
L1, L2, L3, LG = 14.0, 12.0, 12.0, 3.0
PICKUP_Z = 5.0

CUBE_STOP_Y = 25.0
CUBE_ACTION_Y = 26.0
CUBE_X_TOL = 2.5
CUBE_JITTER_MAX = 2.5
CUBE_AREA_MIN = 1500

BIN_STOP_Y = 22.0
BIN_ACTION_Y = 35.0
BIN_CLASSES = ['cup','bowl','basket','box','handbag','vase']

SEND_INTERVAL = 0.08

LOWER_PINK = np.array([135,120,130])
UPPER_PINK = np.array([180,255,255])

# ================= HOMOGRAPHY =================
PIXEL_POINTS = np.array([[383,616],[83,586],[98,494],[348,523]], dtype="float32")
WORLD_POINTS = np.array([[-5,20],[0,20],[0,25],[-5,25]], dtype="float32")
H,_ = cv2.findHomography(PIXEL_POINTS, WORLD_POINTS)

def get_real_world_cm(px,py):
    pt = np.array([px,py,1],dtype="float32")
    t = H.dot(pt)
    return round(t[0]/t[2],2), round(t[1]/t[2],2)

# ================= IK =================
def solve_ik(tx,tz):
    target_x = tx - LG
    target_z = tz - L1

    S = np.sqrt(target_x**2 + target_z**2)
    if S > (L2+L3) or S < abs(L2-L3) or tx < 0:
        return None

    cos_q3 = (target_x**2 + target_z**2 - L2**2 - L3**2)/(2*L2*L3)
    q3 = np.arccos(np.clip(cos_q3,-1,1))

    alpha = np.arctan2(target_z,target_x)
    beta = np.arccos(np.clip((L2**2 + S**2 - L3**2)/(2*L2*S),-1,1))
    q2 = alpha + beta

    if np.isnan(q2) or np.isnan(q3):
        return None

    q2_deg = np.degrees(q2)
    q3_deg = np.degrees(q3) + 60

    # 🔒 HARD LIMITS (protect servos)
    q2_deg = max(30, min(160, q2_deg))
    q3_deg = max(60, min(200, q3_deg))

    return round(q2_deg,1), round(q3_deg,1)

# ================= CAMERA =================
picam2 = Picamera2()
picam2.configure(picam2.create_preview_configuration(main={"size":(640,480)}))
picam2.start()
time.sleep(1)

# ================= STATES =================
STATE_SEARCHING_CUBE=0
STATE_PICKING_CUBE=1
STATE_SEARCHING_BIN=2
STATE_RELEASING_CUBE=3
STATE_DONE=4

state=STATE_SEARCHING_CUBE

x_buf=deque(maxlen=5)
y_buf=deque(maxlen=5)
bin_conf_buf=deque(maxlen=5)

last_send=0
release_sent=False

last_rx, last_ry = 0, 0

# ================= MAIN LOOP =================
while True:

    frame=picam2.capture_array()
    frame=cv2.cvtColor(frame,cv2.COLOR_RGBA2BGR)
    frame=cv2.rotate(frame,cv2.ROTATE_90_CLOCKWISE)

    # ================= SERIAL RX =================
    while ser.in_waiting:
        line=ser.readline().decode(errors='ignore').strip()
        if line:
            print("[SERIAL RX]",line)

        if "DONE" in line:
            if state==STATE_PICKING_CUBE:
                print("[STATE] Pick complete")
                ser.write(b"RESUME\n")
                state=STATE_SEARCHING_BIN

            elif state==STATE_RELEASING_CUBE:
                print("[STATE] Mission complete")
                ser.write(b"STOP\n")
                state=STATE_DONE

    if state==STATE_DONE:
        cv2.imshow("frame",frame)
        if cv2.waitKey(1)==ord('q'): break
        continue

    if state in (STATE_PICKING_CUBE, STATE_RELEASING_CUBE):
        cv2.imshow("frame",frame)
        if cv2.waitKey(1)==ord('q'): break
        continue

    # ================= CUBE =================
    if state==STATE_SEARCHING_CUBE:

        hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)
        mask=cv2.inRange(hsv,LOWER_PINK,UPPER_PINK)

        contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)

        if contours:
            c=max(contours,key=cv2.contourArea)

            if cv2.contourArea(c)>CUBE_AREA_MIN:

                x,y,w,h=cv2.boundingRect(c)
                cx,cy=x+w//2,y+h//2

                rx,ry=get_real_world_cm(cx,cy)
                print(f"[VISION] X={rx} Y={ry}")

                x_buf.append(rx)
                y_buf.append(ry)

                # 🔹 Controlled steering updates
                if ry<=CUBE_ACTION_Y:
                    if abs(rx-last_rx)>0.5 or abs(ry-last_ry)>0.5:
                        if time.time()-last_send>SEND_INTERVAL:
                            ser.write(f"{rx},{ry}\n".encode())
                            last_send=time.time()
                            last_rx, last_ry = rx, ry

                # 🔥 PICK TRIGGER
                if ry<=CUBE_STOP_Y and len(x_buf)>=3 and abs(rx)<CUBE_X_TOL:

                    jitter=max(max(x_buf)-min(x_buf), max(y_buf)-min(y_buf))
                    print("[JITTER]",jitter)

                    if jitter<CUBE_JITTER_MAX:

                        avg_x=sum(x_buf)/len(x_buf)

                        # ✅ CORRECT AXIS
                        target_x=abs(avg_x)+3

                        angles=solve_ik(target_x,PICKUP_Z)

                        if angles:
                            s,e=angles

                            # 🔒 final safety check
                            if 30<=s<=160 and 60<=e<=200:
                                print("[IK] Sending:",angles)
                                ser.write(f"A{s},{e}\n".encode())
                                state=STATE_PICKING_CUBE
                            else:
                                print("[IK] ❌ rejected:",angles)

    # ================= BIN =================
    elif state==STATE_SEARCHING_BIN:

        results=model(frame,verbose=False)
        detected=False

        for r in results:
            for box in r.boxes:
                cls=int(box.cls[0])
                label=model.names[cls]
                conf=float(box.conf[0])

                if label in BIN_CLASSES and conf>0.45:

                    x1,y1,x2,y2=box.xyxy[0].cpu().numpy()
                    cx=int((x1+x2)/2)
                    cy=int(y2)

                    rx,ry=get_real_world_cm(cx,cy)

                    detected=True
                    bin_conf_buf.append(1)

                    if ry<=BIN_ACTION_Y:
                        if time.time()-last_send>SEND_INTERVAL:
                            ser.write(f"B{rx},{ry}\n".encode())
                            last_send=time.time()

                    if ry<=BIN_STOP_Y and sum(bin_conf_buf)>=3 and not release_sent:
                        print("[BIN] RELEASE TRIGGERED")
                        ser.write(b"RELEASE\n")
                        release_sent=True
                        state=STATE_RELEASING_CUBE

        # 🔥 safer fallback
        if not detected:
            bin_conf_buf.append(0)

            if len(bin_conf_buf)>=5 and sum(bin_conf_buf)<=1 and ry<20:
                print("[FALLBACK] CLOSE BIN → RELEASE")
                ser.write(b"RELEASE\n")
                state=STATE_RELEASING_CUBE

    cv2.imshow("frame",frame)

    if cv2.waitKey(1)==ord('q'):
        break

picam2.stop()
ser.close()
cv2.destroyAllWindows()