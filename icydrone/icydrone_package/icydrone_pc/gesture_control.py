# gesture_control.py
# PC side MediaPipe gesture controller for 6 gestures:
# UP, DOWN, LEFT, RIGHT, FRONT, BACK
# Sends commands over TCP to ESP32. Map and debounce implemented.

import cv2
import mediapipe as mp
import socket
import time
from collections import deque

# -------------- CONFIG --------------
ESP32_IP = input("ESP32 IP (e.g. 192.168.1.45): ").strip()
ESP32_PORT = 80
DEBOUNCE_FRAMES = 6
SEND_INTERVAL = 0.12
# degree offsets for pitch/roll commands sent to ESP32
ANGLE_STEP = 8.0
# -------------------------------------

# connect socket
sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.settimeout(5.0)
print("Connecting to ESP32...", ESP32_IP, ESP32_PORT)
sock.connect((ESP32_IP, ESP32_PORT))
print("Connected.")

mp_hands = mp.solutions.hands
mp_draw = mp.solutions.drawing_utils
hands = mp_hands.Hands(max_num_hands=1, min_detection_confidence=0.6, min_tracking_confidence=0.5)

cap = cv2.VideoCapture(0)
history = deque(maxlen=DEBOUNCE_FRAMES)
last_sent = 0
last_command = None

def classify_gesture(lm):
    # lm are normalized landmarks
    # count folded fingers (index/middle/ring/pinky)
    folded = 0
    finger_tips = [8, 12, 16, 20]
    finger_pips = [6, 10, 14, 18]
    for tip, pip in zip(finger_tips, finger_pips):
        if lm[tip].y > lm[pip].y:
            folded += 1

    # UP / DOWN
    if folded <= 1:
        return "UP"
    if folded >= 3:
        return "DOWN"

    # LEFT / RIGHT by lateral offset of index tip relative to wrist
    wrist_x = lm[0].x
    index_x = lm[8].x
    dx = index_x - wrist_x
    if dx < -0.07:
        return "LEFT"
    if dx > 0.07:
        return "RIGHT"

    # FRONT / BACK via z of index relative to wrist (finger closer to camera -> smaller z)
    z_index = lm[8].z
    z_wrist = lm[0].z
    if z_index < z_wrist - 0.18:
        return "FRONT"
    if z_index > z_wrist + 0.18:
        return "BACK"

    return "NONE"

def send_cmd(cmd):
    global last_sent, last_command
    now = time.time()
    if cmd and (cmd != last_command or (now - last_sent) > SEND_INTERVAL):
        try:
            sock.send((cmd + "\n").encode())
            # optional read ack
            sock.settimeout(0.1)
            try:
                ack = sock.recv(256).decode().strip()
                if ack:
                    print("ACK:", ack)
            except socket.timeout:
                pass
            sock.settimeout(5.0)
            last_sent = now
            last_command = cmd
            print("Sent:", cmd)
        except Exception as e:
            print("Send error:", e)
            return False
    return True

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            print("Camera unavailable")
            break

        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        res = hands.process(frame_rgb)
        gesture = "NONE"

        if res.multi_hand_landmarks:
            for handlm in res.multi_hand_landmarks:
                mp_draw.draw_landmarks(frame, handlm, mp_hands.HAND_CONNECTIONS)
                gesture = classify_gesture(handlm.landmark)

        history.append(gesture)
        if len(history) == DEBOUNCE_FRAMES:
            votes = {}
            for g in history:
                votes[g] = votes.get(g, 0) + 1
            best = max(votes, key=votes.get)
        else:
            best = gesture

        # Map to commands
        map_cmd = None
        if best == "UP":
            map_cmd = "THROT_UP"
        elif best == "DOWN":
            map_cmd = "THROT_DOWN"
        elif best == "LEFT":
            map_cmd = f"SETR {-ANGLE_STEP}"
        elif best == "RIGHT":
            map_cmd = f"SETR {ANGLE_STEP}"
        elif best == "FRONT":
            map_cmd = f"SETP {-ANGLE_STEP}"
        elif best == "BACK":
            map_cmd = f"SETP {ANGLE_STEP}"
        else:
            map_cmd = None

        if map_cmd:
            ok = send_cmd(map_cmd)
            if not ok:
                break

        cv2.putText(frame, f"Gesture: {best}", (10,30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0,255,0), 2)
        cv2.imshow("Gesture Control", frame)
        if cv2.waitKey(1) & 0xFF == 27:
            break

finally:
    try: sock.close()
    except: pass
    cap.release()
    cv2.destroyAllWindows()
    print("Exiting")
