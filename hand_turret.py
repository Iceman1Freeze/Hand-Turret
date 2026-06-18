"""
Hand Tracking Turret Controller (Instant Reaction Version)
========================================================
Controls the CrunchLabs IR Turret via serial using hand gestures.
Highly responsive, edge-triggered state changes with zero-latency.
"""

import cv2
import mediapipe as mp
import serial
import serial.tools.list_ports
import time
import argparse
import sys
import math
from collections import deque

# ──────────────────────────────────────────────
#  CONFIG
# ──────────────────────────────────────────────

# Dead zone: fraction of frame width/height where no command is sent (centre region)
# Reverted back to original 0.18 size!
DEAD_ZONE = 0.18

# Serial baud rate — must match Serial.begin() in the Arduino sketch
BAUD_RATE = 9600

# Smoothing: number of frames to average the aim point over.
# DECREASED to 1 to remove all mathematical delay. Immediate reaction!
SMOOTH_FRAMES = 1

# ──────────────────────────────────────────────
#  SERIAL PROTOCOL (State-Based)
# ──────────────────────────────────────────────
CMD_UP    = b'U'
CMD_DOWN  = b'D'
CMD_LEFT  = b'L'
CMD_RIGHT = b'R'
CMD_STOP  = b'S'
CMD_CENTER = b'C'  # Stop all motors immediately
CMD_FIRE  = b'F'  # Single shot command


# ──────────────────────────────────────────────
#  GEOMETRY HELPERS
# ──────────────────────────────────────────────

def dist(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)

def hand_scale(lm):
    return dist(lm[0], lm[9]) or 1e-6


# ──────────────────────────────────────────────
#  FINGER STATE HELPERS
# ──────────────────────────────────────────────

def finger_is_up(lm, tip_idx, pip_idx):
    return lm[tip_idx].y < lm[pip_idx].y

def finger_is_curled(lm, tip_idx, mcp_idx):
    return lm[tip_idx].y > lm[mcp_idx].y - 0.02

def thumb_is_extended(lm):
    scale = hand_scale(lm)
    tip_to_index_mcp = dist(lm[4], lm[5])
    ratio = tip_to_index_mcp / scale
    return ratio > 0.35


# ──────────────────────────────────────────────
#  GESTURE CLASSIFIER
# ──────────────────────────────────────────────

def get_gesture(lm):
    index_up  = finger_is_up(lm, 8,  6)
    middle_up = finger_is_up(lm, 12, 10)

    ring_down  = (not finger_is_up(lm, 16, 14)) and finger_is_curled(lm, 16, 13)
    pinky_down = (not finger_is_up(lm, 20, 18)) and finger_is_curled(lm, 20, 17)

    two_fingers = index_up and middle_up and ring_down and pinky_down

    if not two_fingers:
        return 'none'

    if thumb_is_extended(lm):
        return 'tracking'
    else:
        return 'fire'


# ──────────────────────────────────────────────
#  AIM POINT
# ──────────────────────────────────────────────

def get_palm_centre(lm):
    idxs = [0, 5, 9, 13, 17]
    x = sum(lm[i].x for i in idxs) / len(idxs)
    y = sum(lm[i].y for i in idxs) / len(idxs)
    return x, y


# ──────────────────────────────────────────────
#  DIRECTION MAPPER
# ──────────────────────────────────────────────

def get_direction(aim_x, aim_y, flip_x=False, flip_y=False):
    dx = aim_x - 0.5
    dy = aim_y - 0.5

    if flip_x: dx = -dx
    if flip_y: dy = -dy

    if abs(dx) >= abs(dy):
        if dx >  DEAD_ZONE:  return CMD_RIGHT
        if dx < -DEAD_ZONE:  return CMD_LEFT
    else:
        if dy >  DEAD_ZONE:  return CMD_DOWN
        if dy < -DEAD_ZONE:  return CMD_UP

    return CMD_STOP


# ──────────────────────────────────────────────
#  SERIAL PORT AUTO-DETECT
# ──────────────────────────────────────────────

def find_arduino_port():
    for p in serial.tools.list_ports.comports():
        desc = (p.description or '').lower()
        if any(k in desc for k in ('arduino', 'ch340', 'cp210', 'ftdi', 'usb serial')):
            return p.device
    return None


# ──────────────────────────────────────────────
#  MAIN LOOP
# ──────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description='Hand Tracking Turret Controller')
    parser.add_argument('--port',      type=str,  default=None)
    parser.add_argument('--baud',      type=int,  default=BAUD_RATE)
    parser.add_argument('--debug',     action='store_true')
    parser.add_argument('--no-serial', action='store_true')
    parser.add_argument('--flip-x',    action='store_true')
    parser.add_argument('--flip-y',    action='store_true')
    args = parser.parse_args()

    ser = None
    if not args.no_serial:
        port = args.port or find_arduino_port()
        if port is None:
            print("ERROR: Could not find Arduino.")
            sys.exit(1)
        try:
            ser = serial.Serial(port, args.baud, timeout=1)
            time.sleep(2)
            print(f"Connected to Arduino on {port} @ {args.baud} baud")
            
            # <--- ADD THESE 3 LINES: --->
            ser.write(CMD_CENTER)
            ser.flush()
            print("Turret centered and ready.")
            
        except serial.SerialException as e:
            print(f"ERROR opening serial port: {e}")
            sys.exit(1)

    mp_hands = mp.solutions.hands
    hands_detector = mp_hands.Hands(
        max_num_hands=1,
        min_detection_confidence=0.75,
        min_tracking_confidence=0.6,
    )
    draw      = mp.solutions.drawing_utils
    style_lm  = draw.DrawingSpec(color=(0, 255, 120), thickness=2, circle_radius=3)
    style_con = draw.DrawingSpec(color=(255, 255,  0), thickness=2)

    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("ERROR: Cannot open camera.")
        sys.exit(1)

    # Minimize camera buffering latency
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    aim_buf = deque(maxlen=SMOOTH_FRAMES)
    last_sent_cmd = CMD_STOP
    fire_triggered = False
    status_text   = "Show gesture to begin"
    status_color  = (200, 200, 200)

    print("Camera running. Ready for gestures. Press ESC to quit.")

    while True:
        success, frame = cap.read()
        if not success: break

        frame = cv2.flip(frame, 1)
        h, w  = frame.shape[:2]
        rgb   = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = hands_detector.process(rgb)

        cmd_to_send  = CMD_STOP
        gesture      = 'none'
        debug_thumb  = 0.0
        aim_x = aim_y = 0.5

        if results.multi_hand_landmarks:
            hand_lm = results.multi_hand_landmarks[0]
            draw.draw_landmarks(frame, hand_lm, mp_hands.HAND_CONNECTIONS, style_lm, style_con)

            lm      = hand_lm.landmark
            gesture = get_gesture(lm)

            if args.debug:
                scale = hand_scale(lm)
                debug_thumb = dist(lm[4], lm[5]) / scale

            if gesture == 'fire':
                if not fire_triggered:
                    cmd_to_send = CMD_FIRE
                    fire_triggered = True
                    status_text = "FIRE TRIGGERED"
                    status_color = (0, 0, 255)
                else:
                    cmd_to_send = CMD_STOP
                    status_text = "FIRE CHARGING"
                    status_color = (0, 100, 255)
                aim_buf.clear()

            elif gesture == 'tracking':
                fire_triggered = False

                px, py = get_palm_centre(lm)
                aim_buf.append((px, py))

                aim_x = sum(p[0] for p in aim_buf) / len(aim_buf)
                aim_y = sum(p[1] for p in aim_buf) / len(aim_buf)

                cmd_to_send = get_direction(aim_x, aim_y, flip_x=args.flip_x, flip_y=args.flip_y)
                
                status_color = (0, 255, 120) if cmd_to_send != CMD_STOP else (0, 220, 255)
                status_text = {
                    CMD_UP:    "TRACKING → UP",
                    CMD_DOWN:  "TRACKING → DOWN",
                    CMD_LEFT:  "TRACKING → LEFT",
                    CMD_RIGHT: "TRACKING → RIGHT",
                    CMD_STOP:  "TRACKING (HOLD)",
                }.get(cmd_to_send, "TRACKING")

                cx_px, cy_px = w // 2, h // 2
                dz_px = int(DEAD_ZONE * w)
                cv2.rectangle(frame, (cx_px - dz_px, cy_px - dz_px), (cx_px + dz_px, cy_px + dz_px), (0, 220, 255), 2)
                ax_px, ay_px = int(aim_x * w), int(aim_y * h)
                cv2.circle(frame, (ax_px, ay_px), 8, (0, 255, 255), -1)
                cv2.circle(frame, (ax_px, ay_px), 8, (0, 0, 0), 1)

            else:
                fire_triggered = False
                aim_buf.clear()
                cmd_to_send = CMD_STOP
                status_text  = "Gesture not recognised"
                status_color = (100, 100, 100)

        else:
            fire_triggered = False
            aim_buf.clear()
            cmd_to_send = CMD_STOP
            status_text  = "No hand detected"
            status_color = (80, 80, 80)

        # Immediate state sending
        if cmd_to_send != last_sent_cmd:
            if ser:
                try:
                    ser.write(cmd_to_send)
                    ser.flush()
                except serial.SerialException as e:
                    print(f"Serial write error: {e}")
            
            print(f"State transition: {last_sent_cmd.decode()} -> {cmd_to_send.decode()}")
            last_sent_cmd = cmd_to_send

        cv2.rectangle(frame, (0, 0), (w, 40), (30, 30, 30), -1)
        badge_col = {
            'tracking': (0, 180, 60),
            'fire':     (0, 0, 220),
            'none':     (60, 60, 60),
        }.get(gesture, (60, 60, 60))
        
        cv2.rectangle(frame, (0, 0), (130, 40), badge_col, -1)
        cv2.putText(frame, gesture.upper(), (8, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(frame, status_text, (140, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.60, status_color, 2)

        guide = [
            "Tracking: Index/Middle UP, Thumb OUT, Ring/Pinky CURL",
            "Fire: Fold thumb in. Release gesture or center hand to STOP.",
        ]
        for i, line in enumerate(guide):
            cv2.putText(frame, line, (10, h - 26 + i * 16), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (160, 160, 160), 1)

        cv2.imshow("Hand Turret Controller", frame)
        if cv2.waitKey(1) & 0xFF == 27:
            break

    print("Stopping turret and cleaning up...")
    if ser:
        try:
            ser.write(CMD_STOP)
            ser.close()
        except:
            pass
    cap.release()
    cv2.destroyAllWindows()
    hands_detector.close()

if __name__ == "__main__":
    main()
