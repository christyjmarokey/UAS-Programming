#!/usr/init/env python3
# -*- coding: utf-8 -*-
"""
Tello EDU Control & Telemetry App — Practice 1: Tello Dance with Mission Pads

Controls:
  t          Takeoff + climb to hover altitude
  u          Land normally
  o          Run autonomous mission-pad dance
  y          Toggle YOLO display (disabled in this build)
  TAB        Switch front / downward camera
  SPACE      EMERGENCY stop (kills motors — use only for runaway drone)
  ESC        Exit program

  Arrow keys  strafe forward/back, left/right
  w / s       up / down
  a / d       yaw left / right

YOLO is fully disabled (model = None) to keep the video feed smooth.
Airplane auto-land is therefore inactive — it requires YOLO to be enabled.
"""

import socket
import threading
import time
import cv2
from pynput import keyboard

# ---- YOLO disabled ----
# To re-enable: uncomment the two lines below, then delete "model = None".
# from ultralytics import YOLO
# model = YOLO('yolo26n.pt')
model = None
yolo_enabled = False


# ---- UDP sockets ----
cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
cmd_sock.bind(('', 9001))
cmd_port = 8889
tello_address = ('192.168.10.1', cmd_port)

SPEED = 40
current_velocities = [0, 0, 0, 0]
landing_triggered = False

# ---- Telemetry / UI state ----
battery_val = "N/A"
temp_val = "N/A"
height_val = "N/A"
pad_id = "-1"
pos_info = "x:0, y:0, z:0"
current_camera = "Forward"

# ---- Response / rc gating ----
last_response = "ok"
response_event = threading.Event()
rc_paused = threading.Event()


# ---------------------------------------------------------------
# Background listeners
# ---------------------------------------------------------------
def on_receive_response(sock):
    """Listen for command replies on UDP port 9001."""
    global last_response
    while True:
        try:
            data, _ = sock.recvfrom(1024)
            last_response = data.decode(encoding='utf-8').strip()
            print(f'\nResponse: {last_response}')
            response_event.set()
        except Exception:
            print('\nExit command socket...\n')
            break


def parse_tello_state(state_data):
    """Parse Tello EDU state packet (UDP 8890) into globals."""
    global battery_val, temp_val, height_val, pad_id, pos_info
    try:
        items = state_data.split(';')
        state_dict = {}
        for item in items:
            if ':' in item:
                k, v = item.split(':', 1)
                state_dict[k.strip()] = v.strip()

        if 'bat' in state_dict:
            battery_val = state_dict['bat']
        if 'temph' in state_dict:
            temp_val = state_dict['temph']
        elif 'templ' in state_dict:
            temp_val = state_dict['templ']
        if 'h' in state_dict:
            height_val = state_dict['h']
        if 'mid' in state_dict:
            pad_id = state_dict['mid']

        x = state_dict.get('x', '0')
        y = state_dict.get('y', '0')
        z = state_dict.get('z', '0')
        pos_info = f"x:{x}, y:{y}, z:{z}"
    except Exception:
        pass


def on_receive_state():
    """Telemetry listener thread (UDP 8890)."""
    state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    state_sock.bind(('', 8890))
    while True:
        try:
            data, _ = state_sock.recvfrom(1024)
            parse_tello_state(data.decode(encoding='utf-8').strip())
        except Exception:
            break


# ---------------------------------------------------------------
# Command senders
# ---------------------------------------------------------------
def send_command(msg, wait=0.05):
    """Fire-and-forget. For rc / mon / moff / downvision / emergency."""
    cmd_sock.sendto(msg.encode(), tello_address)
    time.sleep(wait)


def send_and_wait(msg, timeout=7.0):
    """Send a discrete command and block until ok/error.
    Pauses rc output so Tello will accept go/curve/jump/up."""
    rc_paused.set()
    time.sleep(0.15)             # let any in-flight rc packet land
    try:
        response_event.clear()
        cmd_sock.sendto(msg.encode(), tello_address)
        if response_event.wait(timeout):
            return last_response
        print(f"!!! No response to '{msg}' within {timeout}s")
        return None
    finally:
        rc_paused.clear()


# ---------------------------------------------------------------
# RC loop (20 Hz)
# ---------------------------------------------------------------
in_dance = False
in_mission = False
mission_interrupted = False


def rc_loop():
    """Send the current velocity at 20 Hz."""
    while True:
        if not rc_paused.is_set() and not in_dance and not landing_triggered:
            try:
                msg = (f"rc {current_velocities[0]} {current_velocities[1]} "
                       f"{current_velocities[2]} {current_velocities[3]}")
                cmd_sock.sendto(msg.encode(), tello_address)
            except OSError:
                break
        time.sleep(0.05)


# ---------------------------------------------------------------
# Autonomous dance — go ×4, curve ×2, jump ×2, all on Pad 1
# ---------------------------------------------------------------
def drone_dance_motion():
    """Autonomous mission-pad dance. Uses each mid command twice."""
    global current_velocities, in_dance, current_camera, pad_id
    print("\n--- Starting Autonomous Tello EDU Mission Pad Dance ---")

    in_dance = True
    current_velocities = [0, 0, 0, 0]
    send_command('rc 0 0 0 0')
    time.sleep(0.5)

    # Make sure downward camera + pad monitoring are on
    send_command('downvision 1')
    current_camera = "Downward"
    time.sleep(1.0)
    send_command('mon')
    time.sleep(2.0)

    try:
        def wait_for_pad(target="1", timeout=10.0):
            print(f"Waiting for Mission Pad {target} to be detected...")
            start = time.time()
            while time.time() - start < timeout:
                if str(pad_id) == str(target):
                    print(f"-> Pad {target} locked!")
                    return True
                time.sleep(0.2)
            print(f"-> Timeout waiting for Pad {target}, skipping step...")
            return False

        # ---- go #1 ----
        print("Dance Step 1: recenter on Pad 1")
        if wait_for_pad("1"):
            send_and_wait('go 0 0 120 20 m1', timeout=10)
            time.sleep(1.5)

        # ---- curve #1 ----
        print("Dance Step 2: curve from Pad 1 to Pad 2")
        if wait_for_pad("1"):
            send_and_wait('curve 25 100 120 50 0 120 20 m1', timeout=15)
            time.sleep(3.0)

        # ---- go #2: settle over Pad 2 (NOT midpoint) ----
        print("Dance Step 3: recenter on Pad 2")
        if wait_for_pad("2"):
            send_and_wait('go 0 0 120 20 m2', timeout=10)
            time.sleep(2.0)

        # ---- jump #1: dual-mid from over Pad 2 ----
        print("Dance Step 4: JUMP on Pad 2")
        if wait_for_pad("2"):
            rc_paused.set()
            time.sleep(0.15)
            cmd_sock.sendto(b'jump 0 0 130 30 90 m1 m2', tello_address)
            time.sleep(3.0)                     # brief wait — fail fast
            rc_paused.clear()

        # ---- curve #2 ----
        print("Dance Step 5: curve from Pad 2 to Pad 1")
        if wait_for_pad("2"):
            send_and_wait('curve -25 100 120 -50 0 120 20 m2', timeout=15)
            time.sleep(3.0)

        # ---- go #3: settle over Pad 1 ----
        print("Dance Step 6: recenter on Pad 1")
        if wait_for_pad("1"):
            send_and_wait('go 0 0 120 20 m1', timeout=10)
            time.sleep(2.0)

        # ---- jump #2: dual-mid from over Pad 1 ----
        print("Dance Step 7: JUMP on Pad 1")
        if wait_for_pad("1"):
            rc_paused.set()
            time.sleep(0.15)
            cmd_sock.sendto(b'jump 0 0 130 30 -90 m1 m2', tello_address)
            time.sleep(3.0)
            rc_paused.clear()
        
    finally:
        current_velocities = [0, 0, 0, 0]
        send_command("rc 0 0 0 0")
        time.sleep(0.3)
        in_dance = False
        print("\n--- Dance Completed Successfully ---")


def trigger_emergency():
    """Kill motors immediately. Safe to call from any thread."""
    global current_velocities, landing_triggered
    print("\n!!! EMERGENCY CUTOFF — MOTORS STOPPED !!!")
    current_velocities = [0, 0, 0, 0]
    landing_triggered = True          # suppress rc_loop from this moment
    rc_paused.set()
    for _ in range(3):                # send 3× since UDP can drop
        cmd_sock.sendto(b'emergency', tello_address)
        time.sleep(0.05)

def handle_target_detected():
    """Hover over detected pad, then land."""
    global current_velocities, landing_triggered
    target = pad_id
    print(f"\n>>> TARGET DETECTED: Pad {target} <<<")
    print(f">>> Hovering and descending to land...")

    current_velocities = [0, 0, 0, 0]
    send_command('rc 0 0 0 0')
    time.sleep(1.0)

    print(f"Descending over Pad {target}...")
    send_and_wait(f'go 0 0 80 20 m{target}', timeout=15)
    time.sleep(2.0)

    print("Landing on target...")
    landing_triggered = True
    send_and_wait('land', timeout=25)


def search_and_rescue_mission():
    """Lawnmower search. Lands on any non-home pad detected."""
    global in_mission, mission_interrupted, current_velocities, landing_triggered
    print("\n--- Starting Search & Rescue Mission ---")
    in_mission = True
    mission_interrupted = False
    current_velocities = [0, 0, 0, 0]

    SEARCH_SPEED = 30          # cm/s
    STRIP_TIME = 5.0           # ~150 cm per strip
    STEP_TIME = 1.5            # ~45 cm between strips (tighter overlap)

    def wait_or_interrupt(duration):
        """Run for `duration` s, checking for target/interrupt every 100 ms."""
        end = time.time() + duration
        confirm = 0
        while time.time() < end:
            if mission_interrupted or landing_triggered:
                return 'interrupted'
            if pad_id != "-1":
                confirm += 1
                if confirm >= 3:       # 300 ms of stable detection
                    return 'target'
            else:
                confirm = 0
            time.sleep(0.1)
        return 'complete'

    def fly(idx, value, duration):
        current_velocities[idx] = value
        r = wait_or_interrupt(duration)
        if r != 'interrupted':
            current_velocities[idx] = 0
        return r

    try:
        print("Climbing to 150 cm...")
        send_and_wait('up 50', timeout=10)
        time.sleep(1.0)

        for strip in range(4):
            if mission_interrupted or landing_triggered:
                print(">>> Mission stopped by user")
                return

            fwd = SEARCH_SPEED if strip % 2 == 0 else -SEARCH_SPEED
            print(f"Strip {strip+1}/4: flying {'forward' if fwd > 0 else 'backward'}")

            r = fly(1, fwd, STRIP_TIME)               # 1 = pitch (forward/back)
            if r == 'target':
                handle_target_detected(); return
            if r == 'interrupted':
                print(">>> Manual override — search paused")
                return

            if strip < 3:
                print("Stepping right...")
                r = fly(0, SEARCH_SPEED, STEP_TIME)  # 0 = left/right rc channel
                if r == 'target':
                    handle_target_detected(); return
                if r == 'interrupted':
                    print(">>> Manual override — search paused")
                    return

        print(">>> Search complete — no target detected")
    finally:
        current_velocities = [0, 0, 0, 0]
        send_command('rc 0 0 0 0')
        in_mission = False
        
# ---------------------------------------------------------------
# Keyboard handlers
# ---------------------------------------------------------------

def on_press(key):
    global current_velocities, yolo_enabled, current_camera, in_dance
    global in_mission, mission_interrupted

    # SPACE always works
    if key == keyboard.Key.space:
        current_velocities = [0, 0, 0, 0]
        send_command('emergency')
        print("\n!!! EMERGENCY !!!")
        return

    if in_mission:
        if key == keyboard.Key.tab:
            pass  # allow camera switch
        elif hasattr(key, 'char') and key.char in ('u', 'y'):
            pass  # allow land + YOLO toggle
        elif (key in (keyboard.Key.left, keyboard.Key.right,
                      keyboard.Key.up, keyboard.Key.down)
                or (hasattr(key, 'char') and key.char in 'wasd')):
            mission_interrupted = True
            print("\n>>> Manual override — mission paused <<<\n")
        else:
            return

    if in_dance or landing_triggered:
        return

    try:
        if hasattr(key, 'char') and key.char == 't':
            send_and_wait('takeoff', timeout=15)
            return

        if hasattr(key, 'char') and key.char == 'u':
            current_velocities = [0, 0, 0, 0]
            send_and_wait('land', timeout=15)
            return

        if hasattr(key, 'char') and key.char == 'o':
            threading.Thread(target=drone_dance_motion, daemon=True).start()
            return
        if hasattr(key, 'char') and key.char == 'g':
            if in_mission:
                print("\n>>> Search already running <<<\n")
                return
            if height_val == "N/A" or float(height_val) < 20:
                print("\n>>> Take off first (press 't') before starting search <<<\n")
                return
            threading.Thread(target=search_and_rescue_mission,
                             daemon=True).start()
            return

        if hasattr(key, 'char') and key.char == 'y':
            if model is None:
                print("\n>>> YOLO model is disabled in code — nothing to toggle <<<\n")
                return
            yolo_enabled = not yolo_enabled
            print(f"\n>>> YOLO Visual Display "
                  f"{'ENABLED' if yolo_enabled else 'DISABLED'} <<<\n")
            return

        if key == keyboard.Key.tab:
            if current_camera == "Forward":
                send_command('downvision 1')
                current_camera = "Downward"
                print("\n>>> Switched to Downward Camera <<<\n")
            else:
                send_command('downvision 0')
                current_camera = "Forward"
                print("\n>>> Switched to Forward Camera <<<\n")
            return

        # Continuous controls — rc_loop does the actual sending
        if   key == keyboard.Key.left:  current_velocities[0] = -SPEED
        elif key == keyboard.Key.right: current_velocities[0] =  SPEED
        elif key == keyboard.Key.up:    current_velocities[1] =  SPEED
        elif key == keyboard.Key.down:  current_velocities[1] = -SPEED
        elif hasattr(key, 'char') and key.char == 'w': current_velocities[2] =  SPEED
        elif hasattr(key, 'char') and key.char == 's': current_velocities[2] = -SPEED
        elif hasattr(key, 'char') and key.char == 'a': current_velocities[3] = -SPEED
        elif hasattr(key, 'char') and key.char == 'd': current_velocities[3] =  SPEED

    except Exception as e:
        print(f"Error handling key press: {e}")


def on_release(key):
    global current_velocities

    # ESC always works, even during a dance or after an auto-land trigger
    if key == keyboard.Key.esc:
        print("ESC pressed, closing controller...")
        return False

    if in_dance or landing_triggered:
        return

    if   key in (keyboard.Key.left, keyboard.Key.right): current_velocities[0] = 0
    elif key in (keyboard.Key.up,   keyboard.Key.down):  current_velocities[1] = 0
    elif hasattr(key, 'char') and key.char in ('w', 's'): current_velocities[2] = 0
    elif hasattr(key, 'char') and key.char in ('a', 'd'): current_velocities[3] = 0


# ---------------------------------------------------------------
# Startup
# ---------------------------------------------------------------
threading.Thread(target=on_receive_response, args=(cmd_sock,), daemon=True).start()
threading.Thread(target=on_receive_state, daemon=True).start()
threading.Thread(target=rc_loop, daemon=True).start()

print("Initializing Tello EDU SDK mode...")
send_and_wait('command', timeout=5)
send_command('downvision 1')
time.sleep(0.3)
current_camera = "Downward"
send_command('mon')
time.sleep(0.3)

print("Requesting video stream...")
send_and_wait('streamon', timeout=5)
time.sleep(3.0)

print("Connecting to video stream...")
time.sleep(3.0)
cap = cv2.VideoCapture(
    "udp://@192.168.10.2:11111?overrun_nonfatal=1&fifo_size=5000000",
    cv2.CAP_FFMPEG
)

print("\n--- Live Controller Ready ---")
print("Press 't' to Takeoff & Stabilize Height | Press 'u' to Land")
print("Press 'o' to Run Drone Dance            | Press 'y' to Toggle YOLO Display")
print("Press 'TAB' to Switch Camera            | Press 'SPACEBAR' for EMERGENCY")
print("Press 'ESC' to Exit Application")
print("-------------------------------\n")

listener = keyboard.Listener(on_press=on_press, on_release=on_release)
listener.start()

frame_count = 0
detections = []

fps = 0.0
prev_time = time.time()


# ---------------------------------------------------------------
# Main video loop
# ---------------------------------------------------------------
while True:
    received, frame = cap.read()
    if not received or frame is None:
        time.sleep(0.01)
        continue

    curr_time = time.time()
    time_diff = curr_time - prev_time
    if time_diff > 0:
        fps = 1.0 / time_diff
    prev_time = curr_time

    frame_count += 1

    # YOLO inference (only when model present and flag on)
    if yolo_enabled and model is not None and frame_count % 10 == 0:
        small_frame = cv2.resize(frame, (480, 360))
        results = model(small_frame, verbose=False)
        detections = results[0].boxes.data
    elif not yolo_enabled or model is None:
        detections = []

    for detection in detections:
        x1, y1, x2, y2, confidence, class_id = detection.tolist()
        class_name = model.names[int(class_id)]

        h, w, _ = frame.shape
        scale_x = w / 480.0
        scale_y = h / 360.0

        ox1 = int(x1 * scale_x); oy1 = int(y1 * scale_y)
        ox2 = int(x2 * scale_x); oy2 = int(y2 * scale_y)

        if class_name == 'airplane' and confidence > 0.50 and not landing_triggered:
            print(f"\nAIRPLANE DETECTED ({confidence * 100:.1f}%) — landing...")
            landing_triggered = True
            current_velocities = [0, 0, 0, 0]
            threading.Thread(
                target=lambda: send_and_wait('land', timeout=15),
                daemon=True
            ).start()

        if yolo_enabled:
            label = f"{class_name} ({confidence:.2f})"
            cv2.rectangle(frame, (ox1, oy1), (ox2, oy2), (0, 255, 0), 2)
            cv2.putText(frame, label, (ox1, max(oy1 - 10, 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    # --- UI overlays ---
    top_text = (f"FPS: {fps:.1f} | Cam: {current_camera} | "
                f"Pos: {pos_info} | Pad: {pad_id}")
    cv2.putText(frame, top_text, (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

    height_frame, _, _ = frame.shape
    footer_text = (f"Bat: {battery_val}% | Temp: {temp_val}C | "
                   f"Height: {height_val}cm")
    cv2.putText(frame, footer_text, (10, height_frame - 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

    cv2.imshow('Tello EDU Control & Telemetry App', frame)

    if cv2.waitKey(1) & 0xFF == 27 or not listener.running:
        break


# ---------------------------------------------------------------
# Cleanup
# ---------------------------------------------------------------
print("Cleaning up resources...")
listener.stop()
cap.release()
cv2.destroyAllWindows()
cmd_sock.close()
print("Program safely exited.")