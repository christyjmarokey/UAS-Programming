
import socket
from pynput import keyboard
import threading
import time
import cv2
import numpy as np
from ultralytics import YOLO
import math

cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
cmd_sock.bind(('', 9001))
cmd_port = 8889
tello_address = ('192.168.10.1', cmd_port)

SPEED = 40

current_velocities = [0, 0, 0, 0]

# --- YOLO object detection ---
model = YOLO('yolo26n.pt')      # use your actual weights filename
yolo_enabled = False

# --- Safety: auto-land on "airplane" detection ---
# --- Safety: auto-land on "airplane" detection ---
AIRPLANE_CONF_THRESHOLD = 0.50   # 50%
landing_triggered = False        # so we only send 'land' once



# --- HUD telemetry ---
# --- HUD telemetry ---
telemetry = {
    'battery': 0,
    'temp': 0,
    'height': 0,
    'pitch': 0,
    'roll': 0,
    'yaw': 0,
    'fps': 0.0,
    'tab': 'MANUAL',
    'pad_id': -1,        # -1 = no pad, 1..8 = pad ID, -2 = detection off
    'pad_x': 0,
    'pad_y': 0,
    'pad_z': 0,
}

# --- Camera switching (Tello EDU only) ---
downvision_enabled = False       # False = front cam, True = downward cam
camera_switch_requested = False  # set by TAB handler, consumed in main loop
orbit_in_progress = False

# --- State stream (port 8890): carries mission-pad telemetry ---
state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
state_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)  # avoid "address already in use"
state_sock.bind(('', 8890))

last_query = None   # which telemetry query we most recently sent

def telemetry_worker():
    global last_query
    while True:
        if orbit_in_progress:
            time.sleep(0.5)   # yield the command channel to the orbit loop
            continue
        last_query = 'battery'
        send_command('battery?')
        time.sleep(0.25)
        last_query = 'height'
        send_command('height?')
        time.sleep(0.25)
        last_query = 'attitude'
        send_command('attitude?')
        time.sleep(0.25)
        last_query = 'temp'
        send_command('temp?')
        time.sleep(0.25)
        
def on_receive_response(sock):
    global last_query
    while True:
        try:
            data, server = sock.recvfrom(1024)
            msg = data.decode(encoding='utf-8').strip()
            print('\nResponse:', msg)

            # --- Parse telemetry replies based on which query was sent ---
            try:
                if last_query == 'battery':
                    telemetry['battery'] = int(msg)
                elif last_query == 'height':
                    telemetry['height'] = int(msg.rstrip('dm'))   # "0dm" → 0
                elif last_query == 'temp':
                    telemetry['temp'] = int(msg.split('~')[0].rstrip('C'))
                elif last_query == 'attitude' and msg.startswith('pitch:'):
                    kv = dict(p.split(':') for p in msg.strip(';').split(';') if ':' in p)
                    telemetry['pitch'] = int(kv.get('pitch', 0))
                    telemetry['roll']  = int(kv.get('roll', 0))
                    telemetry['yaw']   = int(kv.get('yaw', 0))
            except (ValueError, IndexError):
                pass
        except Exception:  
            print('\nExit socket...\n')
            break

def send_command(msg):
    if not msg.startswith('rc'):
        print(f'Sending Command: {msg}')
    try:
        cmd_sock.sendto(msg.encode(encoding='utf-8'), tello_address)
    except Exception as e:
        print(f"Failed to send command: {e}")

def orbit_motion(radius_cm=30, angular_speed_deg=30, direction='ccw'):
    """
    Orbit around a fixed point at radius_cm, keeping the camera pointed at
    the center and maintaining the current altitude.

    The orbit ends when the drone has actually rotated 360° (tracked from
    the 10 Hz state stream), NOT after a fixed time. This handles the fact
    that Tello achieves only ~50% of the commanded yaw rate at very low
    strafe speeds.
    """
    global orbit_in_progress

    omega_rad = angular_speed_deg * math.pi / 180.0
    strafe_speed = omega_rad * radius_cm  # cm/s

    if direction.lower() == 'ccw':
        strafe_rc = int(round(strafe_speed))          # strafe right
        yaw_rc    = -int(round(angular_speed_deg))    # yaw left
    elif direction.lower() == 'cw':
        strafe_rc = -int(round(strafe_speed))         # strafe left
        yaw_rc    = int(round(angular_speed_deg))     # yaw right
    else:
        print("Invalid direction. Use 'cw' or 'ccw'.")
        return

    telemetry['tab'] = 'ORBIT'
    print(f"\n---> Starting orbit: radius={radius_cm}cm, direction={direction.upper()}")
    print(f"    commanded: rc {strafe_rc} 0 0 {yaw_rc}")
    print(f"    (will stop when yaw delta reaches 360°, timeout 60s)")

    orbit_in_progress = True
    try:
        total_rotation = 0.0
        last_yaw = telemetry['yaw']
        start = time.time()
        MAX_TIME = 60.0
        TARGET = 360.0

        while abs(total_rotation) < TARGET and (time.time() - start) < MAX_TIME:
            send_command(f'rc {strafe_rc} 0 0 {yaw_rc}')

            current_yaw = telemetry['yaw']
            delta = current_yaw - last_yaw
            # Handle ±180° wraparound in the yaw value
            if delta > 180:  delta -= 360
            elif delta < -180: delta += 360
            total_rotation += delta
            last_yaw = current_yaw

            time.sleep(0.1)
    finally:
        send_command('rc 0 0 0 0')
        orbit_in_progress = False
        telemetry['tab'] = 'MANUAL'

    elapsed = time.time() - start
    print(f"---> Orbit done. Total rotation: {total_rotation:.0f}° "
          f"in {elapsed:.1f}s (average {abs(total_rotation) / elapsed:.1f}°/s)\n")
    
def switch_camera():
    global cap
    if telemetry['height'] > 10: # 10 cm threshold to be safe
        print("\n!!! SAFETY: Camera switch aborted. Drone is flying. Land first. !!!")
    return
    print(f"\n--- Switching to {'DOWNWARD' if downvision_enabled else 'FRONT'} camera ---")
    send_command(f"downvision {1 if downvision_enabled else 0}")
    time.sleep(2.0)
    telemetry['tab'] = 'DOWN' if downvision_enabled else 'MANUAL'
    print(f"--- Camera: {'DOWNWARD' if downvision_enabled else 'FRONT'} ---\n")

def state_worker():
    """Read Tello's telemetry broadcast on UDP 8890 (carries mission-pad info)."""
    while True:
        try:
            data, _ = state_sock.recvfrom(2048)
            msg = data.decode('utf-8', errors='ignore')
            kv = {}
            for field in msg.strip(';').split(';'):
                if ':' in field:
                    k, v = field.split(':', 1)
                    kv[k] = v
            if 'mid' in kv: telemetry['pad_id'] = int(kv['mid'])
            if 'x'   in kv: telemetry['pad_x']  = int(kv['x'])
            if 'y'   in kv: telemetry['pad_y']  = int(kv['y'])
            if 'z'   in kv: telemetry['pad_z']  = int(kv['z'])
            if 'yaw' in kv: telemetry['yaw']    = int(kv['yaw']) 
        except Exception:
            pass

def on_press(key):
    global current_velocities
    try:
        if hasattr(key, 'char') and key.char == 't':
            send_command('takeoff')
            return
        if hasattr(key, 'char') and key.char == 'u':
            send_command('land')
            return
        
        if hasattr(key, 'char') and key.char == 'o':
            orbit_thread = threading.Thread(
                target=orbit_motion,
                args=(30, 30, 'ccw'),   # radius_cm, angular_speed_deg, direction
                daemon=True
            )
            orbit_thread.start()
            return
        
        if key == keyboard.Key.space:
            print("\n!!! EMERGENCY STOP TRIGGERED !!!")
            send_command('emergency')
            return

        if key == keyboard.Key.left:
            current_velocities[0] = -SPEED
        elif key == keyboard.Key.right:
            current_velocities[0] = SPEED

        elif key == keyboard.Key.up:
            current_velocities[1] = SPEED
        elif key == keyboard.Key.down:
            current_velocities[1] = -SPEED
        
        elif hasattr(key, 'char') and key.char == 'w':
            current_velocities[2] = SPEED
        elif hasattr(key, 'char') and key.char == 's':
            current_velocities[2] = -SPEED
            
        elif hasattr(key, 'char') and key.char == 'a':
            current_velocities[3] = -SPEED
        elif hasattr(key, 'char') and key.char == 'd':
            current_velocities[3] = SPEED

        send_command(f"rc {current_velocities[0]} {current_velocities[1]} {current_velocities[2]} {current_velocities[3]}")

    except Exception as e:
        print(f"Error handling key press: {e}")
            
def on_release(key):
    global current_velocities, yolo_enabled, landing_triggered
    global downvision_enabled, camera_switch_requested
    
    # --- NEW: toggle YOLO with 'y' (does NOT affect any other key) ---
    if hasattr(key, 'char') and key.char == 'y':
        yolo_enabled = not yolo_enabled
        telemetry['tab'] = 'YOLO' if yolo_enabled else 'MANUAL'
        print(f"\nYOLO detection {'ENABLED' if yolo_enabled else 'DISABLED'}\n")
        return
    # --- TAB: switch front/downward camera (EDU only) ---
    if key == keyboard.Key.tab:
        #downvision_enabled = not downvision_enabled
        camera_switch_requested = True
        print(f"\nTAB pressed — switching to "
              f"{'DOWNWARD' if downvision_enabled else 'FRONT'} camera...\n")
        return
    
    if key == keyboard.Key.esc:
        print("ESC pressed, closing controller...")
        return False  

    if key in [keyboard.Key.left, keyboard.Key.right]:
        current_velocities[0] = 0

    elif key in [keyboard.Key.up, keyboard.Key.down]:
        current_velocities[1] = 0
    
    elif hasattr(key, 'char') and key.char in ['w', 's']:
        current_velocities[2] = 0
        
    elif hasattr(key, 'char') and key.char in ['a', 'd']:
        current_velocities[3] = 0

    send_command(f"rc {current_velocities[0]} {current_velocities[1]} {current_velocities[2]} {current_velocities[3]}")


receive_thread = threading.Thread(target=on_receive_response, args=(cmd_sock,), daemon=True)
receive_thread.start()

print("Initializing Tello SDK mode...")
send_command('command')
time.sleep(0.5)
send_command('battery?')
time.sleep(0.5) 

print("Requesting video stream...")
send_command('streamon') 
time.sleep(2.0)
print("Enabling mission pad detection...")
send_command('mon')            # turn mission pad detection onwhile True:
time.sleep(0.3)
send_command('mdirection 0')   # 0 = downward only, 1 = both, 2 = forward only
time.sleep(0.3)   

print("Connecting to video stream...")
time.sleep(3.0)
cap = cv2.VideoCapture("udp://@192.168.10.2:11111", cv2.CAP_FFMPEG)
print(f"VideoCapture opened: {cap.isOpened()}")


print("\n--- Live Controller Ready ---")
print("Press 't' to Takeoff            | Press 'u' to Land")
print("Press 'o' to FLY IN A SQUARE    | Press 'SPACEBAR' for EMERGENCY STOP")
print("Press 'y' to toggle YOLO object detection")
print("HOLD WASD or ARROW KEYS to fly  | Press 'ESC' to Exit Application")
print("-------------------------------\n")
telemetry_thread = None   # start it after the first successful frame

while True:
    if camera_switch_requested:
        camera_switch_requested = False
        switch_camera()

    received, frame = cap.read()
    if not received or frame is None:
        print('Waiting for video frame or stream dropped...')
        time.sleep(0.1)
        continue

        
    # Safe now — the stream is confirmed live
    if telemetry_thread is None:
        telemetry_thread = threading.Thread(target=telemetry_worker, daemon=True)
        telemetry_thread.start()
        
        state_thread = threading.Thread(target=state_worker, daemon=True)
        state_thread.start()

        listener = keyboard.Listener(on_press=on_press, on_release=on_release)
        listener.start()

        print("Video stream confirmed — telemetry polling started.")
        
    # --- NEW: run YOLO only when enabled via 'y' key ---
    if yolo_enabled:
        results = model(frame, verbose=False)
        frame = results[0].plot()   # returns BGR frame with boxes drawn

        # --- Safety: auto-land if "airplane" is detected above threshold ---
        if not landing_triggered:
            boxes = results[0].boxes
            airplane_found = False
            for i in range(len(boxes)):
                cls_id = int(boxes.cls[i])
                conf   = float(boxes.conf[i])
                if model.names[cls_id] == 'airplane' and conf >= AIRPLANE_CONF_THRESHOLD:
                    print(f"\n!!! SAFETY: 'airplane' detected "
                          f"(conf {conf:.2f}) — auto-landing !!!\n")
                    airplane_found = True
                    break

            if airplane_found:
                send_command('land')
                landing_triggered = True
                yolo_enabled = False   # stop running inference while landing
    # --- end of new block ---

    # --- HUD overlay ---
    t_now = time.time()
    if 'last_t' in globals():
        dt = t_now - last_t
        if dt > 0:
            telemetry['fps'] = 0.9 * telemetry['fps'] + 0.1 * (1.0 / dt)  # smoothed
    last_t = t_now

    h, w = frame.shape[:2]

    # Top line
    top_line = (f"1. {telemetry['fps']:.1f} FPS   "
                f"2. Tab: {telemetry['tab']}   "
                f"3. Pos: ({telemetry['pitch']}, {telemetry['roll']}, {telemetry['yaw']})")
    cv2.putText(frame, top_line, (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2, cv2.LINE_AA)



    # Bottom line
    bot_line = (f"4. Bat: {telemetry['battery']}%   "
                f"5. Temp: {telemetry['temp']} C   "
                f"6. Height: {telemetry['height']} cm")
    cv2.putText(frame, bot_line, (10, h - 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2, cv2.LINE_AA)
    # --- Mission pad overlay (prominent, bottom-center) ---
    if telemetry['pad_id'] >= 1:
        pad_text = f"MISSION PAD: {telemetry['pad_id']}   " \
                   f"REL POS: ({telemetry['pad_x']}, {telemetry['pad_y']}, {telemetry['pad_z']}) cm"
        pad_color = (0, 255, 0)   # bright green = pad acquired
    else:
        pad_text = "MISSION PAD: NONE"
        pad_color = (0, 165, 255) # orange = searching
    
    # Center it horizontally near the bottom of the frame
    (tw, th), _ = cv2.getTextSize(pad_text, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
    tx = (w - tw) // 2
    ty = h - 55
    # Draw a semi-transparent black background box for readability
    cv2.rectangle(frame, (tx - 6, ty - th - 6), (tx + tw + 6, ty + 6), (0, 0, 0), -1)
    cv2.putText(frame, pad_text, (tx, ty),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, pad_color, 2, cv2.LINE_AA)
    # --- end HUD ---

    cv2.imshow('Tello app', frame)
    
    if cv2.waitKey(1) & 0xFF == 27 or not listener.running:
        break
    
print("Cleaning up resources...")
try:
    listener.stop()
except NameError:
    pass   # listener never got created (crash before first frame)
cap.release()
cv2.destroyAllWindows()
cmd_sock.close()
state_sock.close()

print("Program safely exited.")
