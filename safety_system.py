# ================================================================
#  DRIVER SAFETY SYSTEM — RASPBERRY PI 4  (Thonny)
#  All output goes to the terminal — no GUI window needed.
#
#  Features:
#   - Crash Detection      (ADXL335 g-force via Arduino)
#   - Drowsiness Detection (Pi Camera + OpenCV eye detection)
#   - Obstacle Detection   (Ultrasonic + IR via Arduino)
#   - GPS Logging          (GPS module NMEA on /dev/ttyAMA0)
#
#  Install dependencies in terminal first:
#   sudo apt install python3-opencv python3-picamera2 -y
#   pip3 install pyserial --break-system-packages
# ================================================================

import sys
sys.setrecursionlimit(10000)

import cv2
import serial
import json
import math
import time
import threading
import datetime

from picamera2 import Picamera2

# ================================================================
#  CONFIG — adjust ports if needed
# ================================================================

ARDUINO_PORT  = '/dev/ttyUSB0'   # or /dev/ttyACM0
GPS_PORT      = '/dev/ttyAMA0'   # Pi UART for GPS
ARDUINO_BAUD  = 9600
GPS_BAUD      = 9600

CRASH_G       = 2.5   # g-force spike = crash
OBSTACLE_CM   = 50    # ultrasonic warn distance in cm
DROWSY_FRAMES = 20    # consecutive no-eye frames = drowsy alert

LOG_FILE      = 'safety_log.txt'

# ================================================================
#  OPENCV CLASSIFIERS (no window — used for detection only)
# ================================================================

face_cascade = cv2.CascadeClassifier(
    cv2.data.haarcascades + 'haarcascade_frontalface_default.xml')
eye_cascade = cv2.CascadeClassifier(
    cv2.data.haarcascades + 'haarcascade_eye.xml')

# ================================================================
#  SHARED STATE
# ================================================================

state = {
    'dist'    : 0.0,
    'ir'      : 0,
    'ax'      : 0.0,
    'ay'      : 0.0,
    'az'      : 0.0,
    'g'       : 0.0,
    'gps'     : 'No GPS fix',
    'crash'   : False,
    'obstacle': False,
    'drowsy'  : False,
}

# ================================================================
#  HELPERS
# ================================================================

def now():
    return datetime.datetime.now().strftime('%H:%M:%S')

def log(tag, msg):
    line = f"[{now()}] [{tag}] {msg}  | GPS: {state['gps']}"
    print(line)
    try:
        with open(LOG_FILE, 'a') as f:
            f.write(line + '\n')
    except Exception:
        pass

def connect(port, baud, name):
    try:
        s = serial.Serial(port, baud, timeout=1)
        print(f"[OK] {name} connected on {port}")
        return s
    except Exception as e:
        print(f"[WARN] {name} not found ({e})")
        return None

def buzz(cmd='BUZZ'):
    if arduino:
        try:
            arduino.write((cmd + '\n').encode())
        except Exception:
            pass

# ================================================================
#  SERIAL CONNECTIONS
# ================================================================

arduino    = connect(ARDUINO_PORT, ARDUINO_BAUD, 'Arduino')
gps_serial = connect(GPS_PORT,    GPS_BAUD,     'GPS')

# ================================================================
#  THREAD 1 — Arduino sensor reader
# ================================================================

def read_arduino():
    while True:
        if arduino:
            try:
                raw = arduino.readline().decode('utf-8', errors='replace').strip()
                if not raw.startswith('{'):
                    continue

                data = json.loads(raw)
                state['dist'] = data.get('dist', 0.0)
                state['ir']   = data.get('ir',   0)
                state['ax']   = data.get('ax',   0.0)
                state['ay']   = data.get('ay',   0.0)
                state['az']   = data.get('az',   0.0)
                state['g']    = data.get('g',    0.0)

                # ── Crash Detection ──────────────────────────────
                if state['g'] > CRASH_G:
                    if not state['crash']:
                        log('CRASH', f"G-force={state['g']:.2f}g  "
                                     f"ax={state['ax']:.2f} "
                                     f"ay={state['ay']:.2f} "
                                     f"az={state['az']:.2f}")
                    state['crash'] = True
                    buzz('BUZZ_SOS')
                else:
                    if state['crash']:
                        print(f"[{now()}] [INFO] Crash alert cleared.")
                    state['crash'] = False

                # ── Obstacle Detection ───────────────────────────
                near   = 0 < state['dist'] < OBSTACLE_CM
                ir_hit = state['ir'] == 1

                if near or ir_hit:
                    if not state['obstacle']:
                        src = f"Ultrasonic: {state['dist']:.1f}cm" if near else "IR sensor"
                        log('OBSTACLE', f"Object detected via {src}")
                    state['obstacle'] = True
                    buzz('BUZZ')
                else:
                    if state['obstacle']:
                        print(f"[{now()}] [INFO] Obstacle cleared.")
                    state['obstacle'] = False

            except json.JSONDecodeError:
                pass
            except Exception as e:
                print(f"[ERROR] Arduino: {e}")
        time.sleep(0.05)

# ================================================================
#  THREAD 2 — GPS NMEA reader
# ================================================================

def nmea_to_decimal(value, direction):
    try:
        dot = value.index('.')
        deg  = float(value[:dot - 2])
        mins = float(value[dot - 2:])
        dec  = deg + mins / 60.0
        if direction in ('S', 'W'):
            dec = -dec
        return f"{dec:.6f}"
    except Exception:
        return ''

def read_gps():
    while True:
        if gps_serial:
            try:
                line = gps_serial.readline().decode('ascii', errors='replace').strip()

                if line.startswith('$GPGGA') or line.startswith('$GPRMC'):
                    parts = line.split(',')

                    # GPGGA: index 2=lat, 3=N/S, 4=lon, 5=E/W
                    if line.startswith('$GPGGA') and len(parts) > 5:
                        lat = nmea_to_decimal(parts[2], parts[3])
                        lon = nmea_to_decimal(parts[4], parts[5])
                        if lat and lon:
                            state['gps'] = f"Lat:{lat}, Lon:{lon}"

                    # GPRMC: index 2=status, 3=lat, 4=N/S, 5=lon, 6=E/W
                    elif line.startswith('$GPRMC') and len(parts) > 6 and parts[2] == 'A':
                        lat = nmea_to_decimal(parts[3], parts[4])
                        lon = nmea_to_decimal(parts[5], parts[6])
                        if lat and lon:
                            state['gps'] = f"Lat:{lat}, Lon:{lon}"

            except Exception:
                pass
        time.sleep(0.1)

# ================================================================
#  MAIN — Camera loop (terminal output only, no window)
# ================================================================

def run_camera():
    picam2 = Picamera2()
    cfg    = picam2.create_preview_configuration(
                 main={"size": (640, 480), "format": "RGB888"})
    picam2.configure(cfg)
    picam2.start()
    time.sleep(1)
    print(f"[{now()}] [OK] Camera started. Press Ctrl+C to stop.\n")

    eye_closed_count = 0
    last_status_time = time.time()

    while True:
        frame     = picam2.capture_array()
        frame_bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        gray      = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)

        # ── Face & Eye Detection ──────────────────────────────
        faces     = face_cascade.detectMultiScale(gray, 1.1, 5, minSize=(80, 80))
        eyes_open = False

        for (fx, fy, fw, fh) in faces:
            # Check only upper 60% of face (eye region)
            roi = gray[fy : fy + int(fh * 0.6), fx : fx + fw]
            eyes = eye_cascade.detectMultiScale(roi, 1.1, 3)
            if len(eyes) >= 1:
                eyes_open = True

        # Count closed-eye frames
        if len(faces) > 0 and not eyes_open:
            eye_closed_count += 1
        else:
            if state['drowsy'] and eye_closed_count < DROWSY_FRAMES:
                print(f"[{now()}] [INFO] Driver alert — drowsiness cleared.")
            eye_closed_count = 0
            state['drowsy'] = False

        if eye_closed_count >= DROWSY_FRAMES:
            if not state['drowsy']:
                log('DROWSY', f"Eyes closed for {eye_closed_count} frames — WAKE UP!")
            state['drowsy'] = True
            buzz('BUZZ')

        # ── Print live status every 2 seconds ─────────────────
        if time.time() - last_status_time >= 2.0:
            last_status_time = time.time()

            d_str  = f"{state['dist']:.1f}cm" if state['dist'] > 0 else "N/A"
            ir_str = "OBJECT" if state['ir'] else "clear"
            g_str  = f"{state['g']:.2f}g"

            alerts = []
            if state['crash']:    alerts.append('CRASH!')
            if state['obstacle']: alerts.append('OBSTACLE!')
            if state['drowsy']:   alerts.append('DROWSY!')
            alert_str = '  *** ' + ' | '.join(alerts) + ' ***' if alerts else ''

            print(
                f"[{now()}] "
                f"Dist:{d_str}  IR:{ir_str}  "
                f"G:{g_str}  "
                f"GPS:{state['gps']}"
                f"{alert_str}"
            )

# ================================================================
#  START
# ================================================================

if __name__ == '__main__':
    print("=" * 60)
    print("  DRIVER SAFETY SYSTEM  — Starting up")
    print("=" * 60)

    # Start background threads
    threading.Thread(target=read_arduino, daemon=True).start()
    threading.Thread(target=read_gps,     daemon=True).start()

    # Camera runs on main thread
    try:
        run_camera()
    except KeyboardInterrupt:
        print("\n[INFO] System stopped by user.")
