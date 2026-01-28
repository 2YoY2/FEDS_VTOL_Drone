#!/usr/bin/env python3
"""
Backend for IMU + Video + 3D Drone Dashboard.

- UDP IMU datagrams → 0.0.0.0:5005  (17 bytes: 13 B IMU + 4 B altitude)
- UDP JPEG frames   → 0.0.0.0:5006  (complete JPEG per packet)
- HTTP & Socket.IO  → 192.168.137.1:5000 (serves React build & WS)

Z commands sent via Socket.IO event `z_position` are forwarded over raw TCP
to the specified IP on port 5000 as a 32-bit big-endian float, using LAN 2.
"""

import os
import math
import struct
import socket
import threading
import time

import cv2  # optional – comment out if not installed
import numpy as np
from flask import Flask, Response, send_from_directory, abort
from flask_socketio import SocketIO

# ───────────────────────── Filters ──────────────────────────
class LowPassFilter:
    def __init__(self, alpha=0.3):
        self.alpha = alpha
        self.last = None
    def filter(self, value):
        if self.last is None:
            self.last = value
            return value
        self.last = self.alpha * value + (1 - self.alpha) * self.last
        return self.last

class KalmanFilter:
    """1-D Kalman for a single Euler angle."""
    def __init__(self, q_angle=0.001, q_bias=0.003, r_measure=0.03):
        self.q_angle, self.q_bias, self.r_measure = q_angle, q_bias, r_measure
        self.angle, self.bias = 0.0, 0.0
        self.P = [[0.0, 0.0], [0.0, 0.0]]
    def update(self, rate, meas_angle, dt):
        rate_unbiased = rate - self.bias
        self.angle += dt * rate_unbiased
        p00, p01 = self.P[0]
        p10, p11 = self.P[1]
        p00 += dt * (dt * p11 - p01 - p10 + self.q_angle)
        p01 -= dt * p11
        p10 -= dt * p11
        p11 += self.q_bias * dt
        S = p00 + self.r_measure
        K0 = p00 / S
        K1 = p10 / S
        y = meas_angle - self.angle
        self.angle += K0 * y
        self.bias += K1 * y
        self.P = [
            [p00 - K0 * p00, p01 - K0 * p01],
            [p10 - K1 * p00, p11 - K1 * p01]
        ]
        return self.angle

# ───────────────────────── Globals ──────────────────────────
orientation = {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0, 'z': 0.0}
orient_lock = threading.Lock()
_latest_jpeg = None
jpeg_lock = threading.Lock()

# ────────── Frontend Build Directory Discovery ──────────────
base_dir = os.path.dirname(os.path.abspath(__file__))
candidates = [
    os.path.join(base_dir, 'frontend', 'build'),
    os.path.join(base_dir, 'build'),
    os.path.normpath(os.path.join(base_dir, '..', 'frontend', 'build'))
]
BUILD_DIR = None
for path in candidates:
    if os.path.isdir(path):
        BUILD_DIR = path
        break
if BUILD_DIR is None:
    raise RuntimeError(f"Frontend build directory not found; tried: {candidates}")

app = Flask(__name__, static_folder=BUILD_DIR, static_url_path='')
socketio = SocketIO(app, cors_allowed_origins='*', async_mode='threading')

# ────────────────────── UDP Listener Threads ─────────────────────

def imu_listener(port=5005):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', port))
    sock.settimeout(0.1)

    ax = ay = az = gx = gy = gz = mx = my = 0.0
    got_mag = False

    lpf_ax = LowPassFilter(); lpf_ay = LowPassFilter(); lpf_az = LowPassFilter()
    lpf_mx = LowPassFilter(); lpf_my = LowPassFilter()
    kf_r = KalmanFilter(); kf_p = KalmanFilter(); kf_y = KalmanFilter()
    prev_t = None

    while True:
        try:
            data, _ = sock.recvfrom(64)
        except socket.timeout:
            continue

        # expect 17 bytes: 1B type + 3×4B IMU + 4B altitude
        if len(data) != 17:
            continue

        typ, x, y, z, altitude = struct.unpack('!Bffff', data)

        # separate sensor streams
        if typ == 1:
            ax, ay, az = x, y, z
        elif typ == 2:
            gx, gy, gz = x, y, z
        elif typ == 3:
            mx, my, _ = x, y, z
            got_mag = True
        else:
            continue

        # timestamp & dt
        now = time.time()
        dt = (now - prev_t) if prev_t else (1.0/250.0)
        prev_t = now

        # filter & fusion
        ax_f = lpf_ax.filter(ax); ay_f = lpf_ay.filter(ay); az_f = lpf_az.filter(az)
        mx_f = lpf_mx.filter(mx); my_f = lpf_my.filter(my)

        roll_acc  = math.atan2(ay_f, az_f)
        pitch_acc = math.atan2(-ax_f, math.sqrt(ay_f*ay_f + az_f*az_f))
        yaw_mag    = math.atan2(my_f, mx_f) if got_mag else math.radians(orientation['yaw'])

        roll  = kf_r.update(gx, roll_acc, dt)
        pitch = kf_p.update(gy, pitch_acc, dt)
        yaw   = kf_y.update(gz, yaw_mag, dt)

        # emit to frontend
        with orient_lock:
            orientation['roll']  = math.degrees(roll)  % 360.0
            orientation['pitch'] = math.degrees(pitch) % 360.0
            orientation['yaw']   = math.degrees(yaw)   % 360.0
            orientation['z']     = altitude

        socketio.emit('orientation', orientation)
        socketio.emit('raw_datagram', {
            'raw': data.hex(),
            'type': typ,
            'values': [x, y, z],
            'altitude': altitude
        })

def video_listener(port=5006):
    global _latest_jpeg
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', port))
    while True:
        pkt, _ = sock.recvfrom(65536)
        if pkt[:2] != b'\xff\xd8' or pkt[-2:] != b'\xff\xd9':
            continue
        with jpeg_lock:
            _latest_jpeg = pkt

# ───────────────────────── HTTP & Socket.IO ─────────────────────────

def mjpeg_stream():
    while True:
        time.sleep(0.04)
        with jpeg_lock:
            frame = _latest_jpeg
        if frame:
            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')

@app.route('/video_feed')
def video_feed():
    return Response(mjpeg_stream(), mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route('/', defaults={'path': ''})
@app.route('/<path:path>')
def serve(path):
    full = os.path.join(BUILD_DIR, path)
    if path and os.path.isfile(full):
        return send_from_directory(BUILD_DIR, path)
    if path and not os.path.exists(full):
        abort(404)
    return send_from_directory(BUILD_DIR, 'index.html')

# ─────────────── Socket.IO: Z Position Forwarder ───────────────

@socketio.on('z_position')
def handle_z_position(data):
    try:
        z_val = float(data.get('z', 0.0))
    except (ValueError, TypeError):
        return
    target_ip = data.get('ip', '127.0.0.1')
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.bind(('192.168.137.1', 0))  # LAN 2
            s.connect((target_ip, 5000))
            s.sendall(struct.pack('!f', z_val))
        print(f"[Z] Sent {z_val:.1f} cm to {target_ip}:5000")
    except Exception as e:
        print(f"[Z] Forward error to {target_ip}:5000 -> {e}")
    socketio.emit('z_update', {'z': z_val})

# ──────────────────────────── Main ──────────────────────────────

if __name__ == '__main__':
    threading.Thread(target=imu_listener, daemon=True).start()
    threading.Thread(target=video_listener, daemon=True).start()
    print(f"[Backend] Serving frontend from: {BUILD_DIR}")
    print('[Backend] HTTP & WS listening at 192.168.137.1:5000')
    print('[IMU] UDP @0.0.0.0:5005, Video @0.0.0.0:5006')
    socketio.run(app, host='192.168.137.1', port=5000)
