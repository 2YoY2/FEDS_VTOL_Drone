#!/usr/bin/env python3
"""
Professional Multi-Drone Management Backend

Features:
- Multi-drone support with individual IP management
- GPS tracking and mapping integration
- Battery monitoring and alerts
- Fire detection with YOLOv8
- Real-time telemetry streaming
- Command dispatch system
- Professional logging and error handling
"""

import os
import json
import math
import struct
import socket
import threading
import time
import logging
from pathlib import Path
from datetime import datetime, timedelta
from dataclasses import dataclass, asdict
from typing import Dict, List, Optional, Tuple
from collections import defaultdict

import cv2
import numpy as np
from flask import Flask, Response, send_from_directory, abort, request, jsonify
from flask_socketio import SocketIO, emit
from flask_cors import CORS

# Try to import YOLO, but don't fail if not available
try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False
    print("Warning: ultralytics not available, fire detection disabled")

# ───────────────────────── Configuration ──────────────────────────
CONFIG = {
    'imu_port': 5005,
    'video_port': 5006,
    'http_port': 5000,
    'host': '0.0.0.0',  # Fixed: Listen on all interfaces
    'fire_detection_fps': 10,
    'video_stream_fps': 30,
    'telemetry_rate': 50,  # Hz
    'battery_alert_threshold': 20,  # %
    'connection_timeout': 10,  # seconds
    'max_drones': 10
}

# ───────────────────────── Logging Setup ──────────────────────────
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s',
    handlers=[
        logging.FileHandler('drone_backend.log'),
        logging.StreamHandler()
    ]
)
logger = logging.getLogger(__name__)

# ───────────────────────── Data Models ──────────────────────────
@dataclass
class GPSCoordinate:
    latitude: float = 0.0
    longitude: float = 0.0
    altitude: float = 0.0
    accuracy: float = 0.0

@dataclass
class BatteryStatus:
    voltage: float = 0.0
    percentage: int = 100
    current: float = 0.0
    remaining_time: int = 0  # minutes
    is_charging: bool = False

@dataclass
class DroneStatus:
    id: str
    ip: str
    name: str
    is_connected: bool = False
    last_seen: datetime = None
    orientation: Dict[str, float] = None
    gps: GPSCoordinate = None
    battery: BatteryStatus = None
    altitude: float = 0.0
    target_altitude: float = 0.0
    motor_rpm: List[int] = None
    fire_detected: bool = False
    fire_boxes: List[List[int]] = None
    
    def __post_init__(self):
        if self.orientation is None:
            self.orientation = {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
        if self.gps is None:
            self.gps = GPSCoordinate()
        if self.battery is None:
            self.battery = BatteryStatus()
        if self.motor_rpm is None:
            self.motor_rpm = [0, 0, 0]
        if self.fire_boxes is None:
            self.fire_boxes = []
        if self.last_seen is None:
            self.last_seen = datetime.now()

    def to_dict(self):
        """Convert to dictionary with datetime serialization"""
        result = asdict(self)
        if self.last_seen:
            result['last_seen'] = self.last_seen.isoformat()
        return result

# ───────────────────────── Filters & Estimation ──────────────────────────
class LowPassFilter:
    def __init__(self, alpha=0.3):
        self.alpha = alpha
        self.last = None

    def filter(self, value):
        if self.last is None:
            self.last = value
        else:
            self.last = self.alpha * value + (1 - self.alpha) * self.last
        return self.last

class KalmanFilter:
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

# ───────────────────────── Drone Manager ──────────────────────────
class DroneManager:
    def __init__(self):
        self.drones: Dict[str, DroneStatus] = {}
        self.lock = threading.Lock()
        self.filters = defaultdict(lambda: {
            'lpf_ax': LowPassFilter(), 'lpf_ay': LowPassFilter(), 'lpf_az': LowPassFilter(),
            'lpf_mx': LowPassFilter(), 'lpf_my': LowPassFilter(),
            'kf_roll': KalmanFilter(), 'kf_pitch': KalmanFilter(), 'kf_yaw': KalmanFilter()
        })
        self.latest_frames = {}
        self.frame_locks = defaultdict(threading.Lock)
    
    def add_drone(self, drone_id: str, ip: str, name: str) -> bool:
        with self.lock:
            if len(self.drones) >= CONFIG['max_drones']:
                logger.warning(f"Maximum drone limit ({CONFIG['max_drones']}) reached")
                return False
            
            if drone_id in self.drones:
                logger.warning(f"Drone {drone_id} already exists")
                return False
            
            self.drones[drone_id] = DroneStatus(id=drone_id, ip=ip, name=name)
            logger.info(f"Added drone {drone_id} ({name}) at {ip}")
            return True
    
    def remove_drone(self, drone_id: str) -> bool:
        with self.lock:
            if drone_id in self.drones:
                del self.drones[drone_id]
                if drone_id in self.filters:
                    del self.filters[drone_id]
                if drone_id in self.latest_frames:
                    del self.latest_frames[drone_id]
                if drone_id in self.frame_locks:
                    del self.frame_locks[drone_id]
                logger.info(f"Removed drone {drone_id}")
                return True
            return False
    
    def update_drone_telemetry(self, drone_id: str, data: dict):
        with self.lock:
            if drone_id not in self.drones:
                return
            
            drone = self.drones[drone_id]
            drone.last_seen = datetime.now()
            drone.is_connected = True
            
            # Update based on data type
            if 'orientation' in data:
                drone.orientation.update(data['orientation'])
            if 'altitude' in data:
                drone.altitude = data['altitude']
            if 'battery' in data:
                for key, value in data['battery'].items():
                    setattr(drone.battery, key, value)
            if 'gps' in data:
                for key, value in data['gps'].items():
                    setattr(drone.gps, key, value)
            if 'motor_rpm' in data:
                drone.motor_rpm = data['motor_rpm']
    
    def get_drone_list(self) -> List[dict]:
        with self.lock:
            return [drone.to_dict() for drone in self.drones.values()]
    
    def get_drone(self, drone_id: str) -> Optional[DroneStatus]:
        with self.lock:
            return self.drones.get(drone_id)
    
    def check_connections(self):
        """Check drone connection status based on last seen time"""
        now = datetime.now()
        timeout = timedelta(seconds=CONFIG['connection_timeout'])
        
        with self.lock:
            for drone in self.drones.values():
                if drone.last_seen and (now - drone.last_seen) > timeout:
                    if drone.is_connected:
                        drone.is_connected = False
                        logger.warning(f"Drone {drone.id} connection timeout")

# ───────────────────────── Global Instances ──────────────────────────
drone_manager = DroneManager()

# Load YOLOv8 fire detection model
model_path = Path("models/fire_detection_best.pt")
fire_model = None
if YOLO_AVAILABLE and model_path.exists():
    try:
        fire_model = YOLO(str(model_path))
        logger.info("Fire detection model loaded successfully")
    except Exception as e:
        logger.error(f"Failed to load fire model: {e}")
else:
    logger.warning("Fire detection model not found or YOLO not available, fire detection disabled")

# Frontend build directory
base_dir = os.path.dirname(os.path.abspath(__file__))
candidates = [
    os.path.join(base_dir, 'frontend', 'build'),
    os.path.join(base_dir, 'build'),
    os.path.normpath(os.path.join(base_dir, '..', 'frontend', 'build'))
]
BUILD_DIR = next((p for p in candidates if os.path.isdir(p)), None)

app = Flask(__name__, static_folder=BUILD_DIR, static_url_path='')
CORS(app)  # Fixed: Add CORS support
socketio = SocketIO(app, cors_allowed_origins='*', async_mode='threading')

# ───────────────────────── UDP Listeners ──────────────────────────
def imu_listener():
    """Enhanced IMU listener with drone identification"""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('0.0.0.0', CONFIG['imu_port']))
        sock.settimeout(0.1)
        
        logger.info(f"IMU listener started on port {CONFIG['imu_port']}")
        
        while True:
            try:
                data, addr = sock.recvfrom(64)
            except socket.timeout:
                continue
            except Exception as e:
                logger.error(f"IMU listener error: {e}")
                continue
            
            if len(data) < 17:
                continue
            
            # Try to identify drone by IP
            drone_ip = addr[0]
            drone_id = None
            
            with drone_manager.lock:
                for did, drone in drone_manager.drones.items():
                    if drone.ip == drone_ip:
                        drone_id = did
                        break
            
            if not drone_id:
                continue
            
            try:
                # Parse IMU data (type, x, y, z, altitude)
                typ, x, y, z, altitude = struct.unpack('!Bffff', data)
                
                # Process sensor fusion
                filters = drone_manager.filters[drone_id]
                now = time.time()
                dt = getattr(imu_listener, f'last_time_{drone_id}', now)
                dt = min(now - dt, 0.1)  # Cap dt to prevent large jumps
                setattr(imu_listener, f'last_time_{drone_id}', now)
                
                if typ == 1:  # Accelerometer
                    ax_f = filters['lpf_ax'].filter(x)
                    ay_f = filters['lpf_ay'].filter(y)
                    az_f = filters['lpf_az'].filter(z)
                    
                    roll_acc = math.atan2(ay_f, az_f)
                    pitch_acc = math.atan2(-ax_f, math.hypot(ay_f, az_f))
                    
                    roll = filters['kf_roll'].update(0, roll_acc, dt)
                    pitch = filters['kf_pitch'].update(0, pitch_acc, dt)
                    
                    drone = drone_manager.get_drone(drone_id)
                    current_yaw = drone.orientation['yaw'] if drone else 0
                    
                    orientation = {
                        'roll': math.degrees(roll) % 360.0,
                        'pitch': math.degrees(pitch) % 360.0,
                        'yaw': current_yaw
                    }
                    
                    drone_manager.update_drone_telemetry(drone_id, {
                        'orientation': orientation,
                        'altitude': altitude
                    })
                    
                elif typ == 2:  # Gyroscope
                    # Update gyro data for next accelerometer reading
                    pass
                    
                elif typ == 3:  # Magnetometer
                    mx_f = filters['lpf_mx'].filter(x)
                    my_f = filters['lpf_my'].filter(y)
                    yaw_mag = math.atan2(my_f, mx_f)
                    yaw = filters['kf_yaw'].update(0, yaw_mag, dt)
                    
                    drone = drone_manager.get_drone(drone_id)
                    if drone:
                        drone.orientation['yaw'] = math.degrees(yaw) % 360.0
                
                # Emit real-time telemetry
                socketio.emit('drone_telemetry', {
                    'drone_id': drone_id,
                    'data': {
                        'type': typ,
                        'values': [x, y, z],
                        'altitude': altitude,
                        'timestamp': now
                    }
                })
                
            except Exception as e:
                logger.error(f"IMU data processing error: {e}")
                
    except Exception as e:
        logger.error(f"IMU listener failed to start: {e}")

def video_listener():
    """Enhanced video listener with drone identification"""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('0.0.0.0', CONFIG['video_port']))
        
        logger.info(f"Video listener started on port {CONFIG['video_port']}")
        
        while True:
            try:
                pkt, addr = sock.recvfrom(65536)
            except Exception as e:
                logger.error(f"Video listener error: {e}")
                continue
            
            if len(pkt) < 10 or pkt[:2] != b'\xff\xd8' or pkt[-2:] != b'\xff\xd9':
                continue
            
            # Identify drone by IP
            drone_ip = addr[0]
            drone_id = None
            
            with drone_manager.lock:
                for did, drone in drone_manager.drones.items():
                    if drone.ip == drone_ip:
                        drone_id = did
                        break
            
            if not drone_id:
                continue
            
            # Store latest frame
            with drone_manager.frame_locks[drone_id]:
                drone_manager.latest_frames[drone_id] = pkt
                
    except Exception as e:
        logger.error(f"Video listener failed to start: {e}")

def fire_detector():
    """Fire detection service for all drones"""
    if not fire_model:
        logger.warning("Fire detection disabled - model not available")
        return
    
    detect_interval = 1.0 / CONFIG['fire_detection_fps']
    
    logger.info("Fire detection service started")
    
    while True:
        start_time = time.time()
        
        # Process each drone's latest frame
        for drone_id in list(drone_manager.drones.keys()):
            try:
                with drone_manager.frame_locks[drone_id]:
                    frame_data = drone_manager.latest_frames.get(drone_id)
                
                if not frame_data:
                    continue
                
                # Decode image
                arr = np.frombuffer(frame_data, dtype=np.uint8)
                img_bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if img_bgr is None:
                    continue
                
                img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
                
                # Run fire detection
                results = fire_model(img_rgb, conf=0.25, iou=0.45, device='cpu')
                
                fire_boxes = []
                for result in results:
                    for box, cls, conf in zip(
                        result.boxes.xyxy.cpu().numpy(),
                        result.boxes.cls.cpu().numpy(),
                        result.boxes.conf.cpu().numpy()
                    ):
                        class_name = fire_model.names[int(cls)]
                        if class_name.lower() == 'fire' and conf > 0.5:
                            fire_boxes.append([int(x) for x in box])
                
                # Update drone fire status
                drone = drone_manager.get_drone(drone_id)
                if drone:
                    drone.fire_detected = len(fire_boxes) > 0
                    drone.fire_boxes = fire_boxes
                    
                    if fire_boxes:
                        logger.warning(f"Fire detected on drone {drone_id}: {len(fire_boxes)} fire(s)")
                        socketio.emit('fire_alert', {
                            'drone_id': drone_id,
                            'drone_name': drone.name,
                            'fire_count': len(fire_boxes),
                            'bboxes': fire_boxes,
                            'timestamp': time.time()
                        })
                
            except Exception as e:
                logger.error(f"Fire detection error for drone {drone_id}: {e}")
        
        # Maintain target FPS
        elapsed = time.time() - start_time
        if elapsed < detect_interval:
            time.sleep(detect_interval - elapsed)

def connection_monitor():
    """Monitor drone connections and emit status updates"""
    while True:
        try:
            drone_manager.check_connections()
            
            # Emit drone list update
            socketio.emit('drone_list_update', {
                'drones': drone_manager.get_drone_list(),
                'timestamp': time.time()
            })
            
        except Exception as e:
            logger.error(f"Connection monitor error: {e}")
            
        time.sleep(5)

# ───────────────────────── HTTP Routes ──────────────────────────
@app.route('/api/test')
def test_connection():
    """Test endpoint to verify backend is running"""
    return jsonify({
        'success': True,
        'message': 'Backend is running!',
        'timestamp': time.time(),
        'drone_count': len(drone_manager.drones)
    })

@app.route('/api/drones', methods=['GET'])
def get_drones():
    """Get list of all drones"""
    return jsonify({
        'success': True,
        'drones': drone_manager.get_drone_list()
    })

@app.route('/api/drones', methods=['POST'])
def add_drone():
    """Add a new drone"""
    try:
        data = request.get_json()
        
        if not data or 'id' not in data or 'ip' not in data or 'name' not in data:
            return jsonify({'success': False, 'error': 'Missing required fields: id, ip, name'}), 400
        
        success = drone_manager.add_drone(data['id'], data['ip'], data['name'])
        
        if success:
            # Emit update to all clients
            socketio.emit('drone_list_update', {
                'drones': drone_manager.get_drone_list(),
                'timestamp': time.time()
            })
            return jsonify({'success': True, 'message': 'Drone added successfully'})
        else:
            return jsonify({'success': False, 'error': 'Failed to add drone (may already exist or limit reached)'}), 400
            
    except Exception as e:
        logger.error(f"Error adding drone: {e}")
        return jsonify({'success': False, 'error': 'Internal server error'}), 500

@app.route('/api/drones/<drone_id>', methods=['DELETE'])
def remove_drone(drone_id):
    """Remove a drone"""
    try:
        success = drone_manager.remove_drone(drone_id)
        
        if success:
            # Emit update to all clients
            socketio.emit('drone_list_update', {
                'drones': drone_manager.get_drone_list(),
                'timestamp': time.time()
            })
            return jsonify({'success': True, 'message': 'Drone removed successfully'})
        else:
            return jsonify({'success': False, 'error': 'Drone not found'}), 404
            
    except Exception as e:
        logger.error(f"Error removing drone: {e}")
        return jsonify({'success': False, 'error': 'Internal server error'}), 500

@app.route('/api/drones/<drone_id>/video')
def drone_video_feed(drone_id):
    """Video stream for specific drone"""
    def generate():
        while True:
            try:
                with drone_manager.frame_locks[drone_id]:
                    frame_data = drone_manager.latest_frames.get(drone_id)
                
                if not frame_data:
                    time.sleep(0.1)
                    continue
                
                # Decode and overlay fire detection boxes
                arr = np.frombuffer(frame_data, dtype=np.uint8)
                img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                
                if img is not None:
                    drone = drone_manager.get_drone(drone_id)
                    if drone and drone.fire_boxes:
                        for x1, y1, x2, y2 in drone.fire_boxes:
                            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 0, 255), 3)
                            cv2.putText(img, 'FIRE DETECTED', (x1, y1-10),
                                      cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                    
                    ret, jpeg = cv2.imencode('.jpg', img)
                    if ret:
                        yield (b'--frame\r\n'
                               b'Content-Type: image/jpeg\r\n\r\n' + jpeg.tobytes() + b'\r\n')
                        
            except Exception as e:
                logger.error(f"Video stream error for drone {drone_id}: {e}")
            
            time.sleep(1.0 / CONFIG['video_stream_fps'])
    
    return Response(generate(), mimetype='multipart/x-mixed-replace; boundary=frame')

# ───────────────────────── Socket.IO Events ──────────────────────────
@socketio.on('connect')
def handle_connect():
    """Handle client connection"""
    logger.info(f"Client connected: {request.sid}")
    emit('drone_list_update', {
        'drones': drone_manager.get_drone_list(),
        'timestamp': time.time()
    })

@socketio.on('disconnect')
def handle_disconnect():
    """Handle client disconnection"""
    logger.info(f"Client disconnected: {request.sid}")

@socketio.on('send_command')
def handle_command(data):
    """Send command to specific drone"""
    try:
        drone_id = data.get('drone_id')
        command = data.get('command')
        params = data.get('params', {})
        
        drone = drone_manager.get_drone(drone_id)
        if not drone:
            emit('command_error', {'error': 'Drone not found'})
            return
        
        if not drone.is_connected:
            emit('command_error', {'error': 'Drone is not connected'})
            return
        
        if command == 'set_altitude':
            z_val = float(params.get('altitude', 0))
            drone.target_altitude = z_val
            
            # Send to drone via TCP
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.settimeout(5)
                s.connect((drone.ip, 5000))
                s.sendall(struct.pack('!f', z_val))
            
            logger.info(f"Sent altitude command {z_val} to drone {drone_id}")
            emit('command_success', {
                'drone_id': drone_id,
                'command': command,
                'params': params
            })
            
        elif command == 'emergency_stop':
            # Send emergency stop (altitude 0)
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.settimeout(5)
                s.connect((drone.ip, 5000))
                s.sendall(struct.pack('!f', 0.0))
            
            drone.target_altitude = 0.0
            logger.warning(f"Emergency stop sent to drone {drone_id}")
            emit('command_success', {
                'drone_id': drone_id,
                'command': command
            })
            
        else:
            emit('command_error', {'error': f'Unknown command: {command}'})
            
    except Exception as e:
        logger.error(f"Command error for drone {drone_id}: {e}")
        emit('command_error', {
            'drone_id': drone_id,
            'error': str(e)
        })

# ───────────────────────── Static File Serving ──────────────────────────
@app.route('/', defaults={'path': ''})
@app.route('/<path:path>')
def serve_frontend(path):
    """Serve React frontend"""
    if BUILD_DIR:
        full_path = os.path.join(BUILD_DIR, path)
        if path and os.path.isfile(full_path):
            return send_from_directory(BUILD_DIR, path)
        return send_from_directory(BUILD_DIR, 'index.html')
    else:
        return jsonify({
            'error': 'Frontend build not found',
            'message': 'Run npm run build in your frontend directory',
            'api_available': True
        }), 404

# ───────────────────────── Main ──────────────────────────
if __name__ == '__main__':
    # Install required packages reminder
    try:
        import cv2, numpy, flask, flask_socketio, flask_cors
    except ImportError as e:
        print(f"Missing required package: {e}")
        print("Install with: pip install opencv-python numpy flask flask-socketio flask-cors")
        exit(1)
    
    # Add a sample drone for testing
    drone_manager.add_drone('drone_001', '192.168.137.100', 'Test Drone Alpha')
    
    # Start background threads
    threading.Thread(target=imu_listener, daemon=True).start()
    threading.Thread(target=video_listener, daemon=True).start()
    threading.Thread(target=fire_detector, daemon=True).start()
    threading.Thread(target=connection_monitor, daemon=True).start()
    
    logger.info("Professional Drone Management System Starting...")
    logger.info(f"Frontend: {BUILD_DIR or 'Not found (API only mode)'}")
    logger.info(f"HTTP/WebSocket: {CONFIG['host']}:{CONFIG['http_port']}")
    logger.info(f"IMU UDP: 0.0.0.0:{CONFIG['imu_port']}")
    logger.info(f"Video UDP: 0.0.0.0:{CONFIG['video_port']}")
    logger.info(f"Test API: http://localhost:{CONFIG['http_port']}/api/test")
    
    # Run the application
    socketio.run(
        app,
        host=CONFIG['host'],
        port=CONFIG['http_port'],
        debug=False,
        allow_unsafe_werkzeug=True
    )