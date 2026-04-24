#!/usr/bin/env python3
"""
Detecteur cubes + murs + ArUco. Image croppee. OpenCV 4.6.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import cv2
import numpy as np
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
import threading
import time
import base64
import json

COLOR_RANGES = {
    'rouge': [([0, 50, 30], [12, 255, 255]), ([155, 50, 30], [180, 255, 255])],
    'vert':  [([30, 30, 30], [90, 255, 255])],
    'bleu':  [([85, 40, 30], [140, 255, 255])],
    'jaune': [([15, 40, 40], [40, 255, 255])],
}
ARUCO_COLOR_MAP = {1: 'rouge', 2: 'vert', 3: 'bleu', 4: 'jaune'}
WALL_WHITE_LOW = np.array([0, 0, 200])
WALL_WHITE_HIGH = np.array([180, 30, 255])
WALL_MIN_AREA = 8000
ARUCO_DICT = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
ARUCO_PARAMS = cv2.aruco.DetectorParameters_create()
CROP_LEFT = 0.15
CROP_RIGHT = 0.15
CROP_TOP = 0.10
CROP_BOTTOM = 0.0

lock = threading.Lock()
state = {
    'frame': None, 'detected': False, 'cx': 0, 'cube_area': 0,
    'frame_width': 320, 'selected_color': 'rouge', 'debug_info': '',
    'wall_detected': False, 'wall_position': 'none',
    'aruco_id': -1, 'aruco_cx': 0, 'aruco_detected': False,
}

def crop_frame(frame):
    h, w = frame.shape[:2]
    return frame[int(h*CROP_TOP):int(h*(1-CROP_BOTTOM)), int(w*CROP_LEFT):int(w*(1-CROP_RIGHT))]

def detect_color(frame, color_name):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    ranges = COLOR_RANGES.get(color_name, [])
    combined = None
    for lower, upper in ranges:
        mask = cv2.inRange(hsv, np.array(lower), np.array(upper))
        combined = mask if combined is None else cv2.bitwise_or(combined, mask)
    if combined is None:
        return False, 0, 0, ''
    kernel = np.ones((5, 5), np.uint8)
    combined = cv2.morphologyEx(combined, cv2.MORPH_OPEN, kernel)
    combined = cv2.morphologyEx(combined, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(combined, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return False, 0, 0, 'Aucun contour'
    largest = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(largest)
    if area < 400:
        return False, 0, 0, f'aire={int(area)}'
    x, y, w, h = cv2.boundingRect(largest)
    cx = x + w // 2
    cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
    cv2.putText(frame, f'{color_name} ({int(area)})', (x, max(y-10, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
    return True, cx, area, f'aire={int(area)}'

def detect_walls(frame):
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, WALL_WHITE_LOW, WALL_WHITE_HIGH)
    kernel = np.ones((7, 7), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    bottom = mask[int(h * 0.7):, :]
    contours, _ = cv2.findContours(bottom, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < WALL_MIN_AREA:
            continue
        x, y, cw, ch = cv2.boundingRect(cnt)
        center_x = x + cw // 2
        pos = 'left' if center_x < w//3 else ('right' if center_x > 2*w//3 else 'center')
        y_off = int(h * 0.7)
        cv2.rectangle(frame, (x, y+y_off), (x+cw, y+ch+y_off), (0, 0, 255), 2)
        cv2.putText(frame, f'MUR {pos}', (x, y+y_off-5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
        return True, pos
    return False, 'none'

def detect_aruco(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(gray, ARUCO_DICT, parameters=ARUCO_PARAMS)
    aruco_id, aruco_cx, detected = -1, 0, False
    if ids is not None and len(ids) > 0:
        best_area = 0
        for i, corner in enumerate(corners):
            pts = corner[0]
            area = cv2.contourArea(pts)
            if area > best_area:
                best_area = area
                aruco_id = int(ids[i][0])
                aruco_cx = int(np.mean(pts[:, 0]))
                detected = True
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        if detected:
            name = ARUCO_COLOR_MAP.get(aruco_id, '?')
            cv2.putText(frame, f'ArUco #{aruco_id} ({name})', (10, frame.shape[0]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
    return detected, aruco_id, aruco_cx

def camera_loop(node):
    cap = cv2.VideoCapture('/dev/video0', cv2.CAP_V4L2)
    if not cap.isOpened():
        node.get_logger().error("Impossible d'ouvrir la camera")
        return
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    node.get_logger().info("Camera ouverte — 320x240")
    frame_count = 0
    while rclpy.ok():
        ret = cap.grab()
        if not ret:
            time.sleep(0.01)
            continue
        ret, frame = cap.retrieve()
        if not ret:
            time.sleep(0.01)
            continue
        cropped = crop_frame(frame)
        with lock:
            color = state['selected_color']
            fw = cropped.shape[1]
            state['frame_width'] = fw
        detected, cx, area, debug = detect_color(cropped, color)
        wall_detected, wall_position = detect_walls(cropped)
        aruco_detected, aruco_id, aruco_cx = detect_aruco(cropped)
        cv2.line(cropped, (fw//2, 0), (fw//2, cropped.shape[0]), (100, 100, 100), 1)
        cv2.putText(cropped, f'Cible: {color}', (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 0), 1)
        if wall_detected:
            cv2.putText(cropped, f'MUR: {wall_position}', (5, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
        _, jpg = cv2.imencode('.jpg', cropped, [cv2.IMWRITE_JPEG_QUALITY, 70])
        frame_b64 = base64.b64encode(jpg.tobytes()).decode('utf-8')
        with lock:
            state['detected'] = detected
            state['cx'] = cx
            state['cube_area'] = area if detected else 0
            state['frame'] = frame_b64
            state['debug_info'] = debug
            state['wall_detected'] = wall_detected
            state['wall_position'] = wall_position
            state['aruco_detected'] = aruco_detected
            state['aruco_id'] = aruco_id
            state['aruco_cx'] = aruco_cx
        frame_count += 1
        if frame_count % 60 == 0:
            aruco_str = f"aruco={aruco_id}" if aruco_detected else "aruco=none"
            node.get_logger().info(f"[{color}] det={detected} cx={cx} wall={wall_detected}({wall_position}) {aruco_str}")
        node.cube_pub.publish(String(data=json.dumps({'color': color, 'detected': detected, 'cx': cx, 'area': area if detected else 0, 'frame_width': fw})))
        node.wall_pub.publish(String(data=json.dumps({'wall_detected': wall_detected, 'wall_position': wall_position})))
        node.aruco_pub.publish(String(data=json.dumps({'aruco_detected': aruco_detected, 'aruco_id': aruco_id, 'aruco_cx': aruco_cx, 'aruco_color': ARUCO_COLOR_MAP.get(aruco_id, 'inconnu')})))
    cap.release()

class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True

class StreamHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args): pass
    def do_GET(self):
        path = self.path.split('?')[0]
        if path == '/stream.mjpg': self._serve_mjpeg()
        elif path == '/color': self._serve_color_api()
        elif path == '/status': self._serve_status()
        else: self.send_response(404); self.end_headers()
    def _serve_mjpeg(self):
        self.send_response(200)
        self.send_header('Content-type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        try:
            while True:
                with lock: frame_b64 = state.get('frame')
                if frame_b64:
                    buf = base64.b64decode(frame_b64)
                    self.wfile.write(b'--frame\r\n')
                    self.wfile.write(b'Content-Type: image/jpeg\r\n')
                    self.wfile.write(('Content-Length: ' + str(len(buf)) + '\r\n\r\n').encode())
                    self.wfile.write(buf)
                    self.wfile.write(b'\r\n')
                time.sleep(0.03)
        except: pass
    def _serve_color_api(self):
        from urllib.parse import urlparse, parse_qs
        params = parse_qs(urlparse(self.path).query)
        name = params.get('name', [None])[0]
        if name and name in COLOR_RANGES:
            with lock: state['selected_color'] = name
        self.send_response(204); self.end_headers()
    def _serve_status(self):
        self.send_response(200)
        self.send_header('Content-type', 'application/json')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        with lock:
            data = {'color': state['selected_color'], 'detected': state['detected'], 'cx': state['cx'], 'debug': state['debug_info'], 'wall_detected': state['wall_detected'], 'wall_position': state['wall_position'], 'aruco_detected': state['aruco_detected'], 'aruco_id': state['aruco_id']}
        self.wfile.write(json.dumps(data).encode())

def start_server():
    ThreadingHTTPServer(('0.0.0.0', 8081), StreamHandler).serve_forever()

class ColorDetector(Node):
    def __init__(self):
        super().__init__('color_detector')
        self.cube_pub = self.create_publisher(String, '/cube_detection', 10)
        self.wall_pub = self.create_publisher(String, '/wall_detection', 10)
        self.aruco_pub = self.create_publisher(String, '/aruco_detection', 10)
        self.get_logger().info("Detecteur pret — cubes + murs + ArUco")

def main(args=None):
    rclpy.init(args=args)
    threading.Thread(target=start_server, daemon=True).start()
    node = ColorDetector()
    threading.Thread(target=camera_loop, args=(node,), daemon=True).start()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()