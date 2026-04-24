#!/usr/bin/env python3
from flask import Flask, render_template, Response
import requests

app = Flask(__name__)
PI_IP = '11.255.255.204'
CAMERA_URL = f'http://{PI_IP}:8081/stream.mjpg'

@app.route('/')
def index():
    return render_template('index.html')

@app.route('/camera')
def camera_proxy():
    try:
        r = requests.get(CAMERA_URL, stream=True, timeout=5)
        return Response(r.iter_content(chunk_size=4096),
                       content_type=r.headers.get('Content-Type', 'multipart/x-mixed-replace; boundary=frame'))
    except Exception as e:
        return Response(f'Camera inaccessible : {e}', status=503)

if __name__ == '__main__':
    print(f"Interface web : http://localhost:5000")
    app.run(host='0.0.0.0', port=5000, debug=True)