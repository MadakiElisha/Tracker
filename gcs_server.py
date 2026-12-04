#!/usr/bin/env python3
"""
=============================================================
 Drone Tracker — Browser-based GCS Tap-to-Lock Server

 Streams the annotated video feed over HTTP (MJPEG) and
 accepts tap coordinates via POST to select a target.

 Access from any device on the same network:
   http://<WSL2_OR_HOST_IP>:8080

 Integration:
   from gcs_server import GCSServer
   gcs = GCSServer(port=8080)
   gcs.start()
   gcs.update_frame(annotated_frame)      # call every loop
   tap = gcs.consume_tap()                # returns (x, y) or None
=============================================================
"""

import threading
import time
import cv2
from flask import Flask, Response, request, jsonify


class GCSServer:
    def __init__(self, port=8080, frame_w=640, frame_h=480,
                 jpeg_quality=70, fps_cap=25, token='', host='0.0.0.0'):
        self.port    = port
        self.host    = host
        self.token   = token or ''
        self.jpeg_quality = int(jpeg_quality)
        self.frame_period = 1.0 / max(1, fps_cap)
        self.frame_w = frame_w
        self.frame_h = frame_h

        self._frame      = None
        self._frame_lock = threading.Lock()
        self._frame_seq = 0
        self._jpeg, self._jpeg_seq = None, -1

        self._tap        = None
        self._tap_lock   = threading.Lock()

        self.app = Flask(__name__)
        self._setup_routes()

    def _setup_routes(self):

        @self.app.route('/')
        def index():
            return f"""
            <html>
            <head>
                <title>Drone Tracker GCS</title>
                <meta name="viewport" content="width=device-width, initial-scale=1">
                <style>
                    body {{ background:#111; margin:0; text-align:center;
                            font-family: monospace; color:#0f0; }}
                    #wrap {{ position:relative; display:inline-block; }}
                    /* Fill the window (laptop or phone) at the frame's aspect ratio. The click
                       handler below scales taps by the displayed size, so any size works. */
                    img {{ display:block; cursor:crosshair;
                           width:min(100vw, calc((100vh - 40px) * {self.frame_w} / {self.frame_h}));
                           aspect-ratio:{self.frame_w} / {self.frame_h}; height:auto; }}
                    #status {{ padding:8px; font-size:14px; }}
                </style>
            </head>
            <body>
                <div id="status">Tap on the video to lock a target</div>
                <div id="wrap">
                    <img id="feed" alt="tracker view">
                </div>
                <script>
                    const TOKEN = new URLSearchParams(location.search).get('token') || '';
                    const img = document.getElementById('feed');
                    const status = document.getElementById('status');
                    // One fresh picture at a time: the next is asked for only when this one has
                    // arrived, so a slow Wi-Fi link gets fewer frames, never old ones.
                    // (The old continuous stream is still at /stream.)
                    const PERIOD_MS = {int(round(self.frame_period * 1000))};
                    function nextFrame() {{ img.src = '/frame.jpg?t=' + Date.now(); }}
                    img.onload  = function() {{ setTimeout(nextFrame, PERIOD_MS); }};
                    img.onerror = function() {{ setTimeout(nextFrame, 500); }};
                    nextFrame();
                    img.addEventListener('click', function(e) {{
                        const rect = img.getBoundingClientRect();
                        // Scale click position to actual frame resolution
                        const x = Math.round((e.clientX - rect.left) *
                                  ({self.frame_w} / rect.width));
                        const y = Math.round((e.clientY - rect.top) *
                                  ({self.frame_h} / rect.height));
                        fetch('/tap', {{
                            method: 'POST',
                            headers: {{'Content-Type':'application/json', 'X-Token': TOKEN}},
                            body: JSON.stringify({{x: x, y: y}})
                        }}).then(r => r.json()).then(d => {{
                            status.innerText = 'Tap sent: (' + x + ', ' + y + ')';
                        }});
                    }});
                </script>
            </body>
            </html>
            """

        @self.app.route('/frame.jpg')
        def frame_jpg():
            jpeg = self._latest_jpeg()
            if jpeg is None:
                return Response(status=503, headers={'Retry-After': '1'})
            return Response(jpeg, mimetype='image/jpeg',
                            headers={'Cache-Control': 'no-store'})

        @self.app.route('/stream')
        def stream():
            return Response(self._mjpeg_generator(),
                           mimetype='multipart/x-mixed-replace; boundary=frame')

        @self.app.route('/tap', methods=['POST'])
        def tap():
            # Anyone who can reach this port can pick the drone's target, so an
            # optional shared token is supported (gcs.token in config.yaml).
            if self.token and request.headers.get('X-Token', '') != self.token \
                    and request.args.get('token', '') != self.token:
                return jsonify({'status': 'forbidden'}), 403
            data = request.get_json(silent=True)
            try:
                x, y = int(data['x']), int(data['y'])
            except (TypeError, KeyError, ValueError):
                return jsonify({'status': 'bad request: need integer x, y'}), 400
            if not (0 <= x <= self.frame_w and 0 <= y <= self.frame_h):
                return jsonify({'status': 'bad request: outside frame'}), 400
            with self._tap_lock:
                self._tap = (x, y)
            return jsonify({'status': 'ok', 'x': x, 'y': y})

    def _latest_jpeg(self):
        """JPEG of the newest frame, encoded once per new frame however many viewers ask."""
        with self._frame_lock:
            frame, seq = self._frame, self._frame_seq
            if frame is None:
                return None
            if self._jpeg_seq == seq and self._jpeg is not None:
                return self._jpeg
            frame = frame.copy()
        ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            return None
        with self._frame_lock:
            self._jpeg, self._jpeg_seq = jpeg.tobytes(), seq
            return self._jpeg

    def _mjpeg_generator(self):
        while True:
            with self._frame_lock:
                frame = None if self._frame is None else self._frame.copy()

            if frame is not None:
                ok, jpeg = cv2.imencode('.jpg', frame,
                                        [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
                if ok:
                    yield (b'--frame\r\n'
                           b'Content-Type: image/jpeg\r\n\r\n' +
                           jpeg.tobytes() + b'\r\n')
            time.sleep(self.frame_period)

    def update_frame(self, frame):
        """Call this every loop iteration with the annotated frame."""
        with self._frame_lock:
            self._frame = frame
            self._frame_seq += 1

    def consume_tap(self):
        """Returns (x, y) once, then resets to None. Call every frame."""
        with self._tap_lock:
            t = self._tap
            self._tap = None
            return t

    def start(self):
        def _run():
            self.app.run(host=self.host, port=self.port,
                         debug=False, use_reloader=False,
                         threaded=True)
        thread = threading.Thread(target=_run, daemon=True)
        thread.start()
        print(f"[GCS_SERVER] Running on http://0.0.0.0:{self.port}")
        print("[GCS_SERVER] Open from Windows browser at:")
        print(f"             http://<WSL2-IP>:{self.port}")


if __name__ == '__main__':
    import numpy as np
    gcs = GCSServer()
    gcs.start()

    print("Streaming test pattern. Open the URL above and tap the frame.")
    try:
        while True:
            frame = np.full((480, 640, 3), 60, dtype='uint8')
            cv2.putText(frame, "TEST FEED", (220, 240),
                       cv2.FONT_HERSHEY_SIMPLEX, 1, (0,255,0), 2)
            gcs.update_frame(frame)

            tap = gcs.consume_tap()
            if tap:
                print(f"\n[TAP RECEIVED] {tap}")

            time.sleep(0.04)
    except KeyboardInterrupt:
        print("\nStopped.")
