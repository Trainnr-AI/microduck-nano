#!/usr/bin/env python3
"""Serve the USB camera as MJPEG over HTTP on 127.0.0.1 only (reach it through an SSH tunnel).

    python3 cam_stream.py [--dev /dev/video2] [--port 8090] [--size 640x480]
    /stream     multipart MJPEG (what trainnr's start_capture reads)
    /frame.jpg  the latest frame
"""
import argparse
import glob
import http.server
import subprocess
import threading

ap = argparse.ArgumentParser()
ap.add_argument('--dev', default=None)
ap.add_argument('--port', type=int, default=8090)
ap.add_argument('--size', default='640x480')
a = ap.parse_args()

dev = a.dev or (sorted(glob.glob('/dev/v4l/by-id/*video-index0')) or ['/dev/video2'])[0]
w, h = a.size.split('x')
latest = [None]
cond = threading.Condition()


def reader():
    p = subprocess.Popen(['v4l2-ctl', '-d', dev, f'--set-fmt-video=width={w},height={h},pixelformat=MJPG',
                          '--stream-mmap', '--stream-count=0', '--stream-to=-'],
                         stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    buf = b''
    while True:
        chunk = p.stdout.read(65536)
        if not chunk:
            break
        buf += chunk
        while True:
            s = buf.find(b'\xff\xd8')
            e = buf.find(b'\xff\xd9', s + 2) if s >= 0 else -1
            if s < 0 or e < 0:
                break
            frame, buf = buf[s:e + 2], buf[e + 2:]
            with cond:
                latest[0] = frame
                cond.notify_all()


class H(http.server.BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path.startswith('/frame'):
            with cond:
                cond.wait_for(lambda: latest[0] is not None, timeout=5)
                f = latest[0]
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(f)))
            self.end_headers()
            self.wfile.write(f)
            return
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        last = None
        try:
            while True:
                with cond:
                    cond.wait_for(lambda: latest[0] is not last, timeout=5)
                    f = last = latest[0]
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                 + str(len(f)).encode() + b'\r\n\r\n' + f + b'\r\n')
        except (BrokenPipeError, ConnectionResetError):
            pass


threading.Thread(target=reader, daemon=True).start()
print(f'camera {dev} {a.size} on http://127.0.0.1:{a.port}/stream', flush=True)
http.server.ThreadingHTTPServer(('127.0.0.1', a.port), H).serve_forever()
