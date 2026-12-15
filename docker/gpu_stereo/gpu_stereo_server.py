#!/usr/bin/env python3
"""Stereo disparity on the Jetson Nano GPU (VPI 1.2, CUDA), served to the ROS container.

Runs on the Nano itself (python3.6 + python3-vpi1 from JetPack), not in the container: the
container has no GPU access. The container and the host share the network, so stereo_obstacle.py
in the container sends each image pair to 127.0.0.1:PORT and gets the disparity back, in the
same fixed-point form as OpenCV StereoSGBM.compute (int16, disparity x 16, < 0 = no match).

Protocol (one pair per request, keep-alive): request header '<4sHHH' b'DSP1', height, width,
maxdisp; then left and right uint8 images (height*width each). Reply: int16 disparity
(height*width*2 bytes) or a 0-height header on error.

  python3 gpu_stereo_server.py            # on the Nano host, ~/jetbot_ros2/config/gpu_stereo/
"""
import socket
import struct
import sys
import threading
import time

import numpy as np
import vpi

PORT = 7712
HEAD = struct.Struct('<4sHHH')


def recv_exact(conn, n):
    buf = bytearray(n)
    view, got = memoryview(buf), 0
    while got < n:
        k = conn.recv_into(view[got:], n - got)
        if not k:
            raise EOFError
        got += k
    return buf


def disparity(left, right, maxdisp, stream):
    with vpi.Backend.CUDA:
        l16 = vpi.asimage(left).convert(vpi.Format.U16, scale=1)
        r16 = vpi.asimage(right).convert(vpi.Format.U16, scale=1)
        out = vpi.stereodisp(l16, r16, window=5, maxdisp=maxdisp, quality=6)
    d = out.cpu().astype(np.int32)           # Q10.5 fixed point (x32)
    d = d // 2                                # -> x16 like OpenCV SGBM
    d[d <= 0] = -16                           # no match
    return d.astype(np.int16)


def serve(conn, lock):
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    try:
        while True:
            magic, h, w, maxdisp = HEAD.unpack(recv_exact(conn, HEAD.size))
            if magic != b'DSP1':
                return
            left = np.frombuffer(recv_exact(conn, h * w), np.uint8).reshape(h, w)
            right = np.frombuffer(recv_exact(conn, h * w), np.uint8).reshape(h, w)
            try:
                with lock:
                    d = disparity(left, right, maxdisp, None)
                conn.sendall(HEAD.pack(b'DSP1', h, w, maxdisp) + d.tobytes())
            except Exception as error:      # bad size etc.: tell the client to fall back
                sys.stderr.write('disparity failed: %r\n' % (error,))
                conn.sendall(HEAD.pack(b'DSP1', 0, 0, 0))
    except (EOFError, OSError):
        pass
    finally:
        conn.close()


def main():
    lock = threading.Lock()
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('127.0.0.1', PORT))
    srv.listen(4)
    disparity(np.zeros((240, 464), np.uint8), np.zeros((240, 464), np.uint8), 144, None)   # warm up CUDA
    print('%s gpu stereo on 127.0.0.1:%d' % (time.strftime('%H:%M:%S'), PORT), flush=True)
    while True:
        conn, _ = srv.accept()
        threading.Thread(target=serve, args=(conn, lock), daemon=True).start()


if __name__ == '__main__':
    main()
