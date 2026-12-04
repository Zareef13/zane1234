#!/usr/bin/env python3
"""Read-only end-to-end check of the camera-enabled simulator's website."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time
import urllib.error
import urllib.request

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8080')
    parser.add_argument('--timeout', type=float, default=90)
    parser.add_argument('--save-dir', type=Path, default=Path('/tmp/dashboard-check'))
    args = parser.parse_args()
    base = args.url.rstrip('/')
    deadline = time.monotonic()+args.timeout
    args.save_dir.mkdir(parents=True, exist_ok=True)

    def get(path):
        with urllib.request.urlopen(base+path, timeout=5) as response:
            return response.read()

    required = ('goal', 'planned_path', 'scan', 'odometry', 'velocity', 'camera_info', 'road')
    while time.monotonic() < deadline:
        try:
            data = json.loads(get('/status'))
            if (data.get('map') and data.get('pose') is not None
                    and all(key in data.get('telemetry', {}) for key in required)):
                break
        except (urllib.error.URLError, TimeoutError):
            pass
        time.sleep(.5)
    else:
        raise SystemExit('Timed out: start demo_arena with road_vision:=true and dashboard:=true; wait for an exploration goal.')

    def check_camera(camera):
        remaining = max(1, deadline-time.monotonic())
        with urllib.request.urlopen(base+'/stream?camera='+camera, timeout=remaining) as response:
            buffer = b''
            while time.monotonic() < deadline:
                chunk = response.read1(65536)
                if not chunk:
                    break
                buffer += chunk
                first = buffer.find(b'\xff\xd8')
                last = buffer.find(b'\xff\xd9', max(0, first+2))
                if first >= 0 and last >= 0:
                    jpeg = buffer[first:last+2]
                    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                    if image is None:
                        raise AssertionError(f'Invalid {camera} JPEG')
                    (args.save_dir/(camera+'.jpg')).write_bytes(jpeg)
                    return camera, image.shape[:2]
                if len(buffer) > 8_000_000:
                    raise AssertionError(f'Oversized/invalid {camera} stream')
        raise AssertionError(f'No {camera} image before timeout')

    with ThreadPoolExecutor(max_workers=3) as pool:
        images = list(pool.map(check_camera, ('raw', 'road', 'mask')))
    assert len({shape for _, shape in images}) == 1, 'Camera and overlay dimensions differ'
    # Request a matching map version; a newer map can arrive during the HTTP request.
    while time.monotonic() < deadline:
        data = json.loads(get('/status'))
        try:
            png = get('/map.png?v='+str(data['map']['version']))
            break
        except urllib.error.HTTPError as error:
            if error.code != 503:
                raise
    else:
        raise AssertionError('Could not obtain a matching map image')
    occupancy = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_GRAYSCALE)
    assert occupancy is not None and occupancy.shape == (data['map']['height'], data['map']['width'])
    (args.save_dir/'map.png').write_bytes(png)
    (args.save_dir/'status.json').write_text(json.dumps(data, indent=2)+'\n')
    print('PASS: map, pose, goal, path, sensor/road data, and raw/road/mask camera views.')
    print(f'Saved images and telemetry to {args.save_dir}')


if __name__ == '__main__':
    main()
