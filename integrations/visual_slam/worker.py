#!/usr/bin/env python3
"""Private Unix socket stereo service. Its parent owns the connection lifetime."""
import argparse
import socket
import struct
from pathlib import Path

from stereo import Calibration, Stereo, cv, np

MAGIC = 0x31534456  # VDS1
REQUEST = struct.Struct("<5I")
RESPONSE = struct.Struct("<9I")


def read(sock, count):
    result = bytearray(count)
    view = memoryview(result)
    while len(view):
        n = sock.recv_into(view)
        if not n:
            raise EOFError
        view = view[n:]
    return result


def publish_jpeg(path, image):
    ok, data = cv.imencode(".jpg", image, [cv.IMWRITE_JPEG_QUALITY, 83])
    if not ok:
        raise IOError(f"Cannot encode {path}")
    tmp = path.with_suffix(".tmp")
    tmp.write_bytes(data)
    tmp.replace(path)


def previews(runtime, left, right, disparity, info):
    annotated = cv.cvtColor(left, cv.COLOR_RGB2BGR)
    for pixel, inlier in zip(info["feature_points"], info["inlier_mask"]):
        if inlier:
            cv.circle(annotated, tuple(map(round, pixel)), 2, (116, 247, 167), 1)
    publish_jpeg(runtime / "left.jpg", annotated)
    publish_jpeg(runtime / "right.jpg", cv.cvtColor(right, cv.COLOR_RGB2BGR))
    # Larger disparity means nearer objects. Unknown depth remains black.
    depth = cv.applyColorMap(np.clip(disparity * 6, 0, 255).astype(np.uint8), cv.COLORMAP_TURBO)
    depth[disparity <= 0] = 0
    publish_jpeg(runtime / "depth.jpg", depth)


def serve(sock, root, runtime):
    estimator = None
    try:
        while True:
            magic, index, width, height, sides = REQUEST.unpack(read(sock, REQUEST.size))
            if magic != MAGIC or sides > 7:
                raise ValueError("Malformed VDS1 request")
            if not width and not height:  # reset sequence
                if estimator:
                    estimator.close()
                    estimator = None
                continue
            if width % 2 or height % 2:
                raise ValueError("Images require even dimensions")
            w, h = width // 2, height // 2
            camera = Calibration(w, h, w / 2, .40, w / 2, h / 2)
            if estimator is None:
                estimator = Stereo(root, camera)
            if estimator.index != index or estimator.camera != camera:
                raise ValueError("Out-of-order frame or change in calibration without reset")
            images = []
            for _ in range(2):
                raw = read(sock, width * height * 3)
                rgb = np.frombuffer(raw, np.uint8).reshape(height, width, 3)
                images.append(cv.resize(rgb, (w, h), interpolation=cv.INTER_AREA))
            for bit, name in enumerate(("port", "starboard", "rear")):
                if sides & (1 << bit):
                    raw = read(sock, 320 * 180 * 3)
                    side = np.frombuffer(raw, np.uint8).reshape(180, 320, 3)
                    if runtime:
                        publish_jpeg(runtime / (name + ".jpg"), cv.cvtColor(side, cv.COLOR_RGB2BGR))
            pair = [cv.cvtColor(image, cv.COLOR_RGB2GRAY) for image in images]
            pose, info, disparity = estimator.process(*pair)
            if runtime:
                previews(runtime, *images, disparity, info)
            sample = np.asarray(estimator.slam.map_points_sample(700), dtype="<f4")
            header = RESPONSE.pack(MAGIC, index, w, h, int(info["tracking_ok"]),
                                   info["num_inliers"], info["features"],
                                   info["valid_stereo_depth"], len(sample))
            sock.sendall(header)
            sock.sendall(pose.astype("<f8", copy=False).tobytes())
            sock.sendall(disparity.astype("<f4", copy=False).tobytes())
            sock.sendall(sample.tobytes())
    except EOFError:
        return
    finally:
        if estimator:
            estimator.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--runtime", type=Path)
    args = parser.parse_args()
    if args.runtime:
        args.runtime.mkdir(parents=True, exist_ok=True)
    with socket.socket(fileno=0) as sock:
        serve(sock, args.root, args.runtime)


if __name__ == "__main__":
    main()
