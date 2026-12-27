"""Local landmark inference. stdin/stdout use a fixed binary protocol, diagnostics go to stderr."""

from contextlib import nullcontext
import json
import struct
import sys

import mediapipe as mp
import numpy as np


def main():
    source, sink = sys.stdin.buffer, sys.stdout.buffer
    region = sys.argv[2] if len(sys.argv) > 2 else None
    if region not in (None, "full", "center"):
        raise ValueError("Unknown pose region")
    options = mp.tasks.vision.PoseLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(
            model_asset_path=sys.argv[1], delegate=mp.tasks.BaseOptions.Delegate.CPU
        ),
        running_mode=mp.tasks.vision.RunningMode.VIDEO,
        num_poses=2,
        min_pose_detection_confidence=0.5,
        min_pose_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    with (
        mp.tasks.vision.PoseLandmarker.create_from_options(options) as model,
        (open(sys.argv[3], "x", encoding="utf-8") if len(sys.argv) > 3 else nullcontext()) as audit,
    ):
        sink.write(f"GAIT1{mp.__version__:16}".encode("ascii"))
        sink.flush()
        while header := source.read(16):
            width, height, timestamp_ms = struct.unpack("<IIQ", header)
            data = source.read(width * height * 3)
            pixels = np.frombuffer(data, np.uint8).reshape((height, width, 3))
            margin = width // 4 if region == "center" else 0
            if margin:
                pixels = np.ascontiguousarray(pixels[:, margin:width - margin])
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=pixels)
            poses = model.detect_for_video(image, timestamp_ms).pose_landmarks
            # Restore full RGB coordinates before depth alignment, for the cropped region.
            if margin:
                for pose in poses:
                    for point in pose:
                        point.x = (margin + point.x * pixels.shape[1]) / width
            if audit:
                indices = (11, 12, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32)
                candidates = [{i: [p[i].x, p[i].y, p[i].visibility, p[i].presence]
                               for i in indices} for p in poses]
                print(json.dumps({"relative_ms": timestamp_ms, "poses": candidates}),
                      file=audit, flush=True)
            sink.write(struct.pack("<I", len(poses)))
            if len(poses) == 1:
                if len(poses[0]) != 33:
                    raise ValueError("Expected 33 MediaPipe landmarks")
                for point in poses[0]:
                    sink.write(
                        struct.pack("<ffff", point.x, point.y, point.visibility, point.presence)
                    )
            sink.flush()


if __name__ == "__main__":
    main()
