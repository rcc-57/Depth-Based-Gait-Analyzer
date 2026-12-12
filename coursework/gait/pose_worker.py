"""Local landmark inference. stdin/stdout use a fixed binary protocol, diagnostics go to stderr."""

import struct
import sys

import mediapipe as mp
import numpy as np


def main():
    source, sink = sys.stdin.buffer, sys.stdout.buffer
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
    with mp.tasks.vision.PoseLandmarker.create_from_options(options) as model:
        sink.write(f"GAIT1{mp.__version__:16}".encode("ascii"))
        sink.flush()
        while header := source.read(16):
            width, height, timestamp_ms = struct.unpack("<IIQ", header)
            data = source.read(width * height * 3)
            pixels = np.frombuffer(data, np.uint8).reshape((height, width, 3))
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=pixels)
            poses = model.detect_for_video(image, timestamp_ms).pose_landmarks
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
