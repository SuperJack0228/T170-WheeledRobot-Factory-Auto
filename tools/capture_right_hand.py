#!/usr/bin/env python3
"""Save right-hand camera frames. Enter takes one photo. No motors."""

import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs
import yaml

ROOT = Path(__file__).resolve().parents[1]
CAMERA_YAML = ROOT / "config/robots/TH-T170C-0120/cameras/realsense_cameras.yaml"
OUT_DIR = ROOT / "handpicture"
WIDTH, HEIGHT, FPS = 1280, 720, 15


def right_hand():
    data = yaml.safe_load(CAMERA_YAML.read_text())
    node = data["realsense"]["right_hand"]
    serial = str(node["serial"])
    rotation = int(node.get("image_rotation_deg", 180))
    if rotation not in (0, 180):
        raise SystemExit(f"右手 image_rotation_deg 只能是 0 或 180，当前是 {rotation}")
    return serial, rotation


def main():
    serial, rotation = right_hand()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(serial)
    config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)
    try:
        pipeline.start(config)
    except RuntimeError as exc:
        raise SystemExit(
            f"打不开右手相机 SN={serial}：{exc}\n"
            "如果 t170_factory 正在运行，先停掉它。这个脚本不启动电机。"
        ) from exc
    print(f"右手相机 SN={serial} {WIDTH}x{HEIGHT} 旋转 {rotation}°")
    print(f"照片保存到 {OUT_DIR}")
    print("回车拍一张，输入 q 再回车退出。")
    try:
        for _ in range(8):
            pipeline.wait_for_frames(5000)
        count = 0
        while True:
            line = input("回车拍照> ")
            if line.strip().lower() in {"q", "quit", "exit"}:
                break
            frames = pipeline.wait_for_frames(5000)
            color = frames.get_color_frame()
            if not color:
                print("这一帧是空的，再按一次回车。")
                continue
            image = np.asanyarray(color.get_data())
            if rotation == 180:
                image = cv2.rotate(image, cv2.ROTATE_180)
            count += 1
            path = OUT_DIR / f"{datetime.now():%Y%m%d_%H%M%S}_{count:03d}.jpg"
            if not cv2.imwrite(str(path), image):
                print(f"保存失败 {path}")
                continue
            print(f"已保存 {path}")
    except KeyboardInterrupt:
        print()
    finally:
        pipeline.stop()


if __name__ == "__main__":
    try:
        main()
    except EOFError:
        sys.exit(0)
