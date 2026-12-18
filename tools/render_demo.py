#!/usr/bin/env python3
"""Compose the recorded RViz viewport and the corresponding ROS samples."""

import argparse
import os
import shutil
import subprocess
from functools import lru_cache
from pathlib import Path

import numpy as np
from check_run import AXES, measure
from PIL import Image, ImageDraw, ImageFont

FPS = 20
WHITE = "#f4f7fc"
MUTED = "#acbdcf"
CYAN = "#51e0da"
ORANGE = "#ffa44f"
LINE = "#34465b"
PANEL = "#192637"


@lru_cache(None)
def font(size, style):
    names = {
        "regular": ("DejaVuSans.ttf", "Arial.ttf"),
        "bold": ("DejaVuSans-Bold.ttf", "Arial Bold.ttf"),
        "mono": ("DejaVuSansMono.ttf", "Menlo.ttc"),
    }
    for name in names[style]:
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    raise RuntimeError("Install fonts-dejavu-core")


def dashboard(data, path, i, finish):
    row = data[i]
    image = Image.new("RGB", (1440, 900), "#0e1826")
    draw = ImageDraw.Draw(image)

    def label(x, y, string, size=20, color=WHITE, style="regular", anchor="lm"):
        draw.text((x, y), string, fill=color, font=font(size, style), anchor=anchor)

    def line(x, y, end, color=LINE, width=1):
        draw.line((x, y, end, y), fill=color, width=width)

    draw.rectangle((32, 29, 39, 75), fill=ORANGE)
    label(59, 53, "Мобильный манипулятор", 40, style="bold")
    label(1406, 55, "Gazebo Harmonic    /    ROS 2 Humble    /    RViz2", 21, MUTED, anchor="rm")

    draw.rectangle((944, 104, 1407, 399), fill=PANEL)
    label(970, 143, "База", 29, CYAN, "bold")
    label(1380, 143, "MAVProxy", 23, WHITE, "mono", "rm")
    line(970, 176, 1380)
    for j, (key, caption) in enumerate([("rc1", "Руль"), ("rc3", "Газ")]):
        y = 211 + 43 * j
        label(970, y, f"MANUAL> rc {key[-1]} {row[key]:.0f}", 23, WHITE, "mono")
        label(1380, y, caption, 20, MUTED, anchor="rm")
    line(970, 288, 1380)
    label(970, 318, "Путь", 19, MUTED)
    label(1189, 318, "Курс от старта", 19, MUTED)
    label(970, 360, f"{path[i]:.2f} м", 32, CYAN, "bold")
    yaw = np.degrees(row["yaw"] - data["yaw"][0])
    label(1189, 360, f"{yaw:+.1f}°", 32, CYAN, "bold")

    draw.rectangle((944, 419, 1407, 791), fill=PANEL)
    label(970, 458, "Рука", 29, ORANGE, "bold")
    label(1380, 458, "/joint_states", 22, WHITE, "mono", "rm")
    line(970, 491, 1380)
    label(970, 518, "Ось", 17, MUTED)
    label(1380, 518, "Угол, рад", 17, MUTED, anchor="rm")
    for j, key in enumerate(AXES):
        value = row[key]
        y = 554 + j * 41
        label(970, y, key, 19, WHITE, "mono")
        line(1120, y, 1280, LINE, 5)
        line(1200, y, 1200 + 63 * value, ORANGE, 5)
        draw.rectangle((1199, y - 6, 1201, y + 6), fill=MUTED)
        label(1380, y, f"{value if abs(value) >= 0.005 else 0:+.2f}", 20, WHITE, "mono", "rm")

    line(32, 820, 1407, LINE, 4)
    line(32, 820, 32 + int(1375 * row["t"] / data["t"][-1]), CYAN, 4)
    if finish:
        status = "Платформа остановлена  ·  Манипулятор в исходной позе"
    elif row["t"] >= 11:
        status = "Остановка базы  ·  Возврат манипулятора"
    elif row["rc1"] != 1500:
        status = "Поворот базы  ·  Движение шести осей"
    else:
        status = "Прямой ход  ·  Движение шести осей"
    label(32, 860, status, 24, WHITE, "bold")
    label(1407, 860, f"t = {row['t']:05.2f} с", 23, MUTED, "mono", "rm")
    return image


def render(source, output):
    measure(source / "telemetry.csv")
    data = np.genfromtxt(source / "telemetry.csv", delimiter=",", names=True)
    path = np.r_[0.0, np.hypot(np.diff(data["x"]), np.diff(data["y"])).cumsum()]
    epoch = float((source / "start.log").read_text())
    offset = data["unix"][0] - epoch
    duration = data["unix"][-1] - data["unix"][0]
    ffmpeg = os.environ.get("FFMPEG") or shutil.which("ffmpeg")
    output.parent.mkdir(parents=True, exist_ok=True)
    # The virtual screen is fixed at 1280 x 800. Only crop the RViz controls.
    command = [
        ffmpeg,
        "-loglevel",
        "error",
        "-y",
        "-ss",
        str(offset),
        "-i",
        str(source / "rviz.mp4"),
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "1440x900",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-filter_complex",
        (
            f"[0:v]trim=duration={duration},crop=880:688:374:72[view];"
            "[1:v][view]overlay=32:104:repeatlast=1,format=yuv420p"
        ),
        "-c:v",
        "libx264",
        "-crf",
        "17",
        "-movflags",
        "+faststart",
        str(output),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        for frame in range(round((duration + 1.8) * FPS)):
            sec = frame / FPS
            i = max(0, data["unix"].searchsorted(data["unix"][0] + sec, side="right") - 1)
            encoder.stdin.write(dashboard(data, path, i, sec >= duration).tobytes())
    if encoder.returncode:
        raise SystemExit(encoder.returncode)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path, nargs="?", default=Path("run"))
    parser.add_argument("output", type=Path, nargs="?", default=Path("demo/demo.mp4"))
    args = parser.parse_args()
    render(args.source, args.output)
