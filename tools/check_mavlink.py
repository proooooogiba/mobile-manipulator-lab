#!/usr/bin/env python3
"""Compare the Rover's own MAVLink messages with the MAVProxy inputs."""

import csv
import sys
from pathlib import Path

from pymavlink import mavutil


def verify(folder):
    with (folder / "telemetry.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    expected = {(int(r["rc1"]), int(r["rc3"])) for r in rows}
    start, end = (float(rows[i]["unix"]) for i in (0, -1))
    actual = set()
    params = {}
    armed = []
    disarmed = False
    log = mavutil.mavlink_connection(str(folder / "sitl/mav.tlog"))
    while (msg := log.recv_match(type=["PARAM_VALUE", "HEARTBEAT", "RC_CHANNELS"])) is not None:
        if msg.get_srcSystem() != 1:
            continue
        if msg.get_type() == "PARAM_VALUE":
            params[msg.param_id] = msg.param_value
        elif msg.get_type() == "HEARTBEAT" and msg._timestamp > end:
            disarmed = not bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif start <= msg._timestamp <= end:
            if msg.get_type() == "RC_CHANNELS":
                actual.add((msg.chan1_raw, msg.chan3_raw))
            elif msg.get_type() == "HEARTBEAT":
                armed.append(
                    msg.custom_mode == 0
                    and bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                )
    log.close()
    for key, value in {"SERVO1_FUNCTION": 73, "SERVO3_FUNCTION": 74, "ARMING_SKIPCHK": 0}.items():
        if params.get(key) != value:
            raise ValueError(f"{key} = {params.get(key)}, ожидалось {value}")
    if not armed or not all(armed):
        raise ValueError("Нет подтверждения MANUAL и ARMED на протяжении движения")
    if not disarmed:
        raise ValueError("В журнале нет подтверждения DISARMED после остановки")
    if expected - actual:
        raise ValueError(f"В RC_CHANNELS нет команд {expected - actual}")
    print("Rover SITL подтвердил MANUAL, ARMED, ARMING_SKIPCHK=0 и все пары RC1/RC3")


if __name__ == "__main__":
    verify(Path(sys.argv[1] if len(sys.argv) == 2 else "run"))
