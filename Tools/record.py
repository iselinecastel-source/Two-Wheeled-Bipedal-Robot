"""Records the measurements of the robot, sent over USB by logger.cpp, in a new folder of logs/.

    ./record legs_extended          stop with Ctrl+C
    ./record legs_extended --can    also saves every CAN message
    ./record vibration --wheels     also saves the wheels 1000 times per second
"""

import argparse
import csv
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import serial
from serial.tools import list_ports

import report

PROJECT = Path(__file__).resolve().parent.parent
ESPRESSIF_USB = 0x303A
FAST, SLOW, CAN, EVENT, INFO, WHEELS = 1, 2, 3, 4, 5, 6
BEFORE_FAST, BEFORE_SLOW, BEFORE_EVENT, BEFORE_END = 7, 8, 9, 10
CAN_NAMES = {
    0x01: "heartbeat", 0x03: "error", 0x07: "set state", 0x09: "encoder", 0x0C: "set position",
    0x14: "motor current", 0x15: "temperature", 0x17: "supply", 0x18: "clear errors",
}


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


class Decoder:
    """Separates the messages of the logger from the text printed by the robot."""

    def __init__(self):
        self.buffer = bytearray()
        self.text = bytearray()
        self.damaged = 0

    def feed(self, data):
        """Yields (type, data) for each message, and (None, line) for each line of text."""
        self.buffer += data
        while True:
            start = self.buffer.find(b"\xA5\x5A")
            if start < 0:
                keep = 1 if self.buffer.endswith(b"\xA5") else 0
                end = len(self.buffer) - keep
                yield from self._lines(self.buffer[:end])
                del self.buffer[:end]
                return
            if start > 0:
                yield from self._lines(self.buffer[:start])
                del self.buffer[:start]
            if len(self.buffer) < 5:
                return
            length = self.buffer[3] | self.buffer[4] << 8
            if length > 3000:
                self.damaged += 1
                del self.buffer[:2]
                continue
            if len(self.buffer) < length + 7:
                return
            body = bytes(self.buffer[2:length + 5])
            if crc16(body) != struct.unpack_from("<H", self.buffer, length + 5)[0]:
                self.damaged += 1
                del self.buffer[:2]
                continue
            del self.buffer[:length + 7]
            yield body[0], body[3:]

    def _lines(self, data):
        self.text += data
        while b"\n" in self.text:
            line, _, self.text = self.text.partition(b"\n")
            line = line.decode("utf-8", "replace").strip()
            if line and line.isprintable():
                yield None, line


class Clock:
    """Turns the 32-bit microseconds of the robot into seconds since the beginning of the test."""

    def __init__(self):
        self.last = None
        self.seconds = 0.0

    def read(self, micros):
        if self.last is not None:
            step = (micros - self.last) & 0xFFFFFFFF
            if step >= 0x80000000:      # slightly older message, or the robot restarted
                step = step - 0x100000000 if step > 0xFFFFFFFF - 1_000_000 else 0
            self.seconds += step / 1e6
        self.last = micros
        return self.seconds


class Before:
    """What the robot kept in memory before the recording (black_box.cpp), saved like a test in before/."""

    def __init__(self):
        self.lines = {BEFORE_FAST: [], BEFORE_SLOW: [], BEFORE_EVENT: []}

    def add(self, kind, data):
        if kind != BEFORE_END:
            self.lines[kind].append((struct.unpack_from("<I", data)[0] / 1000, data[4:]))

    def save(self, folder, columns, info):
        """Times are in seconds since the startup of the robot. Returns the folder, None if there is nothing."""
        if not any(self.lines.values()) or not columns:
            return None
        folder = folder / "before"
        folder.mkdir()
        for kind, name, header in ((BEFORE_FAST, "fast.csv", columns[FAST]), (BEFORE_SLOW, "slow.csv", columns[SLOW])):
            with open(folder / name, "w", newline="") as file:
                writer = csv.writer(file)
                writer.writerow(["time_s"] + header)
                for seconds, data in self.lines[kind]:
                    values = struct.unpack(f"<{len(data) // 2}e", data)
                    if len(values) == len(header):
                        writer.writerow([f"{seconds:.3f}"] + ["" if math.isnan(v) else f"{v:.4g}" for v in values])
        with open(folder / "events.csv", "w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["time_s", "source", "event"])
            for seconds, data in self.lines[BEFORE_EVENT]:
                writer.writerow([f"{seconds:.3f}", "robot", data.decode("utf-8", "replace")])
        times = [seconds for lines in self.lines.values() for seconds, _ in lines]
        info = dict(info, test=(info["test"] + " (before the recording)").strip(),
                    duration_s=round(max(times) - min(times), 1), lost_lines=0,
                    lines={"fast": len(self.lines[BEFORE_FAST]), "slow": len(self.lines[BEFORE_SLOW])})
        (folder / "info.json").write_text(json.dumps(info, indent=2) + "\n")
        return folder


def number(value):
    return "" if math.isnan(value) else f"{value:.6g}"


class Recording:
    def __init__(self, folder, with_can, with_wheels):
        self.folder = folder
        folder.mkdir(parents=True)
        self.files = []
        self.clock = Clock()
        self.columns = {}
        self.writers = {}
        self.lines = {FAST: 0, SLOW: 0, CAN: 0, WHEELS: 0}
        self.with_wheels = with_wheels
        self.last_slow = {}
        self.texts = 0
        self.info = {}
        self.before = Before()
        self.events = self._open("events.csv", ["time_s", "source", "event"])
        self.can = self._open("can.csv", ["time_s", "direction", "hip", "message", "id", "data"]) if with_can else None

    def _open(self, name, header):
        file = open(self.folder / name, "w", newline="")
        self.files.append(file)
        writer = csv.writer(file)
        writer.writerow(header)
        return writer

    def set_info(self, info):
        if self.columns:
            return                      # the robot restarted: same files, same columns
        for kind, key, name in ((FAST, "fast_columns", "fast.csv"), (SLOW, "slow_columns", "slow.csv"),
                                (WHEELS, "wheels_columns", "wheels.csv")):
            if kind == WHEELS and not self.with_wheels:
                info.pop(key)
                continue
            self.columns[kind] = info.pop(key).strip(",").split(",")
            self.writers[kind] = self._open(name, ["time_s"] + self.columns[kind])
        self.info["robot"] = info

    def add(self, kind, data):
        if kind is None:
            self.events.writerow([f"{self.clock.seconds:.3f}", "text", data])
            self.texts += 1
            return
        if kind == INFO:
            self.set_info(json.loads(data))
            return
        if BEFORE_FAST <= kind <= BEFORE_END:
            self.before.add(kind, data)
            return

        seconds = f"{self.clock.read(struct.unpack_from('<I', data)[0]):.4f}"
        data = data[4:]
        if kind == EVENT:
            text = data.decode("utf-8", "replace")
            if text:
                self.events.writerow([seconds, "robot", text])
        elif kind in (FAST, SLOW, WHEELS) and kind in self.columns:
            values = struct.unpack(f"<{len(data) // 4}f", data)
            if len(values) != len(self.columns[kind]):
                return
            self.writers[kind].writerow([seconds] + [number(v) for v in values])
            self.lines[kind] += 1
            if kind == SLOW:
                self.last_slow = dict(zip(self.columns[SLOW], values))
        elif kind == CAN and self.can:
            flags, id_low, id_high, length = data[:4]
            identifier = id_low | id_high << 8
            self.can.writerow([
                seconds, "sent" if flags & 1 else "received", identifier >> 5,
                CAN_NAMES.get(identifier & 31, f"command {identifier & 31:#04x}") + (" request" if flags & 2 else ""),
                f"{identifier:#05x}", "" if flags & 2 else data[4:4 + min(length, 8)].hex(" "),
            ])
            self.lines[CAN] += 1

    def save_info(self, damaged):
        self.info["duration_s"] = round(self.clock.seconds, 1)
        self.info["lines"] = {"fast": self.lines[FAST], "slow": self.lines[SLOW], "can": self.lines[CAN],
                              "wheels": self.lines[WHEELS]}
        lost = self.last_slow.get("log_lines_lost", 0)
        self.info["lost_lines"] = 0 if math.isnan(lost) else int(lost)
        self.info["damaged_messages"] = damaged
        (self.folder / "info.json").write_text(json.dumps(self.info, indent=2) + "\n")

    def flush(self):
        for file in self.files:
            file.flush()

    def close(self):
        for file in self.files:
            file.close()


def git(*arguments):
    try:
        return subprocess.run(["git", "-C", str(PROJECT), *arguments],
                              capture_output=True, text=True, timeout=5).stdout.strip()
    except (OSError, subprocess.TimeoutExpired):
        return ""


def other_programs(port):
    """Names of the other programs that use this port, for example the PlatformIO monitor."""
    try:
        lines = subprocess.run(["lsof", "-F", "pc", port], capture_output=True, text=True, timeout=5).stdout.split("\n")
    except (OSError, subprocess.TimeoutExpired):
        return []
    programs = []
    for process, name in zip(lines, lines[1:]):
        if process.startswith("p") and name.startswith("c") and process[1:] != str(os.getpid()):
            programs.append(f"{name[1:]} ({process[1:]})")
    return programs


def connect(port):
    programs = other_programs(port)
    if programs:
        raise serial.SerialException("the USB port is already used by " + ", ".join(programs) +
                                     ".\nClose the PlatformIO monitor (trash icon of its terminal), then try again")
    return serial.Serial(port, 115200, timeout=0.05, write_timeout=1)


def reconnect(robot, port):
    """Tries for 10 s, for example after an unplugged cable. Returns None if it does not work."""
    try:
        robot.close()
    except (serial.SerialException, OSError):
        pass
    for _ in range(20):
        time.sleep(0.5)
        try:
            return connect(port)
        except (serial.SerialException, OSError) as error:
            reason = error
    print(f"Recording stopped: {reason}")
    return None


def find_port():
    """Waits for the robot, so the recording can be started before it."""
    waiting = False
    while True:
        ports = [p.device for p in list_ports.comports() if p.vid == ESPRESSIF_USB]
        if ports:
            return ports[0]
        if not waiting:
            print("Waiting for the robot. Plug the USB port named \"USB\" of the ESP32 into this computer. "
                  "Press Ctrl+C to stop.")
            waiting = True
        time.sleep(0.2)


def main():
    parser = argparse.ArgumentParser(description="Records the measurements of the robot in logs/.")
    parser.add_argument("name", nargs="*", help="name of the test, for example legs_extended")
    parser.add_argument("--can", action="store_true", help="also save every CAN message")
    parser.add_argument("--wheels", action="store_true", help="also save the wheels 1000 times per second")
    parser.add_argument("--port", help="serial port (found automatically by default)")
    parser.add_argument("--logs", type=Path, default=PROJECT / "logs", help=argparse.SUPPRESS)
    arguments = parser.parse_args()

    try:
        port = arguments.port or find_port()
    except KeyboardInterrupt:
        sys.exit("\nStopped.")
    try:
        robot = connect(port)
    except (serial.SerialException, OSError) as error:
        sys.exit(f"Cannot record: {error}")

    now = datetime.now()
    name = re.sub(r"[^\w-]+", "_", " ".join(arguments.name)).strip("_")
    folder = arguments.logs / (now.strftime("%Y-%m-%d_%Hh%Mm%S") + (f"_{name}" if name else ""))
    recording = Recording(folder, arguments.can, arguments.wheels)
    recording.info = {
        "test": name,
        "date": now.isoformat(timespec="seconds"),
        "code_version_on_this_computer": git("log", "-1", "--format=%h %s"),
        "code_modified_since": bool(git("status", "--porcelain", "--untracked-files=no")),
    }

    decoder = Decoder()
    ask = b"LOG" + b" CAN" * arguments.can + b" WHEELS" * arguments.wheels + b"\n"
    last_ask = last_print = 0.0
    print(f"Recording in {folder.relative_to(arguments.logs.parent)}. Press Ctrl+C to stop.")

    try:
        while True:
            try:
                if time.monotonic() - last_ask >= 1:
                    last_ask = time.monotonic()
                    robot.write(ask if recording.columns else ask + b"LOGINFO\n")
                received = robot.read(max(1, robot.in_waiting))
            except (serial.SerialException, OSError) as error:
                print(f"\nUSB problem: {error}")
                robot = reconnect(robot, port)
                if robot is None:
                    break
                print("Connected again.")
                continue
            for kind, data in decoder.feed(received):
                recording.add(kind, data)
            if time.monotonic() - last_print >= 1:
                last_print = time.monotonic()
                recording.flush()
                state = (f"{recording.clock.seconds:7.1f} s   {recording.lines[FAST]} lines   "
                         f"{recording.last_slow.get('log_lines_lost', 0):.0f} lost   "
                         f"wheel loop {recording.last_slow.get('wheel_loop_hz', math.nan):.0f} Hz"
                         if recording.lines[FAST] else "Waiting for the robot (it answers after its initialization)...")
                print("\r" + state.ljust(78), end="", flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        try:
            if robot:
                robot.write(b"LOGSTOP\n")
                robot.close()
        except (serial.SerialException, OSError):
            pass
        recording.save_info(decoder.damaged)
        recording.close()

    before = recording.before.save(folder, recording.columns, recording.info)
    if before:
        print(f"Before the recording: {len(recording.before.lines[BEFORE_EVENT])} events and "
              f"{len(recording.before.lines[BEFORE_FAST])} lines kept by the robot. Graphs: open {report.write(before)}")
    if not recording.lines[FAST]:
        if before:
            return
        if recording.texts:
            print("No measurement received, only text: see events.csv. Is the main program on the robot, up to date?")
        else:
            shutil.rmtree(folder)
            print("Nothing received, so nothing was saved. Is the main program on the robot, up to date?")
        return
    page = report.write(folder)
    size = sum(f.stat().st_size for f in folder.iterdir()) / 1e6
    print(f"Saved {recording.lines[FAST]} lines ({size:.1f} MB). Graphs: open {page}")


if __name__ == "__main__":
    main()
