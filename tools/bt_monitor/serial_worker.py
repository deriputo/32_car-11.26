"""后台拥有串口和 CSV 文件。主线程只取出有限长度的批次。"""
from collections import deque
import csv
from dataclasses import dataclass, replace
from datetime import datetime
from pathlib import Path
from threading import Event, Lock, Thread
from time import monotonic

import serial

from protocol import TEL_FIELDS, SampleClock, StreamDecoder, Telemetry

DIRECTION_COMMANDS = frozenset(("RC,F", "RC,B", "RC,L", "RC,R"))


@dataclass(frozen=True, slots=True)
class WorkerStatus:
    connection: str = "正在连接"
    finished: bool = False
    total: int = 0
    bad_checksum: int = 0
    malformed: int = 0
    estimated_missing: int = 0
    ui_dropped: int = 0
    recording: bool = False
    record_path: str = ""
    record_error: str = ""


class SerialWorker(Thread):
    def __init__(self, port, baud, period_ms, output_dir):
        super().__init__(name="bt-serial-reader")
        self.port = port
        self.baud = baud
        self.output_dir = Path(output_dir)
        self.stop_requested = Event()
        self._lock = Lock()
        self._events = deque(maxlen=4096)
        self._status = WorkerStatus()
        self._record_requested = False
        self._commands = deque()
        self._record_file = None
        self._csv = None
        self._decoder = StreamDecoder()
        self._clock = SampleClock(period_ms)

    def _update(self, **changes):
        with self._lock:
            self._status = replace(self._status, **changes)

    def batch(self):
        with self._lock:
            batch = [self._events.popleft() for _ in range(min(256, len(self._events)))]
            return batch, self._status, bool(self._events)

    def request_recording(self, enabled):
        with self._lock:
            self._record_requested = enabled

    def send_command(self, command):
        with self._lock:
            if command == "STOP":
                self._commands.clear()
                self._commands.appendleft(command)
                return
            if command.startswith("MODE,"):
                self._commands = deque(item for item in self._commands if item == "STOP")
            elif command in DIRECTION_COMMANDS or command in ("HB", "RC,S"):
                # 始终保留急停和最近的模式选择，合并未上串口的方向心跳。
                discard = DIRECTION_COMMANDS | {"HB"}
                if command == "RC,S":
                    discard |= {"RC,S"}
                self._commands = deque(item for item in self._commands if item not in discard)
            if len(self._commands) < 16:
                self._commands.append(command)

    def _write_command(self, port, command):
        data = (command + "\n").encode("ascii")
        if port.write(data) != len(data):
            raise serial.SerialTimeoutException("控制指令未完整写入串口")

    def _send_next(self, port):
        with self._lock:
            command = self._commands.popleft() if self._commands else None
        if command is not None:
            self._write_command(port, command)

    def _send_disconnect_stop(self, port):
        with self._lock:
            requested = "STOP" if "STOP" in self._commands else "RC,S"
        self._write_command(port, requested)

    def _close_recording(self):
        output = self._record_file
        self._record_file = None
        self._csv = None
        if output is not None:
            output.close()
        self._update(recording=False)

    def _recording_error(self, error):
        with self._lock:
            self._record_requested = False
        try:
            self._close_recording()
        except OSError:
            pass
        self._update(recording=False, record_error=str(error))

    def _sync_recording(self):
        with self._lock:
            requested = self._record_requested
        try:
            if requested and self._record_file is None:
                self.output_dir.mkdir(parents=True, exist_ok=True)
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                path = self.output_dir / f"telemetry_{timestamp}.csv"
                self._record_file = path.open("x", newline="", encoding="utf-8-sig")
                self._csv = csv.writer(self._record_file)
                self._csv.writerow(TEL_FIELDS)
                self._record_file.flush()
                self._update(recording=True, record_path=str(path), record_error="")
            elif not requested and self._record_file is not None:
                self._close_recording()
        except OSError as error:
            self._recording_error(error)

    def _handle_bytes(self, data):
        decoded = []
        for frame in self._decoder.feed(data):
            if isinstance(frame, Telemetry):
                seconds, reset = self._clock.update(frame.ms)
                if self._csv is not None:
                    try:
                        self._csv.writerow(frame.csv_row())
                    except OSError as error:
                        self._recording_error(error)
                decoded.append((frame, seconds, reset))
            else:
                command = getattr(frame, "command", "")
                if self._record_file and command.startswith("TASK,"):
                    try:
                        with Path(self._record_file.name).with_suffix(".task.log").open("a", encoding="utf-8") as log:
                            print(datetime.now().isoformat(), command, file=log)
                    except OSError as error:
                        self._update(record_error=str(error))
                decoded.append((frame, None, False))
        with self._lock:
            trimmed = max(0, len(decoded) + len(self._events) - self._events.maxlen)
            self._events.extend(decoded)
            self._status = replace(
                self._status, total=self._status.total + len(decoded),
                bad_checksum=self._decoder.bad_checksum, malformed=self._decoder.malformed,
                estimated_missing=self._clock.estimated_missing,
                ui_dropped=self._status.ui_dropped + trimmed,
            )

    def run(self):
        reason = "已断开"
        try:
            with serial.Serial(self.port, self.baud, timeout=0.02, write_timeout=0.08) as port:
                self._update(connection=f"已连接 {self.port}")
                last_flush = monotonic()
                while not self.stop_requested.is_set():
                    self._send_next(port)
                    self._sync_recording()
                    data = port.read(max(1, min(port.in_waiting, 4096)))
                    if data:
                        self._handle_bytes(data)
                    now = monotonic()
                    if self._record_file is not None and now - last_flush >= 1:
                        try:
                            self._record_file.flush()
                        except OSError as error:
                            self._recording_error(error)
                        last_flush = now
                self._send_disconnect_stop(port)
        except (serial.SerialException, OSError, ValueError) as error:
            reason = f"串口异常：{error}"
        finally:
            try:
                self._close_recording()
            except OSError as error:
                self._recording_error(error)
            self._update(connection=reason, finished=True)
