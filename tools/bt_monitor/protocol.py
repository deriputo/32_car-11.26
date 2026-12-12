"""纯 Python 协议解析。串口分块、校验、字段验证与界面独立。"""
from dataclasses import dataclass
import re

TEL_FIELDS = (
    "ms", "target_l", "speed_l", "target_r", "speed_r", "pwm_l", "pwm_r",
    "sensors", "line_err", "turn", "err_mask", "stage", "angle_deg", "capture_ticks", "stop_reason", "capture_kind", "recovering",
)
ERROR_LABELS = {
    1: "丢线全白", 2: "全黑／十字路口", 3: "左轮堵转／无脉冲",
    4: "右轮堵转／无脉冲", 5: "采样丢拍", 6: "左轮 PWM 饱和", 7: "右轮 PWM 饱和",
}
MAX_FRAME_BYTES = 112
U32_MASK = (1 << 32) - 1


@dataclass(frozen=True, slots=True)
class Telemetry:
    ms: int
    target_l: float
    speed_l: float
    target_r: float
    speed_r: float
    pwm_l: float
    pwm_r: float
    sensors: str
    line_err: float
    turn: float
    err_mask: int

    stage: int | None = None
    angle_deg: int | None = None
    capture_ticks: int | None = None
    stop_reason: int | None = None

    capture_kind: int | None = None
    recovering: int | None = None

    def csv_row(self):
        # 保留协议精度及传感器前导零。
        return (
            self.ms, f"{self.target_l:.1f}", f"{self.speed_l:.1f}",
            f"{self.target_r:.1f}", f"{self.speed_r:.1f}", f"{self.pwm_l:.1f}",
            f"{self.pwm_r:.1f}", self.sensors, f"{self.line_err:.2f}",
            f"{self.turn:.1f}", f"0x{self.err_mask:02X}",
            self.stage, self.angle_deg, self.capture_ticks, self.stop_reason, self.capture_kind, self.recovering,
        )


@dataclass(frozen=True, slots=True)
class ErrorEvent:
    ms: int
    code: int
    state: bool
    detail: int

    @property
    def bit(self):
        return 1 << (self.code - 1)


@dataclass(frozen=True, slots=True)
class Acknowledgement:
    command: str


class ChecksumError(ValueError):
    pass


def _uint(value):
    if not re.fullmatch(rb"[0-9]{1,10}", value) or int(value) > U32_MASK:
        raise ValueError("invalid uint32")
    return int(value)


def _fixed(value, places):
    if not re.fullmatch(rb"-?[0-9]{1,10}\.[0-9]{%d}" % places, value):
        raise ValueError("invalid fixed point")
    return float(value)


def parse_frame(frame):
    if not frame.startswith(b"$") or not frame.endswith(b"\r\n") or len(frame) > MAX_FRAME_BYTES:
        raise ValueError("invalid framing")
    body, separator, checksum = frame[1:-2].partition(b"*")
    if not separator or not re.fullmatch(rb"[0-9A-F]{2}", checksum):
        raise ValueError("invalid checksum field")
    actual = 0
    for byte in body:
        actual ^= byte
    if actual != int(checksum, 16):
        raise ChecksumError("XOR mismatch")

    kind, *fields = body.split(b",")
    if kind == b"TEL" and len(fields) in (11, 15, len(TEL_FIELDS)):
        if not re.fullmatch(rb"[01]{4}", fields[7]):
            raise ValueError("invalid sensors")
        if not re.fullmatch(rb"0x[0-9A-F]{2}", fields[10]):
            raise ValueError("invalid error mask")
        return Telemetry(
            _uint(fields[0]), *(_fixed(value, 1) for value in fields[1:7]),
            fields[7].decode("ascii"), _fixed(fields[8], 2),
            _fixed(fields[9], 1), int(fields[10], 16), *map(_uint, fields[11:]),
        )
    if kind == b"ERR" and len(fields) == 4:
        ms, code, state, detail = map(_uint, fields)
        if code in ERROR_LABELS and fields[2] in (b"0", b"1"):
            return ErrorEvent(ms, code, bool(state), detail)
    if kind == b"ACK":
        command = b",".join(fields)
        if re.fullmatch(rb"[A-Z0-9]+(?:,[A-Z0-9]+){0,2}", command):
            return Acknowledgement(command.decode("ascii"))
    raise ValueError("unknown frame or invalid field count")


class StreamDecoder:
    def __init__(self):
        self.partial = bytearray()
        self.bad_checksum = 0
        self.malformed = 0

    def feed(self, data):
        for byte in data:
            if byte == ord("$"):
                if self.partial:
                    self.malformed += 1
                self.partial = bytearray(b"$")
            elif self.partial:
                self.partial.append(byte)
                if len(self.partial) > MAX_FRAME_BYTES:
                    self.malformed += 1
                    self.partial.clear()
                elif byte == ord("\n"):
                    try:
                        frame = parse_frame(self.partial)
                    except ChecksumError:
                        self.bad_checksum += 1
                    except ValueError:
                        self.malformed += 1
                    else:
                        yield frame
                    finally:
                        self.partial.clear()


class SampleClock:
    """将 MCU tick 展开为绘图秒数，并按遥测周期估算缺帧。"""

    def __init__(self, expected_ms):
        self.expected_ms = expected_ms
        self.last_ms = None
        self.elapsed_ms = 0
        self.estimated_missing = 0

    def update(self, ms):
        reset = False
        if self.last_ms is not None:
            step = (ms - self.last_ms) & U32_MASK
            if step > (1 << 31):
                reset = True
                self.elapsed_ms = 0
            else:
                self.elapsed_ms += step
                periods = (step + self.expected_ms // 2) // self.expected_ms
                self.estimated_missing += max(0, periods - 1)
        self.last_ms = ms
        return self.elapsed_ms / 1000, reset
