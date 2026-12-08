from collections.abc import Callable
from contextlib import contextmanager
from time import monotonic, sleep

from serial import Serial


class ProtocolError(RuntimeError):
    pass


class Link:
    def __init__(self, serial_port: Serial):
        self.ser = serial_port
        self.buffer = b""

    def send(self, command: str) -> None:
        self.ser.write((command + "\n").encode("ascii"))
        self.ser.flush()

    def read(self) -> bytes | None:
        if b"\n" not in self.buffer:
            self.buffer += self.ser.read(min(4096, self.ser.in_waiting or 1))
        line, newline, remaining = self.buffer.partition(b"\n")
        if newline or len(line) > 65536:
            self.buffer = remaining
            return line.rstrip(b"\r")
        return None

    def until(
        self, reply: str, timeout: float = 4, log: Callable[[bytes], str] | None = None
    ) -> str:
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            raw = self.read()
            if raw is None:
                continue
            line = log(raw) if log else raw.decode("ascii", errors="backslashreplace")
            if line == reply or (reply.endswith(",") and line.startswith(reply)):
                return line
            if line.startswith("ERR,"):
                raise ProtocolError(line)
            if line == "HELLO":
                raise ProtocolError("ESP32 reset")
        raise ProtocolError(f"Timeout waiting for {reply}")


@contextmanager
def connect(port: str):
    ser = Serial(baudrate=230400, timeout=0.05, write_timeout=1)
    ser.port = port
    ser.dtr = False
    ser.rts = False
    try:
        ser.open()
        sleep(2)
        ser.reset_input_buffer()
        link = Link(ser)
        link.send("HELLO")
        link.until("HELLO")
        yield link
    finally:
        ser.close()
