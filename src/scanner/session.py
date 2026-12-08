import csv
import json
from dataclasses import asdict
from datetime import UTC, datetime
from pathlib import Path
from time import time_ns
from typing import Any
from uuid import uuid4

from .protocol import parse_sample

CSV_FIELDS = [
    "host_ns",
    "sensor",
    "esp_us",
    "step",
    "relative_step",
    "angle_deg_nominal",
    "distance_cm",
    "strength",
]


class Session:
    def __init__(self, base: Path, label: str, nominal_steps: float, metadata: dict):
        stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ")
        self.path = base / f"{stamp}_{label}_{uuid4().hex[:6]}"
        self.path.mkdir(parents=True)
        self.meta: dict[str, Any] = {
            "schema": 2,
            "created_utc": stamp,
            "label": label,
            "steps_per_revolution": nominal_steps,
            "state": "incomplete",
            **metadata,
        }
        self.raw = (self.path / "wire.jsonl").open("w", encoding="utf-8", buffering=1)
        self.csv_file = (self.path / "samples.csv").open("w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.csv_file, fieldnames=CSV_FIELDS)
        self.writer.writeheader()
        self.counts = {"side": 0, "top": 0}
        self.parse_errors = 0
        self.write_meta()

    def write_meta(self) -> None:
        path = self.path / "metadata.json"
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.meta, indent=2, ensure_ascii=False), encoding="utf-8")
        tmp.replace(path)

    def log(self, raw: bytes) -> str:
        host_ns = time_ns()
        line = raw.decode("ascii", errors="backslashreplace")
        entry = {"host_ns": host_ns, "direction": "rx", "line": line, "hex": raw.hex()}
        self.raw.write(json.dumps(entry) + "\n")
        if not line.startswith("D,") or "start" not in self.meta:
            return line

        try:
            sample = parse_sample(line)
        except ValueError:
            self.parse_errors += 1
            return line

        relative = sample.step - self.meta["start"]["step"]
        self.writer.writerow(
            {
                **asdict(sample),
                "host_ns": host_ns,
                "relative_step": relative,
                "angle_deg_nominal": relative * 360 / self.meta["steps_per_revolution"],
            }
        )
        self.counts[sample.sensor] += 1
        if sum(self.counts.values()) % 100 == 0:
            self.csv_file.flush()
        return line

    def sent(self, command: str) -> None:
        self.raw.write(
            json.dumps({"host_ns": time_ns(), "direction": "tx", "line": command}) + "\n"
        )

    def close(self, state: str) -> None:
        self.csv_file.close()
        self.raw.close()
        self.meta.update(state=state, counts=self.counts, sample_parse_errors=self.parse_errors)
        self.write_meta()
