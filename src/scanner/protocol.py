from dataclasses import dataclass


@dataclass(frozen=True)
class Sample:
    sensor: str
    esp_us: int
    step: int
    distance_cm: int
    strength: int


def parse_sample(line: str) -> Sample:
    fields = line.split(",")
    if len(fields) != 6 or fields[0] != "D" or fields[1] not in {"side", "top"}:
        raise ValueError(f"Invalid sample: {line!r}")
    sample = Sample(fields[1], *map(int, fields[2:]))
    if (
        sample.esp_us < 0
        or not 0 <= sample.distance_cm <= 65535
        or not 0 <= sample.strength <= 65535
    ):
        raise ValueError(f"Invalid sample values: {line!r}")
    return sample
