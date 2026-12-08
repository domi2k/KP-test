import csv
import re
from pathlib import Path
from statistics import median, pstdev
from typing import Annotated

import typer
from rich.console import Console
from rich.table import Table

from .session import Session
from .transport import Link, ProtocolError, connect

app = typer.Typer(no_args_is_help=True, help="ESP32 parcel scanner laboratory tools")
console = Console()

Port = Annotated[
    str, typer.Option("--port", "-p", envvar="SCANNER_PORT", help="COM5 or /dev/ttyUSB0")
]
Speed = Annotated[int, typer.Option(min=50, max=600, help="Maximum half-steps/s")]
StepsPerRev = Annotated[
    float, typer.Option(min=100.0, max=100000.0, help="Calibrated half-steps/turn")
]


def fail(exc: Exception) -> None:
    console.print(f"Error: {exc}", style="red", markup=False)
    raise typer.Exit(1)


@app.command(help="List serial ports.")
def ports() -> None:
    from serial.tools.list_ports import comports

    for port in comports():
        console.print(f"{port.device:18} {port.description}", markup=False)


@app.command(help="Check whether the ESP32 responds.")
def ping(port: Port) -> None:
    try:
        with connect(port):
            console.print("HELLO")
    except (OSError, ProtocolError) as exc:
        fail(exc)


def read_status(link: Link, log=None) -> tuple[str, int]:
    link.send("STATUS")
    _, mode, step = link.until("STATE,", log=log).split(",")
    return mode, int(step)


@app.command(help="Show motor state and position.")
def status(port: Port) -> None:
    try:
        with connect(port) as link:
            mode, step = read_status(link)
        console.print(f"Motor: {mode}, logical step: {step}", markup=False)
    except (OSError, ProtocolError, ValueError) as exc:
        fail(exc)


def acquire(
    port: str,
    command: str,
    label: str,
    output: Path,
    steps_per_rev: float,
    timeout: float,
    note: str,
) -> Path:
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,60}", label):
        raise ValueError("Label: use 1-60 letters, digits, underscores or hyphens")

    mode = command.split()[0]
    with connect(port) as link:
        session = Session(
            output, label, steps_per_rev, {"port": port, "command": command, "note": note}
        )
        state = "incomplete"
        active = False
        try:
            console.print(f"Saving: {session.path}", markup=False)
            session.sent("STATUS")
            current_mode, origin = read_status(link, session.log)
            if current_mode != "IDLE":
                raise ProtocolError("Device is not idle; use stop first")

            session.sent(command)
            active = True
            link.send(command)
            link.until(f"START,{mode}", timeout=5, log=session.log)
            session.meta["start"] = {"mode": mode, "step": origin}
            session.write_meta()

            done = link.until(f"DONE,{mode},", timeout=timeout, log=session.log)
            _, _, reason, step = done.split(",")
            session.meta["done"] = {"mode": mode, "reason": reason, "step": int(step)}
            active = False
            state = "complete" if reason == "COMPLETE" else "stopped"
        except KeyboardInterrupt:
            state = "interrupted"
            console.print("Interrupted; requesting STOP.")
        finally:
            if active:
                try:
                    link.send("STOP")
                    session.sent("STOP")
                    link.until("OK, STOP", timeout=3, log=session.log)
                except (OSError, ProtocolError) as exc:
                    console.print(f"STOP not confirmed: {exc}", style="red", markup=False)
            session.close(state)
            console.print(f"{state}: {session.counts}", markup=False)

        if state == "interrupted":
            raise typer.Exit(130)
        if state != "complete":
            raise ProtocolError(f"Operation ended: {state}")
        if mode in {"CAPTURE", "SCAN"} and not all(session.counts.values()):
            console.print("Warning: missing samples from at least one LiDAR.", style="yellow")
        return session.path


def run_operation(*args) -> None:
    try:
        acquire(*args)
    except (OSError, ProtocolError, ValueError) as exc:
        fail(exc)


@app.command(help="Capture stationary data for diagnosis or calibration (no motor motion).")
def capture(
    port: Port,
    seconds: Annotated[float, typer.Option(min=0.1, max=120)] = 10,
    label: str = "stationary",
    output: Path = Path("data"),
    steps_per_rev: StepsPerRev = 4096,
    note: str = "",
) -> None:
    run_operation(
        port, f"CAPTURE {round(seconds * 1000)}", label, output, steps_per_rev, seconds + 10, note
    )


@app.command(help="Move relative half-steps, without acquisition; negative reverses direction.")
def jog(
    port: Port,
    steps: Annotated[int, typer.Option(min=-20000, max=20000)] = 256,
    speed: Speed = 150,
    output: Path = Path("data"),
) -> None:
    if not steps:
        raise typer.BadParameter("steps must be nonzero")
    run_operation(
        port,
        f"JOG {steps} {speed}",
        "jog",
        output,
        4096,
        abs(steps) / speed + 20,
        "motor diagnostic",
    )


@app.command(help="Rotate and record each valid frame from both sensors to a new session.")
def scan(
    port: Port,
    steps: Annotated[int, typer.Option(min=-20000, max=20000)] = 4096,
    speed: Speed = 250,
    steps_per_rev: StepsPerRev = 4096,
    label: str = "scan",
    output: Path = Path("data"),
    note: str = "",
    calibration: Path | None = None,
    tolerance: Annotated[float, typer.Option(min=0.1)] = 2.0,
) -> None:
    if not steps:
        raise typer.BadParameter("steps must be nonzero")
    try:
        c = None
        if calibration is not None:
            from .dimensions import Calibration

            c = Calibration.load(calibration)
        path = acquire(
            port,
            f"SCAN {steps} {speed}",
            label,
            output,
            steps_per_rev,
            abs(steps) / speed + 20,
            note,
        )
        if c is not None:
            report_dimensions(path, c, tolerance)
    except (OSError, ProtocolError, ValueError, KeyError, TypeError) as exc:
        fail(exc)


@app.command(help="Stop the motor or capture.")
def stop(port: Port) -> None:
    try:
        with connect(port) as link:
            link.send("STOP")
            console.print(link.until("OK, STOP"), markup=False)
    except (OSError, ProtocolError) as exc:
        fail(exc)


@app.command(help="Offline statistics from a session directory or its samples.csv.")
def summary(path: Path) -> None:
    path = path / "samples.csv" if path.is_dir() else path
    try:
        with path.open(newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        table = Table(
            "Sensor", "N", "Rate Hz", "Median cm", "Std cm", "Min..max cm", "Median strength"
        )
        for name in ("side", "top"):
            samples = [r for r in rows if r["sensor"] == name]
            if not samples:
                table.add_row(name, "0", "--", "--", "--", "--", "--")
                continue
            dist = [int(r["distance_cm"]) for r in samples]
            strength = [int(r["strength"]) for r in samples]
            dt = (int(samples[-1]["esp_us"]) - int(samples[0]["esp_us"])) / 1e6
            rate = f"{(len(samples) - 1) / dt:.1f}" if dt > 0 else "--"
            table.add_row(
                name,
                str(len(samples)),
                rate,
                f"{median(dist):.2f}",
                f"{pstdev(dist):.2f}",
                f"{min(dist)}..{max(dist)}",
                f"{median(strength):.0f}",
            )
        console.print(table)
        console.print(
            "Unfiltered statistics; scan variation includes object geometry and invalid distances."
        )
    except (OSError, ValueError, KeyError) as exc:
        fail(exc)


@app.command(help="Build geometry calibration from a measured empty-platform reference.")
def calibrate(
    empty: Annotated[Path, typer.Option(help="Complete empty platform session directory")],
    side_radius_cm: Annotated[float, typer.Option(help="Side sensor to rotation axis (cm)")],
    platform_radius_cm: Annotated[float, typer.Option(help="Platform radius (cm)")],
    side_height_cm: Annotated[float, typer.Option(help="Side beam height above platform (cm)")],
    top_x_cm: float = 0.0,
    top_y_cm: float = 0.0,
    rotation_sign: int = 1,
    side_offset_cm: float = 0.0,
    min_strength: int = 100,
    background_margin_cm: float = 2.0,
    output: Path = Path("calibration.json"),
) -> None:
    from .dimensions import make_calibration

    try:
        c = make_calibration(
            empty,
            side_radius_cm,
            platform_radius_cm,
            side_height_cm,
            top_x_cm,
            top_y_cm,
            rotation_sign,
            side_offset_cm,
            min_strength,
            background_margin_cm,
        )
        c.save(output)
        console.print(
            f"Top baseline: {c.top_baseline_cm:.2f} cm; side background: {c.side_background_cm}"
        )
        console.print(f"Saved {output}", markup=False)
        if c.side_background_cm is None:
            console.print(
                "No stable side background; using platform footprint only.", style="yellow"
            )
    except (OSError, ValueError, KeyError, TypeError) as exc:
        fail(exc)


def report_dimensions(path, calibration, tolerance: float) -> None:
    from .dimensions import reconstruct, save_result

    result, points = reconstruct(path, calibration, tolerance)
    save_result(path, result, points)
    table = Table("Parameter", "Estimate")
    for key, unit in [
        ("length_cm", "cm"),
        ("width_cm", "cm"),
        ("height_cm", "cm"),
        ("center_x_cm", "cm"),
        ("center_y_cm", "cm"),
        ("orientation_deg", "deg"),
        ("volume_cm3", "cm³"),
    ]:
        v = result[key]
        table.add_row(key, f"{v:.1f} {unit}" if v is not None else "unavailable")
    console.print(table)
    console.print(f"Status: {result['status']}; diagnostics: {result['diagnostics']}", markup=False)
    for warning in result["warnings"]:
        console.print(warning, style="yellow", markup=False)
    console.print(f"Saved {path / 'dimensions.json'} and points.csv", markup=False)
    if result["status"] != "ok":
        raise typer.Exit(2)


@app.command(help="Estimate rectangular parcel dimensions from a saved scan (no ESP32 needed).")
def dimensions(
    path: Path,
    calibration: Path = Path("calibration.json"),
    tolerance: Annotated[float, typer.Option(min=0.1)] = 2.0,
) -> None:
    from .dimensions import Calibration

    try:
        report_dimensions(path, Calibration.load(calibration), tolerance)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        fail(exc)


if __name__ == "__main__":
    app()
