"""python -m opentune.verify VEHICLE[/goal] [IMAGE]: does the firmware itself deliver the curve?

Runs stock and the candidate in the ECU emulators (tc179x-emu, sh705x-emu), at full load and
held speed, feeding the sensors the air and boost of the model. The firmware then says what
fuel, boost and rail it asks for and which limiter wins. It says nothing about temperatures,
power or whether a part survives: that is not in the emulators."""
from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from . import vehicles


def _expected(work: Path) -> dict:
    return json.loads((work / "result.json").read_text(encoding="utf-8"))["curves"]


def cayenne(files: dict, work: Path, image: Path, points=(1500, 2000, 2500, 3000, 3500, 4000, 4500)) -> list[dict]:
    want = _expected(work)
    script = Path(files["bench"])

    def run(rpm):
        rows = []
        for letter, name, flash in (("o", "Stock", files["stock"]), ("v", "Optimum", str(image))):
            c = want[name]
            at = lambda k: float(np.interp(rpm, c["rpm"], c[k]))
            out = work / "emu" / f"{name}-{rpm}"
            # the simple plant: air, boost and temperatures are imposed here, not worked out by the bench
            env = os.environ | {"FISICA": "0", "AIRE": f"{at('air') * 1.06:.0f}", "TURBO": f"{min(at('boost') * 10, 2900):.0f}"}
            # the launcher takes a pair of images; the same one twice keeps air and boost its own
            subprocess.run([files["sh"], script.as_posix(), flash, flash, str(rpm), out.as_posix()], env=env,
                           capture_output=True, timeout=600)
            text = (out / f"o_{rpm}.txt").read_text(encoding="latin-1")

            def ram(n):
                m = re.findall(rf"^\s+0x[0-9a-f]{{8}}\s+{n}\s+(\S+)", text, re.M)
                return float(m[-1]) if m else float("nan")

            def did(k, scale):
                m = re.search(f"<- 62 {k} (..) (..)", text)
                return int(m[1] + m[2], 16) * scale if m else float("nan")

            rows.append({"image": name, "rpm": rpm, "fuel": ram("InjCtl_qSetUnBal"), "fuel_model": at("q"),
                         "boost": did("11 49", 0.1), "boost_model": at("boost"), "soi": ram("InjCrv_phiMI1Des"), "soi_model": at("soi"), "torque_limit": ram("EngPrt_trqLim"),
                         "smoke_limit": did("13 01", 0.1), "gearbox_limit": ram("PT_trqTraPrt"), "inner": ram("CoETS_trqInrLtd"),
                         "heat_factor": ram("EngPrt_facTempPreTrbn_mp"), "air": did("10 26", 0.1), "air_model": at("air")})
        return rows

    with ThreadPoolExecutor(7) as pool:
        return [r for rows in pool.map(run, points) for r in rows]


WATCH = {"FFFF0D60": "fuel", "FFFF0E70": "fuel_limit", "FFFEFE84": "boost", "FFFEF924": "rail", "FFFF3974": "soi",
         "FFFEFE90": "boost_map", "FFFEFE94": "boost_cap"}


def _first(text: str) -> dict:
    """Setpoints at 0.3 s after the warm-up: without the car's immobiliser frame the pedal is
    cut to half a second later."""
    lines = text.splitlines()
    head = lines[0].split(",")
    row = next(l.split(",") for l in lines[1:] if float(l.split(",")[0]) >= 0.3)
    return {n: float(row[head.index("0x" + a)]) for a, n in WATCH.items()}


def astra(files: dict, work: Path, image: Path, points=(1600, 2000, 2500, 3000, 3500, 4000)) -> list[dict]:
    want = _expected(work)
    folder = work / "emu"
    folder.mkdir(parents=True, exist_ok=True)

    pedal = folder / "pedal.csv"
    pedal.write_text("t,pedal\n0,100\n18,100\n")
    for rpm in points:                                  # before the runs, which share them
        kmh = rpm * 0.0335                              # fourth
        (folder / f"follow-{rpm}.csv").write_text(f"t,rpm,kmh\n0.30,{rpm},{kmh:.1f}\n18,{rpm},{kmh:.1f}\n")

    def run(job):
        rpm, name, flash = job
        follow = folder / f"follow-{rpm}.csv"
        cmd = [files["emulator"], "accel", "--flash", flash, "--eeprom", files["eeprom"], "--gear", "4", "--rpm", str(rpm),
               "--pedal-csv", str(pedal), "--follow", str(follow), "--every", "50",
               "--sensor", "coolant=90"]
        for a in WATCH:
            cmd += ["--watch", a]
        got = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
        text = got.stdout
        if not text:
            raise RuntimeError(f"emulator, {name} at {rpm} rpm: {got.stderr[-300:]}")
        (folder / f"{name}-{rpm}.txt").write_text(text, encoding="utf-8")
        return rpm, name, text

    jobs = [(r, n, f) for r in points for n, f in (("Stock", files["stock"]), ("Optimum", str(image)))]
    with ThreadPoolExecutor(6) as pool:
        done = list(pool.map(run, jobs))
    return [{"image": n, "rpm": r} | _first(t) | {"fuel_model": float(np.interp(r, want[n]["rpm"], want[n]["q"])) / 0.835,
             "boost_model": float(np.interp(r, want[n]["rpm"], want[n]["boost"])),
             "rail_model": float(np.interp(r, want[n]["rpm"], want[n]["rail"])) / 10,
             "soi_model": float(np.interp(r, want[n]["rpm"], want[n]["soi"]))} for r, n, t in done]


def main() -> None:
    name = sys.argv[1]
    work = vehicles.ROOT / "work" / name
    image = Path(sys.argv[2]) if len(sys.argv) > 2 else work / "candidate.bin"
    vehicle = name.split("/")[0]
    rows = {"cayenne": cayenne, "astra": astra}[vehicle](vehicles.files(vehicle), work, image)
    keys = [k for k in rows[0] if k != "text"]
    print("  ".join(f"{k:>13}" for k in keys))
    for r in rows:
        print("  ".join(f"{r[k]:>13.1f}" if isinstance(r[k], float) else f"{r[k]:>13}" for k in keys))
    (work / "verified.json").write_text(json.dumps(rows, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
