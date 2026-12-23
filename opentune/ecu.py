"""An ECU image: its calibration read and written in physical units, and its checksums.

Two families: Bosch EDC17 on TC179x (little endian, flash at 0x80000000) and Denso on
SH705x (big endian, flash at 0). Objects come from an ASAP2 file (A2L) by name; a 16-bit
Bosch map the A2L lacks can be opened by address, since those carry their own sizes.
"""
from __future__ import annotations

import re
import struct
import zlib
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

TYPES = {"UBYTE": "u1", "SBYTE": "i1", "UWORD": "u2", "SWORD": "i2", "ULONG": "u4", "SLONG": "i4",
         "FLOAT32_IEEE": "f4", "A_UINT64": "u8", "A_INT64": "i8", "FLOAT64_IEEE": "f8"}
TOKEN = re.compile(r'"(?:[^"\\]|\\.|"")*"|[^\s"]+')
MAP16 = [(1, "NO_AXIS_PTS_X", "UWORD", ""), (2, "NO_AXIS_PTS_Y", "UWORD", ""), (3, "AXIS_PTS_X", "SWORD", ""),
         (4, "AXIS_PTS_Y", "SWORD", ""), (5, "FNC_VALUES", "SWORD", "COLUMN_DIR")]
CURVE16 = [(1, "NO_AXIS_PTS_X", "UWORD", ""), (2, "AXIS_PTS_X", "SWORD", ""),
           (3, "FNC_VALUES", "SWORD", "COLUMN_DIR")]


class Bosch:
    order, base = "<", 0x80000000
    HEADERS = (0x283000, 0x380000)
    INIT, RESIDUE, POLY = 0xFADECAFE, 0xCAFEAFFE, 0xEDB88320
    rows_first = False          # COLUMN_DIR in its A2L means what ASAP2 says: Y runs fastest

    def __init__(self, data: bytes):
        self.id = re.search(rb"10SW\d{6}(\w{8})", data[:0x100]).group(1).decode()

    @staticmethod
    def match(data: bytes) -> bool:
        return len(data) >= 0x400000 and re.search(rb"10SW\d{6}\w{8}", data[:0x100]) is not None

    def _blocks(self, data):
        # Proven on program 1248 only: any other is refused rather than given a wrong sum.
        if not self.id.startswith("1248"):
            raise ValueError(f"checksum layout not known for program {self.id}")
        for h in self.HEADERS:
            lo, hi = (v - self.base for v in struct.unpack_from("<II", data, h + 0x38))
            yield lo, hi + 1

    def checksums_ok(self, data) -> bool:
        return all(zlib.crc32(bytes(data[a:b]), ~self.INIT & 0xFFFFFFFF) == self.RESIDUE for a, b in self._blocks(data))

    def fix(self, data: bytearray) -> None:
        table = []
        for i in range(256):
            c = i
            for _ in range(8):
                c = (c >> 1) ^ self.POLY if c & 1 else c >> 1
            table.append(c)
        inverse = {t >> 24: i for i, t in enumerate(table)}
        for a, b in self._blocks(data):
            state = ~zlib.crc32(bytes(data[a:b - 4]), ~self.INIT & 0xFFFFFFFF) & 0xFFFFFFFF
            back = ~self.RESIDUE & 0xFFFFFFFF
            for _ in range(4):
                i = inverse[back >> 24]
                back = ((back ^ table[i]) << 8 | i) & 0xFFFFFFFF
            struct.pack_into("<I", data, b - 4, state ^ back)


class Denso:
    order, base = ">", 0
    HEADERS = (0x13FF50, 0x13FF5C, 0x17FB80, 0x17FB8C)
    MAGIC = 0x5AA5A55A
    rows_first = True           # the lookup code reads X fastest, whatever the A2L declares

    def __init__(self, data: bytes):
        self.id = self._find(data).group().decode()

    @staticmethod
    def _find(data):
        return re.search(rb"[A-Z]{2}\d\dNCL[A-Z]{2}\d\d\w", data[0x7000:0x7100])

    @classmethod
    def match(cls, data) -> bool:
        return len(data) == 0x180000 and cls._find(data) is not None

    def _sums(self, data):
        for h in self.HEADERS:
            a, b, stored = struct.unpack_from(">III", data, h)
            total = int(np.frombuffer(bytes(data[a:b + 1]), ">u4").sum(dtype=np.uint64)) & 0xFFFFFFFF
            yield h, stored, (self.MAGIC - total) & 0xFFFFFFFF

    def checksums_ok(self, data) -> bool:
        return all(stored == need for _, stored, need in self._sums(data))

    def fix(self, data: bytearray) -> None:
        for h, _, need in list(self._sums(data)):
            struct.pack_into(">I", data, h + 8, need)


@dataclass
class Obj:
    name: str
    text: str
    kind: str
    off: int
    layout: str
    conv: str
    axes: list = field(default_factory=list)   # (max points, AXIS_PTS_REF or None, conversion)
    count: int = 1


@dataclass
class Table:
    """A map in physical units: z[iy, ix], or z[ix] for a curve, z[()] for a value."""
    name: str
    x: np.ndarray | None
    y: np.ndarray | None
    z: np.ndarray

    def __call__(self, x, y=None):
        """Bilinear, held at the edges, as both firmwares look maps up."""
        def split(axis, v):
            v = np.clip(np.asarray(v, float), axis[0], axis[-1])
            i = np.clip(np.searchsorted(axis, v, side="right") - 1, 0, len(axis) - 2)
            d = axis[i + 1] - axis[i]
            return i, np.where(d > 0, (v - axis[i]) / np.where(d > 0, d, 1), 0.0)
        i, f = split(self.x, x)
        if self.y is None:
            return self.z[i] * (1 - f) + self.z[i + 1] * f
        j, g = split(self.y, y)
        return ((self.z[j, i] * (1 - f) + self.z[j, i + 1] * f) * (1 - g)
                + (self.z[j + 1, i] * (1 - f) + self.z[j + 1, i + 1] * f) * g)


class A2L:
    def __init__(self, path: str | Path):
        raw = Path(path).read_bytes()
        try:
            text = raw.decode("utf-8")
        except UnicodeDecodeError:
            text = raw.decode("latin-1")
        self.layouts = {"MAP16": MAP16, "CURVE16": CURVE16}
        self.convs: dict[str, tuple] = {}
        self.objects: dict[str, Obj] = {}
        for m in re.finditer(r"/begin\s+(RECORD_LAYOUT|COMPU_METHOD|CHARACTERISTIC|AXIS_PTS)\s(.*?)/end\s+\1", text, re.S):
            body = re.sub(r"/\*.*?\*/", " ", m.group(2), flags=re.S) if "/*" in m.group(2) else m.group(2)
            t = TOKEN.findall(body)
            try:
                getattr(self, "_" + m.group(1).lower())(t)
            except (IndexError, ValueError):
                continue

    def _record_layout(self, t):
        self.layouts[t[0]] = sorted((int(t[i + 1]), t[i], t[i + 2], t[i + 3] if t[i] == "FNC_VALUES" else "")
                                    for i in range(1, len(t) - 2) if t[i + 1].isdigit() and t[i + 2] in TYPES)

    def _compu_method(self, t):
        a, b, c, d, e, f = 0.0, 1.0, 0.0, 0.0, 0.0, 1.0
        if "COEFFS" in t:
            i = t.index("COEFFS")
            a, b, c, d, e, f = map(float, t[i + 1:i + 7])
        elif "COEFFS_LINEAR" in t:
            i = t.index("COEFFS_LINEAR")
            f, c = float(t[i + 1]), -float(t[i + 2])
        if a == 0 and d == 0:
            self.convs[t[0]] = (b, c, e, f)

    def _characteristic(self, t):
        o = Obj(t[0], t[1].strip('"'), t[2], int(t[3], 16), t[4], t[6])
        for i, x in enumerate(t):
            if x == "/begin" and t[i + 1] == "AXIS_DESCR":
                end = t.index("/end", i)
                ref = t[t.index("AXIS_PTS_REF", i, end) + 1] if "AXIS_PTS_REF" in t[i:end] else None
                o.axes.append((int(t[i + 5]), ref, t[i + 4]))
        if "NUMBER" in t:
            o.count = int(t[t.index("NUMBER") + 1])
        self.objects[o.name] = o

    def _axis_pts(self, t):
        self.objects[t[0]] = Obj(t[0], t[1].strip('"'), "AXIS_PTS", int(t[2], 16), t[4], t[6], [(int(t[7]), None, t[6])])


class Image:
    def __init__(self, path: str | Path, a2l: A2L):
        self.path = Path(path)
        self.data = bytearray(self.path.read_bytes())
        self.a2l = a2l
        kind = next((k for k in (Bosch, Denso) if k.match(self.data)), None)
        if kind is None:
            raise ValueError(f"{path}: not a Bosch EDC17 (TC179x) or Denso SH705x image")
        self.ecu = kind(self.data)

    # -- raw objects ----------------------------------------------------------------
    def _obj(self, ref: str | dict) -> Obj:
        """A name, or {addr, kind = MAP16|CURVE16, x, y, z}: the scales are raw to physical."""
        if isinstance(ref, str):
            return self.a2l.objects[ref]
        convs = []
        for k in ("x", "y", "z"):
            name = f"*{ref.get(k, 1)}"
            self.a2l.convs[name] = (1.0, 0.0, 0.0, float(ref.get(k, 1)))
            convs.append(name)
        o = Obj(f"{ref['addr']:#x}", "", "MAP", ref["addr"], ref.get("kind", "MAP16"), convs[2])
        o.axes = [(64, None, convs[0]), (64, None, convs[1])][: 2 if o.layout == "MAP16" else 1]
        return o

    def _place(self, o: Obj) -> dict:
        off = o.off
        if self.ecu.base and off >> 28 == 0xA:          # the same flash, uncached
            off = off & 0x0FFFFFFF | 0x80000000
        pos = start = off - self.ecu.base
        counts, out = {}, {"axes": {}, "values": None}
        for _, what, typ, way in self.a2l.layouts[o.layout]:
            dt = np.dtype(self.ecu.order + TYPES[typ])
            if pos != start:
                pos += -pos % min(dt.itemsize, 4)
            k = "XYZ45".find(what[-1])
            most = o.axes[k][0] if 0 <= k < len(o.axes) else 1
            if what.startswith("NO_AXIS_PTS_"):
                n = int(np.frombuffer(self.data, dt, 1, pos)[0])
                if not 1 <= n <= most:
                    raise ValueError(f"{o.name}: {n} points where the A2L allows {most}")
                counts[k] = n
                pos += dt.itemsize
            elif what.startswith("AXIS_PTS_"):
                n = counts.get(k, most)
                out["axes"][k] = (pos, dt, n)
                pos += n * dt.itemsize
            elif what == "FNC_VALUES":
                shape = []
                for i, (most, ref, _) in enumerate(o.axes):
                    if i not in out["axes"] and ref:
                        out["axes"][i] = self._place(self.a2l.objects[ref])["axes"][0]
                    shape.append(out["axes"][i][2] if i in out["axes"] else most)
                n = int(np.prod(shape)) if shape else o.count
                out["values"] = (pos, dt, n)
                out["shape"] = shape
                out["x_fastest"] = self.ecu.rows_first or way != "COLUMN_DIR"
                pos += n * dt.itemsize
        return out

    def _to_phys(self, conv: str, raw: np.ndarray) -> np.ndarray:
        b, c, e, f = self.a2l.convs.get(conv, (1.0, 0.0, 0.0, 1.0))
        raw = raw.astype(float)
        return (raw * f - c) / (b - raw * e)

    def _to_raw(self, conv: str, phys: np.ndarray, dt: np.dtype) -> np.ndarray:
        b, c, e, f = self.a2l.convs.get(conv, (1.0, 0.0, 0.0, 1.0))
        raw = (b * phys + c) / (e * phys + f)
        if dt.kind != "f":
            info = np.iinfo(dt)
            raw = np.rint(raw)
            if raw.min() < info.min or raw.max() > info.max:
                raise ValueError(f"value out of the range of {dt}: {phys.min():g}..{phys.max():g}")
        return raw.astype(dt)

    # -- physical units -------------------------------------------------------------
    def read(self, ref: str | dict) -> Table:
        o = self._obj(ref)
        p = self._place(o)
        ax = {k: self._to_phys(o.axes[k][2], np.frombuffer(self.data, dt, n, pos)) for k, (pos, dt, n) in p["axes"].items()}
        pos, dt, n = p["values"]
        z = self._to_phys(o.conv, np.frombuffer(self.data, dt, n, pos))
        if len(p["shape"]) == 2:
            nx, ny = p["shape"]
            z = z.reshape(ny, nx) if p["x_fastest"] else z.reshape(nx, ny).T
        elif n == 1:
            z = z[0]
        return Table(o.name, ax.get(0), ax.get(1), np.array(z))

    def write(self, ref: str | dict, z) -> int:
        """Writes the values only (never axes) and returns how many raw values changed."""
        o = self._obj(ref)
        p = self._place(o)
        pos, dt, n = p["values"]
        old = self.read(ref).z
        z = np.broadcast_to(np.asarray(z, float), old.shape)
        if len(p["shape"]) == 2 and not p["x_fastest"]:
            z = z.T
        raw_old = np.frombuffer(bytes(self.data[pos:pos + n * dt.itemsize]), dt)
        flat_old = (old.T if len(p["shape"]) == 2 and not p["x_fastest"] else old).reshape(-1)
        flat = z.reshape(-1)
        # what was not asked to change keeps its exact bytes, rounding included
        raw = np.where(np.isclose(flat, flat_old, rtol=1e-9, atol=1e-12), raw_old, self._to_raw(o.conv, flat, dt)).astype(dt)
        self.data[pos:pos + n * dt.itemsize] = raw.tobytes()
        return int((raw != raw_old).sum())

    def save(self, path: str | Path) -> None:
        self.ecu.fix(self.data)
        if not self.ecu.checksums_ok(self.data):
            raise RuntimeError("checksum still wrong after fixing it")
        Path(path).write_bytes(self.data)
