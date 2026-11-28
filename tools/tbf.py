"""F1 Championship Edition track binary files (.tbf): collision mesh, spatial tree, splines, events,
trackside positions, AI speed/corridor tables, track config block, and per-meter profile.

  python -I tools/tbf.py extract <USRDIR> <outdir>            surgically extract track .tbf files from <track>.wad
  python -I tools/tbf.py inspect <file.tbf>                   section breakdown, counts, bounds, and stats
  python -I tools/tbf.py roundtrip <file.tbf>                 verify 100% bit-exact parse -> serialize round-trip
  python -I tools/tbf.py audit <USRDIR> [--verify-roundtrip] [--json <out.json>]
  python -I tools/tbf.py export-json <file.tbf> <out.json>    export Tier-1 editable tables to JSON
  python -I tools/tbf.py import-json <orig.tbf> <edited.json> <out.tbf>

Runtime load order (from EBOOT.ELF):
  - Wad ctor (0x4A8E4) registers each mounted archive at the FRONT of the VFS provider list (r5=1 to 0x16BB8),
    ahead of the loose BDVD/host provider (r5=0 at 0x18E60). Thus all 18 race tracks load tracks/<t>/<t>.tbf from
    <track>.wad; Jerez (which has no jerez.wad) falls back to loose USRDIR/tracks/jerez/jerez.tbf.
  - TrackData::LoadTBF (0x1D6D70) reads the big-endian stream sequentially from byte 0 to EOF:
      Header   u32 version (1006 / 0x000003EE)
      Sec 1    0x1C56F4  Collision / surface triangle mesh (tris 16B, verts vec4 16B, normals vec4 16B)
      Sec 2    0x1C7984  Pre-deindexed 48B spatial collision records (cnt_b + 2 * cnt_a nodes)
      Sec 3    0x1E0798  Named 1-meter splines (actualracingline, pitline, pitstop1..11, ingarage1..22)
      Sec 4    0x1DF520  Per-spline event/trigger maps (actualracingline, pitline)
      Sec 5    0x1D8EDC  Named vec4(x, y, z, yaw_rad) position lists (grid, garage, pits, marshal, props, audio)
      Sec 6    0x1D5F50  AI tables: seg1 (28B speeds), seg2 (48B gates + 8B uninit pad), seg3 (12B pit speeds)
      Sec 7    0x1D6ED4  Fixed 6064-byte (0x17B0) track config block (TrackData + 0x120)
      Sec 8    0x1D5E04  Per-meter profile: sight distances (3x s16) and corridor edge widths (3x f32)
      Trailer  u32 version sentinel (1006 / 0x000003EE)
"""
from __future__ import annotations

import collections
import dataclasses
import hashlib
import json
import math
import struct
import sys
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).parent))
import wad  # noqa: E402

TBF_VERSION = 1006  # 0x000003EE
SEC7_SIZE = 6064    # 0x17B0

# Official 18 race tracks stored inside <track>.wad archives
TRACK_WADS = (
    "bahrain", "brazil", "canada", "france", "hockenheim", "hungary",
    "indy", "istanbul", "malaysia", "melbourne", "monaco", "monza",
    "nurburgring", "sanmarino", "shanghai", "silverstone", "spain", "suzuka",
)

# Known spline names (Section 3 & Section 4)
SPLINE_NAMES = (
    ["actualracingline", "pitline"]
    + [f"pitstop{i}" for i in range(1, 12)]
    + [f"ingarage{i}" for i in range(1, 23)]
)

# Known position-list names (Section 5: core + 14 prop lists from EBOOT.ELF 0x10041BB4 + audio/start/podium)
POSITION_NAMES = [
    "grid", "garage", "pits", "marshal", "startlights", "podiummarker",
    "audio_mic", "audio_swoosh",
    "conepositions", "bollardpositions", "200mpositions", "150mpositions",
    "100mpositions", "50mpositions", "pitpositions", "formulapositions",
    "sappositions", "mobilpositions", "arrowpositions", "chicanepositions",
    "turnpositions", "barrierpositions",
]

HASH_TO_NAME: dict[int, str] = {}
for _n in SPLINE_NAMES + POSITION_NAMES:
    HASH_TO_NAME.setdefault(wad.name_hash(_n), _n)

# Section 4 event (b3=category, b2=code) semantic labels observed across all 19 tracks
EVENT_LABELS: dict[tuple[int, int], str] = {
    (0, 4): "ai_seg_boundary",
    (0, 5): "pit_seg_boundary",
    (1, 0): "lap_marker_0",
    (1, 1): "sector_1_split",
    (1, 2): "sector_2_split",
    (1, 3): "start_finish_line",
    (2, 6): "zone_cat2_start",
    (2, 7): "zone_cat2_end",
    (4, 8): "corner_zone_start",
    (4, 9): "corner_zone_end",
    (5, 16): "point_marker_cat5",
    (6, 17): "zone_cat6_start",
    (6, 18): "zone_cat6_end",
}


def resolve_hash(h: int) -> str:
    return HASH_TO_NAME.get(h, f"#{h:08x}")


class _Reader:
    __slots__ = ("data", "pos")

    def __init__(self, data: bytes):
        self.data = data
        self.pos = 0

    def unpack(self, fmt: str):
        sz = struct.calcsize(fmt)
        if self.pos + sz > len(self.data):
            raise ValueError(f"Unexpected EOF at 0x{self.pos:x} (need {sz}, total {len(self.data)})")
        vals = struct.unpack_from(fmt, self.data, self.pos)
        self.pos += sz
        return vals[0] if len(vals) == 1 else vals

    def read_bytes(self, n: int) -> bytes:
        if self.pos + n > len(self.data):
            raise ValueError(f"Unexpected EOF at 0x{self.pos:x} (need {n}, total {len(self.data)})")
        out = self.data[self.pos:self.pos + n]
        self.pos += n
        return out


# ---------------------------------------------------------------------------
# Section dataclasses
# ---------------------------------------------------------------------------

@dataclasses.dataclass
class TrackMesh:
    """Section 1 (0x1C56F4): Collision / surface triangle mesh."""
    tag: int
    num_tris: int
    num_verts: int
    num_normals: int
    tris_raw: bytes      # num_tris * 16: >7HBB (v0, v1, v2, norm_idx, adj0, adj1, adj2, flags, surface_id)
    verts_raw: bytes     # num_verts * 16: >4f (x, y, z, w)
    normals_raw: bytes   # num_normals * 16: >4f (nx, ny, nz, 1.0)

    def iter_tris(self):
        for i in range(self.num_tris):
            yield struct.unpack_from(">7HBB", self.tris_raw, i * 16)

    def iter_verts(self):
        for i in range(self.num_verts):
            yield struct.unpack_from(">4f", self.verts_raw, i * 16)

    def iter_normals(self):
        for i in range(self.num_normals):
            yield struct.unpack_from(">4f", self.normals_raw, i * 16)

    def surface_counts(self) -> dict[int, int]:
        c: collections.Counter[int] = collections.Counter()
        for i in range(self.num_tris):
            c[self.tris_raw[i * 16 + 15]] += 1
        return dict(sorted(c.items()))

    def bbox(self) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        xs, ys, zs = [], [], []
        for x, y, z, _ in self.iter_verts():
            xs.append(x); ys.append(y); zs.append(z)
        return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))

    def to_bytes(self) -> bytes:
        assert len(self.tris_raw) == self.num_tris * 16
        assert len(self.verts_raw) == self.num_verts * 16
        assert len(self.normals_raw) == self.num_normals * 16
        return (
            struct.pack(">4I", self.tag, self.num_tris, self.num_verts, self.num_normals)
            + self.tris_raw + self.verts_raw + self.normals_raw
        )


@dataclasses.dataclass
class SpatialTree:
    """Section 2 (0x1C7984): Pre-deindexed 48-byte spatial collision records (cnt_b + 2*cnt_a)."""
    cnt_a: int
    cnt_b: int
    nodes_raw: bytes     # (cnt_b + 2*cnt_a) * 48 bytes

    @property
    def num_nodes(self) -> int:
        return self.cnt_b + 2 * self.cnt_a

    def to_bytes(self) -> bytes:
        assert len(self.nodes_raw) == self.num_nodes * 48
        return struct.pack(">2I", self.cnt_a, self.cnt_b) + self.nodes_raw


@dataclasses.dataclass
class Spline:
    """Single named spline in Section 3 (0x1985A4)."""
    reserved_raw: bytes  # 12 bytes (3x u32, always 0)
    num_points: int
    name_hash: int
    inv_len_raw: bytes   # 4 bytes (f32 = 1.0 / num_points; kept raw for bit-exactness unless edited)
    points_raw: bytes    # num_points * 16 bytes (>4f)

    @property
    def name(self) -> str:
        return resolve_hash(self.name_hash)

    @property
    def inv_len(self) -> float:
        return struct.unpack(">f", self.inv_len_raw)[0]

    def points(self) -> list[tuple[float, float, float, float]]:
        return [struct.unpack_from(">4f", self.points_raw, i * 16) for i in range(self.num_points)]

    def set_points(self, pts: list[tuple[float, float, float, float]]) -> None:
        self.num_points = len(pts)
        self.inv_len_raw = struct.pack(">f", 1.0 / self.num_points if self.num_points else 0.0)
        self.points_raw = b"".join(struct.pack(">4f", *p) for p in pts)

    def to_bytes(self) -> bytes:
        assert len(self.reserved_raw) == 12
        assert len(self.inv_len_raw) == 4
        assert len(self.points_raw) == self.num_points * 16
        return (
            self.reserved_raw
            + struct.pack(">2I", self.num_points, self.name_hash)
            + self.inv_len_raw
            + self.points_raw
        )


@dataclasses.dataclass
class SplineEventEntry:
    """One spline-index entry inside a Section 4 event map (0x199CD8 -> 0x1C7B04)."""
    spline_idx: int
    count: int
    payload: bytes  # count * 4 bytes

    def events(self) -> list[tuple[int, int, int, int]]:
        return [tuple(self.payload[i:i + 4]) for i in range(0, len(self.payload), 4)]  # type: ignore[misc]

    def to_bytes(self) -> bytes:
        return struct.pack(">iII", self.spline_idx, self.count, len(self.payload)) + self.payload


@dataclasses.dataclass
class SplineEventMap:
    """Section 4 per-spline event map."""
    spline_hash: int
    entries: list[SplineEventEntry]

    @property
    def name(self) -> str:
        return resolve_hash(self.spline_hash)

    def to_bytes(self) -> bytes:
        return struct.pack(">2I", self.spline_hash, len(self.entries)) + b"".join(
            e.to_bytes() for e in self.entries
        )


@dataclasses.dataclass
class PositionList:
    """Section 5 named vec4(x, y, z, yaw_rad) position list (0x1D8EDC)."""
    name_hash: int
    num_points: int
    points_raw: bytes  # num_points * 16 bytes (>4f)

    @property
    def name(self) -> str:
        return resolve_hash(self.name_hash)

    def points(self) -> list[tuple[float, float, float, float]]:
        return [struct.unpack_from(">4f", self.points_raw, i * 16) for i in range(self.num_points)]

    def set_points(self, pts: list[tuple[float, float, float, float]]) -> None:
        self.num_points = len(pts)
        self.points_raw = b"".join(struct.pack(">4f", *p) for p in pts)

    def to_bytes(self) -> bytes:
        assert len(self.points_raw) == self.num_points * 16
        return struct.pack(">2I", self.name_hash, self.num_points) + self.points_raw


@dataclasses.dataclass
class AISpeedSeg:
    """Section 6a (TrackData + 0xEC): 28-byte main-track AI corner/straight speed segment."""
    speed_center: float
    speed_right: float
    speed_left: float
    len_right: float
    len_left: float
    len_center: float
    start_idx: int
    end_idx: int

    @classmethod
    def from_bytes(cls, data: bytes, offset: int = 0) -> "AISpeedSeg":
        return cls(*struct.unpack_from(">6f2h", data, offset))

    def to_bytes(self) -> bytes:
        return struct.pack(
            ">6f2h",
            self.speed_center, self.speed_right, self.speed_left,
            self.len_right, self.len_left, self.len_center,
            self.start_idx, self.end_idx,
        )


@dataclasses.dataclass
class AIGateSeg:
    """Section 6b (TrackData + 0xFC): 48-byte AI segment boundary gate + 8-byte uninitialized exporter padding.

    Note: Across retail tracks, a subset of trailing gates contain un-swapped little-endian floats
    (recognizable by p0[3] raw bytes == 0x0000803F instead of 0x3F800000 = 1.0f). Raw 40-byte payload
    is preserved verbatim alongside pad8 for bit-exact round-trip.
    """
    data40: bytes  # bytes [0:40]: 10x f32 (p0[4], p1[4], lat_min, lat_max)
    pad8: bytes    # bytes [40:48]: uninitialized exporter memory

    @property
    def is_endian_swapped_bug(self) -> bool:
        return self.data40[12:16] == b"\x00\x00\x80\x3f"

    @property
    def p0(self) -> tuple[float, float, float, float]:
        fmt = "<4f" if self.is_endian_swapped_bug else ">4f"
        return struct.unpack_from(fmt, self.data40, 0)

    @property
    def p1(self) -> tuple[float, float, float, float]:
        fmt = "<4f" if self.is_endian_swapped_bug else ">4f"
        return struct.unpack_from(fmt, self.data40, 16)

    @property
    def lat_min(self) -> float:
        fmt = "<f" if self.is_endian_swapped_bug else ">f"
        return struct.unpack_from(fmt, self.data40, 32)[0]

    @property
    def lat_max(self) -> float:
        fmt = "<f" if self.is_endian_swapped_bug else ">f"
        return struct.unpack_from(fmt, self.data40, 36)[0]

    @classmethod
    def from_bytes(cls, data: bytes, offset: int = 0) -> "AIGateSeg":
        return cls(data[offset:offset + 40], data[offset + 40:offset + 48])

    def to_bytes(self) -> bytes:
        assert len(self.data40) == 40 and len(self.pad8) == 8
        return self.data40 + self.pad8


@dataclasses.dataclass
class PitSpeedSeg:
    """Section 6c (TrackData + 0x10C): 12-byte pit-lane AI speed segment."""
    speed: float
    length: float
    start_idx: int
    end_idx: int

    @classmethod
    def from_bytes(cls, data: bytes, offset: int = 0) -> "PitSpeedSeg":
        return cls(*struct.unpack_from(">2f2h", data, offset))

    def to_bytes(self) -> bytes:
        return struct.pack(">2f2h", self.speed, self.length, self.start_idx, self.end_idx)


@dataclasses.dataclass
class TrackConfigBlock:
    """Section 7 (TrackData + 0x120): Fixed 6064-byte (0x17B0) configuration block.

    Verified sub-regions (offsets relative to start of Section 7):
      +0x0000..+0x0083  11 x 12B  pitstop1..11 metrics {f32 speed, f32 len, u32 len_int}
      +0x0084..+0x018B  22 x 12B  ingarage1..22 metrics {f32 speed, f32 len, u32 len_int}
      +0x0190..+0x144F  60 x 80B  track zone/gate/camera descriptors (ctor loop 60)
      +0x1450..+0x148F  grid-slot metadata (u32 count at +0x1450; 22x u16 grid tris at +0x1460)
      +0x1490..+0x149B  3 x u32   sector split spline indices (sector1, sector2, sector3)
      +0x149C..+0x149F  f32       track_param_149c (TD+0x15BC, read by 0x0EE290/0x0F2CFC; 90/70/40/0)
      +0x14A0..+0x14BF  pitlane entry/exit spline indices & flags
      +0x14C0..+0x16CF  11 x 48B  team pitbox descriptors (ctor loop 11): vec4 dir, vec4 pos, 8x s16 indices
      +0x16D0..+0x16FF  22 x u16  garage splice indices along pitline + u32 max_tri_idx
      +0x1700..+0x1753  21 x u32  pitline splice offsets
      +0x1754..+0x17A3  20 x 4B   named corner spline ranges (s16 start, s16 end; -2/-2 = empty; read by 0x1D5A04)
      +0x17A4..+0x17AF  12B       trailing zeros
    """
    raw: bytearray

    def __post_init__(self):
        if isinstance(self.raw, (bytes, memoryview)):
            self.raw = bytearray(self.raw)
        if len(self.raw) != SEC7_SIZE:
            raise ValueError(f"Section 7 must be {SEC7_SIZE} bytes, got {len(self.raw)}")

    @property
    def pitstop_metrics(self) -> list[tuple[float, float, int]]:
        return [struct.unpack_from(">ffI", self.raw, i * 12) for i in range(11)]

    @property
    def ingarage_metrics(self) -> list[tuple[float, float, int]]:
        return [struct.unpack_from(">ffI", self.raw, 132 + i * 12) for i in range(22)]

    @property
    def sector_indices(self) -> tuple[int, int, int]:
        return struct.unpack_from(">3I", self.raw, 0x1490)

    @sector_indices.setter
    def sector_indices(self, vals: tuple[int, int, int]) -> None:
        struct.pack_into(">3I", self.raw, 0x1490, *vals)

    @property
    def track_param_149c(self) -> float:
        return struct.unpack_from(">f", self.raw, 0x149C)[0]

    @track_param_149c.setter
    def track_param_149c(self, val: float) -> None:
        struct.pack_into(">f", self.raw, 0x149C, val)

    @property
    def corner_ranges(self) -> list[tuple[int, int]]:
        return [struct.unpack_from(">2h", self.raw, 0x1754 + i * 4) for i in range(20)]

    @corner_ranges.setter
    def corner_ranges(self, ranges: list[tuple[int, int]]) -> None:
        if len(ranges) > 20:
            raise ValueError("Section 7 holds at most 20 corner ranges")
        padded = list(ranges) + [(-2, -2)] * (20 - len(ranges))
        for i, (s, e) in enumerate(padded):
            struct.pack_into(">2h", self.raw, 0x1754 + i * 4, s, e)

    def active_corner_ranges(self) -> list[tuple[int, int]]:
        return [(s, e) for s, e in self.corner_ranges if s >= 0 and e >= 0]

    def pitbox_positions(self) -> list[tuple[float, float, float]]:
        out = []
        for i in range(11):
            x, y, z, _ = struct.unpack_from(">4f", self.raw, 0x14C0 + i * 48 + 16)
            out.append((x, y, z))
        return out

    def to_bytes(self) -> bytes:
        return bytes(self.raw)


@dataclasses.dataclass
class PerMeterProfile:
    """Section 8 (0x1D5E04): Per-meter track profile aligned to actualracingline."""
    tag: int
    count: int
    sight_raw: bytes      # count * 6 bytes: >3h (sight/lookahead distances in meters: center/left/right)
    corridor_raw: bytes   # count * 12 bytes: >3f (left_edge_m > 0, right_edge_m < 0, reserved 0.0)

    def sight_distances(self) -> list[tuple[int, int, int]]:
        return [struct.unpack_from(">3h", self.sight_raw, i * 6) for i in range(self.count)]

    def corridor_widths(self) -> list[tuple[float, float, float]]:
        return [struct.unpack_from(">3f", self.corridor_raw, i * 12) for i in range(self.count)]

    def set_corridor_widths(self, rows: list[tuple[float, float, float]]) -> None:
        if len(rows) != self.count:
            raise ValueError(f"Expected {self.count} corridor rows, got {len(rows)}")
        self.corridor_raw = b"".join(struct.pack(">3f", *r) for r in rows)

    def to_bytes(self) -> bytes:
        assert len(self.sight_raw) == self.count * 6
        assert len(self.corridor_raw) == self.count * 12
        return struct.pack(">2I", self.tag, self.count) + self.sight_raw + self.corridor_raw


@dataclasses.dataclass
class TbfFile:
    """Complete parsed representation of an F1 CE track .tbf file."""
    version: int
    mesh: TrackMesh
    tree: SpatialTree
    splines_tag: int
    splines: list[Spline]
    event_maps: list[SplineEventMap]
    positions_tag: int
    positions: list[PositionList]
    ai_speeds: list[AISpeedSeg]
    ai_gates: list[AIGateSeg]
    pit_speeds: list[PitSpeedSeg]
    config: TrackConfigBlock
    profile: PerMeterProfile
    trailer: int
    section_spans: dict[str, tuple[int, int]] = dataclasses.field(default_factory=dict, repr=False)

    @classmethod
    def parse(cls, data: bytes) -> "TbfFile":
        r = _Reader(data)
        spans: dict[str, tuple[int, int]] = {}

        # Header
        version = r.unpack(">I")
        spans["header"] = (0, 4)

        # Section 1: Mesh (0x1C56F4)
        o = r.pos
        s1_tag, nt, nv, nn = r.unpack(">4I")
        tris_raw = r.read_bytes(nt * 16)
        verts_raw = r.read_bytes(nv * 16)
        normals_raw = r.read_bytes(nn * 16)
        mesh = TrackMesh(s1_tag, nt, nv, nn, tris_raw, verts_raw, normals_raw)
        spans["sec1_mesh"] = (o, r.pos)

        # Section 2: Spatial Tree (0x1C7984)
        o = r.pos
        ca, cb = r.unpack(">2I")
        nodes_raw = r.read_bytes((cb + 2 * ca) * 48)
        tree = SpatialTree(ca, cb, nodes_raw)
        spans["sec2_tree"] = (o, r.pos)

        # Section 3: Splines (0x1E0798 -> 0x1985A4)
        o = r.pos
        s3_tag, n_splines = r.unpack(">2I")
        splines: list[Spline] = []
        for _ in range(n_splines):
            reserved_raw = r.read_bytes(12)
            npts, h = r.unpack(">2I")
            inv_len_raw = r.read_bytes(4)
            pts_raw = r.read_bytes(npts * 16)
            splines.append(Spline(reserved_raw, npts, h, inv_len_raw, pts_raw))
        spans["sec3_splines"] = (o, r.pos)

        # Section 4: Spline Event Maps (0x1DF520 -> 0x199CD8 -> 0x1C7B04)
        o = r.pos
        n_maps = r.unpack(">I")
        event_maps: list[SplineEventMap] = []
        for _ in range(n_maps):
            h, n_keys = r.unpack(">2I")
            entries: list[SplineEventEntry] = []
            for _ in range(n_keys):
                s_idx, cnt, blen = r.unpack(">iII")
                payload = r.read_bytes(blen)
                entries.append(SplineEventEntry(s_idx, cnt, payload))
            event_maps.append(SplineEventMap(h, entries))
        spans["sec4_events"] = (o, r.pos)

        # Section 5: Named Position Lists (0x1D8EDC)
        o = r.pos
        s5_tag, n_pos = r.unpack(">2I")
        positions: list[PositionList] = []
        for _ in range(n_pos):
            h, npts = r.unpack(">2I")
            pts_raw = r.read_bytes(npts * 16)
            positions.append(PositionList(h, npts, pts_raw))
        spans["sec5_positions"] = (o, r.pos)

        # Section 6: AI Segment Tables (0x1D5F50)
        o = r.pos
        n_s1 = r.unpack(">I")
        s1_buf = r.read_bytes(n_s1 * 28)
        ai_speeds = [AISpeedSeg.from_bytes(s1_buf, i * 28) for i in range(n_s1)]
        n_s2 = r.unpack(">I")
        s2_buf = r.read_bytes(n_s2 * 48)
        ai_gates = [AIGateSeg.from_bytes(s2_buf, i * 48) for i in range(n_s2)]
        n_s3 = r.unpack(">I")
        s3_buf = r.read_bytes(n_s3 * 12)
        pit_speeds = [PitSpeedSeg.from_bytes(s3_buf, i * 12) for i in range(n_s3)]
        spans["sec6_ai"] = (o, r.pos)

        # Section 7: Fixed 6064-byte config block (TrackData + 0x120)
        o = r.pos
        config = TrackConfigBlock(bytearray(r.read_bytes(SEC7_SIZE)))
        spans["sec7_config"] = (o, r.pos)

        # Section 8: Per-meter profile (0x1D5E04)
        o = r.pos
        s8_tag, s8_cnt = r.unpack(">2I")
        sight_raw = r.read_bytes(s8_cnt * 6)
        corridor_raw = r.read_bytes(s8_cnt * 12)
        profile = PerMeterProfile(s8_tag, s8_cnt, sight_raw, corridor_raw)
        spans["sec8_profile"] = (o, r.pos)

        # Trailer
        o = r.pos
        trailer = r.unpack(">I")
        spans["trailer"] = (o, r.pos)

        if r.pos != len(data):
            raise ValueError(f"Unparsed trailing bytes: parsed {r.pos} of {len(data)} bytes")

        return cls(
            version=version, mesh=mesh, tree=tree,
            splines_tag=s3_tag, splines=splines, event_maps=event_maps,
            positions_tag=s5_tag, positions=positions,
            ai_speeds=ai_speeds, ai_gates=ai_gates, pit_speeds=pit_speeds,
            config=config, profile=profile, trailer=trailer, section_spans=spans,
        )

    @classmethod
    def from_file(cls, path: Path | str) -> "TbfFile":
        return cls.parse(Path(path).read_bytes())

    def to_bytes(self) -> bytes:
        parts = [
            struct.pack(">I", self.version),
            self.mesh.to_bytes(),
            self.tree.to_bytes(),
            struct.pack(">2I", self.splines_tag, len(self.splines)),
            *(s.to_bytes() for s in self.splines),
            struct.pack(">I", len(self.event_maps)),
            *(m.to_bytes() for m in self.event_maps),
            struct.pack(">2I", self.positions_tag, len(self.positions)),
            *(p.to_bytes() for p in self.positions),
            struct.pack(">I", len(self.ai_speeds)),
            *(s.to_bytes() for s in self.ai_speeds),
            struct.pack(">I", len(self.ai_gates)),
            *(g.to_bytes() for g in self.ai_gates),
            struct.pack(">I", len(self.pit_speeds)),
            *(p.to_bytes() for p in self.pit_speeds),
            self.config.to_bytes(),
            self.profile.to_bytes(),
            struct.pack(">I", self.trailer),
        ]
        return b"".join(parts)

    def spline_by_name(self, name: str) -> Spline | None:
        h = wad.name_hash(name)
        for s in self.splines:
            if s.name_hash == h:
                return s
        return None

    def positions_by_name(self, name: str) -> PositionList | None:
        h = wad.name_hash(name)
        for p in self.positions:
            if p.name_hash == h:
                return p
        return None

    def summary(self) -> dict[str, Any]:
        rl = self.spline_by_name("actualracingline")
        pl = self.spline_by_name("pitline")
        bmin, bmax = self.mesh.bbox()
        speeds = [s.speed_center for s in self.ai_speeds]
        widths = self.profile.corridor_widths()
        total_w = [w[0] - w[1] for w in widths]
        sight = self.profile.sight_distances()
        s_max = max((max(a) for a in sight), default=0)
        return {
            "version": self.version,
            "trailer": self.trailer,
            "size_bytes": len(self.to_bytes()),
            "section_sizes": {k: e - s for k, (s, e) in self.section_spans.items()},
            "mesh": {
                "tris": self.mesh.num_tris,
                "verts": self.mesh.num_verts,
                "normals": self.mesh.num_normals,
                "unique_surfaces": len(self.mesh.surface_counts()),
                "bbox_min": [round(x, 2) for x in bmin],
                "bbox_max": [round(x, 2) for x in bmax],
                "elevation_range_m": round(bmax[1] - bmin[1], 2),
            },
            "spatial_tree": {"cnt_a": self.tree.cnt_a, "cnt_b": self.tree.cnt_b, "nodes": self.tree.num_nodes},
            "splines": {
                "count": len(self.splines),
                "actualracingline_m": rl.num_points if rl else 0,
                "pitline_m": pl.num_points if pl else 0,
            },
            "events": {m.name: len(m.entries) for m in self.event_maps},
            "positions": {p.name: p.num_points for p in self.positions},
            "ai": {
                "speed_segs": len(self.ai_speeds),
                "gate_segs": len(self.ai_gates),
                "gate_le_bug_count": sum(g.is_endian_swapped_bug for g in self.ai_gates),
                "pit_segs": len(self.pit_speeds),
                "min_speed_mps": round(min(speeds), 2) if speeds else 0.0,
                "max_speed_mps": round(max(speeds), 2) if speeds else 0.0,
                "min_speed_kph": round(min(speeds) * 3.6, 1) if speeds else 0.0,
                "max_speed_kph": round(max(speeds) * 3.6, 1) if speeds else 0.0,
            },
            "config": {
                "sector_indices": list(self.config.sector_indices),
                "track_param_149c": round(self.config.track_param_149c, 2),
                "active_corner_zones": len(self.config.active_corner_ranges()),
            },
            "profile": {
                "count": self.profile.count,
                "width_min_m": round(min(total_w), 2) if total_w else 0.0,
                "width_median_m": round(sorted(total_w)[len(total_w) // 2], 2) if total_w else 0.0,
                "width_max_m": round(max(total_w), 2) if total_w else 0.0,
                "max_sight_m": s_max,
            },
        }


# ---------------------------------------------------------------------------
# Tier-1 JSON Export / Import (safe, lossless binary round-trip for untouched sections)
# ---------------------------------------------------------------------------

def export_editable_json(tbf: TbfFile) -> dict[str, Any]:
    return {
        "format": "f1ce_tbf_editable_v1",
        "version": tbf.version,
        "racing_line_points": tbf.spline_by_name("actualracingline").num_points if tbf.spline_by_name("actualracingline") else 0,
        "config": {
            "sector_indices": list(tbf.config.sector_indices),
            "track_param_149c": round(tbf.config.track_param_149c, 4),
            "corner_ranges": [[s, e] for s, e in tbf.config.active_corner_ranges()],
        },
        "ai_speeds": [
            {
                "index": i,
                "start_idx": s.start_idx,
                "end_idx": s.end_idx,
                "speed_center": round(s.speed_center, 4),
                "speed_right": round(s.speed_right, 4),
                "speed_left": round(s.speed_left, 4),
                "len_right": round(s.len_right, 4),
                "len_left": round(s.len_left, 4),
                "len_center": round(s.len_center, 4),
            }
            for i, s in enumerate(tbf.ai_speeds)
        ],
        "pit_speeds": [
            {
                "index": i,
                "start_idx": p.start_idx,
                "end_idx": p.end_idx,
                "speed": round(p.speed, 4),
                "length": round(p.length, 4),
            }
            for i, p in enumerate(tbf.pit_speeds)
        ],
        "position_lists": {
            p.name: [[round(v, 4) for v in pt] for pt in p.points()]
            for p in tbf.positions
        },
        "corridor_widths": [[round(a, 4), round(b, 4), round(c, 4)] for a, b, c in tbf.profile.corridor_widths()],
    }


def apply_editable_json(tbf: TbfFile, doc: dict[str, Any]) -> None:
    cfg = doc.get("config", {})
    if "sector_indices" in cfg:
        si = cfg["sector_indices"]
        tbf.config.sector_indices = (int(si[0]), int(si[1]), int(si[2]))
    if "track_param_149c" in cfg:
        tbf.config.track_param_149c = float(cfg["track_param_149c"])
    if "corner_ranges" in cfg:
        tbf.config.corner_ranges = [(int(a), int(b)) for a, b in cfg["corner_ranges"]]

    if "ai_speeds" in doc:
        rows = doc["ai_speeds"]
        if len(rows) != len(tbf.ai_speeds):
            raise ValueError(f"ai_speeds count mismatch: expected {len(tbf.ai_speeds)}, got {len(rows)}")
        for i, row in enumerate(rows):
            tbf.ai_speeds[i] = AISpeedSeg(
                speed_center=float(row["speed_center"]),
                speed_right=float(row["speed_right"]),
                speed_left=float(row["speed_left"]),
                len_right=float(row["len_right"]),
                len_left=float(row["len_left"]),
                len_center=float(row["len_center"]),
                start_idx=int(row["start_idx"]),
                end_idx=int(row["end_idx"]),
            )

    if "pit_speeds" in doc:
        rows = doc["pit_speeds"]
        if len(rows) != len(tbf.pit_speeds):
            raise ValueError(f"pit_speeds count mismatch: expected {len(tbf.pit_speeds)}, got {len(rows)}")
        for i, row in enumerate(rows):
            tbf.pit_speeds[i] = PitSpeedSeg(
                speed=float(row["speed"]),
                length=float(row["length"]),
                start_idx=int(row["start_idx"]),
                end_idx=int(row["end_idx"]),
            )

    if "position_lists" in doc:
        pos_map = {p.name: p for p in tbf.positions}
        for name, pts in doc["position_lists"].items():
            if name in pos_map:
                pos_map[name].set_points([(float(p[0]), float(p[1]), float(p[2]), float(p[3])) for p in pts])

    if "corridor_widths" in doc:
        rows = doc["corridor_widths"]
        if len(rows) != tbf.profile.count:
            raise ValueError(f"corridor_widths count mismatch: expected {tbf.profile.count}, got {len(rows)}")
        tbf.profile.set_corridor_widths([(float(r[0]), float(r[1]), float(r[2])) for r in rows])


# ---------------------------------------------------------------------------
# Curvature, Lateral-G Analysis, USRDIR Loading & Mod-Pack Export Helpers
# ---------------------------------------------------------------------------

def menger_curvature(pts: list[tuple[float, float, float, float]], idx: int, h: int) -> float:
    """3D Menger curvature matching runtime/hle_ai.cpp (0x1D5F50 hook)."""
    n = len(pts)
    if n < 3:
        return 0.0
    ax, ay, az, _ = pts[(idx - h) % n]
    bx, by, bz, _ = pts[idx % n]
    cx, cy, cz, _ = pts[(idx + h) % n]
    abx, aby, abz = bx - ax, by - ay, bz - az
    bcx, bcy, bcz = cx - bx, cy - by, cz - bz
    cax, cay, caz = ax - cx, ay - cy, az - cz
    ab = math.sqrt(abx * abx + aby * aby + abz * abz)
    bc = math.sqrt(bcx * bcx + bcy * bcy + bcz * bcz)
    ca = math.sqrt(cax * cax + cay * cay + caz * caz)
    if ab < 0.1 or bc < 0.1 or ca < 0.1:
        return 0.0
    acx, acy, acz = cx - ax, cy - ay, cz - az
    kx = aby * acz - abz * acy
    ky = abz * acx - abx * acz
    kz = abx * acy - aby * acx
    return 2.0 * math.sqrt(kx * kx + ky * ky + kz * kz) / (ab * bc * ca)


def racing_line_curvatures(tbf: TbfFile) -> list[float]:
    """Per-meter blended Menger curvature 0.5*(k(6) + k(10)) along actualracingline."""
    rl = tbf.spline_by_name("actualracingline")
    if rl is None or rl.num_points < 25:
        return []
    pts = rl.points()
    n = len(pts)
    return [0.5 * (menger_curvature(pts, i, 6) + menger_curvature(pts, i, 10)) for i in range(n)]


def segment_curvature_g(n_pts: int, curv: list[float], seg: AISpeedSeg) -> tuple[float, float]:
    """Return (k85_inv_m, implied_lateral_g) for an AI speed segment."""
    if not curv or n_pts < 25:
        return 0.0, 0.0
    slen = seg.end_idx - seg.start_idx
    if slen < 0:
        slen += n_pts
    if slen <= 0:
        slen = 1
    if slen >= n_pts // 2:
        return 0.0, 0.0
    ks = sorted(curv[(seg.start_idx + k) % n_pts] for k in range(slen))
    k85 = ks[int(0.85 * (len(ks) - 1))]
    lat_g = (seg.speed_center * seg.speed_center * k85) / 9.81 if seg.speed_center > 0 else 0.0
    return k85, lat_g


def bake_curvature_speeds(
    tbf: TbfFile,
    g_slow: float = 3.20,
    g_fast: float = 3.65,
    straight_mps: float = 95.0,
    floor_only: bool = True,
    max_boost: float = 1.20,
) -> list[AISpeedSeg]:
    """Compute curvature-derived AI speed targets (useful for corner floor lifting or baking Jerez)."""
    rl = tbf.spline_by_name("actualracingline")
    n_pts = rl.num_points if rl else 0
    curv = racing_line_curvatures(tbf)
    out: list[AISpeedSeg] = []
    for seg in tbf.ai_speeds:
        k85, _ = segment_curvature_g(n_pts, curv, seg)
        if k85 < 0.0020:
            v_curv = straight_mps
        else:
            # Estimate target lateral G iteratively using slow..fast aero downforce ramp
            v_est = math.sqrt(g_slow * 9.81 / k85)
            alpha = max(0.0, min(1.0, (v_est - 30.0) / 35.0))
            g_tgt = g_slow + alpha * (g_fast - g_slow)
            v_curv = min(straight_mps, max(14.0, math.sqrt(g_tgt * 9.81 / k85)))

        sc = seg.speed_center
        if sc <= 1.0:
            # Unbaked (e.g. Jerez 0.0 m/s): populate center/left/right cleanly
            new_sc = round(v_curv, 3)
            new_sr = round(max(12.0, v_curv * 0.96), 3)
            new_sl = round(max(12.0, v_curv * 0.96), 3)
        elif floor_only:
            if sc >= 84.0 or k85 < 0.0025 or v_curv <= sc:
                new_sc, new_sr, new_sl = seg.speed_center, seg.speed_right, seg.speed_left
            else:
                ratio = min(max_boost, v_curv / sc)
                new_sc = min(85.0, sc * ratio)
                r_eff = new_sc / sc
                new_sr = min(85.0, seg.speed_right * r_eff) if seg.speed_right > 1.0 else seg.speed_right
                new_sl = min(85.0, seg.speed_left * r_eff) if seg.speed_left > 1.0 else seg.speed_left
        else:
            ratio = v_curv / sc
            new_sc = v_curv
            new_sr = min(straight_mps, seg.speed_right * ratio) if seg.speed_right > 1.0 else v_curv * 0.96
            new_sl = min(straight_mps, seg.speed_left * ratio) if seg.speed_left > 1.0 else v_curv * 0.96

        out.append(AISpeedSeg(
            speed_center=new_sc, speed_right=new_sr, speed_left=new_sl,
            len_right=seg.len_right, len_left=seg.len_left, len_center=seg.len_center,
            start_idx=seg.start_idx, end_idx=seg.end_idx,
        ))
    return out


def list_usrdir_tracks(usrdir: Path) -> list[tuple[str, str]]:
    """Return sorted list of (track_name, source) available in USRDIR ('wad' or 'loose')."""
    found: dict[str, str] = {}
    for tr in TRACK_WADS:
        if (usrdir / f"{tr}.wad").exists():
            found[tr] = "wad"
    tracks_dir = usrdir / "tracks"
    if tracks_dir.is_dir():
        for lp in sorted(tracks_dir.rglob("*.tbf")):
            tr = lp.stem.lower()
            found.setdefault(tr, "loose")
    return sorted(found.items(), key=lambda x: (x[1] != "wad", x[0]))


def load_track_from_usrdir(usrdir: Path, track: str) -> tuple[TbfFile, str, str]:
    """Load a track .tbf respecting exact runtime VFS precedence (<track>.wad before loose USRDIR/tracks)."""
    tr = track.lower()
    wp = usrdir / f"{tr}.wad"
    if wp.exists():
        w = wad.Wad(wp)
        rel = f"tracks/{tr}/{tr}.tbf"
        data = w.get(rel)
        if data is not None:
            return TbfFile.parse(data), "wad", rel
    lp = usrdir / "tracks" / tr / f"{tr}.tbf"
    if lp.exists():
        return TbfFile.parse(lp.read_bytes()), "loose", f"tracks/{tr}/{tr}.tbf"
    raise FileNotFoundError(f"Track '{track}' .tbf not found in {usrdir}")


def export_to_mod_pack(tbf: TbfFile, pack_dir: Path, track: str, source: str = "wad") -> Path:
    """Write .tbf into the VFS-correct runtime/mods.cpp override path inside MODS/<pack>/."""
    tr = track.lower()
    if source == "wad" and tr in TRACK_WADS:
        dst = pack_dir / f"{tr}.wad" / "tracks" / tr / f"{tr}.tbf"
    else:
        dst = pack_dir / "USRDIR" / "tracks" / tr / f"{tr}.tbf"
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_bytes(tbf.to_bytes())
    return dst


# ---------------------------------------------------------------------------
# Surgical WAD extraction & cross-track audit
# ---------------------------------------------------------------------------

def surgical_extract(usrdir: Path, outdir: Path) -> list[dict[str, Any]]:
    """Extract ONLY tracks/<track>/<track>.tbf from each track .wad in USRDIR."""
    outdir.mkdir(parents=True, exist_ok=True)
    results: list[dict[str, Any]] = []
    for track in TRACK_WADS:
        wp = usrdir / f"{track}.wad"
        if not wp.exists():
            continue
        w = wad.Wad(wp)
        rel = f"tracks/{track}/{track}.tbf"
        entry = w.by_hash.get(wad.name_hash(rel))
        if entry is None:
            raise KeyError(f"{rel} not found in {wp}")
        data = w.read(entry)
        dst = outdir / f"{track}.tbf"
        dst.write_bytes(data)
        results.append({
            "track": track,
            "wad": wp.name,
            "entry_path": rel,
            "size": entry[2],
            "stored": entry[3],
            "ratio_pct": round(entry[3] / entry[2] * 100.0, 1),
            "sha256": hashlib.sha256(data).hexdigest(),
            "output": str(dst),
        })
    return results


def compare_wad_vs_loose(wad_tbf: TbfFile, loose_tbf: TbfFile, wad_bytes: bytes, loose_bytes: bytes) -> dict[str, Any]:
    """Explain any byte differences between a track's WAD copy and loose USRDIR/tracks copy."""
    if wad_bytes == loose_bytes:
        return {"identical": True}

    diff_secs = []
    for name, (w0, w1) in wad_tbf.section_spans.items():
        l0, l1 = loose_tbf.section_spans[name]
        if wad_bytes[w0:w1] != loose_bytes[l0:l1]:
            nd = sum(a != b for a, b in zip(wad_bytes[w0:w1], loose_bytes[l0:l1]))
            diff_secs.append({"section": name, "diff_bytes": nd})

    # Semantic equivalence checks
    w_tris = sorted((t[0], t[1], t[2], t[3], t[7], t[8]) for t in wad_tbf.mesh.iter_tris())
    l_tris = sorted((t[0], t[1], t[2], t[3], t[7], t[8]) for t in loose_tbf.mesh.iter_tris())
    mesh_semantically_identical = (
        w_tris == l_tris
        and wad_tbf.mesh.verts_raw == loose_tbf.mesh.verts_raw
        and wad_tbf.mesh.normals_raw == loose_tbf.mesh.normals_raw
    )
    ai_speeds_identical = wad_tbf.ai_speeds == loose_tbf.ai_speeds
    pit_speeds_identical = wad_tbf.pit_speeds == loose_tbf.pit_speeds
    gates_data_identical = all(
        a.data40 == b.data40 for a, b in zip(wad_tbf.ai_gates, loose_tbf.ai_gates)
    )
    gates_pad_diffs = sum(a.pad8 != b.pad8 for a, b in zip(wad_tbf.ai_gates, loose_tbf.ai_gates))
    config_gameplay_identical = (
        wad_tbf.config.sector_indices == loose_tbf.config.sector_indices
        and wad_tbf.config.track_param_149c == loose_tbf.config.track_param_149c
        and wad_tbf.config.corner_ranges == loose_tbf.config.corner_ranges
        and wad_tbf.config.pitstop_metrics == loose_tbf.config.pitstop_metrics
        and wad_tbf.config.ingarage_metrics == loose_tbf.config.ingarage_metrics
        and wad_tbf.config.pitbox_positions() == loose_tbf.config.pitbox_positions()
    )
    return {
        "identical": False,
        "diff_sections": diff_secs,
        "mesh_semantically_identical": mesh_semantically_identical,
        "ai_speeds_identical": ai_speeds_identical,
        "pit_speeds_identical": pit_speeds_identical,
        "gates_data_identical": gates_data_identical,
        "gates_pad_diffs": gates_pad_diffs,
        "config_gameplay_identical": config_gameplay_identical,
    }


def cmd_extract(argv: list[str]) -> int:
    if len(argv) < 2:
        print("usage: tbf.py extract <USRDIR> <outdir>", file=sys.stderr)
        return 1
    res = surgical_extract(Path(argv[0]), Path(argv[1]))
    print(f"Surgically extracted {len(res)} track .tbf files -> {argv[1]}")
    for r in res:
        print(f"  {r['wad']:18s} {r['entry_path']:36s} {r['size']:9d} B ({r['ratio_pct']:5.1f}%) sha={r['sha256'][:12]}")
    return 0


def cmd_inspect(argv: list[str]) -> int:
    if not argv:
        print("usage: tbf.py inspect <file.tbf>", file=sys.stderr)
        return 1
    p = Path(argv[0])
    raw = p.read_bytes()
    tbf = TbfFile.parse(raw)
    s = tbf.summary()
    print(f"=== {p.name} ({s['size_bytes']:,} bytes, v{s['version']}, trailer {s['trailer']}) ===")
    print("Sections:")
    for k, (a, b) in tbf.section_spans.items():
        pct = (b - a) / len(raw) * 100.0
        print(f"  {k:16s} 0x{a:06x}..0x{b:06x}  {b - a:9,d} B ({pct:5.1f}%)")
    m = s["mesh"]
    print(f"Mesh: {m['tris']:,} tris, {m['verts']:,} verts, {m['normals']:,} normals, "
          f"{m['unique_surfaces']} surfaces, elev {m['elevation_range_m']}m, "
          f"bbox {m['bbox_min']}..{m['bbox_max']}")
    print(f"Spatial tree: cnt_a={s['spatial_tree']['cnt_a']}, cnt_b={s['spatial_tree']['cnt_b']} "
          f"({s['spatial_tree']['nodes']:,} nodes x 48B)")
    print(f"Splines ({s['splines']['count']}): actualracingline={s['splines']['actualracingline_m']}m, "
          f"pitline={s['splines']['pitline_m']}m")
    print(f"Events: {s['events']}")
    print(f"Positions ({len(s['positions'])} lists): {s['positions']}")
    ai = s["ai"]
    print(f"AI tables: {ai['speed_segs']} speed segs ({ai['min_speed_kph']}..{ai['max_speed_kph']} km/h), "
          f"{ai['gate_segs']} gates ({ai['gate_le_bug_count']} LE-bug), {ai['pit_segs']} pit segs")
    cfg = s["config"]
    print(f"Config: sectors={cfg['sector_indices']}, param_149c={cfg['track_param_149c']}, "
          f"corner_zones={cfg['active_corner_zones']}")
    pr = s["profile"]
    print(f"Profile ({pr['count']}m): width min/med/max = {pr['width_min_m']}/{pr['width_median_m']}/{pr['width_max_m']}m, "
          f"max sight={pr['max_sight_m']}m")
    return 0


def cmd_roundtrip(argv: list[str]) -> int:
    if not argv:
        print("usage: tbf.py roundtrip <file.tbf>", file=sys.stderr)
        return 1
    p = Path(argv[0])
    raw = p.read_bytes()
    tbf = TbfFile.parse(raw)
    rebuilt = tbf.to_bytes()
    h1 = hashlib.sha256(raw).hexdigest()
    h2 = hashlib.sha256(rebuilt).hexdigest()
    ok = raw == rebuilt
    print(f"{'PASS' if ok else 'FAIL'} {p.name}: orig={len(raw)}B ({h1[:12]}) rebuilt={len(rebuilt)}B ({h2[:12]})")
    return 0 if ok else 1


def cmd_audit(argv: list[str]) -> int:
    if not argv:
        print("usage: tbf.py audit <USRDIR> [--verify-roundtrip] [--json <out.json>]", file=sys.stderr)
        return 1
    usrdir = Path(argv[0])
    verify_rt = "--verify-roundtrip" in argv
    json_out = None
    if "--json" in argv:
        idx = argv.index("--json")
        json_out = Path(argv[idx + 1])

    report: dict[str, Any] = {"tracks": {}, "roundtrip_passed": 0, "roundtrip_total": 0}
    print(f"{'Track':12s} {'Source':6s} {'Size':>9s} {'Tris':>6s} {'Verts':>6s} {'Line(m)':>7s} "
          f"{'Pit(m)':>6s} {'AISeg':>5s} {'LEBug':>5s} {'W_med':>6s} {'RT':>4s} {'WAD vs Loose'}")
    print("-" * 108)

    # Audit all 18 WAD tracks + loose Jerez
    track_list = list(TRACK_WADS)
    if (usrdir / "tracks" / "jerez" / "jerez.tbf").exists():
        track_list.append("jerez")

    all_ok = True
    for track in track_list:
        wp = usrdir / f"{track}.wad"
        lp = usrdir / "tracks" / track / f"{track}.tbf"
        wad_bytes = None
        wad_tbf = None
        if wp.exists():
            w = wad.Wad(wp)
            wad_bytes = w.get(f"tracks/{track}/{track}.tbf")
            if wad_bytes is not None:
                wad_tbf = TbfFile.parse(wad_bytes)

        loose_bytes = lp.read_bytes() if lp.exists() else None
        loose_tbf = TbfFile.parse(loose_bytes) if loose_bytes is not None else None

        rt_ok = True
        if verify_rt:
            for raw, obj in ((wad_bytes, wad_tbf), (loose_bytes, loose_tbf)):
                if raw is not None and obj is not None:
                    report["roundtrip_total"] += 1
                    if obj.to_bytes() == raw:
                        report["roundtrip_passed"] += 1
                    else:
                        rt_ok = False
                        all_ok = False

        primary = wad_tbf or loose_tbf
        src = "WAD" if wad_tbf is not None else "loose"
        assert primary is not None
        s = primary.summary()

        diff_info: dict[str, Any] | None = None
        diff_label = "loose only"
        if wad_tbf is not None and loose_tbf is not None and wad_bytes is not None and loose_bytes is not None:
            diff_info = compare_wad_vs_loose(wad_tbf, loose_tbf, wad_bytes, loose_bytes)
            if diff_info["identical"]:
                diff_label = "IDENTICAL"
            else:
                secs = ",".join(d["section"] for d in diff_info["diff_sections"])
                sem = "sem-eq" if (diff_info["mesh_semantically_identical"] and diff_info["ai_speeds_identical"]
                                   and diff_info["gates_data_identical"] and diff_info["config_gameplay_identical"]) else "SEM-DIFF"
                diff_label = f"DIFF({sem}: {secs})"

        print(
            f"{track:12s} {src:6s} {s['size_bytes']:9,d} {s['mesh']['tris']:6d} {s['mesh']['verts']:6d} "
            f"{s['splines']['actualracingline_m']:7d} {s['splines']['pitline_m']:6d} "
            f"{s['ai']['speed_segs']:5d} {s['ai']['gate_le_bug_count']:5d} "
            f"{s['profile']['width_median_m']:6.2f} {'OK' if rt_ok else 'FAIL':>4s} {diff_label}"
        )
        report["tracks"][track] = {
            "primary_source": src,
            "summary": s,
            "wad_vs_loose": diff_info,
            "surface_counts": primary.mesh.surface_counts(),
        }

    if verify_rt:
        print(f"\nRound-trip verification: {report['roundtrip_passed']}/{report['roundtrip_total']} bit-exact PASS")
    if json_out:
        json_out.parent.mkdir(parents=True, exist_ok=True)
        json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(f"Wrote audit JSON -> {json_out}")
    return 0 if all_ok else 1


def cmd_export_json(argv: list[str]) -> int:
    if len(argv) < 2:
        print("usage: tbf.py export-json <file.tbf> <out.json>", file=sys.stderr)
        return 1
    tbf = TbfFile.from_file(argv[0])
    doc = export_editable_json(tbf)
    Path(argv[1]).write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    print(f"Exported editable JSON -> {argv[1]}")
    return 0


def cmd_import_json(argv: list[str]) -> int:
    if len(argv) < 3:
        print("usage: tbf.py import-json <orig.tbf> <edited.json> <out.tbf>", file=sys.stderr)
        return 1
    tbf = TbfFile.from_file(argv[0])
    doc = json.loads(Path(argv[1]).read_text(encoding="utf-8"))
    apply_editable_json(tbf, doc)
    out = tbf.to_bytes()
    Path(argv[2]).write_bytes(out)
    print(f"Wrote {len(out):,} bytes -> {argv[2]}")
    return 0


def main(argv: list[str]) -> int:
    if not argv:
        print(__doc__)
        return 1
    cmd, rest = argv[0], argv[1:]
    handlers = {
        "extract": cmd_extract,
        "inspect": cmd_inspect,
        "roundtrip": cmd_roundtrip,
        "audit": cmd_audit,
        "export-json": cmd_export_json,
        "import-json": cmd_import_json,
    }
    fn = handlers.get(cmd)
    if fn is None:
        print(__doc__)
        return 1
    return fn(rest)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
