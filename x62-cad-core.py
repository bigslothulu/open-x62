"""Core parametric Build123d geometry builder for the Relidol X62 Unibody Drone (Rev 8).

Rev 8 Physical Fit-Test Overhaul (1:1 Calibrated from 14 Photos Next to Printed Rev 5 Frame):
  1. 90-Degree 720 Motor + 16.64 mm Crown-Gearbox Split-Saddle Cradles (Photo 12):
     - Drum cup: dia 17.30 mm x 9.10 mm deep (Z = 1.40..10.50 mm) with molded relief pockets for
       the two outboard front corner lugs (+7.2, +/-5.9 mm) and lateral snap-tabs (+/-9.75 mm).
     - Horizontal 720 motor U-channel: 9.35 mm wide, bottom at Z = 1.65 mm (+0.25 mm near-flush
       with drum floor), extending 27.80 mm inboard of prop shaft + open-top wire-drop bay (27.8..31.8 mm).
     - Open-sky keyhole perimeter clamp ring: dia 12.80 mm front opening + 28.0 x 8.20 mm open slot.
  2. Factory Drop-In Gimbal Fork with Small Rectangular Servo-Horn Slot (Photos 2,3,5,7,8,10,11,13):
     - 30.60 mm clear inner width for 29.40 mm gimbal body, X_pivot = +55.0 mm (21.5 mm ahead of
       X=+33.5 mm front bulkhead for -FPC168A golden ribbon S-bend), Z_pivot = 14.50 mm.
     - Port (+Y) ear: open-top dia 8.50 mm semicircular cylindrical trunnion saddle.
     - Starboard (-Y) ear: open upper servo-hub recess + 4.45 x 2.25 x 8.20 mm vertical rectangular
       anti-rotation pocket slot (with 45-deg top lead-in funnel & >=1.25 mm solid CF walls) capturing
       the white servo-horn tang, plus 2 bolt-on Half-Moon Gimbal Keeper Caps (13.40 mm screw pitch).
  3. Second Downward-Looking 8x8 mm Square CMOS Camera Bezel Box (Photos 1, 4, 6):
     - Rear-belly 8.55 x 8.55 mm square pocket at (X=-18.5, Y=0) with chamfered dia 5.50 mm floor
       lens hole, front FPC ribbon notch, diagonal screw bosses, and printable hold-down strap.
  4. Dual-PCB Avionics Bay (XR872AT Lower Wi-Fi + XQ-LS-X68RX Upper FC, Photo 14):
     - Widened to 33.6 mm inner width x 60.5 mm inner length with unobstructed floor for stacked PCBs.
"""

from __future__ import annotations

from collections import Counter
import json
import math
import importlib.util
from pathlib import Path
import struct
import sys
from typing import Any


def _load_local_mod(mod_key: str, filename: str):
    if mod_key in sys.modules:
        return sys.modules[mod_key]
    spec = importlib.util.spec_from_file_location(mod_key, Path(__file__).resolve().parent / filename)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_key] = mod
    spec.loader.exec_module(mod)
    return mod


def _kebab_keys(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {str(k).replace("_", "-"): _kebab_keys(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_kebab_keys(x) for x in obj]
    if isinstance(obj, str):
        return obj.replace("_", "-")
    return obj

from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.StlAPI import StlAPI_Writer
from build123d import (
    Axis,
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Color,
    Compound,
    Location,
    Locations,
    Plane,
    Polygon,
    Rectangle,
    RectangleRounded,
    SlotOverall,
    Solid,
    SortBy,
    export_step,
    export_stl,
    extrude,
    fillet,
    loft,
)

_params_mod = _load_local_mod("x62-params", "x62-params.py")
ArmSpec = _params_mod.ArmSpec
DonorHardwareConfig = _params_mod.DonorHardwareConfig
MaterialVariantProfile = _params_mod.MaterialVariantProfile
FILAMENT_SPECS = _params_mod.FILAMENT_SPECS


def _export_watertight_stl(
    shape: Solid | Compound,
    file_path: str | Path,
    tolerance: float = 0.015,
    angular_tolerance: float = 0.1,
) -> dict[str, int]:
    """Clean stale OCCT face triangulations, mesh uniformly (isRelative=False), write binary STL & assert 0 open edges."""
    out_path = Path(file_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    # Wipe any stale partial triangulations cached during boolean/section/bbox checks (prevents T-junction open edges!)
    BRepTools.Clean_s(shape.wrapped)
    mesh = BRepMesh_IncrementalMesh(shape.wrapped, tolerance, False, angular_tolerance, False)
    mesh.Perform()
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    ok = writer.Write(shape.wrapped, str(out_path))
    assert ok and out_path.exists(), f"Failed writing binary STL: {out_path}"

    # Verify exact float32 edge sharing (same topological check as Bambu Studio / PrusaSlicer) & strip any 0-area degenerate tris
    data = out_path.read_bytes()
    n_tris = struct.unpack_from("<I", data, 80)[0]
    ec: Counter = Counter()
    valid_chunks: list[bytes] = []
    deg = 0
    off = 84
    for _ in range(n_tris):
        chunk = data[off : off + 50]
        vals = struct.unpack_from("<12fH", data, off)
        off += 50
        v0, v1, v2 = vals[3:6], vals[6:9], vals[9:12]
        if v0 == v1 or v1 == v2 or v2 == v0:
            deg += 1
            continue
        valid_chunks.append(chunk)
        for a, b in ((v0, v1), (v1, v2), (v2, v0)):
            k = (a, b) if a < b else (b, a)
            ec[k] += 1
    header = f"open-x62 watertight binary mesh ({out_path.name})".encode("ascii")[:80].ljust(80, b" ")
    out_path.write_bytes(header + struct.pack("<I", len(valid_chunks)) + b"".join(valid_chunks))
    open_edges = sum(1 for c in ec.values() if c == 1)
    non_manifold = sum(1 for c in ec.values() if c > 2)
    assert open_edges == 0 and non_manifold == 0, (
        f"Non-watertight STL {out_path.name}: open_edges={open_edges}, non_manifold={non_manifold}, tris={len(valid_chunks)}"
    )
    return {"tris": len(valid_chunks), "open_edges": open_edges, "non_manifold": non_manifold, "stripped_deg": deg}


def _safe_fillet(shape: Solid, edges: list, radius: float) -> Solid:
    """Apply a 3D fillet safely via verified Mixin3D.fillet(radius, edge_list) with fast fallback on small sub-solids."""
    if not edges or radius <= 0.0:
        return shape
    try:
        res = shape.fillet(radius, edges)
        if res is not None and res.is_valid:
            return res
    except Exception:
        pass
    # Only run per-edge fallback on compact sub-solids (< 450 faces) so builds stay fast & deterministic
    if len(shape.faces()) > 450:
        return shape
    cur = shape
    for e in edges:
        ec = e.center()
        try:
            cand = min(cur.edges(), key=lambda ce: (ce.center() - ec).length)
            if (cand.center() - ec).length < 0.25:
                nxt = cur.fillet(radius, [cand])
                if nxt is not None and nxt.is_valid:
                    cur = nxt
        except Exception:
            continue
    return cur


def _arm_z_deck(hw: DonorHardwareConfig, prof: MaterialVariantProfile) -> float:
    return max(prof.floor_mm + hw.fc_deck_clear_h_mm, prof.arm_root_h_mm)


def _pod_top_z(hw: DonorHardwareConfig, prof: MaterialVariantProfile) -> float:
    return prof.floor_mm + hw.gearbox_drum_height_mm  # 1.40 + 9.10 = 10.50 mm


def _airfoil_arm_section_pts(
    w: float,
    h: float,
    bevel: float,
    crown_shoulder_ratio: float = 0.44,
    n_arch: int = 18,
) -> list[tuple[float, float]]:
    """Flat Z=0 bed contact + 45-deg lower bevel + smooth C1 semi-elliptical upper airfoil crown."""
    hw_ = w * 0.5
    b = min(bevel, hw_ * 0.28, h * 0.22)
    z_sh = max(b + 0.5, min(h - 1.0, h * crown_shoulder_ratio))
    arch_h = max(0.8, h - z_sh)

    pts: list[tuple[float, float]] = [
        (-hw_ + b, 0.0),
        (hw_ - b, 0.0),
        (hw_, b),
    ]
    for i in range(n_arch + 1):
        theta = math.pi * (i / n_arch)
        v = hw_ * math.cos(theta)
        z = z_sh + arch_h * math.sin(theta)
        pts.append((v, z))
    pts.append((-hw_, b))
    return pts


def _inscribed_dcell_bounds(
    w: float,
    h: float,
    bevel: float,
    crown_shoulder_ratio: float,
    wall: float,
    floor: float,
    web_t: float,
) -> tuple[float, float, float, float]:
    """Compute guaranteed gap-proof twin D-cell inner bounds strictly >= wall inside outer skin."""
    hw_ = w * 0.5
    b = min(bevel, hw_ * 0.28, h * 0.22)
    z_sh_outer = max(b + 0.5, min(h - 1.0, h * crown_shoulder_ratio))
    arch_h = max(0.8, h - z_sh_outer)

    hw_at_floor = hw_ - max(0.0, b - floor)
    v_in = web_t * 0.5
    v_out = min(hw_at_floor - wall - 0.15, hw_ - wall - 0.15)
    v_out = max(v_in + 0.65, v_out)
    v_mid = 0.5 * (v_in + v_out)

    def _z_outer(v_val: float) -> float:
        r = min(0.99, abs(v_val) / max(hw_, 0.1))
        return z_sh_outer + arch_h * math.sqrt(max(0.0, 1.0 - r * r))

    z_peak = max(floor + 1.6, _z_outer(v_mid) - wall - 0.35)
    z_sh_limit = _z_outer(v_out) - wall - 0.30
    cell_w = max(0.65, v_out - v_in)
    z_sh = max(floor + 0.5, min(z_sh_limit, z_peak - cell_w * 0.65))
    if z_peak < z_sh + 0.45:
        z_peak = z_sh + 0.45
    return v_in, v_out, z_sh, z_peak


def _inscribed_single_cell_pts(
    w: float,
    h: float,
    bevel: float,
    crown_shoulder_ratio: float,
    wall: float,
    floor: float,
    z_cap: float | None = None,
) -> list[tuple[float, float]]:
    """Compute a support-free (<=45 deg Gothic-arch roof) single-cell hollow arm polygon with >= wall skin everywhere."""
    hw_ = w * 0.5
    b = min(bevel, hw_ * 0.28, h * 0.22)
    z_sh_outer = max(b + 0.5, min(h - 1.0, h * crown_shoulder_ratio))
    arch_h = max(0.8, h - z_sh_outer)

    v_out = max(1.60, hw_ - wall)
    # Cap roof peak so top crown is >= wall (and optionally <= z_cap under pod pinch-latch deck)
    z_pk = h - max(wall, 1.40)
    if z_cap is not None:
        z_pk = min(z_pk, z_cap)

    # Check outer ellipse height at v_out so shoulder wall perpendicular distance stays >= wall everywhere
    r_v = min(0.98, v_out / max(hw_, 0.1))
    z_out_at_v = z_sh_outer + arch_h * math.sqrt(max(0.0, 1.0 - r_v * r_v))
    # 45-deg roof descending from (0, z_pk) gives z_roof(v_out) = z_pk - v_out; clamp safely below outer ellipse
    z_sh = min(z_pk - v_out, z_out_at_v - wall * 1.22)
    z_sh = max(floor + 1.0, z_sh)
    # Recompute peak from 45-deg roof starting at (v_out, z_sh) capped at z_pk (small flat ceiling <= 0.8 mm if capped)
    z_45_pk = z_sh + v_out
    if z_45_pk <= z_pk + 1e-6:
        return [
            (-v_out, floor),
            (+v_out, floor),
            (+v_out, z_sh),
            (0.0, z_45_pk),
            (-v_out, z_sh),
        ]
    v_top = max(0.0, v_out - (z_pk - z_sh))
    return [
        (-v_out, floor),
        (+v_out, floor),
        (+v_out, z_sh),
        (+v_top, z_pk),
        (-v_top, z_pk),
        (-v_out, z_sh),
    ]


def _arm_outer_wh_at_u(
    u: float,
    u_root: float,
    u_flare_end: float,
    u_arm_end: float,
    w_root: float,
    w_tip: float,
    h_root: float,
    h_tip: float,
    w_pod_blend: float = 12.60,
) -> tuple[float, float]:
    """Smooth analytical arm outer width & height at local spanwise station u (mm), flaring seamlessly into hull & pod."""
    t_lin = max(0.0, min(1.0, (u - u_root) / max(1.0, u_arm_end - u_root)))
    w_base = w_root + (w_tip - w_root) * t_lin
    h_val = h_root + (h_tip - h_root) * t_lin
    if u < u_flare_end:
        xi = min(1.0, (u_flare_end - max(u_root, u)) / max(1.0, u_flare_end - u_root))
        w_val = w_base + (0.42 * w_root) * (xi * xi)
    elif u > u_arm_end - 9.0 and w_pod_blend > w_tip:
        xi_p = min(1.0, (u - (u_arm_end - 9.0)) / 9.0)
        w_val = w_base + (w_pod_blend - w_base) * (xi_p * xi_p)
    else:
        w_val = w_base
    return w_val, h_val


def _bitangent_pod_pts(
    x1: float,
    r1: float,
    x2: float,
    r2: float,
    n_arc: int = 22,
) -> list[tuple[float, float]]:
    """Exact 2D XY closed contour of the smooth external-bitangent hull around two circles."""
    d = x2 - x1
    assert d > abs(r2 - r1) + 0.1, "Circles must allow external bitangents"
    cos_a = (r1 - r2) / d
    alpha = math.acos(max(-0.99, min(0.99, cos_a)))

    pts: list[tuple[float, float]] = []
    for i in range(n_arc + 1):
        ang = -alpha + (2.0 * alpha) * (i / n_arc)
        pts.append((x2 + r2 * math.cos(ang), r2 * math.sin(ang)))
    span_left = 2.0 * math.pi - 2.0 * alpha
    for i in range(n_arc + 1):
        ang = alpha + span_left * (i / n_arc)
        pts.append((x1 + r1 * math.cos(ang), r1 * math.sin(ang)))
    return pts


def _build_single_arm_and_pod(
    hw: DonorHardwareConfig,
    prof: MaterialVariantProfile,
    arm_span_mm: float | None = None,
) -> tuple[Solid, Solid]:
    """Build one gap-proof 7-station bicellular I-beam arm + 90-deg 720 motor & 16.64 mm drum cradle."""
    r_prop = hw.arm_specs[0].span_mm if arm_span_mm is None else arm_span_mm
    u_embed = -3.0
    u_root = 0.0
    u_flare_end = 15.0
    u_arm_end = r_prop - 35.5
    pod_top = _pod_top_z(hw, prof)  # 1.40 + 11.35 = 12.75 mm (.445" gearbox height!)

    w_root = prof.arm_root_w_mm
    w_tip = prof.arm_tip_w_mm
    h_root = prof.arm_root_h_mm
    h_tip = prof.arm_tip_h_mm
    wall = prof.wall_mm
    floor = prof.floor_mm
    arm_floor = hw.arm_dcell_floor_mm          # 1.20 mm lightened arm floor inside twin D-cell cavities
    bevel = prof.lower_bevel_mm
    web_t = prof.arm_shear_web_mm
    tight = hw.snap_fit_tight_gap_mm  # 0.05 mm (.002") zero-slop seated snap tolerance!

    drum_r = hw.gearbox_drum_bore_dia_mm * 0.5         # 8.89 mm (17.78 mm = .700" bore for .690" drum)
    drum_full_od_r = hw.pod_drum_smooth_od_r_mm        # 12.30 mm (kept for lower skid-snap tangent pads!)
    drum_slim_od_r = hw.pod_drum_slim_od_r_mm          # 10.65 mm (21.30 mm scalloped drum OD!)
    pod_rear_r = 6.38                                  # 12.76 mm rear nacelle (1.255 mm wall outside 10.25 mm motor!)
    x_pod_rear_c = r_prop - 35.5
    tab_r_orbit = (hw.gearbox_drum_nom_od_mm * 0.5 + hw.gearbox_side_tab_protrude_mm + 0.30) - 1.45  # 9.035 mm

    u_mid1 = u_flare_end + 0.30 * (u_arm_end - u_flare_end)
    u_mid2 = u_flare_end + 0.60 * (u_arm_end - u_flare_end)
    u_mid3 = u_flare_end + 0.85 * (u_arm_end - u_flare_end)
    u_outer_stations = [
        u_embed,
        7.5,
        u_flare_end,
        u_mid1,
        u_mid2,
        u_mid3,
        u_arm_end,
    ]

    # --- 1. ADDITIVE 7-STATION RULED AIRFOIL ARM + SMOOTH BOSS-FREE 90-DEG MOTOR/DRUM NACELLE ---
    with BuildPart() as add_bp:
        for u_s in u_outer_stations:
            w_s, h_s = _arm_outer_wh_at_u(
                u_s, u_root, u_flare_end, u_arm_end, w_root, w_tip, h_root, h_tip
            )
            with BuildSketch(Plane.YZ.offset(u_s)):
                Polygon(
                    *_airfoil_arm_section_pts(w_s, h_s, bevel, prof.crown_shoulder_ratio),
                    align=None,
                )
        loft(ruled=True)

        # Smooth SINGLE continuous-radius Ø23.60 mm (r=11.80) bitangent motor pod — zero bumps/blisters!
        # Correlates concentrically with the top snap-cap (r=9.65 -> 5.75) & keeps 1.315 mm wall outside all 4 .0875" tabs!
        # Built with 45-deg bottom Z=0 bevel (0.60 mm) + smooth curved top rim fillet (R = 1.05 mm) strictly outside cap seat!
        pod_hull_pts = _bitangent_pod_pts(x_pod_rear_c, pod_rear_r, r_prop, drum_slim_od_r)
        pod_hull_base_pts = _bitangent_pod_pts(x_pod_rear_c, pod_rear_r - 0.6, r_prop, drum_slim_od_r - 0.6)
        r_top_fil = 1.05
        pod_hull_top_mid_pts = _bitangent_pod_pts(
            x_pod_rear_c, pod_rear_r - r_top_fil * (1.0 - math.cos(math.pi / 4.0)),
            r_prop, drum_slim_od_r - r_top_fil * (1.0 - math.cos(math.pi / 4.0)),
        )
        pod_hull_top_pts = _bitangent_pod_pts(x_pod_rear_c, pod_rear_r - r_top_fil, r_prop, drum_slim_od_r - r_top_fil)
        with BuildSketch(Plane.XY.offset(0.0)):
            Polygon(*pod_hull_base_pts, align=None)
        with BuildSketch(Plane.XY.offset(0.6)):
            Polygon(*pod_hull_pts, align=None)
        loft()
        with Locations((0.0, 0.0, 0.6)):
            with BuildSketch(Plane.XY):
                Polygon(*pod_hull_pts, align=None)
            extrude(amount=(pod_top - r_top_fil) - 0.6)
        # Smooth 3-station rounded top outer shoulder (Z = pod_top - 1.05 .. pod_top, r = 11.80 -> 10.75 > 9.65 mm cap!)
        with BuildSketch(Plane.XY.offset(pod_top - r_top_fil)):
            Polygon(*pod_hull_pts, align=None)
        with BuildSketch(Plane.XY.offset(pod_top - r_top_fil * (1.0 - math.sin(math.pi / 4.0)))):
            Polygon(*pod_hull_top_mid_pts, align=None)
        with BuildSketch(Plane.XY.offset(pod_top)):
            Polygon(*pod_hull_top_pts, align=None)
        loft()

    # Skim Z = pod_top flat across the cap seating pad first, then fuse the tightened 3-zone 45-deg cap keepers!
    with BuildPart() as top_skim_bp:
        with Locations((0.0, 0.0, pod_top)):
            with BuildSketch(Plane.XY):
                Polygon(*pod_hull_pts, align=None)
                with Locations((r_prop, 0.0)):
                    Circle(drum_full_od_r + 0.5)
                with Locations((x_pod_rear_c - 2.5, 0.0)):
                    Circle(pod_rear_r + 1.0)
            extrude(amount=4.5)

    cap_drum_r = 9.65
    cap_rear_r = 5.75
    cap_t = hw.pod_clamp_cap_thickness_mm  # 1.90 mm (1.40 mm vertical shoulder + 0.50 mm 45-deg top bevel)
    cap_bev = 0.50

    with BuildPart() as keepers_bp:
        # Zone 1: Tightened (0.05 mm gap!) front 45-deg toe-under hood seated cleanly on smooth r=11.80 mm pod rim!
        x_f_in = cap_drum_r + tight  # 9.70 mm (+0.05 mm snug fit!)
        with BuildSketch(Plane.XZ):
            Polygon(
                (r_prop + 8.80, pod_top - 0.80),
                (r_prop + 11.20, pod_top - 0.80),
                (r_prop + 11.20, pod_top + cap_t + 0.25),
                (r_prop + x_f_in - cap_bev, pod_top + cap_t + 0.25),
                (r_prop + x_f_in - cap_bev, pod_top + cap_t + tight),
                (r_prop + x_f_in, pod_top + cap_t - cap_bev + tight),
                (r_prop + x_f_in, pod_top),
                (r_prop + 8.80, pod_top),
                align=None,
            )
        extrude(amount=3.60, both=True)

        # Zone 2: Tightened (0.05 mm gap!) Left & Right mid-side 45-deg dovetail keeper rails flush on smooth r=11.80 pod!
        flank_rad = math.asin((cap_drum_r - cap_rear_r) / 28.5)
        cos_f = math.cos(flank_rad)
        sin_f = math.sin(flank_rad)
        y_cap_mid = cap_drum_r * cos_f + (sin_f / cos_f) * (-8.0 + cap_drum_r * sin_f)
        for s_y in (-1.0, 1.0):
            ux = -sin_f
            uy = s_y * cos_f
            pln_side = Plane(
                origin=(r_prop - 8.0, s_y * y_cap_mid, pod_top),
                x_dir=(ux, uy, 0.0),
                z_dir=(uy, -ux, 0.0),
            )
            with BuildSketch(pln_side):
                Polygon(
                    (-0.30, -0.80),
                    (1.75, -0.80),
                    (1.75, cap_t + 0.25),
                    (tight - cap_bev, cap_t + 0.25),
                    (tight - cap_bev, cap_t + tight),
                    (tight, cap_t - cap_bev + tight),
                    (tight, 0.0),
                    (-0.30, 0.0),
                    align=None,
                )
            extrude(amount=3.00, both=True)

        # Zone 3: Tightened (0.05 mm axial lock!) inboard wiring-end XY twin pinch-latch keeper cheeks
        for s_y in (-1.0, 1.0):
            with BuildSketch(Plane.XY.offset(pod_top - 0.50)):
                Polygon(
                    (r_prop - 34.55, s_y * 3.12),
                    (r_prop - 36.15, s_y * 3.12),
                    (r_prop - 36.95, s_y * 3.98),
                    (r_prop - 38.10, s_y * 3.98),
                    (r_prop - 38.90, s_y * 3.18),
                    (r_prop - 39.60, s_y * 3.18),
                    (r_prop - 39.60, s_y * 5.65),
                    (r_prop - 34.55, s_y * 5.80),
                    align=None,
                )
            extrude(amount=cap_t + 0.65)

    # Soften exposed outer top & front vertical edges on the pod keepers (leaving inner snap lips sharp!)
    k_part = keepers_bp.part
    k_fillet_edges = [
        e for e in k_part.edges()
        if (
            e.center().Z > pod_top + cap_t - 0.05
            and (
                e.center().X > r_prop + 10.6
                or (r_prop - 12.0 < e.center().X < r_prop - 4.0 and abs(e.center().Y) > 9.6)
                or (e.center().X < r_prop - 34.0 and abs(e.center().Y) > 5.0)
            )
        )
        or (
            e.center().X > r_prop + 11.10
            and abs(e.center().Y) > 3.50
            and abs(e.bounding_box().max.X - e.bounding_box().min.X) < 0.1
            and abs(e.bounding_box().max.Y - e.bounding_box().min.Y) < 0.1
        )
    ]
    k_part = _safe_fillet(k_part, k_fillet_edges, radius=0.45)

    pod_add_part = (add_bp.part - top_skim_bp.part) + k_part

    # --- 2. SUBTRACTIVE SINGLE-CELL (OR D-CELL) CAVITIES + CALIPER-EXACT .394" MOTOR & .690"x.445" DRUM (+ 4x TABS) ---
    u_cav_start = 7.2
    u_cav_end = r_prop - 36.2 if web_t <= 0.05 else r_prop - 40.0
    u_c1 = u_cav_start + 0.18 * (u_cav_end - u_cav_start)
    u_c2 = u_cav_start + 0.36 * (u_cav_end - u_cav_start)
    u_c3 = u_cav_start + 0.56 * (u_cav_end - u_cav_start)
    u_c4 = u_cav_start + 0.76 * (u_cav_end - u_cav_start)
    u_c5 = u_cav_start + 0.90 * (u_cav_end - u_cav_start)
    u_cav_stations = [
        u_cav_start,
        u_c1,
        u_c2,
        u_c3,
        u_c4,
        u_c5,
        u_cav_end,
    ]

    with BuildPart() as cut_bp:
        if web_t <= 0.05:
            # Single-cell closed torsion box (#2 + #3): uniform >=1.35 mm wall & 45-deg self-supporting Gothic roof!
            for u_c in u_cav_stations:
                u_clamp = max(u_root, min(u_arm_end, u_c))
                w_nom, h_nom = _arm_outer_wh_at_u(
                    u_clamp, u_root, u_flare_end, u_arm_end, w_root, w_tip, h_root, h_tip
                )
                # Keep >= 1.65 mm solid roof under Zone-3 twin pinch-latch deck near u_cav_end
                z_cap = (pod_top - 1.65) if u_c > r_prop - 41.5 else None
                pts_sc = _inscribed_single_cell_pts(
                    w_nom, h_nom, bevel, prof.crown_shoulder_ratio, wall, arm_floor, z_cap=z_cap
                )
                with BuildSketch(Plane.YZ.offset(u_c)):
                    Polygon(*pts_sc, align=None)
            loft(ruled=True)
        else:
            for side in (-1.0, 1.0):
                for u_c in u_cav_stations:
                    u_clamp = max(u_root, min(u_arm_end, u_c))
                    t_lin = max(0.0, min(1.0, (u_clamp - u_root) / max(1.0, u_arm_end - u_root)))
                    w_nom = w_root + (w_tip - w_root) * t_lin
                    h_nom = h_root + (h_tip - h_root) * t_lin
                    v_in, v_out, z_sh, z_pk = _inscribed_dcell_bounds(
                        w_nom, h_nom, bevel, prof.crown_shoulder_ratio, wall, arm_floor, web_t
                    )
                    v_lo, v_hi = sorted((side * v_in, side * v_out))
                    v_mid = 0.5 * (v_lo + v_hi)
                    with BuildSketch(Plane.YZ.offset(u_c)):
                        Polygon(
                            (v_lo, arm_floor),
                            (v_hi, arm_floor),
                            (v_hi, z_sh),
                            (v_mid, z_pk),
                            (v_lo, z_sh),
                            align=None,
                        )
                loft(ruled=True)

        # 2a. Root motor-wire tunnel punching cleanly into central FC avionics bay (keeps current arm routing!)
        with BuildSketch(Plane.YZ.offset(-4.0)):
            with Locations((0.0, floor + prof.wire_channel_h_mm * 0.5)):
                Rectangle(prof.wire_channel_w_mm, prof.wire_channel_h_mm)
        extrude(amount=u_cav_start + 6.5)

        # 2b. Direct central motor-wire tunnel connecting wire-drop pocket straight into hollow arm bore
        u_wire_drop_start = r_prop - hw.wire_drop_bay_inboard_mm
        with BuildSketch(Plane.YZ.offset(u_cav_end - 2.0)):
            with Locations((0.0, floor + prof.wire_channel_h_mm * 0.5)):
                Rectangle(prof.wire_channel_w_mm, prof.wire_channel_h_mm)
        extrude(amount=(u_wire_drop_start - u_cav_end) + 3.5)

        # 2c. Open-top solder-tab & motor-wire drop pocket right behind the white 720 motor end-bell
        sleeve_r = hw.horiz_sleeve_bore_w_mm * 0.5
        u_sleeve_start = r_prop - hw.horiz_sleeve_inboard_len_mm
        drop_len = (u_sleeve_start + 0.8) - u_wire_drop_start
        with Locations((u_wire_drop_start + drop_len * 0.5, 0.0, floor)):
            with BuildSketch(Plane.XY):
                RectangleRounded(drop_len, 7.60, radius=1.1)
            extrude(amount=pod_top + 3.0)

        # 2d. Horizontal .394" (10.01 mm) motor-sleeve open-top U-cradle (10.25 mm wide x 27.20 mm inboard, Z_bottom = 1.65 mm)
        z_sleeve_c = floor + hw.horiz_sleeve_floor_step_mm + sleeve_r
        with BuildSketch(Plane.YZ.offset(u_sleeve_start)):
            with Locations((0.0, z_sleeve_c)):
                Circle(sleeve_r)
            with Locations((0.0, z_sleeve_c + 6.0)):
                Rectangle(hw.horiz_sleeve_bore_w_mm, 12.0)
        extrude(amount=hw.horiz_sleeve_inboard_len_mm - 7.5)

        # 2d-cool. Filleted Gothic-arch (<= 45-deg roof) side motor-cooling windows punching cleanly through r=11.80 pod!
        with BuildSketch(Plane.XZ) as cool_sk:
            Polygon(
                (r_prop - 24.8, 3.30),
                (r_prop - 12.6, 3.30),
                (r_prop - 12.6, 6.80),
                (r_prop - 14.9, 9.10),
                (r_prop - 22.5, 9.10),
                (r_prop - 24.8, 6.80),
                align=None,
            )
            fillet(cool_sk.vertices(), radius=1.10)
        extrude(amount=drum_slim_od_r + 2.5, both=True)

        # 2d-cool-tip. Matching filleted Gothic-arch (<= 45-deg roof) cooling window at the outer end of each arm!
        with BuildSketch(Plane.YZ.offset(r_prop + 6.0)) as cool_tip_sk:
            Polygon(
                (-4.80, 3.30),
                (+4.80, 3.30),
                (+4.80, 6.80),
                (+2.50, 9.10),
                (-2.50, 9.10),
                (-4.80, 6.80),
                align=None,
            )
            fillet(cool_tip_sk.vertices(), radius=1.10)
        extrude(amount=drum_slim_od_r - 3.5)

        with Locations((r_prop - 18.7, 0.0, -0.5)):
            with BuildSketch(Plane.XY):
                SlotOverall(11.6, 4.4)
            extrude(amount=floor + hw.horiz_sleeve_floor_step_mm + 1.0)

        # 2e. Vertical .690" (17.53 mm -> 17.78 mm bore) x .445" (11.35 mm deep) crown-gearbox drum pocket
        #     + 4 peripheral kidney relief pockets (r_max = 10.48 mm) for the four .0875" (2.22 mm) tabs sticking out .056"!
        with Locations((r_prop, 0.0, floor)):
            with BuildSketch(Plane.XY):
                Circle(drum_r)
                for s_ang in (-1.0, 1.0):
                    for ang_deg in (23.0, 28.0, 33.0, 38.0, 43.0, 121.0, 126.0, 131.0, 136.0, 141.0):
                        ar = math.radians(s_ang * ang_deg)
                        with Locations((tab_r_orbit * math.cos(ar), tab_r_orbit * math.sin(ar))):
                            Circle(1.45)
            extrude(amount=pod_top + 3.0)

        # 2f. Center 45-deg Inverted-Dovetail Foot Snap Socket (support-free, zero protrusion above Z=1.40 gearbox floor!)
        #     + 2x Anti-Spin Peg Sockets at (r_prop, +/-6.65 mm) + 3x Spoked Pod-Floor Cooling Vents!
        sk_x = hw.skid_center_socket_x_mm        # 3.64 mm (slip-fits 3.40 mm foot)
        sk_yn = hw.skid_center_socket_y_neck_mm  # 5.80 mm neck at Z=0..0.40 mm
        sk_yt = sk_yn + 2.0 * (floor - 0.40)     # 7.80 mm at Z=1.40 mm (exact 45-deg upward-flaring dovetail lock!)
        with Locations((r_prop, 0.0, -0.5)):
            with BuildSketch(Plane.XY):
                RectangleRounded(sk_x, sk_yn, radius=0.15)
            extrude(amount=0.90)
        with BuildSketch(Plane.XY.offset(0.40)):
            with Locations((r_prop, 0.0)):
                RectangleRounded(sk_x, sk_yn, radius=0.15)
        with BuildSketch(Plane.XY.offset(floor)):
            with Locations((r_prop, 0.0)):
                RectangleRounded(sk_x, sk_yt, radius=0.15)
        loft()
        with Locations((r_prop, 0.0, floor)):
            with BuildSketch(Plane.XY):
                RectangleRounded(sk_x, sk_yt, radius=0.15)
            extrude(amount=0.50)

        # 2x Anti-Spin Peg Sockets (+/-90 deg on pod spokes, >=1.75 mm solid bridge to center socket) + 3x Curved Floor Vents
        with Locations((r_prop, 0.0, -0.6)):
            with BuildSketch(Plane.XY):
                for s_peg in (-1.0, 1.0):
                    with Locations((0.0, s_peg * hw.skid_antispin_peg_y_mm)):
                        RectangleRounded(sk_x, hw.skid_antispin_socket_y_mm, radius=0.15)
                # Front curved cooling vent (-38..+38 deg) & twin rear vents (+/-132..+/-156 deg), clear of +/-90 deg peg spokes!
                for ang_deg in range(-38, 39, 8):
                    ar = math.radians(ang_deg)
                    with Locations((6.25 * math.cos(ar), 6.25 * math.sin(ar))):
                        Circle(1.15)
                for s_v in (-1.0, 1.0):
                    for ang_deg in range(132, 157, 8):
                        ar = math.radians(s_v * ang_deg)
                        with Locations((6.25 * math.cos(ar), 6.25 * math.sin(ar))):
                            Circle(1.15)
            extrude(amount=floor + 1.4)

    return pod_add_part, cut_bp.part


def _place_arm_shape(shape, arm: ArmSpec):
    """Transform a local +X arm shape (root at 0,0) into global H-trapezoid coordinates."""
    return shape.rotate(Axis.Z, arm.angle_deg).translate((arm.root_x_mm, arm.root_y_mm, 0.0))


def build_unibody_frame(
    hw: DonorHardwareConfig,
    prof: MaterialVariantProfile,
) -> Solid:
    """Build Part 1: Rev 10 Caliper-Exact Unibody with Tight Snaps, Deep Dual-PCB Bay & Stand-Up Board Snaps."""
    h_deck = _arm_z_deck(hw, prof)                              # 20.00 mm deepened dual-board hull!
    floor = prof.floor_mm

    ear_y_in = hw.cam_ear_inner_gap_mm * 0.5                    # 12.80 mm (clears .972" = 24.69 mm gimbal body!)
    port_ear_t = hw.cam_port_ear_thickness_mm                   # 7.60 mm (Y = +12.80 .. +20.40 mm)
    stbd_ear_t = hw.cam_stbd_ear_thickness_mm                   # 6.40 mm (Y = -12.80 .. -19.20 mm)
    port_ear_yc = ear_y_in + port_ear_t * 0.5                   # +16.60 mm
    stbd_ear_yc = -(ear_y_in + stbd_ear_t * 0.5)                # -16.00 mm

    hull_wid = hw.hull_outer_wid_mm                             # 41.50 mm (+/-20.75 mm)
    hull_len = hw.hull_x_max_mm - hw.hull_x_min_mm              # 70.00 mm (X = -36.5 .. +33.5 mm)
    hull_x_mid = 0.5 * (hw.hull_x_min_mm + hw.hull_x_max_mm)
    hy = hull_wid * 0.5                                         # 20.75 mm

    arm_templates: dict[int, tuple[Solid, Solid]] = {}
    for arm in hw.arm_specs:
        key = int(round(arm.span_mm * 100))
        if key not in arm_templates:
            arm_templates[key] = _build_single_arm_and_pod(hw, prof, arm.span_mm)

    ear_x_start = 26.0
    ped_body_half = 7.70                                        # Narrowed 15.40 mm flush fore-aft span (down from 20.20 mm!)
    ped_neck_half = 6.35                                        # Upper recessed snap neck (Z = 12.15..15.00) so snap legs sit FLUSH!
    ear_ped_lo = hw.cam_nose_x_mm - ped_body_half               # 47.30 mm rear pedestal face
    ear_ped_hi = hw.cam_nose_x_mm + ped_body_half               # 62.70 mm front pedestal face
    ear_split_z = hw.cam_pivot_z_mm                             # 15.00 mm flat split-plane for snap keeper clips!
    ear_shelf_z = 11.40                                         # Smooth rear strut height behind pedestal

    # 1a. Deepened H-fuselage central hull (Z = 0..h_deck) with 45-deg lower bevel & smooth R=0.85 mm outer top rim fillet!
    b_lo = prof.lower_bevel_mm
    with BuildPart() as hull_core:
        with Locations((hull_x_mid, 0.0, 0.0)):
            with BuildSketch(Plane.XY.offset(0.0)):
                RectangleRounded(hull_len - 2.0 * b_lo, hull_wid - 2.0 * b_lo, radius=8.5)
            with BuildSketch(Plane.XY.offset(b_lo)):
                RectangleRounded(hull_len, hull_wid, radius=9.0)
            loft()
        with Locations((hull_x_mid, 0.0, b_lo)):
            with BuildSketch(Plane.XY):
                RectangleRounded(hull_len, hull_wid, radius=9.0)
            extrude(amount=h_deck - b_lo)
    # Fillet the entire 360-deg top outer hull rim (R=0.85 mm keeps Z=h_deck flat out to |Y|=19.90 > 19.85 mm dovetail base!)
    hull_solid = hull_core.part
    hull_top_edges = [e for e in hull_solid.edges() if abs(e.center().Z - h_deck) < 0.05]
    hull_solid = _safe_fillet(hull_solid, hull_top_edges, radius=0.85)

    # 1b. Fuse all 4 H-trapezoid diagonal arms & smooth single-radius Ø23.60 mm 90-deg motor-gearbox nacelles
    for arm in hw.arm_specs:
        add_t, _ = arm_templates[int(round(arm.span_mm * 100))]
        hull_solid = hull_solid + _place_arm_shape(add_t, arm)

    # 1c. Sleek Narrowed & Smoothed Port (+Y, 7.35 mm upper stepped) & Starboard (-Y, 4.65 mm white-tang) Gimbal Fork Mounts!
    #     - Large sweeping XY outer corner radii (R=2.60..2.90 mm) eliminating boxy outer slabs
    #     - Slim 2.95 mm lower foot (|Y|=12.80..15.75 mm, flush with strut!) flaring upward at exact 45-deg only under upper bores
    #     - Recessed upper snap neck (+/-6.35 mm, Z=12.15..15.00) so domed snap-keeper legs sit 100% FLUSH at +/-7.70 mm!
    t_strut = hw.gimbal_strut_taper_t_mm  # 2.95 mm
    y_strut_out = ear_y_in + t_strut      # 15.75 mm
    for s_y, yc_ear, t_ear in ((+1.0, port_ear_yc, port_ear_t), (-1.0, stbd_ear_yc, stbd_ear_t)):
        is_port_ear = s_y > 0
        y_full_out = ear_y_in + t_ear     # +20.15 (Port) / -17.45 (Stbd)
        dy_ped = y_full_out - y_strut_out # 4.40 (Port) / 1.70 (Stbd)
        r_xy_ped = 2.85 if is_port_ear else 2.35
        with BuildPart() as ear_bp:
            with BuildSketch(Plane.XY.offset(0.0)) as ear_plan:
                Polygon(
                    (ear_x_start, s_y * ear_y_in),
                    (ear_ped_hi, s_y * ear_y_in),
                    (ear_ped_hi, s_y * y_full_out),
                    (ear_ped_lo, s_y * y_full_out),
                    (ear_ped_lo - dy_ped - 1.20, s_y * y_strut_out),
                    (ear_x_start, s_y * y_strut_out),
                    align=None,
                )
                fillet(
                    [v for v in ear_plan.vertices() if abs(v.Y) > ear_y_in + 1.0 and v.X > ear_x_start + 1.0],
                    radius=r_xy_ped,
                )
            extrude(amount=h_deck)

        with BuildPart() as ear_trim:
            # Side profile: smooth ramp from hull -> strut -> recessed +/-6.35 mm upper snap neck + rounded front chin!
            x_neck_lo = hw.cam_nose_x_mm - ped_neck_half  # 48.65 mm
            x_neck_hi = hw.cam_nose_x_mm + ped_neck_half  # 61.35 mm
            z_neck_sh = ear_split_z - 2.85                # 12.15 mm flush shoulder receiving snap-cap leg tips!
            with BuildSketch(Plane.XZ.offset(-yc_ear)):
                Polygon(
                    (ear_x_start, h_deck),
                    (hw.hull_x_max_mm + 1.2, ear_shelf_z),
                    (ear_ped_lo - 0.6, ear_shelf_z),
                    (ear_ped_lo + 0.55, z_neck_sh),
                    (x_neck_lo, z_neck_sh),
                    (x_neck_lo, ear_split_z),
                    (ear_ped_hi + 1.5, ear_split_z),
                    (ear_ped_hi + 1.5, h_deck + 2.0),
                    (ear_x_start - 1.0, h_deck + 2.0),
                    (ear_x_start - 1.0, h_deck),
                    align=None,
                )
                # Front recessed snap-neck step (X = 61.35..63.50, Z = 12.15..15.10)
                Polygon(
                    (x_neck_hi, z_neck_sh),
                    (ear_ped_hi + 1.5, z_neck_sh),
                    (ear_ped_hi + 1.5, ear_split_z + 0.5),
                    (x_neck_hi, ear_split_z + 0.5),
                    align=None,
                )
                # Smooth multi-segment rounded front chin (Z = 0..4.20 mm at X = 58.5..62.7 mm)
                Polygon(
                    (ear_ped_hi - 4.20, -0.5),
                    (ear_ped_hi + 1.5, -0.5),
                    (ear_ped_hi + 1.5, 4.20),
                    (ear_ped_hi, 4.20),
                    (ear_ped_hi - 0.45, 2.35),
                    (ear_ped_hi - 1.55, 0.95),
                    (ear_ped_hi - 3.20, 0.15),
                    (ear_ped_hi - 4.20, 0.0),
                    align=None,
                )
            extrude(amount=t_ear * 0.5 + 1.5, both=True)

            # Support-free 45-deg lower-outer lateral undercut trimming bulky outer pedestal base flush to the 2.95 mm strut!
            # Port (+Y): Z=0..5.20 at Y=+15.75, flaring 45-deg to Y=+20.15 by Z=9.60 (clears Z>=10.10 .375" & Z>=11.82 .240" bores!)
            # Stbd (-Y): Z=0..3.45 at Y=-15.75, flaring 45-deg to Y=-17.45 by Z=5.15 (clears Z>=6.20 vertical tang slot by >1.0 mm!)
            z_flare_start = 5.20 if is_port_ear else 3.45
            z_flare_end = z_flare_start + dy_ped
            with BuildSketch(Plane.YZ.offset(ear_x_start)):
                Polygon(
                    (s_y * y_strut_out, -0.5),
                    (s_y * (y_full_out + 1.5), -0.5),
                    (s_y * (y_full_out + 1.5), z_flare_end),
                    (s_y * y_full_out, z_flare_end),
                    (s_y * y_strut_out, z_flare_start),
                    align=None,
                )
            extrude(amount=(ear_ped_hi + 2.0) - ear_x_start)

        ear_part = ear_bp.part - ear_trim.part
        # Smooth outer longitudinal shoulder & transition edges on each gimbal fork ear before fusing to hull
        ear_outer_edges = [
            e for e in ear_part.edges()
            if abs(e.center().Y) > ear_y_in + 0.65
            and 34.5 < e.center().X < ear_ped_hi - 0.35
            and 1.2 < e.center().Z < z_neck_sh - 0.35
        ]
        ear_part = _safe_fillet(ear_part, ear_outer_edges, radius=0.75)
        hull_solid = hull_solid + ear_part

    # --- 2. SUBTRACTIVE DEEP WIDENED DUAL-PCB BAY (1.80 mm WALLS + 45-DEG RIM), GIMBAL SOCKETS & TAPERED STRUTS ---
    fc_bay_len = hw.fc_bay_x_max_mm - hw.fc_bay_x_min_mm
    fc_bay_x_mid = 0.5 * (hw.fc_bay_x_min_mm + hw.fc_bay_x_max_mm)
    rim_step_y = 0.5 * (hw.fc_bay_wid_mm - hw.fc_bay_rim_wid_mm)  # 1.65 mm self-supporting 45-deg rim inward step!
    z_rim_flare_lo = h_deck - (rim_step_y + 1.20)                 # 19.15 mm (1.20 mm solid rim land at top!)
    z_rim_flare_hi = h_deck - 1.20                                # 20.80 mm

    with BuildPart() as hull_cut:
        # 2a. Thin-wall widened avionics bay (37.9 mm lower -> 45-deg flare -> 34.6 mm top rim supporting Z=h_deck dovetails!)
        with Locations((fc_bay_x_mid, 0.0, floor)):
            with BuildSketch(Plane.XY):
                RectangleRounded(fc_bay_len, hw.fc_bay_wid_mm, radius=5.8)
            extrude(amount=z_rim_flare_lo - floor)
        with BuildSketch(Plane.XY.offset(z_rim_flare_lo)):
            with Locations((fc_bay_x_mid, 0.0)):
                RectangleRounded(fc_bay_len, hw.fc_bay_wid_mm, radius=5.8)
        with BuildSketch(Plane.XY.offset(z_rim_flare_hi)):
            with Locations((fc_bay_x_mid, 0.0)):
                RectangleRounded(fc_bay_len, hw.fc_bay_rim_wid_mm, radius=5.2)
        loft()
        with Locations((fc_bay_x_mid, 0.0, z_rim_flare_hi)):
            with BuildSketch(Plane.XY):
                RectangleRounded(fc_bay_len, hw.fc_bay_rim_wid_mm, radius=5.2)
            extrude(amount=4.5)

        # Planar Z = h_deck skim over entire dorsal snap-deck seating pad
        with Locations((-2.0, 0.0, h_deck)):
            with BuildSketch(Plane.XY):
                RectangleRounded(70.0, 48.0, radius=6.0)
            extrude(amount=5.0)

        # 2b. Full-board-width (21.6 mm > 18.06 mm cam PCB!) -FPC168A golden 24-pin ribbon + servo wire pass-through
        #     through front bulkhead (lowered sill Z=2.00 mm so underside ZIF ribbon glides straight out without pinch!)
        with Locations((hw.fc_bay_x_max_mm - 1.5, 0.0, 8.60)):
            with BuildSketch(Plane.YZ):
                RectangleRounded(21.60, 13.20, radius=1.6)
            extrude(amount=10.0)

        # 2c. OPEN-FRONT & OPEN-BOTTOM CAMERA FOV CORRIDOR (X = +33.5 .. +96.0, Y = -12.80 .. +12.80)
        open_x_lo = hw.hull_x_max_mm
        open_x_hi = 96.0
        with Locations(((open_x_lo + open_x_hi) * 0.5, 0.0, -5.0)):
            with BuildSketch(Plane.XY):
                Rectangle(open_x_hi - open_x_lo, hw.cam_ear_inner_gap_mm)
            extrude(amount=48.0)

        # 2d. PORT (+Y, Left) STEPPED EAR:
        #     1) Inner .375" (9.53 mm -> 9.80 mm bore) wide collar cradle from Y = +12.70 to +17.05 mm (.177" from body!)
        y_port_step = hw.cam_body_nom_w_mm * 0.5 + hw.cam_port_wide_reach_mm + 0.21  # +17.05 mm
        y_port_pin_end = hw.cam_body_nom_w_mm * 0.5 + hw.cam_port_pin_reach_mm + 0.25  # +19.05 mm (closed wall +19.05..+20.40!)
        with BuildSketch(Plane.XZ.offset(-0.5 * (ear_y_in - 0.2 + y_port_step))):
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm)):
                Circle(hw.cam_port_wide_saddle_dia_mm * 0.5)
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm + 3.5)):
                Rectangle(hw.cam_port_wide_saddle_dia_mm, 7.0)
        extrude(amount=0.5 * (y_port_step - (ear_y_in - 0.2)), both=True)

        #     2) Outer .240" (6.10 mm -> 6.35 mm bore) pin cradle from Y = +17.00 to +18.95 mm (.254" from body, 1.20 mm end wall!)
        y_port_pin_end = hw.cam_body_nom_w_mm * 0.5 + hw.cam_port_pin_reach_mm + 0.15  # +18.95 mm (closed wall +18.95..+20.15!)
        with BuildSketch(Plane.XZ.offset(-0.5 * (y_port_step - 0.1 + y_port_pin_end))):
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm)):
                Circle(hw.cam_port_pin_saddle_dia_mm * 0.5)
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm + 3.5)):
                Rectangle(hw.cam_port_pin_saddle_dia_mm, 7.0)
        extrude(amount=0.5 * (y_port_pin_end - (y_port_step - 0.1)), both=True)

        # 2e. STARBOARD (-Y, Right) WHITE-TAB EAR:
        #     1) Upper .212" (5.38 mm -> 5.66 mm bore) round hub cradle from Y = -12.70 to -16.15 mm (closed wall -16.15..-17.45!)
        hub_cut_y_lo = -16.15
        hub_cut_y_hi = -(ear_y_in - 0.2)  # -12.60
        with BuildSketch(Plane.XZ.offset(-0.5 * (hub_cut_y_lo + hub_cut_y_hi))):
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm)):
                Circle(hw.cam_stbd_hub_recess_dia_mm * 0.5)
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm + 3.5)):
                Rectangle(hw.cam_stbd_hub_recess_dia_mm + 0.8, 7.0)
        extrude(amount=0.5 * (hub_cut_y_hi - hub_cut_y_lo), both=True)

        #     2) Lower .130" x .040" (3.56 x 1.70 mm) Vertical Rectangular Tang Slot (Z = 6.20..12.35 mm) + 45-deg funnel!
        slot_depth = hw.cam_stbd_rect_slot_top_z_mm - hw.cam_stbd_rect_slot_floor_z_mm
        with Locations((hw.cam_nose_x_mm, hw.cam_stbd_rect_slot_center_y_mm, hw.cam_stbd_rect_slot_floor_z_mm)):
            with BuildSketch(Plane.XY):
                RectangleRounded(hw.cam_stbd_rect_slot_len_x_mm, hw.cam_stbd_rect_slot_wid_y_mm, radius=0.25)
            extrude(amount=slot_depth + 0.4)
        with BuildSketch(Plane.XY.offset(hw.cam_stbd_rect_slot_top_z_mm - 0.5)):
            with Locations((hw.cam_nose_x_mm, hw.cam_stbd_rect_slot_center_y_mm)):
                RectangleRounded(hw.cam_stbd_rect_slot_len_x_mm, hw.cam_stbd_rect_slot_wid_y_mm, radius=0.25)
        with BuildSketch(Plane.XY.offset(hw.cam_stbd_rect_slot_top_z_mm + 0.2)):
            with Locations((hw.cam_nose_x_mm, hw.cam_stbd_rect_slot_center_y_mm)):
                RectangleRounded(hw.cam_stbd_rect_slot_len_x_mm + 0.7, hw.cam_stbd_rect_slot_wid_y_mm + 0.5, radius=0.35)
        loft()

        # 2f. Front & Rear 45-deg Snap V-Grooves on Recessed (+/-6.35 mm) Upper Gimbal Pedestal Necks (Flush Keeper Fit!)
        x_neck_lo = hw.cam_nose_x_mm - ped_neck_half  # 48.65 mm
        x_neck_hi = hw.cam_nose_x_mm + ped_neck_half  # 61.35 mm
        z_gv_c = ear_split_z - 1.45                    # 13.55 mm (leaves >=1.05 mm solid wall to r=4.90 Port bore!)
        for yc_ear, t_ear in ((port_ear_yc, port_ear_t), (stbd_ear_yc, stbd_ear_t)):
            with BuildSketch(Plane.XZ.offset(-yc_ear)):
                Polygon(
                    (x_neck_hi + 0.6, z_gv_c - 0.80),
                    (x_neck_hi, z_gv_c - 0.80),
                    (x_neck_hi - 0.65, z_gv_c - 0.15),
                    (x_neck_hi - 0.65, z_gv_c + 0.15),
                    (x_neck_hi, z_gv_c + 0.80),
                    (x_neck_hi + 0.6, z_gv_c + 0.80),
                    align=None,
                )
                Polygon(
                    (x_neck_lo - 0.6, z_gv_c - 0.80),
                    (x_neck_lo, z_gv_c - 0.80),
                    (x_neck_lo + 0.65, z_gv_c - 0.15),
                    (x_neck_lo + 0.65, z_gv_c + 0.15),
                    (x_neck_lo, z_gv_c + 0.80),
                    (x_neck_lo - 0.6, z_gv_c + 0.80),
                    align=None,
                )
            extrude(amount=t_ear * 0.5 + 0.8, both=True)

        # 2f-truss. Smoothly filleted self-supporting 45-deg Gothic-arch truss windows through front gimbal fork side-arms
        with BuildSketch(Plane.XZ) as truss_sk1:
            Polygon(
                (35.4, 2.0), (44.4, 2.0), (44.4, 4.9), (40.6, 8.7), (39.4, 8.7), (35.4, 4.9), align=None
            )
            fillet(truss_sk1.vertices(), radius=0.60)
        extrude(amount=23.0, both=True)
        with BuildSketch(Plane.XZ) as truss_sk2:
            Polygon(
                (49.8, 1.9), (59.4, 1.9), (57.2, 4.10), (52.0, 4.10), align=None
            )
            fillet(truss_sk2.vertices(), radius=0.70)
        extrude(amount=23.0, both=True)

        # 2g. SYMMETRIC (`Y=0, both=True`) upper FC bay side ventilation slots (disabled in Rev 12+ per user request)
        if prof.enable_fc_side_slots:
            with BuildSketch(Plane.XZ):
                with Locations((2.0, floor + 12.2)):
                    SlotOverall(14.0, 3.2)
            extrude(amount=hy + 1.5, both=True)

    frame = hull_solid - hull_cut.part

    # --- 3. ADD INTEGRATED BELLY CAM SNAP BEZEL (FIX A), COMPACT DUAL-PCB SUPPORTS & DOVETAILS/FUSED STOPS ---
    dc_x = hw.down_cam_x_mm
    dc_in = hw.down_cam_pocket_sq_mm
    dc_out_x = 12.00
    dc_out_y = dc_in + 2.0 * hw.down_cam_wall_t_mm  # 12.60 mm (+/-6.30 mm)
    dc_h = hw.down_cam_wall_h_mm                    # 3.60 mm (Z_top = 5.00 mm)
    cleat_y = 18.70

    cam_y_half = hw.cam_pcb_wid_y_mm * 0.5          # 9.030 mm (.711" / 2)
    cam_x_half = hw.cam_pcb_len_x_mm * 0.5          # 13.995 mm (1.102" / 2)
    fc_y_half = hw.fc_pcb_wid_y_mm * 0.5            # 12.573 mm (.990" / 2)
    fc_x_half = hw.fc_pcb_len_x_mm * 0.5            # 24.638 mm (1.940" / 2)

    with BuildPart() as bosses_add:
        # 3a. Downward-looking 8x8 mm CMOS camera bezel ("square pocket was perfect sized")
        if hw.down_cam_integrated_snaps:
            # Fix A: Integrated ultra-low-profile retention (Z_max = 6.10 mm -> 5.25 mm clear under FC board! Zero loose clip!)
            #   1) Rear fixed hood wall (X = dc_x-6.00 .. dc_x-4.275, Y = -6.35..+6.35) w/ 45-deg overhanging catch lip (Z=4.85..6.10)!
            with BuildSketch(Plane.XZ):
                Polygon(
                    (dc_x - 6.00, 0.0),
                    (dc_x - dc_in * 0.5, 0.0),
                    (dc_x - dc_in * 0.5, 4.85),
                    (dc_x - dc_in * 0.5 + 0.70, 5.55),
                    (dc_x - dc_in * 0.5 + 0.70, 6.10),
                    (dc_x - 6.00, 6.10),
                    align=None,
                )
            extrude(amount=6.35, both=True)
            #   2) Rear corner side guides (X = dc_x-4.30 .. dc_x-3.00, solidly joined to rear hood & floor before U-slots!)
            for s_y in (-1.0, 1.0):
                with Locations((dc_x - 3.65, s_y * 5.3125, 0.0)):
                    with BuildSketch(Plane.XY):
                        Rectangle(1.30, 2.075)
                    extrude(amount=4.85)
            #   3) Front (+X) locating corner stops flanking widened 5.76 mm (+0.022" vs 5.20 mm!) FPC ribbon exit slot!
            for s_y in (-1.0, 1.0):
                with Locations((dc_x + dc_in * 0.5 + 0.70, s_y * 3.565, floor)):
                    with BuildSketch(Plane.XY):
                        Rectangle(1.40, 1.37)
                    extrude(amount=3.35)
            #   4) Twin continuous-fiber XY cantilever snap arms (1.25 mm thick, free length 8.40 mm, Z=0..6.10 mm, <0.7% CF flex strain!)
            for s_y in (-1.0, 1.0):
                # Main vertical beam flat on Z=0 bed (|Y| = 5.10..6.35 mm, anchored at X = dc_x-6.00..-3.00, free tip at X = dc_x+5.40!)
                with Locations((dc_x - 0.30, s_y * 5.725, 0.0)):
                    with BuildSketch(Plane.XY):
                        Rectangle(11.40, 1.25)
                    extrude(amount=6.10)
                # 45-deg self-supporting inward snap barb near front tip (X = dc_x+1.15 .. dc_x+4.10) + 45-deg top entry bevel!
                # Catches 0.275 mm over each 8.05 mm camera edge at Z = 4.95..5.20 mm (+0.175 mm clearance at Z=4.75 corner!)
                with BuildSketch(Plane.YZ.offset(dc_x + 1.15)):
                    Polygon(
                        (s_y * 5.10, 3.85),
                        (s_y * 6.35, 3.85),
                        (s_y * 6.35, 6.10),
                        (s_y * 4.15, 6.10),
                        (s_y * 3.75, 5.70),
                        (s_y * 3.75, 5.20),
                        (s_y * 5.10, 3.85),
                        align=None,
                    )
                extrude(amount=2.95)
        else:
            with Locations((dc_x, 0.0, floor)):
                with BuildSketch(Plane.XY):
                    RectangleRounded(dc_out_x, dc_out_y, radius=1.0)
                extrude(amount=dc_h)

        # 3b. Underside ZIF & ribbon pocket under camera board (X-ribs removed! Recessed to Z=1.20 mm in bosses_cut
        #     so bare PCB at Z=5.15 mm gets a full 3.95 mm / .156" of flat, unobstructed bottom clearance!)

        # 3c. LOWER CAMERA BOARD (.711" x 1.102" x .040") — SYMMETRICAL TWIN DOUBLE-ANCHORED XY LEAF-SPRING SNAP MOUNT!
        #     Fixes all 3 bench-assembly issues:
        #       1) 3.95 mm (.156" > .144" max possible protrusion of .184" thick board) bottom clearance for underside white ZIFs!
        #       2) 18.90 mm (> .711" = 18.06 mm full board width!) 100% unobstructed front & rear ribbon corridors below Z=5.15 mm!
        #       3) Symmetrical flexing leaf-spring bridges (L=21.0 mm, t=0.88 mm, Z=0..7.45 mm, anchored at BOTH ends!) on BOTH
        #          Starboard ("GND" bare zone X=+5.4..+9.0) and Port (central bare rim X=+1.2..+4.8): zero board tilting required,
        #          0.39% peak fiber strain (4.2x ASA-CF08 yield FoS — impossible to break by pushing down!), ~4 N push force/side!
        z_cs = hw.cam_pcb_shelf_z_mm              # 5.15 mm
        z_ct = z_cs + hw.cam_pcb_thick_mm + 0.08  # 6.25 mm seated hold-down plane
        x_cb_lo = hw.cam_pcb_center_x_mm - cam_x_half  # -9.495 mm
        x_cb_hi = hw.cam_pcb_center_x_mm + cam_x_half  # +18.495 mm

        # (i) 4 Fixed Mid-Side PCB Edge Rest Pedestals (|Y| = 8.15 .. 8.95 mm, Z = 1.15 .. 5.15 mm):
        #     Positioned at X = -5.20..-3.40 and X = +11.60..+13.40 mm — strictly BETWEEN the rear ZIF (-9.5..-5.3) and
        #     the full-width front 24-pin white ZIF (+13.6..+18.5), leaving 100% of both ZIF & ribbon ends wide open!
        for s_y in (-1.0, 1.0):
            for x_ped_c in (-4.30, 12.50):
                with Locations((x_ped_c, s_y * 8.55, 1.15)):
                    with BuildSketch(Plane.XY):
                        RectangleRounded(1.80, 0.80, radius=0.22)
                    extrude(amount=z_cs - 1.15)

        # (ii) Twin Solid End-Piers (Rear X = -8.60..-6.00, Front X = +15.00..+17.60, |Y| = 9.55..10.85 mm, Z = 0..7.45 mm)
        #      + L = 21.00 mm Continuous-Fiber XY Leaf-Spring Bridges (X = -6.00..+15.00, |Y| = 9.55..10.43 mm, t = 0.88 mm)!
        for s_y in (-1.0, 1.0):
            for x_pier_c in (-7.30, 16.30):
                with Locations((x_pier_c, s_y * 10.20, 0.0)):
                    with BuildSketch(Plane.XY):
                        Rectangle(2.60, 1.30)
                    extrude(amount=z_ct + 1.20)
            # 21.00 mm span double-anchored continuous-fiber XY leaf spring (printed flat on Z=0, zero mid-air bridging!)
            with Locations((4.50, s_y * 9.99, 0.0)):
                with BuildSketch(Plane.XY):
                    Rectangle(21.40, 0.88)
                extrude(amount=z_ct + 1.20)

        # (iii) Symmetrical 3.60 mm Wide Snap Barbs w/ Vertical Square-Edge PCB Pocket (|Y|=9.11, Z=5.15..6.25),
        #       45-deg Self-Supporting Lower Build-Up & Catch Lip, and Gentle Push-Down Entry Ramp!
        #       Starboard (-Y): X = +5.40 .. +9.00 mm (100% bare "GND" FR4 edge — clear of u.FL & SMD crystal!)
        #       Port (+Y):      X = +1.20 .. +4.80 mm (central bare rim opposite XR872AT — clear of rear & front 5V-CAM wires!)
        for s_y, x_barb0 in ((-1.0, 5.40), (+1.0, 1.20)):
            with BuildSketch(Plane.YZ.offset(x_barb0)):
                Polygon(
                    (s_y * 9.60, z_cs - 0.49),
                    (s_y * 10.15, z_cs - 0.49),
                    (s_y * 10.15, z_ct + 1.16),
                    (s_y * 9.35, z_ct + 1.16),
                    (s_y * 8.71, z_ct + 0.46),
                    (s_y * 8.71, z_ct + 0.40),
                    (s_y * 9.11, z_ct),
                    (s_y * 9.11, z_cs),
                    align=None,
                )
            extrude(amount=3.60)

        # (iv) 4 High-Only (Z >= 5.15 mm!) Corner X-Locating Cheeks cantilevered on 45-deg side corbels from the outer piers!
        #      Keeps 100% of |Y| <= 9.55 mm (19.10 mm > 18.06 mm board width!) completely open below Z = 4.70..5.15 mm at BOTH ends
        #      so full-board-width front & rear ribbon cables and underside white ZIF connectors never touch any stop!
        for s_y in (-1.0, 1.0):
            with Locations((x_cb_hi - 0.10, s_y * 10.20, floor)):
                with BuildSketch(Plane.XY):
                    Rectangle(2.60, 1.30)
                extrude(amount=(z_ct + 0.25) - floor)
            z_rear_stop_top = (z_cs + 0.85) if s_y < 0 else (z_ct + 0.25)  # Rear-Stbd stops at Z=6.00 for 360-deg u.FL coax exit!
            with Locations((x_cb_lo + 0.10, s_y * 10.20, floor)):
                with BuildSketch(Plane.XY):
                    Rectangle(2.60, 1.30)
                extrude(amount=z_rear_stop_top - floor)

            for x_end_lo, z_top_s in ((x_cb_hi + 0.08, z_ct + 0.22), (x_cb_lo - 1.18, z_rear_stop_top - 0.03)):
                with BuildSketch(Plane.YZ.offset(x_end_lo)):
                    Polygon(
                        (s_y * 9.60, z_cs - 1.15),
                        (s_y * 10.30, z_cs - 1.15),
                        (s_y * 10.30, z_top_s),
                        (s_y * 8.45, z_top_s),
                        (s_y * 8.45, z_cs),
                        align=None,
                    )
                extrude(amount=1.10)

        # 3d. UPPER FLIGHT CONTROLLER BOARD (.990" x 1.940" x .036") — ROTATED 180 DEG (+X = JST, -X = ANT/LED)!
        #     COMPACT FREESTANDING PEG TOWERS + 4x CONTINUOUS-FIBER XY CANTILEVER FLEXURES (SOFT GIVE + 0.89 mm OVERLAP)!
        #     Eliminates the old rigid 0.97 mm vertical Z-stubs in favor of L=10.6 mm horizontal continuous-fiber XY flex
        #     arms (t=0.88 mm, ~3.8 N/mm soft click, <1.0% XY fiber strain, >2x PCB overlap = 0.89 mm!) with 45-deg
        #     self-supporting undersides that keep rear/side motor-wire alleys wide open and require zero belly floor slits!
        z_fs = hw.fc_pcb_shelf_z_mm   # 11.50 mm (5.33 mm above cam PCB & 5.40 mm above integrated belly cam bezel!)
        z_ft = z_fs + hw.fc_pcb_thick_mm + 0.08  # 12.50 mm seated top-board hold-down plane

        # (i) Rear compact peg-pair towers (X = -23.40 .. -15.30 mm, |Y| = 7.75 .. 10.60 mm):
        #     Completely decoupled from the outer XY flexures so the rear flexures bend freely!
        for s_y in (-1.0, 1.0):
            with Locations((-19.35, s_y * 9.175, floor)):
                with BuildSketch(Plane.XY):
                    RectangleRounded(8.10, 2.85, radius=0.5)
                extrude(amount=z_fs - floor)

        # (ii) Front compact peg-pair towers (X = +3.55 .. +10.95 mm): slim leg at |Y|=11.75..13.85 mm (1.32 mm clear
        #      outward flex gap outside |Y|=10.43 camera-board leaf springs!) with 45-deg inward cantilever cap starting
        #      at Z = 7.85 mm supporting the 2 front FC peg pairs (stops at |Y|<=12.45 mm at Z=11.50, decoupled from flex beam!)
        for s_y in (-1.0, 1.0):
            with BuildSketch(Plane.YZ.offset(3.55)):
                Polygon(
                    (s_y * 11.75, floor),
                    (s_y * 13.85, floor),
                    (s_y * 13.85, z_fs),
                    (s_y * 8.10, z_fs),
                    (s_y * 8.10, z_fs - 1.30),
                    (s_y * 11.75, z_fs - 4.95),
                    align=None,
                )
            extrude(amount=7.40)

        # (iii) 4x Continuous-Fiber Horizontal XY Cantilever Flexures for Top FC Board (2x Front + 2x Rear):
        #       - Seated inner PCB guide face: |Y| = y_in_f = 12.625 mm (0.052 mm snug fit on .990" = 25.146 mm board)
        #       - Flex beam: t_y = 0.88 mm (|Y| = 12.625 .. 13.505 mm, 2 continuous XY Arachne perimeter loops!), L = 10.60 mm
        #       - 45-deg self-supporting underside rises from Z = floor (1.40) at anchor pier to Z = 10.80 mm near free tip!
        #       - Barb at free tip (3.20 mm wide): 0.893 mm net PCB overlap (|Y| = 11.68 mm!) w/ 45-deg lower catch & 32-deg top ramp!
        y_in_f = fc_y_half + 0.052   # 12.625 mm
        t_flex_fc = 0.88             # Continuous-fiber XY flex beam thickness (~3.8 N/mm soft elastic give!)
        y_out_f = y_in_f + t_flex_fc # 13.505 mm (stays 0.90 mm inside |Y|=14.40 wire-gutter check & has 5.45 mm outward travel!)
        y_barb_fc = fc_y_half - 0.893  # 11.680 mm -> 0.893 mm positive overlap over the 12.573 mm PCB edge (>2x old 0.425 mm!)
        z_barb_lo = z_ft + 0.945     # 13.445 mm (exact 45-deg self-supporting lower catch slope from (12.625, 12.50)!)
        z_barb_hi = z_barb_lo + 0.16 # 13.605 mm
        z_ramp_top = z_barb_hi + 1.65  # 15.255 mm (~32-deg easy push-down entry funnel, 6.75 mm clear below h_deck=22.0!)

        for s_y in (-1.0, 1.0):
            # A) FRONT XY FLEXURE: full-height root pier at X = +9.65..+10.95 mm on outer edge of front peg tower,
            #    free L = 9.85 mm XY cantilever extending forward to X = +20.80 mm!
            with Locations((10.30, s_y * 13.2375, z_fs - 0.20)):
                with BuildSketch(Plane.XY):
                    Rectangle(1.30, 1.225)
                extrude(amount=(z_ramp_top - (z_fs - 0.20)))
            with BuildSketch(Plane.XZ.offset(-s_y * 0.5 * (y_in_f + y_out_f))):
                Polygon(
                    (9.75, floor),
                    (11.35, floor),
                    (20.80, floor + 9.45),
                    (20.80, z_ramp_top),
                    (9.75, z_ramp_top),
                    align=None,
                )
            extrude(amount=t_flex_fc * 0.5, both=True)
            # Front tip inward snap barb on bare FR4 front corner (X = +17.60 .. +20.80 mm, inside X_max = +23.14 mm!)
            with BuildSketch(Plane.YZ.offset(17.60)):
                Polygon(
                    (s_y * y_in_f, z_ft - 0.45),
                    (s_y * (y_in_f + 0.45), z_ft - 0.45),
                    (s_y * (y_in_f + 0.45), z_ramp_top),
                    (s_y * (y_in_f + 0.10), z_ramp_top),
                    (s_y * y_barb_fc, z_barb_hi),
                    (s_y * y_barb_fc, z_barb_lo),
                    (s_y * y_in_f, z_ft),
                    align=None,
                )
            extrude(amount=3.20)

            # B) REAR XY FLEXURE: dedicated slim anchor pier at X = -14.60 .. -12.40 mm (|Y| = 12.625 .. 13.88 mm, clear of
            #    middle motor solder pads X>=-10 & cam-board rear corner X>=-10.7!), free tip extending aft to X = -24.20 mm!
            with Locations((-13.50, s_y * 13.2525, floor)):
                with BuildSketch(Plane.XY):
                    RectangleRounded(2.20, 1.255, radius=0.25)
                extrude(amount=z_ramp_top - floor)
            with BuildSketch(Plane.XZ.offset(-s_y * 0.5 * (y_in_f + y_out_f))):
                Polygon(
                    (-13.60, floor),
                    (-15.00, floor),
                    (-24.20, floor + 9.20),
                    (-24.20, z_ramp_top),
                    (-13.60, z_ramp_top),
                    align=None,
                )
            extrude(amount=t_flex_fc * 0.5, both=True)
            # Rear tip inward snap barb on bare FR4 rear corner (X = -24.20 .. -21.00 mm, inside X_min = -26.14 mm!)
            with BuildSketch(Plane.YZ.offset(-24.20)):
                Polygon(
                    (s_y * y_in_f, z_ft - 0.45),
                    (s_y * (y_in_f + 0.45), z_ft - 0.45),
                    (s_y * (y_in_f + 0.45), z_ramp_top),
                    (s_y * (y_in_f + 0.10), z_ramp_top),
                    (s_y * y_barb_fc, z_barb_hi),
                    (s_y * y_barb_fc, z_barb_lo),
                    (s_y * y_in_f, z_ft),
                    align=None,
                )
            extrude(amount=3.20)

        # Compact 45-deg wall corbels strictly under the fused front battery-deck stop buttresses (X = +18.50..+28.00)
        # Supports buttress inner face (|Y| = 14.90 mm) from the 18.95 mm thin hull wall without supports & clear of PCBs!
        for s_y in (-1.0, 1.0):
            with BuildSketch(Plane.YZ.offset(18.50)):
                Polygon(
                    (s_y * 19.30, h_deck - 5.60),
                    (s_y * 14.90, h_deck - 1.20),
                    (s_y * 14.90, h_deck),
                    (s_y * 19.30, h_deck),
                    align=None,
                )
            extrude(amount=9.50)

        # 8x Tapered Locating Pin Tabs (dia 1.26 -> 0.96 mm x 1.75 mm tall) entering the eight .063" (1.60 mm) FC holes!
        for dx_h, dy_h in hw.fc_pcb_hole_offsets_mm:
            xh = hw.fc_pcb_center_x_mm + dx_h
            with BuildSketch(Plane.XY.offset(z_fs)):
                with Locations((xh, dy_h)):
                    Circle(0.63)
            with BuildSketch(Plane.XY.offset(z_fs + 1.75)):
                with Locations((xh, dy_h)):
                    Circle(0.48)
            loft()

        # 3e. 4x Tightened Dovetail Blocks + FUSED 9.50 mm MONOLITHIC FRONT STOP BUTTRESSES + 2x REAR SNAP-CATCH BLOCKS!
        for sy_c in (-cleat_y, cleat_y):
            s_c = 1.0 if sy_c > 0 else -1.0
            for x_c0 in (-18.50, 10.25):
                with BuildSketch(Plane.YZ.offset(x_c0)):
                    Polygon(
                        (sy_c - 1.15, h_deck),
                        (sy_c + 1.15, h_deck),
                        (sy_c + 2.05, h_deck + 2.00),
                        (sy_c + 1.70, h_deck + 2.35),
                        (sy_c - 1.70, h_deck + 2.35),
                        (sy_c - 2.05, h_deck + 2.00),
                        align=None,
                    )
                extrude(amount=8.25)
            # DEDICATED REAR SNAP-CATCH BLOCK (X = -25.80 .. -21.50 mm): crisp 90-deg lock at X=-21.50, softened outer ramp!
            with BuildSketch(Plane.XY.offset(h_deck)) as catch_sk:
                Polygon(
                    (-21.50, s_c * 17.60),
                    (-21.50, s_c * 21.10),
                    (-22.25, s_c * 21.10),
                    (-25.80, s_c * 19.55),
                    (-25.80, s_c * 17.60),
                    align=None,
                )
                fillet([v for v in catch_sk.vertices() if v.X < -21.8], radius=0.55)
            extrude(amount=2.85)

    # FUSED MONOLITHIC FRONT STOP BUTTRESSES (built outside bosses_add so R=0.80 mm top/outer fillets aren't overwritten!)
    but_solids = []
    for s_c in (-1.0, 1.0):
        with BuildPart() as but_bp:
            with BuildSketch(Plane.XY.offset(h_deck)) as but_sk:
                Polygon(
                    (18.50, s_c * 14.90),
                    (28.00, s_c * 14.90),
                    (28.00, s_c * 19.75),
                    (24.50, s_c * 20.55),
                    (18.50, s_c * 20.55),
                    align=None,
                )
                fillet([v for v in but_sk.vertices() if v.X > 20.0], radius=1.00)
            extrude(amount=4.20)
        with BuildPart() as but_chamf:
            with BuildSketch(Plane.XZ):
                Polygon(
                    (23.80, h_deck + 4.20),
                    (28.50, h_deck + 4.20),
                    (28.50, h_deck - 0.50),
                    align=None,
                )
            extrude(amount=22.0, both=True)
        but_part = but_bp.part - but_chamf.part
        but_fil_edges = [
            e for e in but_part.edges()
            if e.center().X > 18.80 and e.center().Z > h_deck + 3.80
        ]
        but_part = _safe_fillet(but_part, but_fil_edges, radius=0.75)
        but_solids.append(but_part)

    with BuildPart() as bosses_cut:
        if hw.down_cam_integrated_snaps:
            # Continuous U-shaped floor flex-relief slots starting strictly ahead of rear corner guides (X = dc_x-2.95)
            # and wrapping cleanly past the free cantilever snap arm tips (X = dc_x+5.40 -> slot out to dc_x+6.35)!
            for s_y in (-1.0, 1.0):
                # Inner flex-relief slot separating snap arm (|Y|=5.10..6.35) from central lens-floor island (|Y|<=4.25)
                with Locations((dc_x + 1.70, s_y * 4.675, -0.5)):
                    with BuildSketch(Plane.XY):
                        Rectangle(9.30, 0.85)
                    extrude(amount=floor + 1.2)
                # Outer flex-relief slot separating snap arm from outer belly floor (|Y|>=7.20 mm, clear of rear FC towers!)
                with Locations((dc_x + 1.70, s_y * 6.775, -0.5)):
                    with BuildSketch(Plane.XY):
                        Rectangle(9.30, 0.85)
                    extrude(amount=floor + 1.2)
                # Front tip wrap-around relief slot freeing the front tip completely (X = dc_x+5.40..dc_x+6.35, |Y|=4.25..7.20)
                with Locations((dc_x + 5.875, s_y * 5.725, -0.5)):
                    with BuildSketch(Plane.XY):
                        Rectangle(0.95, 2.95)
                    extrude(amount=floor + 1.2)
        else:
            # Perfect 8.55 x 8.55 mm square pocket down to Z = floor
            with Locations((dc_x, 0.0, floor)):
                with BuildSketch(Plane.XY):
                    RectangleRounded(dc_in, dc_in, radius=0.35)
                extrude(amount=dc_h + 1.5)
            # Front (+X) ribbon exit slot in bezel wall for short golden FPC tail to XR872AT board (widened +.022" to 5.76 mm!)
            with Locations((dc_x + dc_out_x * 0.5, 0.0, floor + 0.8)):
                with BuildSketch(Plane.XY):
                    Rectangle(dc_out_x, 5.76)
                extrude(amount=dc_h + 1.5)
            # Deepened (0.75 mm deep) 45-deg V-grooves on +Y/-Y outer bezel walls for tight snap-fit downward camera U-clip!
            for s_dc in (-1.0, 1.0):
                y_w = dc_out_y * 0.5  # 6.30 mm
                with BuildSketch(Plane.YZ.offset(dc_x - 3.8)):
                    Polygon(
                        (s_dc * (y_w + 0.8), 2.30),
                        (s_dc * y_w, 2.30),
                        (s_dc * (y_w - 0.75), 3.05),
                        (s_dc * (y_w - 0.75), 3.35),
                        (s_dc * y_w, 4.10),
                        (s_dc * (y_w + 0.8), 4.10),
                        align=None,
                    )
                extrude(amount=7.6)

        # Recessed Z = 1.20 mm flat underside ZIF & ribbon clearance pocket under camera board (X = -11.80 .. +25.50 mm)!
        # Gives a full 3.95 mm (.156") of unobstructed height below Z=5.15 mm shelf while keeping 1.20 mm solid belly skin!
        with BuildSketch(Plane.XY.offset(1.20)):
            with Locations((6.85, 0.0)):
                RectangleRounded(36.80, 15.70, radius=1.2)
        with BuildSketch(Plane.XY.offset(floor + 0.05)):
            with Locations((6.85, 0.0)):
                RectangleRounded(37.30, 16.20, radius=1.4)
        loft()

        # Parallel longitudinal flex-relief floor slits freeing BOTH Port (+Y) & Starboard (-Y) 21.00 mm double-anchored
        # XY leaf-spring bridges (X = -6.00 .. +15.00 mm, BOTH ends solidly fused to piers — zero free tips to snap off!)
        for s_y in (-1.0, 1.0):
            # Inner flex slit (|Y| = 8.95 .. 9.55 mm, uninterrupted across X = -5.98 .. +14.98 mm!)
            with Locations((4.50, s_y * 9.25, -0.5)):
                with BuildSketch(Plane.XY):
                    Rectangle(20.96, 0.60)
                extrude(amount=floor + 1.2)
            # Outer flex slit (|Y| = 10.43 .. 11.35 mm, uninterrupted across X = -5.98 .. +14.98 mm -> 0.92 mm outward flex room!)
            with Locations((4.50, s_y * 10.89, -0.5)):
                with BuildSketch(Plane.XY):
                    Rectangle(20.96, 0.92)
                extrude(amount=floor + 1.2)

        # Enlarged .236" (6.00 mm >= .230") downward lens aperture + 45-deg underside FOV bevel (r_bot = 3.60 < 4.25 mm island!)
        with Locations((dc_x, 0.0, -1.0)):
            with BuildSketch(Plane.XY):
                Circle(hw.down_cam_lens_dia_mm * 0.5)
            extrude(amount=floor + 3.0)
        with BuildSketch(Plane.XY.offset(-0.05)):
            with Locations((dc_x, 0.0)):
                Circle(hw.down_cam_lens_dia_mm * 0.5 + 0.60)
        with BuildSketch(Plane.XY.offset(0.55)):
            with Locations((dc_x, 0.0)):
                Circle(hw.down_cam_lens_dia_mm * 0.5)
        loft()

    frame = frame + bosses_add.part
    for b_part in but_solids:
        frame = frame + b_part
    frame = frame - bosses_cut.part

    # Subtract arm hollow cavities & root wire tunnels AFTER bosses_add so rear/front wire exits can NEVER be pinched!
    for arm in hw.arm_specs:
        _, cut_t = arm_templates[int(round(arm.span_mm * 100))]
        frame = frame - _place_arm_shape(cut_t, arm)
    solids = frame.solids().sort_by(SortBy.VOLUME)
    assert len(solids) >= 1, "Unibody frame boolean produced no solids!"
    frame = solids[-1]
    assert frame.is_valid and frame.volume > 5000.0, f"Invalid frame solid: vol={frame.volume:.1f}"
    frame.label = f"x62-{prof.name}-unibody-frame"
    frame.color = Color(*prof.color_rgba)
    return frame


def build_gimbal_keeper_cap(
    hw: DonorHardwareConfig,
    prof: MaterialVariantProfile,
    is_port: bool = True,
) -> Solid:
    """Build one sleek, narrowed, flush-fitting continuous-dome snap-fit gimbal keeper clip.

    - Fore-aft span narrowed from 20.20 mm to 15.40 mm (+/-7.70 mm), sitting 100% FLUSH with the pedestal!
    - Smooth continuous C1 cosine dome top contour (zero flat rectangular T-bar shelf or sharp step!).
    - Support-free 45-deg domed/tapered outer lateral face (printed flat on Z=0 bed via +-90 deg X rotation!).
    """
    del prof
    tight = hw.snap_fit_tight_gap_mm  # 0.05 mm
    cap_w = hw.cam_port_ear_thickness_mm if is_port else hw.cam_stbd_ear_thickness_mm
    max_bore_r = (hw.cam_port_wide_saddle_dia_mm if is_port else hw.cam_stbd_hub_recess_dia_mm) * 0.5
    crown_h = max_bore_r + (1.45 if is_port else 1.65)  # 6.35 mm (Port) / 4.48 mm (Stbd) slim low-profile dome!

    neck_half = 6.35
    leg_in = neck_half + tight        # 6.40 mm (+0.05 mm snug fit on +/-6.35 mm recessed pedestal neck!)
    leg_out = 7.70                    # 15.40 mm total span — 100% FLUSH with +/-7.70 mm lower pedestal!
    z_leg_bot = -2.65                 # Clears z_neck_sh = -2.85 mm by 0.20 mm so cap seats tight on Z=0 split-plane!
    z_dome_base = 0.55

    def _dome_outer_loop() -> list[tuple[float, float]]:
        n_dome = 32
        pts: list[tuple[float, float]] = [
            (-leg_out + 0.35, z_leg_bot),
            (-leg_out, z_leg_bot + 0.35),
        ]
        for i in range(n_dome + 1):
            u = -1.0 + 2.0 * (i / n_dome)  # -1 .. +1 across [-leg_out .. +leg_out]
            ang = 0.5 * math.pi * u
            c_val = math.cos(ang)
            dome_frac = 0.62 * (c_val ** 0.78) + 0.38 * (c_val * c_val)
            pts.append((leg_out * u, z_dome_base + (crown_h - z_dome_base) * dome_frac))
        pts.append((+leg_out, z_leg_bot + 0.35))
        pts.append((+leg_out - 0.35, z_leg_bot))
        # Inner cavity + twin snap barbs engaging +/-6.35 -> +/-5.70 mm pedestal grooves at Z_rel = -1.45 mm:
        barb_tip_x = neck_half - 0.52  # 5.83 mm (+0.52 mm crisp zero-slop catch per side!)
        pts.extend([
            (+leg_in, z_leg_bot),
            (+leg_in, -2.12),
            (+barb_tip_x, -1.55),
            (+barb_tip_x, -1.35),
            (+leg_in, -0.78),
            (+leg_in, 0.0),
            (-leg_in, 0.0),
            (-leg_in, -0.78),
            (-barb_tip_x, -1.35),
            (-barb_tip_x, -1.55),
            (-leg_in, -2.12),
            (-leg_in, z_leg_bot),
        ])
        return pts

    with BuildPart() as body_bp:
        with BuildSketch(Plane.XZ):
            Polygon(*_dome_outer_loop(), align=None)
        extrude(amount=cap_w * 0.5, both=True)

    # Support-free (<=45 deg from Z=0 print bed!) 3-station rounded outer-dome bevel:
    # Smoothly narrows & domes the outer lateral face and crown (+Y on Port, -Y on Starboard) with 35 distinct vertices/station!
    taper_d = 1.55 if is_port else 1.05
    s_out = 1.0 if is_port else -1.0
    y_bed_face = s_out * (cap_w * 0.5)
    with BuildPart() as outer_dome_bevel_cut:
        with Locations((0.0, s_out * (cap_w * 0.5 - 0.5 * taper_d + 0.5), 0.5 * (crown_h + z_leg_bot))):
            Box(2.0 * leg_out + 4.0, taper_d + 1.0, (crown_h - z_leg_bot) + 4.0)

    def _solid_dome_silhouette(inset_s: float) -> list[tuple[float, float]]:
        n_d = 32
        x_w = leg_out - 0.42 * inset_s
        z_pk = crown_h - inset_s
        pts_s: list[tuple[float, float]] = [(-x_w, z_leg_bot - 1.5)]
        for i in range(n_d + 1):
            u = -1.0 + 2.0 * (i / n_d)
            cm = math.cos(0.5 * math.pi * u)
            df = 0.62 * (cm ** 0.78) + 0.38 * (cm * cm)
            pts_s.append((x_w * u, z_dome_base + (z_pk - z_dome_base) * df))
        pts_s.append((+x_w, z_leg_bot - 1.5))
        return pts_s

    st_mask = [
        (-(y_bed_face + s_out * 0.05), taper_d),
        (-(y_bed_face - s_out * (0.55 * taper_d)), 0.34 * taper_d),
        (-(y_bed_face - s_out * (taper_d + 0.15)), 0.0),
    ]
    if st_mask[0][0] > st_mask[-1][0]:
        st_mask = list(reversed(st_mask))
    with BuildPart() as keep_mask_bp:
        for off_m, ins_m in st_mask:
            with BuildSketch(Plane.XZ.offset(off_m)):
                Polygon(*_solid_dome_silhouette(ins_m), align=None)
        loft(ruled=True)

    outer_trim = outer_dome_bevel_cut.part - keep_mask_bp.part

    with BuildPart() as cut_bp:
        if is_port:
            # Local Y in [-3.675, +3.675] corresponds to global Y in [+12.80, +20.15]:
            # Wide .375" (9.80 mm) bore across [-3.675 .. +0.575] (Y=+12.80..+17.05),
            # Narrow .240" (6.35 mm) pin bore across [+0.575 .. +2.475] (Y=+17.05..+18.95), solid end wall [+2.475..+3.675]!
            y_loc_in = -cap_w * 0.5 - 0.20
            y_loc_step = (hw.cam_body_nom_w_mm * 0.5 + hw.cam_port_wide_reach_mm + 0.21) - (12.80 + cap_w * 0.5)
            y_loc_end = (hw.cam_body_nom_w_mm * 0.5 + hw.cam_port_pin_reach_mm + 0.15) - (12.80 + cap_w * 0.5)
            with BuildSketch(Plane.XZ.offset(-0.5 * (y_loc_in + y_loc_step))):
                Circle(hw.cam_port_wide_saddle_dia_mm * 0.5)
            extrude(amount=0.5 * (y_loc_step - y_loc_in), both=True)
            with BuildSketch(Plane.XZ.offset(-0.5 * (y_loc_step - 0.08 + y_loc_end))):
                Circle(hw.cam_port_pin_saddle_dia_mm * 0.5)
            extrude(amount=0.5 * (y_loc_end - (y_loc_step - 0.08)), both=True)
        else:
            # Local Y in [-2.325, +2.325] corresponds to global Y in [-17.45, -12.80]:
            # .212" (5.66 mm) hub bore from inner face (+2.325) out to Y=-16.15 (local Y = -16.15 - (-15.125) = -1.025),
            # leaving solid 1.30 mm outer thrust wall [-2.325 .. -1.025]!
            y_loc_hub_lo = -16.15 - (-(12.80 + cap_w * 0.5))
            y_loc_hub_hi = cap_w * 0.5 + 0.20
            with BuildSketch(Plane.XZ.offset(-0.5 * (y_loc_hub_lo + y_loc_hub_hi))):
                Circle(hw.cam_stbd_hub_recess_dia_mm * 0.5)
            extrude(amount=0.5 * (y_loc_hub_hi - y_loc_hub_lo), both=True)

    raw_cap = (body_bp.part - outer_trim) - cut_bp.part
    cap_solids = raw_cap.solids().sort_by(SortBy.VOLUME)
    assert len(cap_solids) == 1, f"Expected 1 solid for snap gimbal keeper, got {len(cap_solids)}"
    cap = cap_solids[0]
    # Smooth the 45-deg-to-horizontal crease line along the upper dome shoulder for a continuous organic crown!
    crease_y = y_bed_face - s_out * taper_d
    crease_edges = [
        e for e in cap.edges()
        if abs(e.center().Y - crease_y) < 0.12 and e.center().Z > z_dome_base + 0.3
    ]
    cap = _safe_fillet(cap, crease_edges, radius=0.85)
    cap.label = f"gimbal-keeper-{'port' if is_port else 'stbd'}"
    cap.color = Color(0.26, 0.28, 0.32, 1.0)
    return cap


def build_downward_cam_retainer(hw: DonorHardwareConfig) -> Solid:
    """Build one tightened (0.05 mm zero-slop!), low-profile snap-fit U-clip for the 8x8 mm downward CMOS camera bezel.

    Low Z_top (<= 8.15 mm) clears the Z = 8.90 mm upper controller board above it!
    """
    tight = hw.snap_fit_tight_gap_mm  # 0.05 mm
    y_bezel = (hw.down_cam_pocket_sq_mm + 2.0 * hw.down_cam_wall_t_mm) * 0.5  # 6.30 mm
    y_in_seat = 3.65
    leg_in = y_bezel + tight   # 6.35 mm (+0.05 mm tight fit!)
    leg_out = leg_in + 1.65    # 8.00 mm
    clip_w = 5.00

    with BuildPart() as bp:
        with BuildSketch(Plane.YZ):
            # Self-supporting 45-deg Gothic-arch bridge (Z_rel = 0..3.35 mm -> global Z_max = 8.35 mm < 8.90 mm FC board!)
            Polygon(
                (-leg_out, 0.0),
                (-leg_out, 1.75),
                (-2.20, 3.35),
                (+2.20, 3.35),
                (+leg_out, 1.75),
                (+leg_out, 0.0),
                (+y_in_seat, 0.0),
                (+1.60, 2.05),
                (-1.60, 2.05),
                (-y_in_seat, 0.0),
                align=None,
            )
            # Tightened snap barbs engaging Z = 2.30..4.10 mm (Z_rel = -2.70..-0.90 mm, floor y_bezel-0.75) bezel grooves!
            for s_y in (-1.0, 1.0):
                Polygon(
                    (s_y * leg_in, 0.0),
                    (s_y * leg_out, 0.0),
                    (s_y * leg_out, -3.20),
                    (s_y * (leg_in + 0.65), -3.20),
                    (s_y * leg_in, -2.55),
                    (s_y * (y_bezel - 0.60), -1.90),
                    (s_y * (y_bezel - 0.60), -1.70),
                    (s_y * leg_in, -1.05),
                    align=None,
                )
        extrude(amount=clip_w * 0.5, both=True)

    ret_solids = bp.part.solids().sort_by(SortBy.VOLUME)
    assert len(ret_solids) == 1, f"Expected 1 solid for snap downward_cam_retainer, got {len(ret_solids)}"
    ret = ret_solids[0]
    ret.label = "downward-cam-retainer"
    ret.color = Color(0.26, 0.28, 0.32, 1.0)
    return ret


def build_custom_battery_dorsal_deck(
    hw: DonorHardwareConfig,
    prof: MaterialVariantProfile,
    cell_dia_mm: float,
    cell_len_mm: float,
    n_cells_side_by_side: int = 1,
    assembled_pose: bool = True,
    cg_x_offset_mm: float | None = None,
) -> Solid:
    """Parametric tool-free snap-fit dorsal battery cradle (supports 1x and 2x side-by-side Li-ion cells).

    Shares the unified Rev 14 4-cleat Gothic-arch dovetail rails, X=+18.44 mm front stop abutment,
    compliant 1.22 x 15.5 mm rear XY spring latches, R=2.40 mm outer corner fillets, R=0.65 mm 360-deg
    rounded top rim, and filleted skeletonized U-saddle window across all cell sizes.
    For 2-cell side-by-side packs (outer_half_w > 14.40 mm), elevates the upper dual-cell cradle above
    a support-free 45-deg-flared central spine so the wide cradle clears the frame's 4.20 mm tall front
    stop buttresses and leaves both rear XY spring latches 100% free to flex.
    """
    assert n_cells_side_by_side in (1, 2), "Supports 1 or 2 cells side-by-side"
    z0 = _arm_z_deck(hw, prof) if assembled_pose else 0.0
    base_t = prof.dorsal_deck_base_mm  # 1.30 mm slimmed baseplate
    c_wall = 1.75 if n_cells_side_by_side == 1 else max(prof.dorsal_deck_wall_mm, 1.95)
    bore_dia = cell_dia_mm + 0.35
    cell_r = bore_dia * 0.5
    bay_len = cell_len_mm + 4.0
    bh_t = 4.00  # Keeps exact 1.25 mm solid walls on BOTH sides of 1.50 mm contact slot!
    total_len = bay_len + 2.0 * bh_t
    default_cg_x = -8.5 if cell_len_mm > 67.0 else hw.cell_cg_x_offset_mm
    x_cg = default_cg_x if cg_x_offset_mm is None else cg_x_offset_mm
    x_rear = x_cg - total_len * 0.5
    x_front = x_cg + total_len * 0.5

    sep_wall = 1.20 if n_cells_side_by_side == 2 else 0.0
    cell_y_centers = (
        [0.0]
        if n_cells_side_by_side == 1
        else [-(cell_r + sep_wall * 0.5), +(cell_r + sep_wall * 0.5)]
    )
    outer_half_w = (cell_r + c_wall) if n_cells_side_by_side == 1 else (2.0 * cell_r + sep_wall * 0.5 + c_wall)

    cleat_y = 18.70
    rail_in_y = 15.20
    rail_out_y = 22.15
    rail_h = 5.35  # Keeps >= 1.22 mm solid cap over 4.13 mm Gothic dovetail arch (passes 1.20 mm FDM wall check!)

    is_wide_2cell = outer_half_w > 14.40
    ped_half_w = 14.35  # Clears frame's |Y|=14.90 mm front stop buttresses by 0.55 mm/side!
    if is_wide_2cell:
        z_ped = rail_h  # 5.35 mm (> 4.20 mm front buttresses & > 2.85 mm rear catch blocks!)
        # Exact 45-deg tangent wall-thickness bound guaranteeing >= 1.80 mm solid wall around outer cell bores:
        z_floor_2x = max(
            z_ped + base_t,
            math.sqrt(2.0) * (cell_r + 1.80) - (ped_half_w - z_ped - sep_wall * 0.5),
        )
        z_cradle_base = z0 + (z_floor_2x - base_t)
    else:
        z_ped = 0.0
        z_cradle_base = z0

    z_cell_c = z_cradle_base + base_t + cell_r
    snap_open_w = bore_dia * 0.89
    dy_clip = math.sqrt(max(0.4, cell_r**2 - (snap_open_w * 0.5) ** 2))
    z_clip_top = z_cell_c + dy_clip + 1.25

    with BuildPart() as bp:
        # Cutaway front & rear mounting wing plates ONLY at front cleat (+8.8..+18.44) and rear cleat/latch (-19.20..-4.80)!
        # Dead middle skirt (-4.80..+8.80) is cut away flush to the 18650 cradle (Option #5)!
        with Locations((13.62, 0.0, z0)):
            with BuildSketch(Plane.XY):
                Rectangle(9.64, 2.0 * 18.60)
            extrude(amount=base_t)
        with Locations((-12.00, 0.0, z0)):
            with BuildSketch(Plane.XY):
                Rectangle(14.40, 2.0 * 18.60)
            extrude(amount=base_t)

        # Left & Right Cutaway Gothic-Arch Dovetail Side Rails (front +9.30..+18.44, rear latch anchor -7.50..-5.00, rear rail -19.20..-7.20)
        # Preserves 100% identical Rev 12 dovetail fit, X=+18.44 front stop abutment & 15.5 mm compliant rear spring latch!
        for s_y in (-1.0, 1.0):
            # Front cleat dovetail block (X = +9.30 .. +18.44 mm, solid front face hits X=+18.50 fused hull buttress!)
            with BuildSketch(Plane.YZ.offset(9.30)):
                Polygon(
                    (s_y * rail_in_y, z0),
                    (s_y * rail_out_y, z0),
                    (s_y * rail_out_y, z0 + rail_h - 0.90),
                    (s_y * (rail_out_y - 0.90), z0 + rail_h),
                    (s_y * (rail_in_y + 0.80), z0 + rail_h),
                    (s_y * rail_in_y, z0 + rail_h - 0.80),
                    align=None,
                )
            extrude(amount=9.14)
            # Rear latch root anchor block (X = -7.50 .. -4.80 mm) preserving exact Rev 12 spring latch stiffness & cantilever length!
            with BuildSketch(Plane.YZ.offset(-7.50)):
                Polygon(
                    (s_y * rail_in_y, z0),
                    (s_y * rail_out_y, z0),
                    (s_y * rail_out_y, z0 + rail_h - 0.90),
                    (s_y * (rail_out_y - 0.90), z0 + rail_h),
                    (s_y * (rail_in_y + 0.80), z0 + rail_h),
                    (s_y * rail_in_y, z0 + rail_h - 0.80),
                    align=None,
                )
            extrude(amount=2.70)
            # Rear cleat inner dovetail rail (X = -19.20 .. -7.20 mm)
            with BuildSketch(Plane.YZ.offset(-19.20)):
                Polygon(
                    (s_y * rail_in_y, z0),
                    (s_y * 18.60, z0),
                    (s_y * 18.60, z0 + rail_h - 0.65),
                    (s_y * 17.95, z0 + rail_h),
                    (s_y * (rail_in_y + 0.80), z0 + rail_h),
                    (s_y * rail_in_y, z0 + rail_h - 0.80),
                    align=None,
                )
            extrude(amount=12.00)

            # Exact Rev 12 compliant 1.22 mm x 15.5 mm XY spring latch clicking onto X=-21.50 hull catch block!
            with BuildSketch(Plane.XY.offset(z0)):
                Polygon(
                    (-6.50, s_y * 21.16),
                    (-19.30, s_y * 21.16),
                    (-20.20, s_y * 19.95),
                    (-21.44, s_y * 19.95),
                    (-21.44, s_y * 21.16),
                    (-26.20, s_y * 21.16),
                    (-27.40, s_y * 22.00),
                    (-29.20, s_y * 22.00),
                    (-29.20, s_y * 23.45),
                    (-26.40, s_y * 22.38),
                    (-6.50, s_y * 22.38),
                    align=None,
                )
            extrude(amount=2.65)

        # Smoothly filleted end-to-end cell cradle: R=2.40 mm vertical outer corners, 45-deg self-supporting bottom
        # spandrel (or 45-deg pedestal flare on wide 2-cell packs), and smooth 3-station R=0.65 mm 360-deg top rim!
        r_cradle_xy = min(2.40, outer_half_w * 0.25)
        r_top_d = 0.65
        if is_wide_2cell:
            # 1) Lower spine pedestal (|Y| <= 14.35 mm, Z = z0 .. z0 + 5.35 mm) passing cleanly between |Y|=14.90 front stops
            st_ped = 1.20
            r_ped_xy = 2.00
            # Ensure lower spine also reaches X=+18.44 front wing even on compact 34.2 mm 16340 packs
            spine_x_lo = min(x_rear, -19.20)
            spine_x_hi = max(x_front, 18.44)
            if spine_x_hi > x_front + 0.05 or spine_x_lo < x_rear - 0.05:
                with Locations((0.5 * (spine_x_lo + spine_x_hi), 0.0, z0)):
                    with BuildSketch(Plane.XY):
                        RectangleRounded(spine_x_hi - spine_x_lo, 2.0 * (ped_half_w - st_ped), radius=1.4)
                    extrude(amount=z_ped)
            with BuildSketch(Plane.XY.offset(z0)):
                with Locations((x_cg, 0.0)):
                    RectangleRounded(total_len, 2.0 * (ped_half_w - st_ped), radius=r_ped_xy - 0.5)
            with BuildSketch(Plane.XY.offset(z0 + st_ped)):
                with Locations((x_cg, 0.0)):
                    RectangleRounded(total_len, 2.0 * ped_half_w, radius=r_ped_xy)
            loft()
            with Locations((x_cg, 0.0, z0 + st_ped)):
                with BuildSketch(Plane.XY):
                    RectangleRounded(total_len, 2.0 * ped_half_w, radius=r_ped_xy)
                extrude(amount=z_ped - st_ped)
            # 2) Exact 45-deg self-supporting outward flare (Z = z0 + z_ped .. z_flare_hi) to full 2-cell width!
            dz_flare = outer_half_w - ped_half_w
            z_flare_hi = z0 + z_ped + dz_flare
            with BuildSketch(Plane.XY.offset(z0 + z_ped)):
                with Locations((x_cg, 0.0)):
                    RectangleRounded(total_len, 2.0 * ped_half_w, radius=r_ped_xy)
            with BuildSketch(Plane.XY.offset(z_flare_hi)):
                with Locations((x_cg, 0.0)):
                    RectangleRounded(total_len, 2.0 * outer_half_w, radius=r_cradle_xy)
            loft()
            z_straight_lo = z_flare_hi
        else:
            st_y = min(2.00, outer_half_w * 0.20)
            with BuildSketch(Plane.XY.offset(z0)):
                with Locations((x_cg, 0.0)):
                    RectangleRounded(total_len, 2.0 * (outer_half_w - st_y), radius=max(0.8, r_cradle_xy - st_y * 0.4))
            with BuildSketch(Plane.XY.offset(z0 + st_y)):
                with Locations((x_cg, 0.0)):
                    RectangleRounded(total_len, 2.0 * outer_half_w, radius=r_cradle_xy)
            loft()
            z_straight_lo = z0 + st_y

        if (z_clip_top - r_top_d) > z_straight_lo + 0.02:
            with Locations((x_cg, 0.0, z_straight_lo)):
                with BuildSketch(Plane.XY):
                    RectangleRounded(total_len, 2.0 * outer_half_w, radius=r_cradle_xy)
                extrude(amount=(z_clip_top - r_top_d) - z_straight_lo)
        with BuildSketch(Plane.XY.offset(z_clip_top - r_top_d)):
            with Locations((x_cg, 0.0)):
                RectangleRounded(total_len, 2.0 * outer_half_w, radius=r_cradle_xy)
        with BuildSketch(Plane.XY.offset(z_clip_top - r_top_d * (1.0 - math.sin(math.pi / 4.0)))):
            with Locations((x_cg, 0.0)):
                d_mid = r_top_d * (1.0 - math.cos(math.pi / 4.0))
                RectangleRounded(total_len - 2.0 * d_mid, 2.0 * (outer_half_w - d_mid), radius=r_cradle_xy - d_mid)
        with BuildSketch(Plane.XY.offset(z_clip_top)):
            with Locations((x_cg, 0.0)):
                RectangleRounded(total_len - 2.0 * r_top_d, 2.0 * (outer_half_w - r_top_d), radius=r_cradle_xy - r_top_d)
        loft()

    with BuildPart() as cut_bp:
        for yc in cell_y_centers:
            with BuildSketch(Plane.YZ.offset(x_rear + bh_t)):
                with Locations((yc, z_cell_c)):
                    Circle(cell_r)
                with Locations((yc, z_cell_c + cell_r)):
                    Rectangle(snap_open_w, cell_r * 2.0)
            extrude(amount=bay_len)

            for bx_inner in (x_rear + bh_t, x_front - bh_t):
                sign = -1.0 if bx_inner < x_cg else 1.0
                slot_x_mid = bx_inner + sign * (hw.contact_slot_t_mm * 0.5 + 1.25)
                contact_w = min(hw.contact_slot_w_mm, bore_dia * 0.72)
                with Locations((slot_x_mid, yc, z_cradle_base + base_t + 1.5)):
                    with BuildSketch(Plane.XY):
                        Rectangle(hw.contact_slot_t_mm, contact_w)
                    extrude(amount=z_clip_top - z_cradle_base + 4.0)
                with Locations((bx_inner - 1.5, yc, z_cell_c)):
                    with BuildSketch(Plane.YZ):
                        Rectangle(min(7.0, bore_dia * 0.5), min(8.0, bore_dia * 0.55))
                    extrude(amount=3.2)
                with Locations((slot_x_mid, yc, z0 - 1.0)):
                    with BuildSketch(Plane.XY):
                        Rectangle(2.6, 4.2)
                    extrude(amount=(z_cradle_base - z0) + base_t + 4.0)

            if bay_len > 28.0 and not is_wide_2cell:
                # Twin bottom spine weight-relief slots on 1-cell decks (preserving 8.0 mm central cross-tie bridge at x_cg!)
                slot_len_1x = min(22.0, bay_len * 0.34)
                slot_dx_1x = min(15.0, bay_len * 0.23)
                for sx_slot in (-1.0, 1.0):
                    with Locations((x_cg + sx_slot * slot_dx_1x, yc, z0 - 1.0)):
                        with BuildSketch(Plane.XY):
                            SlotOverall(slot_len_1x, min(9.6, bore_dia * 0.52))
                        extrude(amount=base_t + 3.0)

        if is_wide_2cell:
            # Support-free 45-deg Gothic-arch central pedestal lightening pockets on 2-cell decks (zero bridging!)
            pock_half_len = 0.5 * (bay_len - 10.0)
            if pock_half_len >= 8.0:
                for sx_p in (-1.0, 1.0):
                    px_lo = (x_cg + 3.0) if sx_p > 0 else (x_cg - 3.0 - (pock_half_len - 3.0))
                    plen = pock_half_len - 3.0
                    if plen >= 6.0:
                        with BuildSketch(Plane.YZ.offset(px_lo)):
                            Polygon(
                                (-7.40, z0 - 0.5),
                                (+7.40, z0 - 0.5),
                                (+7.40, z0 + 0.60),
                                (+3.00, z0 + 5.00),
                                (-3.00, z0 + 5.00),
                                (-7.40, z0 + 0.60),
                                align=None,
                            )
                        extrude(amount=plen)

        # Skeletonized open-top 45-deg-ramped middle U-saddle window w/ smooth R=2.0 mm filleted lower corners!
        if bay_len > 50.0:
            z_skel_floor = z_cradle_base + 5.20
            dz_skel = (z_clip_top + 1.0) - z_skel_floor
            skel_half_top = max(19.5, dz_skel + 4.5)
            skel_half_top = min(skel_half_top, bay_len * 0.5 - 5.5)
            if skel_half_top - dz_skel >= 3.2:
                with BuildSketch(Plane.XZ) as skel_sk:
                    Polygon(
                        (x_cg - skel_half_top, z_clip_top + 1.0),
                        (x_cg - skel_half_top + dz_skel, z_skel_floor),
                        (x_cg + skel_half_top - dz_skel, z_skel_floor),
                        (x_cg + skel_half_top, z_clip_top + 1.0),
                        align=None,
                    )
                    fillet(skel_sk.vertices().sort_by(Axis.Y)[:2], radius=2.0)
                extrude(amount=outer_half_w + 1.2, both=True)

        # 2x Rear wing relief slots on slim 1-cell decks where wing gap >= 3.8 mm (middle skirt already cut away!)
        if n_cells_side_by_side == 1 and (rail_in_y - outer_half_w) >= 3.80:
            for sy_w in (-1.0, 1.0):
                with Locations((-12.0, sy_w * 12.60, z0 - 1.0)):
                    with BuildSketch(Plane.XY):
                        SlotOverall(9.6, 2.8)
                    extrude(amount=base_t + 2.5)

        # Tightened (0.06 mm per-side clearance!) Self-Supporting Gothic-Arch Female Dovetail Channels (+ 0.35 mm Z=0 elephant-foot relief)!
        for s_y in (-1.0, 1.0):
            yc_d = s_y * cleat_y
            with BuildSketch(Plane.YZ.offset(-20.5)):
                Polygon(
                    (yc_d - 1.37, z0 - 0.2),
                    (yc_d + 1.37, z0 - 0.2),
                    (yc_d + 1.37, z0 + 0.35),
                    (yc_d + 2.11, z0 + 2.02),
                    (yc_d, z0 + 4.13),
                    (yc_d - 2.11, z0 + 2.02),
                    (yc_d - 1.37, z0 + 0.35),
                    align=None,
                )
            extrude(amount=40.15)

    deck = bp.part - cut_bp.part
    solids = deck.solids().sort_by(SortBy.VOLUME)
    deck = solids[-1]
    assert deck.is_valid, "Dorsal 18650 deck B-Rep invalid!"
    deck.label = f"x62-{prof.name}-{n_cells_side_by_side}x-{int(round(cell_dia_mm*10))}-deck"
    deck.color = Color(*prof.color_rgba)
    return deck


def build_18650_dorsal_deck(
    hw: DonorHardwareConfig,
    prof: MaterialVariantProfile,
    assembled_pose: bool = True,
) -> Solid:
    """Build locked baseline 1S 18650 dorsal cradle deck."""
    deck = build_custom_battery_dorsal_deck(
        hw,
        prof,
        cell_dia_mm=hw.cell_18650_dia_mm,
        cell_len_mm=hw.cell_18650_len_mm,
        n_cells_side_by_side=1,
        assembled_pose=assembled_pose,
    )
    deck.label = f"x62-{prof.name}-18650-dorsal-deck"
    return deck


def build_gear_cap(
    hw: DonorHardwareConfig,
    prof: MaterialVariantProfile,
) -> Solid:
    """Build one tightened (0.05 mm!) 3-zone snap-fit top motor cap with .311" boss hole & 3x .044" stub-pin holes!"""
    cap_drum_r = 9.65
    cap_rear_r = 5.75
    cap_t = hw.pod_clamp_cap_thickness_mm  # 1.90 mm
    bev = 0.50

    cap_hull_pts = _bitangent_pod_pts(-28.5, cap_rear_r, 0.0, cap_drum_r)
    cap_top_pts = _bitangent_pod_pts(-28.5, cap_rear_r - bev, 0.0, cap_drum_r - bev)

    with BuildPart() as body_bp:
        with BuildSketch(Plane.XY.offset(0.0)):
            Polygon(*cap_hull_pts, align=None)
        extrude(amount=cap_t - bev)
        with BuildSketch(Plane.XY.offset(cap_t - bev)):
            Polygon(*cap_hull_pts, align=None)
        with BuildSketch(Plane.XY.offset(cap_t)):
            Polygon(*cap_top_pts, align=None)
        loft()

    with BuildPart() as latch_bp:
        # Compliant 1.25 mm-beam horizontal XY twin continuous-fiber pinch-snap prongs (0.05 mm tight axial lock!)
        for s_y in (-1.0, 1.0):
            with BuildSketch(Plane.XY.offset(0.0)):
                Polygon(
                    (-29.2, s_y * 1.82),
                    (-40.6, s_y * 1.82),
                    (-40.6, s_y * 3.12),
                    (-38.6, s_y * 3.12),
                    (-37.8, s_y * 3.92),
                    (-37.0, s_y * 3.92),
                    (-36.20, s_y * 3.07),
                    (-29.2, s_y * 3.07),
                    align=None,
                )
            extrude(amount=cap_t)

    with BuildPart() as cut_bp:
        # 1. Dia 8.35 mm (.329") center hole clearing .311" (7.90 mm) upper boss while clamping full 360-deg deck!
        with Locations((0.0, 0.0, -0.5)):
            with BuildSketch(Plane.XY):
                Circle(hw.gearbox_top_collar_clear_dia_mm * 0.5)
            extrude(amount=cap_t + 2.0)

        # 2. 3x Stub-Pin Indexing Holes at r = .240" (6.10 mm) at 90/180/270 deg from motor (0/+90/-90 deg local: opposite motor + two sides)!
        for ang_pin in hw.gearbox_stub_pin_angles_deg:
            ap = math.radians(ang_pin)
            xp = hw.gearbox_stub_pin_orbit_r_mm * math.cos(ap)
            yp = hw.gearbox_stub_pin_orbit_r_mm * math.sin(ap)
            with Locations((xp, yp, -0.5)):
                with BuildSketch(Plane.XY):
                    Circle(hw.gearbox_stub_pin_hole_dia_mm * 0.5)
                extrude(amount=cap_t + 2.0)

        # 3. Open-sky motor cooling & wire-drop window starting behind the .690" drum (dx = -8.80 .. -30.20 mm)!
        slot_len = hw.wire_drop_bay_inboard_mm - 8.80
        slot_x_c = -0.5 * (hw.wire_drop_bay_inboard_mm + 8.80)
        with Locations((slot_x_c, 0.0, -0.5)):
            with BuildSketch(Plane.XY):
                RectangleRounded(slot_len, 8.40, radius=2.0)
            extrude(amount=cap_t + 2.0)

    raw_cap = (body_bp.part + latch_bp.part) - cut_bp.part
    cap_solids = raw_cap.solids().sort_by(SortBy.VOLUME)
    assert len(cap_solids) == 1, f"Expected 1 solid for snap pod clamp cap, got {len(cap_solids)}"
    cap = cap_solids[0]
    cap.label = f"x62-{prof.name}-pod-clamp-cap"
    cap.color = Color(0.28, 0.30, 0.34, 1.0)
    return cap


def build_snap_landing_skid(hw: DonorHardwareConfig, prof: MaterialVariantProfile) -> Solid:
    """Build one ultralight center-snap + 2x anti-spin peg 12 mm A-frame landing foot (zero external pod claws!).

    Prints flat on its side on Z=0 (100% continuous XY carbon fibers along the twin spring prongs, ~1.3% elastic
    strain, 0% overhangs). Twin 45-deg snap barbs lock strictly inside the Z=0..1.40 mm inverted-dovetail center
    socket (Z_max = +1.35 mm, zero gearbox contact), while twin +/-6.65 mm pegs stop all rotation & rocking.
    """
    skid_h = hw.skid_drop_h_mm              # 12.0 mm ground clearance
    skid_len_x = 3.40                       # 0.12 mm per-side slip clearance inside 3.64 mm pod sockets!
    hoop_t = 1.65                           # Continuous-fiber spring-arch leg & pad wall thickness
    y_sh_out = 8.25                         # Flat pod-seating shoulder outer edge (stays well inside r=10.65 mm pod!)
    y_sh_in = 4.15                          # Clears +/-2.90..3.90 mm center snap socket with generous prong flex room
    y_pad = 5.40                            # 10.8 mm wide flat landing pad at Z = -12.0 mm
    z_tie_bot = -8.25                       # Internal A-frame truss cross-bar & snap prong anchor (L_free = 8.3 mm!)
    z_tie_top = -6.60

    y_neck_half = hw.skid_center_socket_y_neck_mm * 0.5  # 2.90 mm
    y_stem_out = y_neck_half - 0.06                      # 2.84 mm (0.06 mm tight zero-slop fit!)
    y_stem_in = y_stem_out - 1.25                        # 1.59 mm (1.25 mm thick continuous-CF prong, 3.18 mm squeeze gap!)
    y_barb_tip = y_neck_half + 0.44                      # 3.34 mm (+0.44 mm/side positive 45-deg lock inside +/-3.90 mm cone!)
    y_peg_c = hw.skid_antispin_peg_y_mm                  # 6.65 mm
    y_peg_hw = 0.88                                      # 1.76 mm wide peg (0.12 mm/side slip-fit inside 2.00 mm socket!)

    with BuildPart() as bp:
        with BuildSketch(Plane.YZ):
            # 1. Outer A-frame trapezoidal arch silhouette (Z = -12.0 .. 0.0 mm)
            Polygon(
                (-y_sh_out, 0.0),
                (+y_sh_out, 0.0),
                (+y_sh_out, -1.55),
                (+y_pad, -skid_h),
                (-y_pad, -skid_h),
                (-y_sh_out, -1.55),
                align=None,
            )
            # 2. Twin central continuous-fiber snap prongs (Z = -7.20 .. +1.35 mm, strictly below Z=1.40 mm gearbox floor!)
            for s_y in (-1.0, 1.0):
                Polygon(
                    (s_y * y_stem_in, z_tie_bot + 0.40),
                    (s_y * y_stem_out, z_tie_bot + 0.40),
                    (s_y * y_stem_out, 0.44),
                    (s_y * y_barb_tip, 0.94),
                    (s_y * y_barb_tip, 0.99),
                    (s_y * 2.68, 1.35),
                    (s_y * y_stem_in, 1.35),
                    align=None,
                )
            # 3. Twin anti-spin locating pegs at Y = +/-6.65 mm (Z = 0.00 .. +1.30 mm w/ 45-deg self-centering lead-in!)
            for s_y in (-1.0, 1.0):
                yc_p = s_y * y_peg_c
                Polygon(
                    (yc_p - y_peg_hw, -0.30),
                    (yc_p + y_peg_hw, -0.30),
                    (yc_p + y_peg_hw, 1.00),
                    (yc_p + (y_peg_hw - 0.30), 1.30),
                    (yc_p - (y_peg_hw - 0.30), 1.30),
                    (yc_p - y_peg_hw, 1.00),
                    align=None,
                )
        extrude(amount=skid_len_x * 0.5, both=True)

    with BuildPart() as cut_bp:
        with BuildSketch(Plane.YZ) as sk_cut:
            # Lower hollow spring-arch window below truss tie-bar (filleted internal corners!)
            Polygon(
                (-4.20, -skid_h + hoop_t),
                (+4.20, -skid_h + hoop_t),
                (+4.75, z_tie_bot),
                (-4.75, z_tie_bot),
                align=None,
            )
            # Upper open flex bays flanking both central snap prongs (Z = -6.60 .. +0.05 mm)
            for s_y in (-1.0, 1.0):
                Polygon(
                    (s_y * y_stem_out, z_tie_top),
                    (s_y * 5.05, z_tie_top),
                    (s_y * 6.55, -1.65),
                    (s_y * y_sh_in, -1.65),
                    (s_y * y_sh_in, 0.05),
                    (s_y * y_stem_out, 0.05),
                    align=None,
                )
            # Central pinch/squeeze relief bay between the twin snap prongs (|Y| <= 1.59 mm, Z = -6.60 .. +2.0 mm)
            Polygon(
                (-y_stem_in, z_tie_top),
                (+y_stem_in, z_tie_top),
                (+y_stem_in, 2.00),
                (-y_stem_in, 2.00),
                align=None,
            )
            fillet([v for v in sk_cut.vertices() if v.Y < -0.5], radius=0.60)
        extrude(amount=skid_len_x, both=True)

    raw_skid = bp.part - cut_bp.part
    sk_solids = raw_skid.solids().sort_by(SortBy.VOLUME)
    assert len(sk_solids) == 1, f"Expected 1 solid for center-snap landing skid, got {len(sk_solids)}"
    skid = sk_solids[0]
    # Soften outer heel corners of the A-frame landing foot (keeps flat print face & snap barbs/pegs sharp!)
    sk_outer_edges = [
        e for e in skid.edges()
        if e.center().Z < -0.5 and abs(e.center().X) < 0.2 and abs(e.center().Y) > 5.0
    ]
    skid = _safe_fillet(skid, sk_outer_edges, radius=1.20)
    skid.label = f"x62-{prof.name}-landing-skid"
    skid.color = Color(0.22, 0.24, 0.26, 1.0)
    return skid


def _build_phantom_90deg_motor_module(hw: DonorHardwareConfig, prof: MaterialVariantProfile) -> Solid:
    """Caliper-exact 3D B-Rep phantom: .690"x.445" drum + 4x .0875"x.056" tabs + .311"x.086" boss + 3x .044"x.042" pins + .394" motor."""
    z_floor = prof.floor_mm + 0.03
    z_top = prof.floor_mm + 11.303  # exact .445" height above floor!
    z_motor_c = prof.floor_mm + hw.horiz_sleeve_floor_step_mm + 0.04 + hw.horiz_sleeve_nom_od_mm * 0.5
    tab_center_r = hw.gearbox_drum_nom_od_mm * 0.5 + hw.gearbox_side_tab_protrude_mm - hw.gearbox_side_tab_dia_mm * 0.5
    with BuildPart() as bp:
        # 1. .690" (17.526 mm) drum + four .0875" (2.223 mm) peripheral tabs sticking out .056" (1.422 mm)!
        with Locations((0.0, 0.0, z_floor)):
            with BuildSketch(Plane.XY):
                Circle(hw.gearbox_drum_nom_od_mm * 0.5)
                for ang_t in (+26.0, -37.0, +132.0, -132.0):
                    ar = math.radians(ang_t)
                    with Locations((tab_center_r * math.cos(ar), tab_center_r * math.sin(ar))):
                        Circle(hw.gearbox_side_tab_dia_mm * 0.5)
            extrude(amount=z_top - z_floor)
        # 2. .311" (7.899 mm) x .086" (2.184 mm) center boss + three .044" (1.118 mm) x .042" (1.067 mm) stub pins at r=.240"!
        with Locations((0.0, 0.0, z_top)):
            with BuildSketch(Plane.XY):
                Circle(hw.gearbox_top_boss_nom_dia_mm * 0.5)
            extrude(amount=hw.gearbox_top_boss_h_mm)
        for ang_p in hw.gearbox_stub_pin_angles_deg:
            ap = math.radians(ang_p)
            with Locations((hw.gearbox_stub_pin_orbit_r_mm * math.cos(ap), hw.gearbox_stub_pin_orbit_r_mm * math.sin(ap), z_top)):
                with BuildSketch(Plane.XY):
                    Circle(hw.gearbox_stub_pin_nom_dia_mm * 0.5)
                extrude(amount=hw.gearbox_stub_pin_h_mm)
        # 3. .140" (3.556 mm) D-shaft extending .235" (5.969 mm) above .311" boss
        with Locations((0.0, 0.0, z_top + hw.gearbox_top_boss_h_mm)):
            with BuildSketch(Plane.XY):
                Circle(hw.gearbox_shaft_dia_mm * 0.5)
            extrude(amount=5.969)
        # 4. .394" (10.008 mm) horizontal motor housing sleeve reaching 26.8 mm inboard!
        with BuildSketch(Plane.YZ.offset(-26.8)):
            with Locations((0.0, z_motor_c)):
                Circle(hw.horiz_sleeve_nom_od_mm * 0.5)
        extrude(amount=26.8)
    return bp.part


def _build_phantom_gimbal_and_downward_cam(
    hw: DonorHardwareConfig,
    prof: MaterialVariantProfile,
) -> tuple[Solid, Solid]:
    """Caliper-exact 3D B-Rep phantoms: .972" gimbal + Port .375"/.240" stepped pin + Stbd .212"/.130"x.040" white tab, & 8x8 cam."""
    half_w = hw.cam_body_nom_w_mm * 0.5  # 12.3445 mm (.972" / 2)
    r_body = 12.20
    c_bev = 3.5
    with BuildPart() as gim_bp:
        with BuildSketch(Plane.XZ):
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm)):
                Polygon(
                    (-r_body + c_bev, -r_body),
                    (+r_body - c_bev, -r_body),
                    (+r_body, -r_body + c_bev),
                    (+r_body, +r_body - c_bev),
                    (+r_body - c_bev, +r_body),
                    (-r_body + c_bev, +r_body),
                    (-r_body, +r_body - c_bev),
                    (-r_body, -r_body + c_bev),
                    align=None,
                )
        extrude(amount=half_w, both=True)

        # Port (+Y): .375" (9.525 mm) wide collar out to .177" (4.496 mm), plus .240" (6.096 mm) pin out to .254" (6.452 mm)!
        with BuildSketch(Plane.XZ.offset(-half_w)):
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm)):
                Circle(hw.cam_port_wide_nom_dia_mm * 0.5)
        extrude(amount=-hw.cam_port_wide_reach_mm)
        with BuildSketch(Plane.XZ.offset(-half_w)):
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm)):
                Circle(hw.cam_port_pin_nom_dia_mm * 0.5)
        extrude(amount=-hw.cam_port_pin_reach_mm)

        # Starboard (-Y): .212" (5.385 mm) white hub sticking out .130" (3.302 mm) + .130"x.040" tang (.410" over dia = 7.72 mm below center)!
        with BuildSketch(Plane.XZ.offset(half_w)):
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm)):
                Circle(hw.cam_stbd_hub_nom_dia_mm * 0.5)
        extrude(amount=hw.cam_stbd_hub_stickout_mm)

        tang_reach_below_c = hw.cam_stbd_over_dia_mm - hw.cam_stbd_hub_nom_dia_mm * 0.5  # 7.722 mm
        y_tang_c = hw.cam_stbd_rect_slot_center_y_mm
        with BuildSketch(Plane.XZ.offset(-y_tang_c)):
            with Locations((hw.cam_nose_x_mm, hw.cam_pivot_z_mm - tang_reach_below_c * 0.5)):
                Rectangle(hw.cam_stbd_tang_nom_w_mm, tang_reach_below_c)
        extrude(amount=hw.cam_stbd_tang_nom_t_mm * 0.5, both=True)

    # 2. Second Downward-Looking 8.0 x 8.0 x 3.3 mm Square CMOS Camera + .225" (5.72 mm) lens barrel
    with BuildPart() as dc_bp:
        with Locations((hw.down_cam_x_mm, 0.0, prof.floor_mm + 0.05)):
            with BuildSketch(Plane.XY):
                Rectangle(8.05, 8.05)
            extrude(amount=3.30)
        with Locations((hw.down_cam_x_mm, 0.0, -0.2)):
            with BuildSketch(Plane.XY):
                Circle(2.85)
            extrude(amount=prof.floor_mm + 0.5)

    return gim_bp.part, dc_bp.part


def _build_phantom_dual_pcbs(hw: DonorHardwareConfig) -> tuple[Solid, Solid]:
    """Caliper-exact 3D B-Rep phantoms of (1) .711"x1.102"x.040" camera board (+ underside ZIFs, full-width ribbon & wires) & (2) FC board."""
    # 1. Lower Camera Board (XR872AT):
    #    - Bare .040" (1.016 mm) PCB at Z = cam_pcb_shelf_z_mm (5.15 mm)
    #    - Full-board-width (17.80 mm!) front underside 24-pin white ZIF connector + 17.40 mm wide golden ribbon through bulkhead!
    #    - Rear underside white ZIF connector + downward-cam ribbon envelope (15.0 mm wide x 3.60 mm below PCB!)
    #    - Top-side QFN/SOIC, rear-Starboard u.FL coax plug, Starboard-aft SMD crystal, & Port front/rear soldered wire bundles!
    z_cs = hw.cam_pcb_shelf_z_mm
    x_cb_lo = hw.cam_pcb_center_x_mm - hw.cam_pcb_len_x_mm * 0.5
    x_cb_hi = hw.cam_pcb_center_x_mm + hw.cam_pcb_len_x_mm * 0.5
    with BuildPart() as cam_bp:
        with Locations((hw.cam_pcb_center_x_mm, 0.0, z_cs + 0.03)):
            with BuildSketch(Plane.XY):
                Rectangle(hw.cam_pcb_len_x_mm, hw.cam_pcb_wid_y_mm)
            extrude(amount=hw.cam_pcb_thick_mm)
        # Underside full-board-width (17.80 mm!) front 24-pin white ZIF connector (3.65 mm deep below PCB = full .184"-.040"=.144"!)
        with Locations((x_cb_hi - 2.30, 0.0, z_cs - 3.65)):
            with BuildSketch(Plane.XY):
                Rectangle(4.60, 17.80)
            extrude(amount=3.68)
        # Full-board-width (17.40 mm!) golden 24-pin front camera ribbon cable exiting forward all the way through front bulkhead!
        with Locations((0.5 * (x_cb_hi + hw.hull_x_max_mm + 2.0), 0.0, z_cs - 3.00)):
            with BuildSketch(Plane.XY):
                Rectangle((hw.hull_x_max_mm + 2.0) - x_cb_hi, 17.40)
            extrude(amount=2.60)
        # Underside rear white ZIF connector + ribbon envelope (15.60 mm wide x 3.65 mm deep below PCB!)
        with Locations((x_cb_lo + 1.10, 0.0, z_cs - 3.65)):
            with BuildSketch(Plane.XY):
                Rectangle(6.00, 15.60)
            extrude(amount=3.68)
        # Central underside SMD components keep-out (15.80 mm wide between the 4 mid-side pedestals, 3.65 mm deep below PCB!)
        with Locations((hw.cam_pcb_center_x_mm, 0.0, z_cs - 3.65)):
            with BuildSketch(Plane.XY):
                Rectangle(hw.cam_pcb_len_x_mm, 15.80)
            extrude(amount=3.68)
        # Top-side QFN/SOIC central component keep-out
        with Locations((hw.cam_pcb_center_x_mm, 0.0, z_cs + hw.cam_pcb_thick_mm)):
            with BuildSketch(Plane.XY):
                Rectangle(hw.cam_pcb_len_x_mm - 2.4, hw.cam_pcb_wid_y_mm - 3.2)
            extrude(amount=2.20)
        # Mated u.FL coaxial plug envelope at rear-starboard corner (3.50 mm tall above camera PCB!)
        with Locations((hw.cam_pcb_center_x_mm - 11.25, -6.8, z_cs + hw.cam_pcb_thick_mm)):
            with BuildSketch(Plane.XY):
                Rectangle(4.8, 4.2)
            extrude(amount=3.50)
        # Starboard-aft SMD metal crystal oscillator keep-out (photo-verified at X=-2.0..+2.5, Y=-9.0..-5.5!)
        with Locations((hw.cam_pcb_center_x_mm - 4.25, -7.25, z_cs + hw.cam_pcb_thick_mm)):
            with BuildSketch(Plane.XY):
                Rectangle(4.8, 3.5)
            extrude(amount=2.20)
        # Port (+Y) soldered wire bundles: front 5V-CAM wires (X=+9.8..+17.2) & rear UART/power wires (X=-9.4..-4.2)!
        for x_w_lo, x_w_hi in ((9.80, 17.20), (-9.40, -4.20)):
            with Locations((0.5 * (x_w_lo + x_w_hi), 7.70, z_cs + hw.cam_pcb_thick_mm + 0.02)):
                with BuildSketch(Plane.XY):
                    Rectangle(x_w_hi - x_w_lo, 2.60)
                extrude(amount=2.60)

    # 2. Upper Motor Controller Board (XQ-LS-X68RX) w/ 8x .063" (1.60 mm) holes + central .409" component keep-out
    with BuildPart() as fc_add:
        with Locations((hw.fc_pcb_center_x_mm, 0.0, hw.fc_pcb_shelf_z_mm + 0.03)):
            with BuildSketch(Plane.XY):
                Rectangle(hw.fc_pcb_len_x_mm, hw.fc_pcb_wid_y_mm)
            extrude(amount=hw.fc_pcb_thick_mm)
        with Locations((hw.fc_pcb_center_x_mm, 0.0, hw.fc_pcb_shelf_z_mm + hw.fc_pcb_thick_mm)):
            with BuildSketch(Plane.XY):
                Rectangle(hw.fc_pcb_len_x_mm - 4.0, hw.fc_pcb_wid_y_mm - 7.5)
            extrude(amount=hw.fc_pcb_max_h_mm - hw.fc_pcb_thick_mm)
    with BuildPart() as fc_holes:
        for dx_h, dy_h in hw.fc_pcb_hole_offsets_mm:
            with Locations((hw.fc_pcb_center_x_mm + dx_h, dy_h, hw.fc_pcb_shelf_z_mm - 0.5)):
                with BuildSketch(Plane.XY):
                    Circle(hw.fc_pcb_hole_dia_mm * 0.5)
                extrude(amount=4.0)

    return cam_bp.part, (fc_add.part - fc_holes.part)


def compute_arm_stiffness_and_verify(
    frame: Solid,
    deck: Solid,
    caps_asm: list[Solid],
    gimbal_keepers_asm: list[Solid],
    hw: DonorHardwareConfig,
    prof: MaterialVariantProfile,
) -> dict[str, Any]:
    """Run strict OpenCASCADE B-Rep symmetry, 720 motor module, rectangular-slot gimbal, belly cam & stiffness checks."""
    # --- 1. 4-QUADRANT PORT/STARBOARD ARM MIRROR SYMMETRY ASSERTION (|Y| > 22.0 mm tests all 4 arms!) ---
    with BuildPart() as q_fl:
        with Locations((55.0, 68.0, 10.0)):
            Box(112.0, 92.0, 34.0)
    with BuildPart() as q_fr:
        with Locations((55.0, -68.0, 10.0)):
            Box(112.0, 92.0, 34.0)
    with BuildPart() as q_rl:
        with Locations((-55.0, 68.0, 10.0)):
            Box(112.0, 92.0, 34.0)
    with BuildPart() as q_rr:
        with Locations((-55.0, -68.0, 10.0)):
            Box(112.0, 92.0, 34.0)
    vol_fl = (frame & q_fl.part).volume
    vol_fr = (frame & q_fr.part).volume
    vol_rl = (frame & q_rl.part).volume
    vol_rr = (frame & q_rr.part).volume
    front_asym_mm3 = abs(vol_fl - vol_fr)
    rear_asym_mm3 = abs(vol_rl - vol_rr)
    assert front_asym_mm3 < 0.25, f"ASYMMETRIC FRONT ARM! FL={vol_fl:.2f} vs FR={vol_fr:.2f} mm^3"
    assert rear_asym_mm3 < 0.25, f"ASYMMETRIC REAR ARM! RL={vol_rl:.2f} vs RR={vol_rr:.2f} mm^3"

    # --- 2. FACTORY 90-DEGREE 720 MOTOR + 16.64MM DRUM (+ LUGS) FIT ASSERTION (All 4 Arms & Center-Snap Feet!) ---
    phantom_local = _build_phantom_90deg_motor_module(hw, prof)
    for idx, arm in enumerate(hw.arm_specs):
        ph = phantom_local.rotate(Axis.Z, arm.angle_deg).translate((arm.prop_x_mm, arm.prop_y_mm, 0.0))
        v_f = (ph & frame).volume
        v_c = (ph & caps_asm[idx]).volume
        assert v_f < 1e-3, f"90-deg 720 motor module collides with arm {arm.name} cradle! vol={v_f:.4f} mm^3"
        assert v_c < 1e-3, f"90-deg 720 motor module collides with clamp ring {idx + 1}! vol={v_c:.4f} mm^3"

    # --- 3. GIMBAL (+ PORT BARREL + STARBOARD WHITE RECTANGULAR TANG) & 8x8 DOWNWARD CAM FIT ASSERTIONS ---
    gimbal_phantom, down_cam_phantom = _build_phantom_gimbal_and_downward_cam(hw, prof)
    assert (gimbal_phantom & frame).volume < 1e-3, (
        f"Gimbal / Port barrel / Stbd white tang collides with frame! vol={(gimbal_phantom & frame).volume:.4f}"
    )
    assert (gimbal_phantom & deck).volume < 1e-3, "Gimbal collides with 18650 dorsal deck!"
    for gk in gimbal_keepers_asm:
        assert (gimbal_phantom & gk).volume < 1e-3, f"Gimbal trunnion collides with keeper cap {gk.label}!"

    assert (down_cam_phantom & frame).volume < 1e-3, (
        f"8x8 mm downward CMOS camera collides with belly bezel pocket! vol={(down_cam_phantom & frame).volume:.4f}"
    )

    # --- 3b. STACKED DUAL PCBS (.711"x1.102" CAMERA BOARD & .990"x1.940" FC BOARD w/ 8x .063" HOLES) FIT ASSERTIONS ---
    cam_pcb_ph, fc_pcb_ph = _build_phantom_dual_pcbs(hw)
    isec_cam_f = cam_pcb_ph & frame
    assert isec_cam_f is None or isec_cam_f.volume < 1e-3, (
        f"Lower camera PCB (.711x1.102 in) collides with stand-up snaps/frame! vol={0.0 if isec_cam_f is None else isec_cam_f.volume:.4f}"
    )
    isec_fc_f = fc_pcb_ph & frame
    assert isec_fc_f is None or isec_fc_f.volume < 1e-3, (
        f"Upper motor controller PCB (.990x1.940 in w/ 8x .063 holes) collides with snaps/pins/frame! vol={0.0 if isec_fc_f is None else isec_fc_f.volume:.4f}"
    )
    isec_fc_d = fc_pcb_ph & deck
    assert isec_fc_d is None or isec_fc_d.volume < 1e-3, (
        f"Upper motor controller PCB (.409 in height) collides with dorsal 18650 deck! vol={0.0 if isec_fc_d is None else isec_fc_d.volume:.4f}"
    )
    isec_pcbs = cam_pcb_ph & fc_pcb_ph
    assert isec_pcbs is None or isec_pcbs.volume < 1e-3, "Lower camera PCB and upper FC PCB envelopes collide!"

    # Vertical open-sky drop-in column straight above the camera board's rear u.FL SMT antenna connector!
    with BuildPart() as ufl_sky_bp:
        with Locations((hw.cam_pcb_center_x_mm - 11.25, 0.0, hw.cam_pcb_shelf_z_mm + hw.cam_pcb_thick_mm)):
            with BuildSketch(Plane.XY):
                Rectangle(5.5, hw.cam_pcb_wid_y_mm)
            extrude(amount=20.0)
    isec_ufl_sky = ufl_sky_bp.part & frame
    assert isec_ufl_sky is None or isec_ufl_sky.volume < 1e-3, (
        f"Upper frame ledges overhang rear u.FL zone of camera board! vol={0.0 if isec_ufl_sky is None else isec_ufl_sky.volume:.4f}"
    )

    # Side wire-gutter & unobstructed rear-arm wire exit clearance assertion (|Y| = 14.3 .. 18.7, X = -28.0 .. +28.0, Z = 1.5 .. 9.0)
    for s_g in (-1.0, 1.0):
        with BuildPart() as gutter_bp:
            with Locations((0.0, s_g * 16.50, prof.floor_mm + 0.15)):
                with BuildSketch(Plane.XY):
                    Rectangle(54.0, 4.20)
                extrude(amount=7.50)
        isec_gut = gutter_bp.part & frame
        assert isec_gut is None or isec_gut.volume < 1e-3, (
            f"Internal bay side wire gutter obstructed on side {s_g:+.0f}! vol={0.0 if isec_gut is None else isec_gut.volume:.4f}"
        )

    # --- 4. OPEN-FRONT & OPEN-BOTTOM CAMERA FOV CORRIDOR ZERO-OBSTRUCTION ASSERTION ---
    fov_x_lo = hw.hull_x_max_mm + 0.15
    fov_x_hi = 96.0
    with BuildPart() as fov_bp:
        with Locations(((fov_x_lo + fov_x_hi) * 0.5, 0.0, 8.0)):
            Box(fov_x_hi - fov_x_lo, hw.cam_ear_inner_gap_mm - 2.2, 46.0)
    fov_box = fov_bp.part
    assert (fov_box & frame).volume < 1e-3, "Camera open-front/bottom FOV corridor blocked by frame!"
    assert (fov_box & deck).volume < 1e-3, "Camera open-front/bottom FOV corridor blocked by deck!"

    # --- 5. Locked 1x 18650 Cell & Stock X62 Propeller Disc Clearance Assertions ---
    z_deck = _arm_z_deck(hw, prof)
    z_cell_c = z_deck + prof.dorsal_deck_base_mm + hw.cell_18650_bore_dia_mm * 0.5
    with BuildPart() as cell_bp:
        with BuildSketch(Plane.YZ.offset(hw.cell_cg_x_offset_mm - hw.cell_18650_len_mm * 0.5)):
            with Locations((0.0, z_cell_c)):
                Circle(hw.cell_18650_dia_mm * 0.5)
        extrude(amount=hw.cell_18650_len_mm)
    cell_solid = cell_bp.part
    assert (cell_solid & frame).volume < 1e-4, "18650 cell intersects unibody frame!"
    assert (cell_solid & deck).volume < 1e-4, "18650 cell intersects dorsal deck!"

    prop_z = _pod_top_z(hw, prof) + hw.pod_clamp_cap_thickness_mm + 4.0
    prop_r = hw.max_prop_dia_mm * 0.5
    min_adj_tip_clear = min(
        math.hypot(x2 - x1, y2 - y1) - hw.max_prop_dia_mm
        for i, (x1, y1) in enumerate(hw.prop_xy_coords)
        for j, (x2, y2) in enumerate(hw.prop_xy_coords)
        if i < j
    )
    assert min_adj_tip_clear > 25.0, f"Adjacent prop tip clearance too small: {min_adj_tip_clear:.2f} mm"

    for px, py in hw.prop_xy_coords:
        with BuildPart() as prop_bp:
            with Locations((px, py, prop_z)):
                with BuildSketch(Plane.XY):
                    Circle(prop_r)
                extrude(amount=3.0)
        prop_disc = prop_bp.part
        assert (prop_disc & cell_solid).volume < 1e-4, "Prop disc intersects 18650 cell!"
        assert (prop_disc & deck).volume < 1e-4, "Prop disc intersects dorsal deck!"
        assert (prop_disc & gimbal_phantom).volume < 1e-4, "Prop disc intersects gimbal!"

    min_prop_to_cell_xy = min(
        math.hypot(
            max(0.0, abs(px - hw.cell_cg_x_offset_mm) - hw.cell_18650_len_mm * 0.5),
            max(0.0, abs(py) - hw.cell_18650_dia_mm * 0.5),
        ) - prop_r
        for px, py in hw.prop_xy_coords
    )

    # --- 6. Multi-Station Arm Wall Continuity (Front & Rear Hollow Spans) & Mid-Span Stiffness ---
    min_section_area = 1e9
    front_arm = hw.arm_specs[0]
    rear_arm = hw.arm_specs[1]
    for arm_chk in (front_arm, rear_arm):
        frame_local = frame.translate((-arm_chk.root_x_mm, -arm_chk.root_y_mm, 0.0)).rotate(Axis.Z, -arm_chk.angle_deg)
        u_max_free = arm_chk.span_mm - 43.0
        stations = [13.0 + (u_max_free - 13.0) * (k / 5.0) for k in range(6)]
        for u_chk in stations:
            sec_f = [
                f for f in frame_local.intersect(Plane.YZ.offset(u_chk)).faces()
                if abs(f.center().Y) < 9.5
            ]
            assert len(sec_f) == 1, (
                f"ARM WALL GAP DETECTED on {arm_chk.name} at u={u_chk:.1f} mm! Got {len(sec_f)} faces!"
            )
            min_section_area = min(min_section_area, sec_f[0].area)

    fl_local = frame.translate((-front_arm.root_x_mm, -front_arm.root_y_mm, 0.0)).rotate(Axis.Z, -front_arm.angle_deg)
    u_mid = 0.5 * (13.0 + front_arm.span_mm - 43.0)
    section_faces = [
        f for f in fl_local.intersect(Plane.YZ.offset(u_mid)).faces()
        if abs(f.center().Y) < 9.5
    ]
    total_area = sum(f.area for f in section_faces)
    y_bar = sum(f.area * f.center().Y for f in section_faces) / total_area
    z_bar = sum(f.area * f.center().Z for f in section_faces) / total_area
    t_slab = 1.0
    i_bend_mm4 = 0.0
    i_lat_mm4 = 0.0
    for f in section_faces:
        slab = extrude(f, amount=t_slab)
        moi = slab.matrix_of_inertia
        i_yy_local = max(0.0, float(moi[1][1]) - (f.area * (t_slab ** 3) / 12.0))
        i_zz_local = max(0.0, float(moi[2][2]) - (f.area * (t_slab ** 3) / 12.0))
        dz = f.center().Z - z_bar
        dy = f.center().Y - y_bar
        i_bend_mm4 += i_yy_local + f.area * (dz ** 2)
        i_lat_mm4 += i_zz_local + f.area * (dy ** 2)
    j_polar_mm4 = i_bend_mm4 + i_lat_mm4

    l_eff_mm = front_arm.span_mm - 7.0
    e_mpa = prof.youngs_modulus_mpa
    delta_mm = (1.0 * (l_eff_mm ** 3)) / (3.0 * e_mpa * i_bend_mm4)
    stiffness_n_per_mm = (3.0 * e_mpa * i_bend_mm4) / (l_eff_mm ** 3)

    bb = frame.bounding_box()
    x_span = bb.max.X - bb.min.X
    y_span = bb.max.Y - bb.min.Y
    z_span = bb.max.Z - bb.min.Z
    assert x_span <= 245.0 and y_span <= 245.0, f"Frame exceeds P1S 256 mm bed: {x_span:.1f}x{y_span:.1f}"
    assert abs(bb.min.Z) < 1e-3, f"Frame bottom is not coplanar at Z=0: min.Z={bb.min.Z:.4f}"

    return {
        "revision": "rev13-superlight-aero-thin-hull-integrated-belly-cam-snaps",
        "locked_battery": hw.locked_battery_config,
        "fastener_architecture": "100% tool-free plastic snap-fit + integrated XY downward-cam snap bezel (Fix A) + fused 9.5 mm front stops + cutaway 18650 deck",
        "variant": prof.name,
        "material": prof.material_label,
        "taper_gimbal_fork_struts": hw.taper_gimbal_fork_struts,
        "down_cam_integrated_snaps": hw.down_cam_integrated_snaps,
        "motor_mount_architecture": {
            "type": "Caliper-exact .690x.445 in drum (+ 4x .0875x.056 in tabs) + .394 in motor + 3x .044 in top stub-pin indexing snap-cap",
            "drum_bore_dia_mm": hw.gearbox_drum_bore_dia_mm,
            "drum_smooth_outer_dia_mm": round(2.0 * hw.pod_drum_smooth_od_r_mm, 2),
            "drum_pocket_depth_mm": hw.gearbox_drum_height_mm,
            "side_tab_relief_x4_dia_protrude_mm": [round(hw.gearbox_side_tab_dia_mm, 3), round(hw.gearbox_side_tab_protrude_mm, 3)],
            "top_boss_clear_hole_dia_mm": hw.gearbox_top_collar_clear_dia_mm,
            "top_stub_pin_holes_x3_orbit_r_dia_mm": [round(hw.gearbox_stub_pin_orbit_r_mm, 3), hw.gearbox_stub_pin_hole_dia_mm],
            "top_stub_pin_angles_from_motor_deg": [90.0, 180.0, 270.0],
            "horiz_sleeve_channel_w_mm": hw.horiz_sleeve_bore_w_mm,
            "horiz_sleeve_inboard_len_mm": hw.horiz_sleeve_inboard_len_mm,
            "phantom_caliper_motor_module_fit_verified": True,
        },
        "dual_pcb_avionics_bay_architecture": {
            "bay_clear_depth_mm": hw.fc_deck_clear_h_mm,
            "cam_pcb_lxwxh_mm": [round(hw.cam_pcb_len_x_mm, 2), round(hw.cam_pcb_wid_y_mm, 2), round(hw.cam_pcb_max_h_mm, 2)],
            "cam_pcb_shelf_z_mm": hw.cam_pcb_shelf_z_mm,
            "fc_pcb_lxwxh_mm": [round(hw.fc_pcb_len_x_mm, 2), round(hw.fc_pcb_wid_y_mm, 2), round(hw.fc_pcb_max_h_mm, 2)],
            "fc_pcb_shelf_z_mm": hw.fc_pcb_shelf_z_mm,
            "fc_pcb_locating_pins_count": len(hw.fc_pcb_hole_offsets_mm),
            "phantom_dual_pcbs_fit_verified": True,
        },
        "gimbal_and_downward_cam_architecture": {
            "gimbal_clear_inner_gap_mm": hw.cam_ear_inner_gap_mm,
            "gimbal_pivot_xz_mm": [hw.cam_nose_x_mm, hw.cam_pivot_z_mm],
            "port_stepped_saddle_dias_mm": [hw.cam_port_wide_saddle_dia_mm, hw.cam_port_pin_saddle_dia_mm],
            "starboard_hub_and_rect_tang_slot_mm": [
                hw.cam_stbd_hub_recess_dia_mm,
                hw.cam_stbd_rect_slot_len_x_mm,
                hw.cam_stbd_rect_slot_wid_y_mm,
            ],
            "downward_cam_square_pocket_mm": [hw.down_cam_pocket_sq_mm, hw.down_cam_pocket_sq_mm],
            "downward_cam_lens_hole_dia_mm": hw.down_cam_lens_dia_mm,
            "phantom_gimbal_and_belly_cam_verified": True,
        },
        "stock_x62_rotor_layout_mm": {
            "front_prop_xy": [hw.front_prop_x_mm, hw.front_prop_y_mm],
            "rear_prop_xy": [-hw.rear_prop_x_mm * -1.0, hw.rear_prop_y_mm],
            "front_lateral_span_mm": round(2.0 * hw.front_prop_y_mm, 1),
            "rear_lateral_span_mm": round(2.0 * hw.rear_prop_y_mm, 1),
            "fore_aft_pitch_mm": round(hw.front_prop_x_mm - hw.rear_prop_x_mm, 1),
            "diagonal_wheelbase_mm": round(hw.wheelbase_diag_mm, 2),
        },
        "frame_bbox_mm": [round(x_span, 2), round(y_span, 2), round(z_span, 2)],
        "fits_p1s_256mm_bed": True,
        "port_starboard_arm_symmetry_diff_mm3": round(max(front_asym_mm3, rear_asym_mm3), 4),
        "open_front_camera_fov_unobstructed": True,
        "arm_closed_single_face_front_and_rear": True,
        "min_arm_section_area_mm2": round(min_section_area, 2),
        "min_adj_prop_tip_clearance_mm": round(min_adj_tip_clear, 2),
        "min_prop_to_18650_clearance_mm": round(min_prop_to_cell_xy, 2),
        "arm_midspan_area_mm2": round(total_area, 2),
        "arm_midspan_I_bend_mm4": round(i_bend_mm4, 2),
        "arm_midspan_I_lat_mm4": round(i_lat_mm4, 2),
        "arm_midspan_J_polar_mm4": round(j_polar_mm4, 2),
        "arm_bending_EI_N_mm2": round(e_mpa * i_bend_mm4, 1),
        "arm_cantilever_stiffness_N_per_mm": round(stiffness_n_per_mm, 2),
        "arm_tip_deflection_at_1N_mm": round(delta_mm, 4),
        "clearance_assertions_passed": True,
    }


def generate_unified_x62_package(
    hw: DonorHardwareConfig,
    prof: MaterialVariantProfile,
    out_dir: Path,
    export_alternate_battery_decks: bool = False,
) -> tuple[Compound, dict[str, Any], list[tuple[str, Solid]]]:
    """Build, verify, and export the single unified Open-X62 STEP + watertight STLs (`stl/open-x62-*.stl`).

    Returns `(assembly_compound, metrics_dict, plate_named_solids)` where `plate_named_solids` are the 12
    individually oriented `Z = 0` Bambu Lab P1S build-plate solids ready for multi-object `.3mf` packaging.
    """
    stl_dir = out_dir / "stl"
    stl_dir.mkdir(parents=True, exist_ok=True)

    frame = build_unibody_frame(hw, prof)
    frame.label = "open-x62-unibody-frame"
    deck_asm = build_18650_dorsal_deck(hw, prof, assembled_pose=True)
    deck_asm.label = "open-x62-18650-dorsal-deck"
    deck_flat = build_18650_dorsal_deck(hw, prof, assembled_pose=False)
    deck_flat.label = "open-x62-18650-dorsal-deck"
    cap_local = build_gear_cap(hw, prof)
    skid_local = build_snap_landing_skid(hw, prof)
    gk_port_local = build_gimbal_keeper_cap(hw, prof, is_port=True)
    gk_stbd_local = build_gimbal_keeper_cap(hw, prof, is_port=False)
    dc_retainer_local = build_downward_cam_retainer(hw)

    pod_top = _pod_top_z(hw, prof)
    port_ear_yc = hw.cam_ear_inner_gap_mm * 0.5 + hw.cam_port_ear_thickness_mm * 0.5
    stbd_ear_yc = -(hw.cam_ear_inner_gap_mm * 0.5 + hw.cam_stbd_ear_thickness_mm * 0.5)
    caps_asm = []
    skids_asm = []
    for idx, arm in enumerate(hw.arm_specs):
        c = cap_local.rotate(Axis.Z, arm.angle_deg).translate((arm.prop_x_mm, arm.prop_y_mm, pod_top))
        c.label = f"pod-clamp-cap-{idx + 1}"
        caps_asm.append(c)

        sk = skid_local.rotate(Axis.Z, arm.angle_deg).translate((arm.prop_x_mm, arm.prop_y_mm, 0.0))
        sk.label = f"landing-skid-{idx + 1}"
        skids_asm.append(sk)

    gk_port_asm = gk_port_local.translate((hw.cam_nose_x_mm, port_ear_yc, hw.cam_pivot_z_mm))
    gk_port_asm.label = "gimbal-keeper-port"
    gk_stbd_asm = gk_stbd_local.translate((hw.cam_nose_x_mm, stbd_ear_yc, hw.cam_pivot_z_mm))
    gk_stbd_asm.label = "gimbal-keeper-stbd"
    gimbal_keepers_asm = [gk_port_asm, gk_stbd_asm]

    dc_ret_asm = dc_retainer_local.translate(
        (hw.down_cam_x_mm, 0.0, prof.floor_mm + hw.down_cam_wall_h_mm)
    )
    dc_ret_asm.label = "downward-cam-retainer"

    metrics = compute_arm_stiffness_and_verify(
        frame, deck_asm, caps_asm, gimbal_keepers_asm, hw, prof
    )
    metrics["model_architecture"] = "unified-single-geometry-multi-filament-3mf"
    metrics["revision"] = "open-x62-unified-rev14-smooth-pods-filleted-watertight"

    phantom_motor_local = _build_phantom_90deg_motor_module(hw, prof)
    for idx, arm in enumerate(hw.arm_specs):
        ph_m = phantom_motor_local.rotate(Axis.Z, arm.angle_deg).translate((arm.prop_x_mm, arm.prop_y_mm, 0.0))
        isec_sk_m = ph_m & skids_asm[idx]
        assert isec_sk_m is None or isec_sk_m.volume < 1e-4, (
            f"Center-snap landing foot {idx + 1} collides with gearbox bottom! vol={0.0 if isec_sk_m is None else isec_sk_m.volume:.4f}"
        )
        isec_sk_f = frame & skids_asm[idx]
        assert isec_sk_f is None or isec_sk_f.volume < 1e-4, (
            f"Center-snap landing foot {idx + 1} collides with motor pod floor! vol={0.0 if isec_sk_f is None else isec_sk_f.volume:.4f}"
        )

    assembly_solids = [frame, deck_asm, *caps_asm, *gimbal_keepers_asm, *skids_asm]
    assembly = Compound(children=assembly_solids, label="open-x62-assembly")
    export_step(assembly, str(out_dir / "open-x62-assembly.step"))

    _export_watertight_stl(frame, stl_dir / "open-x62-unibody-frame.stl", tolerance=0.015, angular_tolerance=0.1)
    _export_watertight_stl(deck_flat, stl_dir / "open-x62-18650-dorsal-deck.stl", tolerance=0.015, angular_tolerance=0.1)

    caps_plate = []
    skids_plate = []
    sk_rot = skid_local.rotate(Axis.Y, -90.0)
    sk_flat_proto = sk_rot.translate((0.0, 0.0, -sk_rot.bounding_box().min.Z))
    assert abs(sk_flat_proto.bounding_box().min.Z) < 1e-3, f"Hoop skid not flat on Z=0: {sk_flat_proto.bounding_box().min.Z:.4f}"
    for i in range(4):
        caps_plate.append(cap_local.rotate(Axis.Z, 90.0).translate((i * 23.0 - 34.5, 0.0, 0.0)))
        skids_plate.append(sk_flat_proto.translate((i * 21.0 - 31.5, 0.0, 0.0)))

    gk_port_flat = gk_port_local.rotate(Axis.X, -90.0).translate((-13.0, 0.0, hw.cam_port_ear_thickness_mm * 0.5))
    gk_stbd_flat = gk_stbd_local.rotate(Axis.X, +90.0).translate((+13.0, 0.0, hw.cam_stbd_ear_thickness_mm * 0.5))
    _export_watertight_stl(
        Compound(children=[gk_port_flat, gk_stbd_flat]),
        stl_dir / "open-x62-gimbal-retainer-caps-x2.stl",
        tolerance=0.015,
    )
    _export_watertight_stl(Compound(children=caps_plate), stl_dir / "open-x62-90deg-pod-clamp-caps-x4.stl", tolerance=0.015)
    _export_watertight_stl(Compound(children=skids_plate), stl_dir / "open-x62-snap-landing-skids-x4.stl", tolerance=0.015)

    deck_rot = deck_flat.rotate(Axis.Z, 90.0).moved(Location((-108.5, -35.0, 0.0)))
    cap_rot_centered = cap_local.rotate(Axis.Z, 90.0).translate((0.0, 15.0, 0.0))
    caps_col = [
        cap_rot_centered.moved(Location((83.5, -28.0, 0.0))),
        cap_rot_centered.moved(Location((83.5, +28.0, 0.0))),
        cap_rot_centered.moved(Location((105.5, -28.0, 0.0))),
        cap_rot_centered.moved(Location((105.5, +28.0, 0.0))),
    ]
    skids_col = [
        sk_flat_proto.rotate(Axis.Z, 90.0).moved(Location((-108.5, 8.0 + i * 19.0, 0.0)))
        for i in range(4)
    ]
    keepers_col = [
        gk_port_local.rotate(Axis.X, -90.0).translate((0.0, 0.0, hw.cam_port_ear_thickness_mm * 0.5)).moved(Location((83.5, -64.0, 0.0))),
        gk_stbd_local.rotate(Axis.X, +90.0).translate((0.0, 0.0, hw.cam_stbd_ear_thickness_mm * 0.5)).moved(Location((106.5, -64.0, 0.0))),
    ]
    named_plate_parts: list[tuple[str, Solid]] = [
        ("open-x62-unibody-frame", frame.moved(Location())),
        ("open-x62-18650-dorsal-deck", deck_rot),
        ("pod-clamp-cap-1", caps_col[0]),
        ("pod-clamp-cap-2", caps_col[1]),
        ("pod-clamp-cap-3", caps_col[2]),
        ("pod-clamp-cap-4", caps_col[3]),
        ("landing-skid-1", skids_col[0]),
        ("landing-skid-2", skids_col[1]),
        ("landing-skid-3", skids_col[2]),
        ("landing-skid-4", skids_col[3]),
        ("gimbal-keeper-port", keepers_col[0]),
        ("gimbal-keeper-stbd", keepers_col[1]),
    ]
    BRepTools.Clean_s(frame.wrapped)
    full_plate_parts = [s for _, s in named_plate_parts]
    for idx_a in range(len(full_plate_parts)):
        bb_a = full_plate_parts[idx_a].bounding_box()
        for idx_b in range(idx_a + 1, len(full_plate_parts)):
            bb_b = full_plate_parts[idx_b].bounding_box()
            if (
                bb_a.max.X > bb_b.min.X and bb_b.max.X > bb_a.min.X
                and bb_a.max.Y > bb_b.min.Y and bb_b.max.Y > bb_a.min.Y
                and bb_a.max.Z > bb_b.min.Z and bb_b.max.Z > bb_a.min.Z
            ):
                isec = full_plate_parts[idx_a] & full_plate_parts[idx_b]
                ov = 0.0 if isec is None else isec.volume
                assert ov < 1e-4, f"Full plate overlap between part {idx_a} and {idx_b}: {ov:.4f} mm^3"
    full_plate_cmp = Compound(children=full_plate_parts)
    fp_bb = full_plate_cmp.bounding_box()
    fp_x = fp_bb.max.X - fp_bb.min.X
    fp_y = fp_bb.max.Y - fp_bb.min.Y
    assert abs(fp_bb.min.Z) < 1e-3, f"Full P1S plate not coplanar on Z=0: min.Z={fp_bb.min.Z:.4f}"
    assert fp_x <= 252.0 and fp_y <= 252.0, f"Full P1S plate {fp_x:.1f}x{fp_y:.1f} exceeds 256x256 mm!"

    # Center all 12 plate parts around XY = (0, 0) so they map directly to (128 + x, 128 + y) on P1S!
    cx_plate = 0.5 * (fp_bb.min.X + fp_bb.max.X)
    cy_plate = 0.5 * (fp_bb.min.Y + fp_bb.max.Y)
    centered_named_parts: list[tuple[str, Solid]] = [
        (nm, s.translate((-cx_plate, -cy_plate, 0.0))) for nm, s in named_plate_parts
    ]
    centered_cmp = Compound(children=[s for _, s in centered_named_parts])
    _export_watertight_stl(centered_cmp, stl_dir / "open-x62-full-plate-p1s.stl", tolerance=0.015)
    metrics["full_plate_p1s_bbox_mm"] = [round(fp_x, 2), round(fp_y, 2), round(fp_bb.max.Z - fp_bb.min.Z, 2)]

    # Export all 7 alternate/study snap-fit battery decks when requested (clean cached mesh first before booleans!)
    if export_alternate_battery_decks:
        BRepTools.Clean_s(frame.wrapped)
        deck_stl_dir = stl_dir / "battery-decks"
        deck_stl_dir.mkdir(parents=True, exist_ok=True)
        battery_deck_specs = (
            ("open-x62-deck-1x-14x50.stl", 14.5, 50.5, 1, None),
            ("open-x62-deck-1x-18x65.stl", 18.5, 65.2, 1, None),
            ("open-x62-deck-1x-21x70.stl", 21.3, 70.2, 1, -8.5),
            ("open-x62-deck-1x-22x65.stl", 22.5, 65.2, 1, None),
            ("open-x62-deck-2x-14x50.stl", 14.5, 50.5, 2, None),
            ("open-x62-deck-2x-16x34.stl", 16.5, 34.2, 2, None),
            ("open-x62-deck-2x-18x65.stl", 18.5, 65.2, 2, None),
        )
        for b_fname, b_dia, b_len, b_n, b_cgx in battery_deck_specs:
            b_asm = build_custom_battery_dorsal_deck(
                hw, prof, cell_dia_mm=b_dia, cell_len_mm=b_len, n_cells_side_by_side=b_n, assembled_pose=True, cg_x_offset_mm=b_cgx
            )
            isec_bf = b_asm & frame
            assert isec_bf is None or isec_bf.volume < 1e-3, (
                f"Battery deck {b_fname} collides with unibody frame! vol={0.0 if isec_bf is None else isec_bf.volume:.4f}"
            )
            b_flat = build_custom_battery_dorsal_deck(
                hw, prof, cell_dia_mm=b_dia, cell_len_mm=b_len, n_cells_side_by_side=b_n, assembled_pose=False, cg_x_offset_mm=b_cgx
            )
            _export_watertight_stl(b_flat, deck_stl_dir / b_fname, tolerance=0.015, angular_tolerance=0.1)

    v_frame_cm3 = frame.volume / 1000.0
    v_deck_cm3 = deck_asm.volume / 1000.0
    v_caps_cm3 = sum(c.volume for c in caps_asm) / 1000.0
    v_keepers_cm3 = sum(g.volume for g in gimbal_keepers_asm) / 1000.0
    v_skids_cm3 = sum(s.volume for s in skids_asm) / 1000.0

    def _slicer_eff_cm3(sol_list: list[Solid], w_loops: int, lh: float, tb: int, inf_pct: int) -> float:
        t_skin = 0.72 * (w_loops * 0.42) + 0.28 * (tb * lh)
        tot = 0.0
        for s in sol_list:
            w_h = (2.0 * s.volume) / max(1.0, s.area)
            cav = max(0.04, min(0.45, 0.26 * (w_h / max(0.5, t_skin))))
            tot += (s.volume * ((1.0 - cav) + (inf_pct / 100.0) * cav)) / 1000.0
        return tot

    by_filament: dict[str, Any] = {}
    for fspec in FILAMENT_SPECS:
        rho_af = fspec.printed_airframe_density_g_cm3
        rho_hw = fspec.printed_hardware_density_g_cm3
        hw_inf = 15 if fspec.key == "lw-pla-hybrid-snaps" else fspec.infill_pct
        solid_kit = (v_frame_cm3 + v_deck_cm3) * rho_af + (v_caps_cm3 + v_keepers_cm3 + v_skids_cm3) * rho_hw
        ef_frame = _slicer_eff_cm3([frame], fspec.wall_loops, fspec.layer_height_mm, fspec.top_shell_layers, fspec.infill_pct)
        ef_deck = _slicer_eff_cm3([deck_asm], fspec.wall_loops, fspec.layer_height_mm, fspec.top_shell_layers, fspec.infill_pct)
        ef_hw = _slicer_eff_cm3([*caps_asm, *gimbal_keepers_asm, *skids_asm], fspec.wall_loops, 0.16, 4, hw_inf)
        sliced_kit = (ef_frame + ef_deck) * rho_af + ef_hw * rho_hw
        i_bend = metrics["arm_midspan_I_bend_mm4"]
        l_eff = hw.arm_specs[0].span_mm - 7.0
        k_arm = (3.0 * fspec.youngs_modulus_airframe_mpa * i_bend) / (l_eff ** 3)
        by_filament[fspec.key] = {
            "label": fspec.label,
            "bambu-3mf": f"bambu-p1s/{fspec.bambu_3mf_filename}",
            "bambu-filament-slot": fspec.bambu_filament_slot,
            "solid_equiv_kit_mass_g": round(solid_kit, 2),
            "est_sliced_kit_mass_g": round(sliced_kit, 2),
            "est_sliced_frame_mass_g": round(ef_frame * rho_af, 2),
            "est_sliced_deck_mass_g": round(ef_deck * rho_af, 2),
            "est_sliced_hardware_mass_g": round(ef_hw * rho_hw, 2),
            "arm_cantilever_stiffness_N_per_mm": round(k_arm, 2),
            "arm_tip_deflection_1N_mm": round(1.0 / k_arm, 4),
            "hdt_045mpa_c": fspec.hdt_045mpa_c,
        }

    metrics.update({
        "volumes_cm3": {
            "unibody_frame": round(v_frame_cm3, 3),
            "dorsal_18650_deck": round(v_deck_cm3, 3),
            "pod_90deg_clamp_caps_x4": round(v_caps_cm3, 3),
            "gimbal_retainer_caps_x2": round(v_keepers_cm3, 3),
            "landing_skids_x4": round(v_skids_cm3, 3),
            "total_kit_cm3": round(v_frame_cm3 + v_deck_cm3 + v_caps_cm3 + v_keepers_cm3 + v_skids_cm3, 3),
        },
        "filament_variants_on_unified_geometry": by_filament,
    })

    clean_metrics = _kebab_keys(metrics)
    (out_dir / "metrics-open-x62.json").write_text(json.dumps(clean_metrics, indent=2), encoding="utf-8")
    return assembly, clean_metrics, centered_named_parts


def generate_variant_package(
    hw: DonorHardwareConfig,
    prof: MaterialVariantProfile,
    out_dir: Path,
) -> tuple[Compound, dict[str, Any]]:
    """Backward-compatible wrapper around `generate_unified_x62_package`."""
    assembly, metrics, _ = generate_unified_x62_package(hw, prof, out_dir)
    return assembly, metrics
