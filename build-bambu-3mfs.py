"""Native Bambu Studio P1S (.3mf) Unified Full-Plate + 3-Filament Project Packager.

Packages the verified watertight single-plate mesh (`stl/open-x62-full-plate-p1s.stl`, all 12 Open-X62 parts
pre-arranged flat on `Z = 0` within `248.55 x 208.59 x 26.20 mm`) directly into Core-3MF `3D/3dmodel.model`
centered at `(128.0, 128.0, 0.0)` on the `256 x 256 mm` Bambu Lab P1S Textured PEI Plate inside ONE unified
project file:

  * `bambu-p1s/open-x62-p1s.3mf`

with all 3 calibrated filament profiles pre-loaded into the Bambu Studio Filament Rack (`Slots 1, 2, 3`):
  - Slot 1 (Default): `Polymaker Fiberon ASA-CF08 @Open-X62 P1S 0.4` (275C/100C, 0.96 flow, 12 mm^3/s, 10-15% fan, 0% aux)
  - Slot 2:           `Inland Active-Foaming LW-PLA @Open-X62 P1S 0.4` (245C/60C, 0.54 flow, 3.8 mm^3/s = ~55 mm/s constant foaming, 0 Z-hop)
  - Slot 3:           `Inland PLA Pro (PLA+) @Open-X62 P1S 0.4` (215C/55C, 0.98 flow, 18 mm^3/s, 100% fan, 70% aux)
"""

from __future__ import annotations

from collections import Counter
import copy
import datetime
import io
import json
import math
from pathlib import Path
import struct
from typing import Any
import uuid
import zipfile

import numpy as np

# Empirically verified Bambu Studio 02.08.02.61 per-filament array keys (145 core + 6 colour/AMS-drying keys).
# Each key's template block (length 1, V=2 hotend variants on P1S, or 4 AMS models) is replicated N=3 times.
PER_FILAMENT_KEYS_0208: frozenset[str] = frozenset({
    "activate_air_filtration",
    "additional_cooling_fan_speed",
    "additional_fan_full_speed_layer",
    "chamber_temperatures",
    "circle_compensation_speed",
    "close_additional_fan_first_x_layers",
    "close_fan_the_first_x_layers",
    "complete_print_exhaust_fan_speed",
    "cool_plate_temp",
    "cool_plate_temp_initial_layer",
    "cooling_perimeter_transition_distance",
    "cooling_slowdown_logic",
    "counter_coef_1",
    "counter_coef_2",
    "counter_coef_3",
    "counter_limit_max",
    "counter_limit_min",
    "default_filament_colour",
    "diameter_limit",
    "during_print_exhaust_fan_speed",
    "enable_overhang_bridge_fan",
    "enable_pressure_advance",
    "eng_plate_temp",
    "eng_plate_temp_initial_layer",
    "fan_cooling_layer_time",
    "fan_max_speed",
    "fan_min_speed",
    "filament_adaptive_volumetric_speed",
    "filament_adhesiveness_category",
    "filament_bridge_speed",
    "filament_change_length",
    "filament_change_length_nc",
    "filament_colour",
    "filament_colour_type",
    "filament_cooling_before_tower",
    "filament_cost",
    "filament_density",
    "filament_deretraction_speed",
    "filament_dev_ams_drying_ams_limitations",
    "filament_dev_ams_drying_heat_distortion_temperature",
    "filament_dev_ams_drying_temperature",
    "filament_dev_ams_drying_time",
    "filament_dev_chamber_drying_bed_temperature",
    "filament_dev_chamber_drying_time",
    "filament_dev_drying_cooling_temperature",
    "filament_dev_drying_softening_temperature",
    "filament_diameter",
    "filament_enable_overhang_speed",
    "filament_end_gcode",
    "filament_extruder_compatibility",
    "filament_extruder_variant",
    "filament_flow_ratio",
    "filament_flush_temp",
    "filament_flush_temp_fast",
    "filament_flush_volumetric_speed",
    "filament_ids",
    "filament_is_mixed",
    "filament_is_support",
    "filament_long_retractions_when_cut",
    "filament_map",
    "filament_max_volumetric_speed",
    "filament_metal_stickiness",
    "filament_minimal_purge_on_wipe_tower",
    "filament_mixed_components",
    "filament_mixed_gradient",
    "filament_mixed_gradient_curve",
    "filament_mixed_gradient_per_part",
    "filament_mixed_gradient_range",
    "filament_mixed_sublayer_ratios",
    "filament_multi_colour",
    "filament_nozzle_map",
    "filament_overhang_1_4_speed",
    "filament_overhang_2_4_speed",
    "filament_overhang_3_4_speed",
    "filament_overhang_4_4_speed",
    "filament_overhang_totally_speed",
    "filament_pre_cooling_temperature",
    "filament_pre_cooling_temperature_nc",
    "filament_preheat_temperature_delta",
    "filament_prime_volume",
    "filament_prime_volume_nc",
    "filament_printable",
    "filament_ramming_travel_time",
    "filament_ramming_travel_time_nc",
    "filament_ramming_volumetric_speed",
    "filament_ramming_volumetric_speed_nc",
    "filament_retract_before_wipe",
    "filament_retract_length_nc",
    "filament_retract_restart_extra",
    "filament_retract_when_changing_layer",
    "filament_retraction_distances_when_cut",
    "filament_retraction_length",
    "filament_retraction_minimum_travel",
    "filament_retraction_speed",
    "filament_scarf_gap",
    "filament_scarf_height",
    "filament_scarf_length",
    "filament_scarf_seam_type",
    "filament_settings_id",
    "filament_shrink",
    "filament_soluble",
    "filament_start_gcode",
    "filament_tower_interface_pre_extrusion_dist",
    "filament_tower_interface_pre_extrusion_length",
    "filament_tower_interface_print_temp",
    "filament_tower_interface_purge_volume",
    "filament_tower_ironing_area",
    "filament_type",
    "filament_velocity_adaptation_factor",
    "filament_vendor",
    "filament_volume_map",
    "filament_wipe",
    "filament_wipe_distance",
    "filament_z_hop",
    "filament_z_hop_types",
    "first_x_layer_fan_speed",
    "first_x_layer_part_fan_speed",
    "full_fan_speed_layer",
    "hole_coef_1",
    "hole_coef_2",
    "hole_coef_3",
    "hole_limit_max",
    "hole_limit_min",
    "hot_plate_temp",
    "hot_plate_temp_initial_layer",
    "impact_strength_z",
    "ironing_fan_speed",
    "long_retractions_when_ec",
    "no_slow_down_for_cooling_on_outwalls",
    "nozzle_temperature",
    "nozzle_temperature_initial_layer",
    "nozzle_temperature_range_high",
    "nozzle_temperature_range_low",
    "overhang_fan_speed",
    "overhang_fan_threshold",
    "overhang_threshold_participating_cooling",
    "override_process_overhang_speed",
    "pre_start_fan_time",
    "pressure_advance",
    "reduce_fan_stop_start_freq",
    "required_nozzle_HRC",
    "retraction_distances_when_ec",
    "slow_down_for_layer_cooling",
    "slow_down_layer_time",
    "slow_down_min_speed",
    "supertack_plate_temp",
    "supertack_plate_temp_initial_layer",
    "temperature_vitrification",
    "textured_plate_temp",
    "textured_plate_temp_initial_layer",
    "volumetric_speed_coefficients",
})


def _load_full_plate_indexed_mesh(
    full_plate_stl_path: Path,
) -> tuple[list[tuple[float, float, float]], list[tuple[int, int, int]], np.ndarray, tuple[float, float, float], tuple[float, float, float, float]]:
    """Read `stl/open-x62-full-plate-p1s.stl`, assert 0 open edges, center vertices at (128, 128, 0), and return indexed mesh."""
    data = full_plate_stl_path.read_bytes()
    n_tris = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + 50 * n_tris, f"Invalid binary STL size for {full_plate_stl_path}"

    vert_map: dict[tuple[float, float, float], int] = {}
    verts_raw: list[tuple[float, float, float]] = []
    tris: list[tuple[int, int, int]] = []
    ec: Counter = Counter()

    off = 84
    for _ in range(n_tris):
        vals = struct.unpack_from("<12fH", data, off)
        off += 50
        v0, v1, v2 = vals[3:6], vals[6:9], vals[9:12]
        if v0 == v1 or v1 == v2 or v2 == v0:
            continue
        idxs = []
        for v in (v0, v1, v2):
            idx = vert_map.get(v)
            if idx is None:
                idx = len(verts_raw)
                vert_map[v] = idx
                verts_raw.append(v)
            idxs.append(idx)
        i0, i1, i2 = idxs
        tris.append((i0, i1, i2))
        for a, b in ((i0, i1), (i1, i2), (i2, i0)):
            k = (a, b) if a < b else (b, a)
            ec[k] += 1

    open_edges = sum(1 for c in ec.values() if c == 1)
    non_manifold = sum(1 for c in ec.values() if c > 2)
    assert open_edges == 0 and non_manifold == 0, (
        f"Full-plate STL non-watertight: open={open_edges}, non_manifold={non_manifold}"
    )

    arr_v = np.asarray(verts_raw, dtype=np.float64)
    xmin, ymin, zmin = arr_v.min(axis=0)
    xmax, ymax, zmax = arr_v.max(axis=0)
    assert abs(zmin) < 1e-2, f"Full plate not flat on Z=0: zmin={zmin}"

    cx = float(0.5 * (xmin + xmax))
    cy = float(0.5 * (ymin + ymax))
    cz = float(0.5 * (zmax - zmin))

    verts_plate = [(float((x - cx) + 128.0), float((y - cy) + 128.0), float(z - zmin)) for x, y, z in verts_raw]
    half_x = 0.5 * float(xmax - xmin)
    half_y = 0.5 * float(ymax - ymin)
    bbox_plate_2d = (128.0 - half_x, 128.0 - half_y, 128.0 + half_x, 128.0 + half_y)

    arr_world = np.asarray(verts_plate, dtype=np.float64)
    tris_np = np.asarray(tris, dtype=np.int32)
    world_tris = arr_world[tris_np]
    return verts_plate, tris, world_tris, (cx, cy, cz), bbox_plate_2d


def _project_ortho(pts: np.ndarray, elev_deg: float, azim_deg: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Orthographic camera projection around bed center (128, 128, 10) returning (u, v, depth_along_view)."""
    el = math.radians(elev_deg)
    az = math.radians(azim_deg)
    # View direction from target toward camera
    view_dir = np.array([
        math.cos(el) * math.cos(az),
        math.cos(el) * math.sin(az),
        math.sin(el),
    ], dtype=np.float64)
    right = np.array([-math.sin(az), math.cos(az), 0.0], dtype=np.float64)
    up = np.cross(view_dir, right)
    centered = pts - np.array([128.0, 128.0, 8.0], dtype=np.float64)
    u = centered @ right
    v = centered @ up
    d = centered @ view_dir
    return u, v, d, view_dir


def _render_shaded_plate_png_bytes(
    world_tris: np.ndarray,
    elev_deg: float,
    azim_deg: float,
    size_px: tuple[int, int] = (512, 512),
) -> bytes:
    """Render a full-resolution back-face-culled depth-sorted 3D shaded plate thumbnail via 2D PolyCollection."""
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib.collections import PolyCollection
    import matplotlib.pyplot as plt

    v1 = world_tris[:, 1] - world_tris[:, 0]
    v2 = world_tris[:, 2] - world_tris[:, 0]
    norms = np.cross(v1, v2)
    norms /= (np.linalg.norm(norms, axis=1, keepdims=True) + 1e-12)

    el = math.radians(elev_deg)
    az = math.radians(azim_deg)
    view_dir = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)], dtype=np.float64)

    # Keep all front-facing triangles (~89.5k of 179k) — zero sparse gaps and 2x faster!
    front_mask = (norms @ view_dir) >= -0.03
    tris_f = world_tris[front_mask]
    norms_f = norms[front_mask]

    u, v, d, _ = _project_ortho(tris_f, elev_deg, azim_deg)
    order = np.argsort(d.mean(axis=1))  # Painter's back-to-front order
    polys_2d = np.stack([u[order], v[order]], axis=-1)
    norms_sorted = norms_f[order]

    # Studio 2-light metallic carbon-slate shading so all 12 parts pop crisply off the dark PEI plate
    key_light = np.array([-0.35, -0.52, 0.78], dtype=np.float64)
    key_light /= np.linalg.norm(key_light)
    fill_light = np.array([0.55, 0.35, 0.76], dtype=np.float64)
    fill_light /= np.linalg.norm(fill_light)
    diff_k = np.clip(norms_sorted @ key_light, 0.0, 1.0)
    diff_f = np.clip(norms_sorted @ fill_light, 0.0, 1.0)
    half_vec = key_light + view_dir
    half_vec /= np.linalg.norm(half_vec)
    spec = np.clip(norms_sorted @ half_vec, 0.0, 1.0) ** 14

    base_rgb = np.array([0.46, 0.53, 0.62], dtype=np.float64)  # Crisp studio slate-silver highlight for dark CF/PLA
    lum = 0.28 + 0.56 * diff_k + 0.18 * diff_f
    rgb = np.clip(lum[:, None] * base_rgb[None, :] + 0.22 * spec[:, None], 0.14, 0.98)
    fcols = np.column_stack([rgb, np.ones(len(rgb), dtype=np.float64)])

    dpi = 128
    fig, ax = plt.subplots(figsize=(size_px[0] / dpi, size_px[1] / dpi), dpi=dpi)
    fig.patch.set_facecolor("#181A1E")
    ax.set_facecolor("#181A1E")

    # Draw 256x256 mm Textured PEI bed & 32 mm grid strictly underneath the 3D mesh (zorder 1 & 2)
    bed_corners = np.array([[0.0, 0.0, 0.0], [256.0, 0.0, 0.0], [256.0, 256.0, 0.0], [0.0, 256.0, 0.0]])
    bu, bv, _, _ = _project_ortho(bed_corners, elev_deg, azim_deg)
    ax.fill(bu, bv, facecolor="#25282E", edgecolor="#3EC966", linewidth=1.6, zorder=1)

    for g in range(32, 256, 32):
        seg_x = np.array([[float(g), 0.0, 0.0], [float(g), 256.0, 0.0]])
        seg_y = np.array([[0.0, float(g), 0.0], [256.0, float(g), 0.0]])
        gx_u, gx_v, _, _ = _project_ortho(seg_x, elev_deg, azim_deg)
        gy_u, gy_v, _, _ = _project_ortho(seg_y, elev_deg, azim_deg)
        ax.plot(gx_u, gx_v, color="#323741", lw=0.65, zorder=2)
        ax.plot(gy_u, gy_v, color="#323741", lw=0.65, zorder=2)

    # P1S front-left cutter exclusion notch indicator (18 x 28 mm)
    excl = np.array([[0.0, 0.0, 0.0], [18.0, 0.0, 0.0], [18.0, 28.0, 0.0], [0.0, 28.0, 0.0]])
    eu, ev, _, _ = _project_ortho(excl, elev_deg, azim_deg)
    ax.fill(eu, ev, facecolor="#1D2025", edgecolor="#484F5C", linewidth=0.75, zorder=2)

    coll = PolyCollection(polys_2d, facecolors=fcols, edgecolors="none", linewidths=0.0, antialiased=False, zorder=3)
    ax.add_collection(coll)

    span = 152.0 if elev_deg > 80.0 else 192.0
    ax.set_xlim(-span, span)
    ax.set_ylim(-span, span)
    ax.set_aspect("equal")
    ax.set_axis_off()
    plt.subplots_adjust(left=0.0, right=1.0, bottom=0.0, top=1.0)

    buf = io.BytesIO()
    fig.savefig(buf, format="png", facecolor=fig.get_facecolor())
    plt.close(fig)
    return buf.getvalue()


def _set_fil_slot(cfg: dict[str, Any], template_block_lens: dict[str, int], slot_idx: int, key: str, val: str) -> None:
    """Set a per-filament key for filament `slot_idx` (0..N-1), broadcasting across its `B` hotend/AMS variant slots."""
    assert key in PER_FILAMENT_KEYS_0208, f"Key {key} is not a verified Bambu 02.08 per-filament key!"
    b_len = template_block_lens[key]
    arr = cfg[key]
    for j in range(b_len):
        arr[slot_idx * b_len + j] = val


def _build_unified_3filament_project_settings(base_cfg: dict[str, Any]) -> dict[str, Any]:
    """Build complete 581-key Bambu Studio 02.08.02.61 P1S 3-filament `project_settings.config`."""
    n_fil = 3
    cfg = copy.deepcopy(base_cfg)

    # Record original block length B (1, 2 for Standard/High-Flow, or 4 for AMS models) and expand all 151 per-filament keys N=3x
    template_block_lens: dict[str, int] = {}
    for k in PER_FILAMENT_KEYS_0208:
        assert k in base_cfg and isinstance(base_cfg[k], list), f"Missing per-filament list key in template: {k}"
        orig_block = list(base_cfg[k])
        template_block_lens[k] = len(orig_block)
        cfg[k] = orig_block * n_fil

    # Multi-filament global tables required by Bambu Studio 02.08 PresetBundle / PartPlateList
    v_variants = template_block_lens["filament_extruder_variant"]  # 2 on P1S (Direct Drive Standard, Direct Drive High Flow)
    cfg["filament_self_index"] = [str(i + 1) for i in range(n_fil) for _ in range(v_variants)]
    cfg["flush_volumes_matrix"] = [
        "0" if r == c else "280"
        for r in range(n_fil)
        for c in range(n_fil)
    ]
    cfg["flush_volumes_vector"] = ["140"] * (2 * n_fil)

    # Bambu Lab P1S 0.4 mm Hardened Steel + Textured PEI Plate baseline (compatible with all 3 filaments!)
    cfg["printer_model"] = "Bambu Lab P1S"
    cfg["printer_variant"] = "0.4"
    cfg["printer_settings_id"] = "Bambu Lab P1S 0.4 nozzle"
    cfg["nozzle_diameter"] = ["0.4"]
    cfg["nozzle_type"] = ["hardened_steel", "hardened_steel"]
    cfg["curr_bed_type"] = "Textured PEI Plate"
    cfg["extruder_colour"] = ["#24272C"]

    # Unified Open-X62 Structural Process Profile (works cleanly across all 3 filament slots without process edits;
    # Slot 2 LW-PLA's 3.8 mm^3/s volumetric limit automatically caps 0.16 mm extrusion speed to ~55 mm/s constant foaming!)
    cfg["print_settings_id"] = "0.16mm High Quality @BBL X1C"
    cfg["layer_height"] = "0.16"
    cfg["initial_layer_print_height"] = "0.2"
    cfg["wall_generator"] = "arachne"
    cfg["wall_loops"] = "3"
    cfg["top_shell_layers"] = "5"
    cfg["bottom_shell_layers"] = "5"
    cfg["top_shell_thickness"] = "0.8"
    cfg["bottom_shell_thickness"] = "0.8"
    cfg["sparse_infill_density"] = "8%"
    cfg["sparse_infill_pattern"] = "gyroid"
    cfg["enable_support"] = "0"
    cfg["support_critical_regions_only"] = "0"
    cfg["support_on_build_plate_only"] = "0"
    cfg["enable_prime_tower"] = "0"
    cfg["detect_thin_wall"] = "1"
    cfg["ensure_vertical_shell_thickness"] = "enabled"
    cfg["brim_type"] = "auto_brim"
    cfg["brim_width"] = "3"
    cfg["seam_position"] = "aligned"
    cfg["reduce_crossing_wall"] = "1"
    cfg["outer_wall_speed"] = ["65", "65"]
    cfg["inner_wall_speed"] = ["135", "135"]
    cfg["sparse_infill_speed"] = ["160", "160"]
    cfg["internal_solid_infill_speed"] = ["135", "135"]
    cfg["top_surface_speed"] = ["85", "85"]
    cfg["initial_layer_speed"] = ["40", "40"]
    cfg["process_notes"] = (
        "Open-X62 Unified Full-Plate Project: Select Filament Slot 1 (Polymaker Fiberon ASA-CF08), "
        "Slot 2 (Inland Active-Foaming LW-PLA 245C / 0.54 flow), or Slot 3 (Inland PLA Pro 215C) and click Slice."
    )

    # --- Slot 1 (index 0): Polymaker Fiberon ASA-CF08 ---
    _set_fil_slot(cfg, template_block_lens, 0, "filament_settings_id", "Polymaker Fiberon ASA-CF08 @Open-X62 P1S 0.4")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_colour", "#24272C")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_multi_colour", "#24272C")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_vendor", "Polymaker")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_type", "ASA-CF")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_ids", "GFB98")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_density", "1.09")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_flow_ratio", "0.96")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_max_volumetric_speed", "12")
    _set_fil_slot(cfg, template_block_lens, 0, "nozzle_temperature", "275")
    _set_fil_slot(cfg, template_block_lens, 0, "nozzle_temperature_initial_layer", "275")
    _set_fil_slot(cfg, template_block_lens, 0, "nozzle_temperature_range_low", "260")
    _set_fil_slot(cfg, template_block_lens, 0, "nozzle_temperature_range_high", "290")
    for bk in ("textured_plate_temp", "textured_plate_temp_initial_layer", "hot_plate_temp", "hot_plate_temp_initial_layer", "eng_plate_temp", "eng_plate_temp_initial_layer"):
        _set_fil_slot(cfg, template_block_lens, 0, bk, "100")
    _set_fil_slot(cfg, template_block_lens, 0, "temperature_vitrification", "100")
    _set_fil_slot(cfg, template_block_lens, 0, "close_fan_the_first_x_layers", "4")
    _set_fil_slot(cfg, template_block_lens, 0, "fan_min_speed", "10")
    _set_fil_slot(cfg, template_block_lens, 0, "fan_max_speed", "15")
    _set_fil_slot(cfg, template_block_lens, 0, "overhang_fan_speed", "35")
    _set_fil_slot(cfg, template_block_lens, 0, "additional_cooling_fan_speed", "0")
    _set_fil_slot(cfg, template_block_lens, 0, "activate_air_filtration", "0")
    _set_fil_slot(cfg, template_block_lens, 0, "required_nozzle_HRC", "55")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_retraction_length", "0.8")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_retraction_speed", "30")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_deretraction_speed", "30")
    _set_fil_slot(cfg, template_block_lens, 0, "filament_z_hop", "0.4")

    # --- Slot 2 (index 1): Inland Active-Foaming LW-PLA (245C / 0.54 Flow / 3.8 mm^3/s = ~55 mm/s @ 0.16 mm) ---
    _set_fil_slot(cfg, template_block_lens, 1, "filament_settings_id", "Inland Active-Foaming LW-PLA @Open-X62 P1S 0.4")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_colour", "#E6E6DC")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_multi_colour", "#E6E6DC")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_vendor", "Inland")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_type", "PLA-Aero")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_ids", "GFA07")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_density", "1.22")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_flow_ratio", "0.54")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_max_volumetric_speed", "3.8")
    _set_fil_slot(cfg, template_block_lens, 1, "nozzle_temperature", "245")
    _set_fil_slot(cfg, template_block_lens, 1, "nozzle_temperature_initial_layer", "235")
    _set_fil_slot(cfg, template_block_lens, 1, "nozzle_temperature_range_low", "195")
    _set_fil_slot(cfg, template_block_lens, 1, "nozzle_temperature_range_high", "255")
    for bk in ("textured_plate_temp", "textured_plate_temp_initial_layer", "hot_plate_temp", "hot_plate_temp_initial_layer", "eng_plate_temp", "eng_plate_temp_initial_layer"):
        _set_fil_slot(cfg, template_block_lens, 1, bk, "60")
    _set_fil_slot(cfg, template_block_lens, 1, "temperature_vitrification", "52")
    _set_fil_slot(cfg, template_block_lens, 1, "close_fan_the_first_x_layers", "2")
    _set_fil_slot(cfg, template_block_lens, 1, "fan_min_speed", "20")
    _set_fil_slot(cfg, template_block_lens, 1, "fan_max_speed", "30")
    _set_fil_slot(cfg, template_block_lens, 1, "overhang_fan_speed", "45")
    _set_fil_slot(cfg, template_block_lens, 1, "additional_cooling_fan_speed", "0")
    _set_fil_slot(cfg, template_block_lens, 1, "activate_air_filtration", "0")
    _set_fil_slot(cfg, template_block_lens, 1, "required_nozzle_HRC", "3")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_retraction_length", "0.6")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_retraction_speed", "35")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_deretraction_speed", "35")
    _set_fil_slot(cfg, template_block_lens, 1, "filament_z_hop", "0")

    # --- Slot 3 (index 2): Inland PLA Pro (PLA+) ---
    _set_fil_slot(cfg, template_block_lens, 2, "filament_settings_id", "Inland PLA Pro (PLA+) @Open-X62 P1S 0.4")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_colour", "#1E5AA8")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_multi_colour", "#1E5AA8")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_vendor", "Inland")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_type", "PLA")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_ids", "GFA01")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_density", "1.24")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_flow_ratio", "0.98")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_max_volumetric_speed", "18")
    _set_fil_slot(cfg, template_block_lens, 2, "nozzle_temperature", "215")
    _set_fil_slot(cfg, template_block_lens, 2, "nozzle_temperature_initial_layer", "220")
    _set_fil_slot(cfg, template_block_lens, 2, "nozzle_temperature_range_low", "205")
    _set_fil_slot(cfg, template_block_lens, 2, "nozzle_temperature_range_high", "225")
    for bk in ("textured_plate_temp", "textured_plate_temp_initial_layer", "hot_plate_temp", "hot_plate_temp_initial_layer", "eng_plate_temp", "eng_plate_temp_initial_layer"):
        _set_fil_slot(cfg, template_block_lens, 2, bk, "55")
    _set_fil_slot(cfg, template_block_lens, 2, "temperature_vitrification", "53")
    _set_fil_slot(cfg, template_block_lens, 2, "close_fan_the_first_x_layers", "1")
    _set_fil_slot(cfg, template_block_lens, 2, "fan_min_speed", "100")
    _set_fil_slot(cfg, template_block_lens, 2, "fan_max_speed", "100")
    _set_fil_slot(cfg, template_block_lens, 2, "overhang_fan_speed", "100")
    _set_fil_slot(cfg, template_block_lens, 2, "additional_cooling_fan_speed", "70")
    _set_fil_slot(cfg, template_block_lens, 2, "activate_air_filtration", "0")
    _set_fil_slot(cfg, template_block_lens, 2, "required_nozzle_HRC", "3")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_retraction_length", "0.8")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_retraction_speed", "35")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_deretraction_speed", "35")
    _set_fil_slot(cfg, template_block_lens, 2, "filament_z_hop", "0.4")

    proc_diff = ";".join([
        "layer_height", "initial_layer_print_height", "wall_generator", "wall_loops",
        "top_shell_layers", "bottom_shell_layers", "top_shell_thickness", "bottom_shell_thickness",
        "sparse_infill_density", "sparse_infill_pattern", "enable_support", "support_critical_regions_only",
        "support_on_build_plate_only", "enable_prime_tower", "detect_thin_wall", "ensure_vertical_shell_thickness",
        "brim_type", "brim_width", "outer_wall_speed", "inner_wall_speed", "sparse_infill_speed",
        "internal_solid_infill_speed", "top_surface_speed", "initial_layer_speed", "seam_position",
        "reduce_crossing_wall", "process_notes",
    ])
    fil_diff = ";".join([
        "filament_vendor", "filament_type", "filament_density", "filament_flow_ratio",
        "filament_max_volumetric_speed", "nozzle_temperature", "nozzle_temperature_initial_layer",
        "textured_plate_temp", "textured_plate_temp_initial_layer", "hot_plate_temp",
        "hot_plate_temp_initial_layer", "eng_plate_temp", "eng_plate_temp_initial_layer",
        "fan_min_speed", "fan_max_speed", "overhang_fan_speed", "close_fan_the_first_x_layers",
        "additional_cooling_fan_speed", "filament_retraction_length", "filament_retraction_speed",
        "filament_deretraction_speed", "filament_z_hop", "filament_colour", "filament_multi_colour",
        "required_nozzle_HRC",
    ])
    prn_diff = "nozzle_type;curr_bed_type"
    # N + 2 = 5 entries: [process, filament_1, filament_2, filament_3, machine]
    cfg["different_settings_to_system"] = [proc_diff, fil_diff, fil_diff, fil_diff, prn_diff]
    return cfg


def write_unified_bambu_full_plate_3mf(
    out_3mf_path: Path,
    model_xml_mesh_block: str,
    n_tris: int,
    bbox_plate_2d: tuple[float, float, float, float],
    world_tris: np.ndarray,
    project_cfg: dict[str, Any],
) -> dict[str, Any]:
    """Write the single unified Core-3MF + Bambu Studio 02.08 `.3mf` containing `open-x62-full-plate-p1s` + all 3 filaments."""
    today = datetime.date.today().isoformat()
    ns_uuid = uuid.UUID("6ba7b810-9dad-11d1-80b4-00c04fd430c8")

    def det_uuid(tag: str) -> str:
        return str(uuid.uuid5(ns_uuid, f"open-x62:{out_3mf_path.name}:{tag}"))

    obj_name = "open-x62-full-plate-p1s"
    title = "Open-X62 Full Plate - Bambu Lab P1S (ASA-CF08 + LW-PLA + PLA Pro)"
    description = (
        "Complete Open-X62 12-part single-plate project (open-x62-full-plate-p1s.stl) centered on Bambu Lab P1S "
        "Textured PEI Plate with 3 pre-configured filament slots: [1] Polymaker Fiberon ASA-CF08, "
        "[2] Inland Active-Foaming LW-PLA (245C / 0.54 flow), and [3] Inland PLA Pro (PLA+)."
    )
    bx0, by0, bx1, by1 = bbox_plate_2d
    assert bx0 >= 2.0 and by0 >= 2.0 and bx1 <= 254.0 and by1 <= 254.0, (
        f"Full plate [{bx0:.2f},{by0:.2f}..{bx1:.2f},{by1:.2f}] exceeds P1S 256x256 mm bed!"
    )

    content_types_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
        ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
        ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
        ' <Default Extension="png" ContentType="image/png"/>\n'
        ' <Default Extension="gcode" ContentType="text/x.gcode"/>\n'
        '</Types>\n'
    )

    root_rels_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        ' <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n'
        ' <Relationship Target="/Metadata/plate_1.png" Id="rel-2" Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/thumbnail"/>\n'
        ' <Relationship Target="/Metadata/plate_1.png" Id="rel-4" Type="http://schemas.bambulab.com/package/2021/cover-thumbnail-middle"/>\n'
        ' <Relationship Target="/Metadata/plate_1_small.png" Id="rel-5" Type="http://schemas.bambulab.com/package/2021/cover-thumbnail-small"/>\n'
        '</Relationships>\n'
    )

    top_model_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
        'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
        'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p">\n'
        ' <metadata name="Application">BambuStudio-02.08.02.61</metadata>\n'
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
        f' <metadata name="CreationDate">{today}</metadata>\n'
        f' <metadata name="Description">{description}</metadata>\n'
        ' <metadata name="Designer">bigslothulu</metadata>\n'
        ' <metadata name="DesignerUserId"></metadata>\n'
        f' <metadata name="ModificationDate">{today}</metadata>\n'
        f' <metadata name="Title">{title}</metadata>\n'
        ' <resources>\n'
        f'  <object id="2" p:UUID="{det_uuid("obj-2")}" type="model">\n'
        f'{model_xml_mesh_block}'
        '  </object>\n'
        ' </resources>\n'
        f' <build p:UUID="{det_uuid("build")}">\n'
        f'  <item objectid="2" p:UUID="{det_uuid("item-2")}" printable="1"/>\n'
        ' </build>\n'
        '</model>\n'
    )

    model_settings_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<config>\n'
        '  <object id="2">\n'
        f'    <metadata key="name" value="{obj_name}"/>\n'
        '    <metadata key="extruder" value="1"/>\n'
        '    <metadata key="enable_support" value="0"/>\n'
        '  </object>\n'
        '  <plate>\n'
        '    <metadata key="plater_id" value="1"/>\n'
        f'    <metadata key="plater_name" value="{obj_name}"/>\n'
        '    <metadata key="locked" value="false"/>\n'
        '    <metadata key="filament_map_mode" value="Auto For Flush"/>\n'
        '    <metadata key="filament_maps" value="1 1 1"/>\n'
        '    <metadata key="filament_volume_maps" value="0 0 0"/>\n'
        '    <metadata key="thumbnail_file" value="Metadata/plate_1.png"/>\n'
        '    <metadata key="thumbnail_no_light_file" value="Metadata/plate_no_light_1.png"/>\n'
        '    <metadata key="top_file" value="Metadata/top_1.png"/>\n'
        '    <model_instance>\n'
        '      <metadata key="object_id" value="2"/>\n'
        '      <metadata key="instance_id" value="0"/>\n'
        '      <metadata key="identify_id" value="1"/>\n'
        '    </model_instance>\n'
        '  </plate>\n'
        '</config>\n'
    )

    slice_info_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<config>\n'
        '  <header>\n'
        '    <header_item key="X-BBL-Client-Type" value="slicer"/>\n'
        '    <header_item key="X-BBL-Client-Version" value="02.08.02.61"/>\n'
        '  </header>\n'
        '</config>\n'
    )

    plate_1_json = json.dumps({
        "bbox_all": [round(bx0, 3), round(by0, 3), round(bx1, 3), round(by1, 3)],
        "bbox_objects": [
            {
                "area": round((bx1 - bx0) * (by1 - by0), 2),
                "bbox": [round(bx0, 3), round(by0, 3), round(bx1, 3), round(by1, 3)],
                "id": 1,
                "layer_height": float(project_cfg["layer_height"]),
                "name": obj_name,
            }
        ],
        "bed_type": "textured_plate",
        "filament_colors": project_cfg["filament_colour"],
        "filament_ids": project_cfg["filament_ids"],
        "first_extruder": 0,
        "is_seq_print": False,
        "nozzle_diameter": 0.4,
        "version": 2,
    }, indent=2)

    thumb_iso_512 = _render_shaded_plate_png_bytes(world_tris, elev_deg=42.0, azim_deg=-60.0, size_px=(512, 512))
    thumb_top_512 = _render_shaded_plate_png_bytes(world_tris, elev_deg=89.9, azim_deg=-90.0, size_px=(512, 512))
    thumb_iso_128 = _render_shaded_plate_png_bytes(world_tris, elev_deg=42.0, azim_deg=-60.0, size_px=(128, 128))

    out_3mf_path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out_3mf_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        zf.writestr("[Content_Types].xml", content_types_xml)
        zf.writestr("_rels/.rels", root_rels_xml)
        zf.writestr("3D/3dmodel.model", top_model_xml)
        zf.writestr("Metadata/project_settings.config", json.dumps(project_cfg, indent=4, sort_keys=True))
        zf.writestr("Metadata/model_settings.config", model_settings_xml)
        zf.writestr("Metadata/slice_info.config", slice_info_xml)
        zf.writestr("Metadata/plate_1.json", plate_1_json)
        zf.writestr("Metadata/filament_sequence.json", '{"plate_1":{"nozzle_sequence":[],"optimal_assignment":[],"sequence":[]}}')
        zf.writestr("Metadata/plate_1.png", thumb_iso_512)
        zf.writestr("Metadata/plate_no_light_1.png", thumb_iso_512)
        zf.writestr("Metadata/top_1.png", thumb_top_512)
        zf.writestr("Metadata/plate_1_small.png", thumb_iso_128)

    with zipfile.ZipFile(out_3mf_path, "r") as zf:
        for n in zf.namelist():
            raw = zf.read(n)
            assert b"c:\\users\\" not in raw.lower(), f"Local path leak in {out_3mf_path.name}:{n}"
            assert b"2408266783" not in raw, f"Legacy user ID leak in {out_3mf_path.name}:{n}"

    return {
        "file": str(out_3mf_path.name),
        "plate-object": obj_name,
        "size-kb": round(out_3mf_path.stat().st_size / 1024.0, 1),
        "objects-count": 1,
        "total-triangles": n_tris,
        "plate-bbox-mm": [round(bx0, 2), round(by0, 2), round(bx1, 2), round(by1, 2)],
        "default-active-filament-slot": 1,
        "filament-slots": [
            {
                "slot": 1,
                "name": project_cfg["filament_settings_id"][0],
                "type": project_cfg["filament_type"][0],
                "color": project_cfg["filament_colour"][0],
                "nozzle-temp-c": project_cfg["nozzle_temperature"][0],
                "bed-temp-c": project_cfg["textured_plate_temp"][0],
                "flow-ratio": project_cfg["filament_flow_ratio"][0],
                "max-volumetric-speed-mm3-s": project_cfg["filament_max_volumetric_speed"][0],
            },
            {
                "slot": 2,
                "name": project_cfg["filament_settings_id"][1],
                "type": project_cfg["filament_type"][1],
                "color": project_cfg["filament_colour"][1],
                "nozzle-temp-c": project_cfg["nozzle_temperature"][2],
                "bed-temp-c": project_cfg["textured_plate_temp"][1],
                "flow-ratio": project_cfg["filament_flow_ratio"][2],
                "max-volumetric-speed-mm3-s": project_cfg["filament_max_volumetric_speed"][2],
            },
            {
                "slot": 3,
                "name": project_cfg["filament_settings_id"][2],
                "type": project_cfg["filament_type"][2],
                "color": project_cfg["filament_colour"][2],
                "nozzle-temp-c": project_cfg["nozzle_temperature"][4],
                "bed-temp-c": project_cfg["textured_plate_temp"][2],
                "flow-ratio": project_cfg["filament_flow_ratio"][4],
                "max-volumetric-speed-mm3-s": project_cfg["filament_max_volumetric_speed"][4],
            },
        ],
        "layer-height-mm": project_cfg["layer_height"],
        "wall-loops": project_cfg["wall_loops"],
        "infill": f'{project_cfg["sparse_infill_density"]} {project_cfg["sparse_infill_pattern"]}',
    }


def generate_all_bambu_p1s_3mfs(
    centered_named_parts: Any,
    root_dir: Path,
) -> list[dict[str, Any]]:
    """Package `stl/open-x62-full-plate-p1s.stl` + all 3 filament profiles into ONE unified `bambu-p1s/open-x62-p1s.3mf`."""
    del centered_named_parts
    out_dir = root_dir / "bambu-p1s"
    base_cfg_path = out_dir / "bambu-p1s-template-settings.json"
    base_cfg = json.loads(base_cfg_path.read_text(encoding="utf-8"))

    # Remove separate legacy per-filament .3mf files so there is ONE clean all-in-one full-plate .3mf!
    for old_name in (
        "open-x62-asa-cf08-p1s.3mf",
        "open-x62-lw-pla-p1s.3mf",
        "open-x62-pla-pro-p1s.3mf",
        "open-x62-lw-pla-unfoamed-snaps-p1s.3mf",
    ):
        old_p = out_dir / old_name
        if old_p.exists():
            old_p.unlink()

    full_plate_stl = root_dir / "stl" / "open-x62-full-plate-p1s.stl"
    verts_local, tris, world_tris, _, bbox_2d = _load_full_plate_indexed_mesh(full_plate_stl)

    v_str = "\n".join(f'     <vertex x="{vx:.6f}" y="{vy:.6f}" z="{vz:.6f}"/>' for vx, vy, vz in verts_local)
    t_str = "\n".join(f'     <triangle v1="{t0}" v2="{t1}" v3="{t2}"/>' for t0, t1, t2 in tris)
    mesh_xml_block = (
        '   <mesh>\n'
        f'    <vertices>\n{v_str}\n    </vertices>\n'
        f'    <triangles>\n{t_str}\n    </triangles>\n'
        '   </mesh>\n'
    )

    unified_manifest = write_unified_bambu_full_plate_3mf(
        out_dir / "open-x62-p1s.3mf",
        mesh_xml_block,
        len(tris),
        bbox_2d,
        world_tris,
        _build_unified_3filament_project_settings(base_cfg),
    )
    manifests = [unified_manifest]
    (out_dir / "bambu-p1s-3mf-manifest.json").write_text(json.dumps(manifests, indent=2), encoding="utf-8")
    return manifests


if __name__ == "__main__":
    here = Path(__file__).resolve().parent
    res = generate_all_bambu_p1s_3mfs(None, here)
    print("UNIFIED-3MF-GENERATED:", json.dumps(res, indent=2))
