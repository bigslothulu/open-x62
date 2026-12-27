"""Native Bambu Studio P1S (.3mf) Project Packager with Embedded Filament & Process Profiles.

Generates ready-to-slice Bambu Lab P1S (256x256x256 mm, 0.4 mm nozzle, Textured PEI Plate) `.3mf` project
files containing the unified Open-X62 12-part geometry as individually selectable, pre-positioned, watertight
`Z = 0` objects with full recommended print & filament settings pre-embedded:

  1. `bambu-p1s/open-x62-asa-cf08-p1s.3mf`               — Polymaker Fiberon ASA-CF08 (275C/100C, 0.96 flow, 3 Arachne walls, 7% Gyroid)
  2. `bambu-p1s/open-x62-lw-pla-p1s.3mf`                 — Inland Active-Foaming LW-PLA (245C/60C, 0.54 flow, 4.5 mm^3/s constant foaming, Slot 2 202C unfoamed preset pre-loaded)
  3. `bambu-p1s/open-x62-lw-pla-unfoamed-snaps-p1s.3mf`  — Optional 10-clip precision snap-hardware plate (202C/0.98 flow unfoamed LW-PLA using the same spool!)
  4. `bambu-p1s/open-x62-pla-pro-p1s.3mf`                — Inland PLA Pro / PLA+ (215C/55C, 0.98 flow, 3 Arachne walls, 8% Gyroid, 100% cooling)
"""

from __future__ import annotations

from collections import Counter
import copy
import datetime
import io
import json
from pathlib import Path
import struct
import tempfile
from typing import Any
import uuid
import zipfile

from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.StlAPI import StlAPI_Writer
from build123d import Solid


def _solid_to_indexed_mesh(
    solid: Solid,
    tolerance: float = 0.015,
    angular_tolerance: float = 0.1,
) -> tuple[list[tuple[float, float, float]], list[tuple[int, int, int]], tuple[float, float, float], tuple[float, float, float, float]]:
    """Tessellate a Build123d Solid cleanly (0 open edges), center vertices around local (cx, cy, cz), and return indexed mesh."""
    BRepTools.Clean_s(solid.wrapped)
    mesh = BRepMesh_IncrementalMesh(solid.wrapped, tolerance, False, angular_tolerance, False)
    mesh.Perform()

    with tempfile.NamedTemporaryFile(suffix=".stl", delete=False) as tf:
        tmp_path = Path(tf.name)
    try:
        writer = StlAPI_Writer()
        writer.ASCIIMode = False
        ok = writer.Write(solid.wrapped, str(tmp_path))
        assert ok and tmp_path.exists(), "StlAPI_Writer failed"
        data = tmp_path.read_bytes()
    finally:
        tmp_path.unlink(missing_ok=True)

    n_tris = struct.unpack_from("<I", data, 80)[0]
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
        f"3MF mesh non-watertight for {solid.label}: open={open_edges}, non_manifold={non_manifold}"
    )

    xs = [v[0] for v in verts_raw]
    ys = [v[1] for v in verts_raw]
    zs = [v[2] for v in verts_raw]
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    zmin, zmax = min(zs), max(zs)
    assert abs(zmin) < 1e-2, f"Part {solid.label} not on Z=0 bed: zmin={zmin}"

    cx = 0.5 * (xmin + xmax)
    cy = 0.5 * (ymin + ymax)
    cz = 0.5 * (zmax - zmin)
    verts_local = [(v[0] - cx, v[1] - cy, (v[2] - zmin) - cz) for v in verts_raw]
    bbox_plate_2d = (128.0 + xmin, 128.0 + ymin, 128.0 + xmax, 128.0 + ymax)
    return verts_local, tris, (cx, cy, cz), bbox_plate_2d


def _make_thumbnail_png_bytes(
    bboxes_2d: list[tuple[str, tuple[float, float, float, float]]],
    hex_color: str,
    title_text: str,
    size_px: tuple[int, int] = (512, 512),
) -> bytes:
    """Render a clean top-down 256x256 mm P1S bed layout thumbnail PNG in memory (zero personal metadata)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.patches as patches
    import matplotlib.pyplot as plt

    dpi = 128
    fig, ax = plt.subplots(figsize=(size_px[0] / dpi, size_px[1] / dpi), dpi=dpi)
    fig.patch.set_facecolor("#1E2024")
    ax.set_facecolor("#2A2D32")
    ax.set_xlim(0, 256)
    ax.set_ylim(0, 256)
    ax.set_aspect("equal")

    # P1S 32 mm grid lines
    for g in range(32, 256, 32):
        ax.axhline(g, color="#3A3E45", lw=0.6)
        ax.axvline(g, color="#3A3E45", lw=0.6)

    for nm, (x0, y0, x1, y1) in bboxes_2d:
        rect = patches.FancyBboxPatch(
            (x0, y0), max(1.0, x1 - x0), max(1.0, y1 - y0),
            boxstyle="round,pad=0.3,rounding_size=1.5",
            linewidth=1.1,
            edgecolor="#56C271",
            facecolor=hex_color,
            alpha=0.88,
        )
        ax.add_patch(rect)

    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_edgecolor("#56C271")
        sp.set_linewidth(1.5)
    ax.set_title(title_text, color="#EAECEF", fontsize=8.5, pad=6)
    buf = io.BytesIO()
    fig.savefig(buf, format="png", bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)
    return buf.getvalue()


def _set_fil_val(cfg: dict[str, Any], key: str, slot_values: list[str], broadcast_dual: bool = True) -> None:
    """Safely assign a filament array setting matching Bambu Studio 02.08 single- vs dual-slot list conventions."""
    n_slots = len(slot_values)
    existing = cfg.get(key)
    if isinstance(existing, list):
        if n_slots == 1 and len(existing) == 2 and broadcast_dual:
            cfg[key] = [slot_values[0], slot_values[0]]
        else:
            cfg[key] = list(slot_values)
    else:
        cfg[key] = slot_values[0] if n_slots == 1 else list(slot_values)


def _build_project_settings(
    base_cfg: dict[str, Any],
    profile_mode: str,
) -> dict[str, Any]:
    """Build complete 581-key Bambu Studio 02.08 P1S `project_settings.config` with locked process & filament overrides."""
    cfg = copy.deepcopy(base_cfg)

    # Common Bambu Lab P1S 0.4 mm Hardened Steel + Textured PEI Plate baseline
    cfg["printer_model"] = "Bambu Lab P1S"
    cfg["printer_variant"] = "0.4"
    cfg["printer_settings_id"] = "Bambu Lab P1S 0.4 nozzle"
    cfg["nozzle_diameter"] = ["0.4"]
    cfg["nozzle_type"] = ["hardened_steel", "hardened_steel"]
    cfg["curr_bed_type"] = "Textured PEI Plate"

    # Common Open-X62 Support-Free Structural Process Settings
    cfg["initial_layer_print_height"] = "0.2"
    cfg["wall_generator"] = "arachne"
    cfg["wall_loops"] = "3"
    cfg["top_shell_layers"] = "4"
    cfg["bottom_shell_layers"] = "4"
    cfg["top_shell_thickness"] = "0.8"
    cfg["bottom_shell_thickness"] = "0.8"
    cfg["sparse_infill_pattern"] = "gyroid"
    cfg["enable_support"] = "0"
    cfg["support_critical_regions_only"] = "0"
    cfg["detect_thin_wall"] = "1"
    cfg["ensure_vertical_shell_thickness"] = "ensure_all"

    proc_diff = [
        "layer_height", "initial_layer_print_height", "wall_generator", "wall_loops",
        "top_shell_layers", "bottom_shell_layers", "top_shell_thickness", "bottom_shell_thickness",
        "sparse_infill_density", "sparse_infill_pattern", "enable_support", "brim_type", "brim_width",
        "outer_wall_speed", "inner_wall_speed", "sparse_infill_speed", "internal_solid_infill_speed",
        "top_surface_speed", "initial_layer_speed", "seam_position", "reduce_crossing_wall",
    ]
    fil_diff = [
        "filament_vendor", "filament_type", "filament_density", "filament_flow_ratio",
        "filament_max_volumetric_speed", "nozzle_temperature", "nozzle_temperature_initial_layer",
        "textured_plate_temp", "textured_plate_temp_initial_layer", "hot_plate_temp",
        "hot_plate_temp_initial_layer", "eng_plate_temp", "eng_plate_temp_initial_layer",
        "fan_min_speed", "fan_max_speed", "overhang_fan_speed", "close_fan_the_first_x_layers",
        "additional_cooling_fan_speed", "filament_retraction_length", "filament_retraction_speed",
        "filament_z_hop", "filament_multi_colour",
    ]
    prn_diff = ["nozzle_type", "curr_bed_type"]

    if profile_mode == "asa_cf08":
        cfg["print_settings_id"] = "0.16mm High Quality @BBL X1C"
        cfg["layer_height"] = "0.16"
        cfg["sparse_infill_density"] = "7%"
        cfg["brim_type"] = "outer_only"
        cfg["brim_width"] = "5"
        cfg["seam_position"] = "aligned"
        cfg["reduce_crossing_wall"] = "0"
        cfg["outer_wall_speed"] = ["60", "60"]
        cfg["inner_wall_speed"] = ["120", "120"]
        cfg["sparse_infill_speed"] = ["150", "150"]
        cfg["internal_solid_infill_speed"] = ["120", "120"]
        cfg["top_surface_speed"] = ["80", "80"]
        cfg["initial_layer_speed"] = ["40", "40"]

        cfg["filament_settings_id"] = ["Polymaker Fiberon ASA-CF08 @Open-X62 P1S 0.4"]
        _set_fil_val(cfg, "filament_vendor", ["Polymaker"], False)
        _set_fil_val(cfg, "filament_type", ["ASA-CF"], False)
        _set_fil_val(cfg, "filament_ids", ["GFB98"], False)
        _set_fil_val(cfg, "filament_multi_colour", ["#24272C"], False)
        _set_fil_val(cfg, "filament_density", ["1.09"], False)
        _set_fil_val(cfg, "filament_flow_ratio", ["0.96"])
        _set_fil_val(cfg, "filament_max_volumetric_speed", ["12"])
        _set_fil_val(cfg, "nozzle_temperature", ["275"])
        _set_fil_val(cfg, "nozzle_temperature_initial_layer", ["275"])
        _set_fil_val(cfg, "nozzle_temperature_range_low", ["260"], False)
        _set_fil_val(cfg, "nozzle_temperature_range_high", ["290"], False)
        for bk in ("textured_plate_temp", "textured_plate_temp_initial_layer", "hot_plate_temp", "hot_plate_temp_initial_layer", "eng_plate_temp", "eng_plate_temp_initial_layer"):
            _set_fil_val(cfg, bk, ["100"], False)
        _set_fil_val(cfg, "temperature_vitrification", ["100"], False)
        _set_fil_val(cfg, "close_fan_the_first_x_layers", ["4"], False)
        _set_fil_val(cfg, "fan_min_speed", ["10"], False)
        _set_fil_val(cfg, "fan_max_speed", ["15"], False)
        _set_fil_val(cfg, "overhang_fan_speed", ["35"], False)
        _set_fil_val(cfg, "additional_cooling_fan_speed", ["0"], False)
        _set_fil_val(cfg, "activate_air_filtration", ["0"], False)
        _set_fil_val(cfg, "filament_retraction_length", ["0.8"])
        _set_fil_val(cfg, "filament_retraction_speed", ["30"])
        _set_fil_val(cfg, "filament_z_hop", ["0.4"])
        cfg["filament_notes"] = "Polymaker Fiberon ASA-CF08: Dry 70-80C for 6-8h. Preheat enclosed P1S chamber 15-20 min at 100C bed before starting."
        cfg["different_settings_to_system"] = [";".join(proc_diff), ";".join(fil_diff), ";".join(prn_diff)]

    elif profile_mode == "lw_pla_foamed":
        cfg["print_settings_id"] = "0.20mm Standard @BBL X1C"
        cfg["layer_height"] = "0.2"
        cfg["sparse_infill_density"] = "8%"
        cfg["brim_type"] = "no_brim"
        cfg["brim_width"] = "0"
        cfg["seam_position"] = "nearest"
        cfg["reduce_crossing_wall"] = "1"
        cfg["reduce_infill_retraction_mode"] = "Always"
        cfg["outer_wall_speed"] = ["50", "50"]
        cfg["inner_wall_speed"] = ["55", "55"]
        cfg["sparse_infill_speed"] = ["60", "60"]
        cfg["internal_solid_infill_speed"] = ["55", "55"]
        cfg["top_surface_speed"] = ["50", "50"]
        cfg["initial_layer_speed"] = ["35", "35"]

        # Pre-load BOTH Slot 1 (Active Foaming 245C / 0.54 flow) AND Slot 2 (Unfoamed Crisp Snaps 202C / 0.98 flow)!
        cfg["filament_settings_id"] = [
            "Inland LW-PLA Active Foaming 245C (0.54 Flow) @Open-X62 P1S",
            "Inland LW-PLA Unfoamed Snaps 202C (0.98 Flow) @Open-X62 P1S",
        ]
        cfg["filament_vendor"] = ["Inland", "Inland"]
        cfg["filament_type"] = ["PLA-Aero", "PLA"]
        cfg["filament_ids"] = ["GFA07", "GFA01"]
        cfg["filament_multi_colour"] = ["#EAEAE2", "#C8D0D8"]
        cfg["filament_colour"] = ["#EAEAE2", "#C8D0D8"]
        cfg["filament_density"] = ["1.22", "1.22"]
        cfg["filament_diameter"] = ["1.75", "1.75"]
        cfg["filament_flow_ratio"] = ["0.54", "0.98"]
        cfg["filament_max_volumetric_speed"] = ["4.5", "12"]
        cfg["nozzle_temperature"] = ["245", "202"]
        cfg["nozzle_temperature_initial_layer"] = ["235", "205"]
        cfg["nozzle_temperature_range_low"] = ["195", "195"]
        cfg["nozzle_temperature_range_high"] = ["255", "220"]
        for bk, v2 in (
            ("textured_plate_temp", ["60", "55"]),
            ("textured_plate_temp_initial_layer", ["60", "55"]),
            ("hot_plate_temp", ["60", "55"]),
            ("hot_plate_temp_initial_layer", ["60", "55"]),
            ("eng_plate_temp", ["60", "55"]),
            ("eng_plate_temp_initial_layer", ["60", "55"]),
        ):
            cfg[bk] = v2
        cfg["temperature_vitrification"] = ["52", "52"]
        cfg["close_fan_the_first_x_layers"] = ["2", "1"]
        cfg["fan_min_speed"] = ["20", "80"]
        cfg["fan_max_speed"] = ["30", "100"]
        cfg["overhang_fan_speed"] = ["45", "100"]
        cfg["additional_cooling_fan_speed"] = ["0", "70"]
        cfg["activate_air_filtration"] = ["0", "0"]
        cfg["filament_retraction_length"] = ["0.6", "0.8"]
        cfg["filament_retraction_speed"] = ["35", "35"]
        cfg["filament_z_hop"] = ["0", "0.4"]
        cfg["z_hop"] = ["0", "0.4"]
        cfg["filament_is_support"] = ["0", "0"]
        cfg["filament_soluble"] = ["0", "0"]
        cfg["filament_map"] = ["1", "2"]
        cfg["filament_nozzle_map"] = ["0", "0"]
        cfg["filament_notes"] = (
            "Inland Active-Foaming LW-PLA: Slot 1 (245C, 0.54 flow, 4.5 mm^3/s, 0 Z-hop, Avoid Crossing Walls) foams ~1.85x "
            "for featherweight Frame + 18650 Deck. For crisp .002in snap clips with the SAME spool, print open-x62-lw-pla-unfoamed-snaps-p1s.3mf "
            "(Slot 2: 202C below foaming threshold, 0.98 flow) or print clips in Inland PLA Pro."
        )
        cfg["different_settings_to_system"] = [
            ";".join(proc_diff),
            ";".join(fil_diff),
            ";".join(fil_diff),
            ";".join(prn_diff),
        ]

    elif profile_mode == "lw_pla_unfoamed_snaps":
        cfg["print_settings_id"] = "0.16mm High Quality @BBL X1C"
        cfg["layer_height"] = "0.16"
        cfg["sparse_infill_density"] = "15%"
        cfg["brim_type"] = "no_brim"
        cfg["brim_width"] = "0"
        cfg["seam_position"] = "aligned"
        cfg["reduce_crossing_wall"] = "0"
        cfg["outer_wall_speed"] = ["60", "60"]
        cfg["inner_wall_speed"] = ["120", "120"]
        cfg["sparse_infill_speed"] = ["150", "150"]
        cfg["internal_solid_infill_speed"] = ["120", "120"]
        cfg["top_surface_speed"] = ["80", "80"]
        cfg["initial_layer_speed"] = ["45", "45"]

        cfg["filament_settings_id"] = ["Inland LW-PLA Unfoamed Crisp Snaps 202C (0.98 Flow) @Open-X62 P1S"]
        _set_fil_val(cfg, "filament_vendor", ["Inland"], False)
        _set_fil_val(cfg, "filament_type", ["PLA"], False)
        _set_fil_val(cfg, "filament_ids", ["GFA01"], False)
        _set_fil_val(cfg, "filament_multi_colour", ["#C8D0D8"], False)
        _set_fil_val(cfg, "filament_density", ["1.22"], False)
        _set_fil_val(cfg, "filament_flow_ratio", ["0.98"])
        _set_fil_val(cfg, "filament_max_volumetric_speed", ["12"])
        _set_fil_val(cfg, "nozzle_temperature", ["202"])
        _set_fil_val(cfg, "nozzle_temperature_initial_layer", ["205"])
        _set_fil_val(cfg, "nozzle_temperature_range_low", ["190"], False)
        _set_fil_val(cfg, "nozzle_temperature_range_high", ["212"], False)
        for bk in ("textured_plate_temp", "textured_plate_temp_initial_layer", "hot_plate_temp", "hot_plate_temp_initial_layer", "eng_plate_temp", "eng_plate_temp_initial_layer"):
            _set_fil_val(cfg, bk, ["55"], False)
        _set_fil_val(cfg, "temperature_vitrification", ["52"], False)
        _set_fil_val(cfg, "close_fan_the_first_x_layers", ["1"], False)
        _set_fil_val(cfg, "fan_min_speed", ["85"], False)
        _set_fil_val(cfg, "fan_max_speed", ["100"], False)
        _set_fil_val(cfg, "overhang_fan_speed", ["100"], False)
        _set_fil_val(cfg, "additional_cooling_fan_speed", ["70"], False)
        _set_fil_val(cfg, "filament_retraction_length", ["0.8"])
        _set_fil_val(cfg, "filament_retraction_speed", ["35"])
        _set_fil_val(cfg, "filament_z_hop", ["0.4"])
        cfg["filament_notes"] = "Companion 10-clip snap hardware plate printed at 202C (below LW-PLA foaming activation) using the SAME Inland LW-PLA spool for crisp .002in snap locking."
        cfg["different_settings_to_system"] = [";".join(proc_diff), ";".join(fil_diff), ";".join(prn_diff)]

    elif profile_mode == "pla_pro":
        cfg["print_settings_id"] = "0.16mm High Quality @BBL X1C"
        cfg["layer_height"] = "0.16"
        cfg["sparse_infill_density"] = "8%"
        cfg["brim_type"] = "no_brim"
        cfg["brim_width"] = "0"
        cfg["seam_position"] = "aligned"
        cfg["reduce_crossing_wall"] = "0"
        cfg["outer_wall_speed"] = ["80", "80"]
        cfg["inner_wall_speed"] = ["160", "160"]
        cfg["sparse_infill_speed"] = ["200", "200"]
        cfg["internal_solid_infill_speed"] = ["160", "160"]
        cfg["top_surface_speed"] = ["100", "100"]
        cfg["initial_layer_speed"] = ["50", "50"]

        cfg["filament_settings_id"] = ["Inland PLA Pro (PLA+) @Open-X62 P1S 0.4"]
        _set_fil_val(cfg, "filament_vendor", ["Inland"], False)
        _set_fil_val(cfg, "filament_type", ["PLA"], False)
        _set_fil_val(cfg, "filament_ids", ["GFA01"], False)
        _set_fil_val(cfg, "filament_multi_colour", ["#1E5AA8"], False)
        _set_fil_val(cfg, "filament_density", ["1.24"], False)
        _set_fil_val(cfg, "filament_flow_ratio", ["0.98"])
        _set_fil_val(cfg, "filament_max_volumetric_speed", ["18"])
        _set_fil_val(cfg, "nozzle_temperature", ["215"])
        _set_fil_val(cfg, "nozzle_temperature_initial_layer", ["220"])
        _set_fil_val(cfg, "nozzle_temperature_range_low", ["205"], False)
        _set_fil_val(cfg, "nozzle_temperature_range_high", ["225"], False)
        for bk in ("textured_plate_temp", "textured_plate_temp_initial_layer", "hot_plate_temp", "hot_plate_temp_initial_layer", "eng_plate_temp", "eng_plate_temp_initial_layer"):
            _set_fil_val(cfg, bk, ["55"], False)
        _set_fil_val(cfg, "temperature_vitrification", ["53"], False)
        _set_fil_val(cfg, "close_fan_the_first_x_layers", ["1"], False)
        _set_fil_val(cfg, "fan_min_speed", ["100"], False)
        _set_fil_val(cfg, "fan_max_speed", ["100"], False)
        _set_fil_val(cfg, "overhang_fan_speed", ["100"], False)
        _set_fil_val(cfg, "additional_cooling_fan_speed", ["70"], False)
        _set_fil_val(cfg, "filament_retraction_length", ["0.8"])
        _set_fil_val(cfg, "filament_retraction_speed", ["35"])
        _set_fil_val(cfg, "filament_z_hop", ["0.4"])
        cfg["filament_notes"] = "Inland PLA Pro (PLA+): 215C nozzle / 55C Textured PEI bed, 100% part fan + 70% aux fan. Crack P1S front door or top glass slightly to prevent PLA heat creep."
        cfg["different_settings_to_system"] = [";".join(proc_diff), ";".join(fil_diff), ";".join(prn_diff)]
    else:
        raise ValueError(f"Unknown profile_mode: {profile_mode}")

    return cfg


def write_bambu_p1s_3mf(
    out_3mf_path: Path,
    prepared_objects: list[dict[str, Any]],
    project_cfg: dict[str, Any],
    title: str,
    description: str,
    hex_color: str,
) -> dict[str, Any]:
    """Package prepared mesh objects + Bambu Studio 02.08 configs into a verified `.3mf` archive."""
    today = datetime.date.today().isoformat()
    ns_uuid = uuid.UUID("6ba7b810-9dad-11d1-80b4-00c04fd430c8")

    def det_uuid(tag: str) -> str:
        return str(uuid.uuid5(ns_uuid, f"open-x62:{out_3mf_path.name}:{tag}"))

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

    model_rels_lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">',
    ]
    res_lines = []
    build_lines = [f' <build p:UUID="{det_uuid("build")}">']
    ms_obj_lines = []
    ms_inst_lines = []
    ms_asm_lines = []
    plate_bboxes = []
    object_files: dict[str, str] = {}

    for idx, pobj in enumerate(prepared_objects, start=1):
        obj_file_rel = f"/3D/Objects/object_{idx}.model"
        wrapper_id = idx + 1
        identify_id = 100 + idx
        name = pobj["name"]
        verts = pobj["verts"]
        tris = pobj["tris"]
        cx, cy, cz = pobj["center"]
        bx0, by0, bx1, by1 = pobj["bbox_2d"]
        plate_bboxes.append((name, (bx0, by0, bx1, by1)))

        model_rels_lines.append(
            f' <Relationship Target="{obj_file_rel}" Id="rel-{idx}" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
        )

        # Sub-object mesh XML
        v_str = "\n".join(f'     <vertex x="{vx:.6f}" y="{vy:.6f}" z="{vz:.6f}"/>' for vx, vy, vz in verts)
        t_str = "\n".join(f'     <triangle v1="{t0}" v2="{t1}" v3="{t2}"/>' for t0, t1, t2 in tris)
        sub_xml = (
            '<?xml version="1.0" encoding="UTF-8"?>\n'
            '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
            'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
            'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p">\n'
            ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
            ' <resources>\n'
            f'  <object id="1" p:UUID="{det_uuid(f"mesh_{idx}")}" type="model">\n'
            '   <mesh>\n'
            f'    <vertices>\n{v_str}\n    </vertices>\n'
            f'    <triangles>\n{t_str}\n    </triangles>\n'
            '   </mesh>\n'
            '  </object>\n'
            ' </resources>\n'
            ' <build/>\n'
            '</model>\n'
        )
        object_files[f"3D/Objects/object_{idx}.model"] = sub_xml

        tx_plate = 128.0 + cx
        ty_plate = 128.0 + cy
        tz_plate = cz

        res_lines.append(
            f'  <object id="{wrapper_id}" p:UUID="{det_uuid(f"wrap_{idx}")}" type="model">\n'
            '   <components>\n'
            f'    <component p:path="{obj_file_rel}" objectid="1" p:UUID="{det_uuid(f"comp_{idx}")}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
            '   </components>\n'
            '  </object>'
        )
        build_lines.append(
            f'  <item objectid="{wrapper_id}" p:UUID="{det_uuid(f"item_{idx}")}" '
            f'transform="1 0 0 0 1 0 0 0 1 {tx_plate:.6f} {ty_plate:.6f} {tz_plate:.6f}" printable="1"/>'
        )

        ms_obj_lines.append(
            f'  <object id="{wrapper_id}">\n'
            f'    <metadata key="name" value="{name}"/>\n'
            '    <metadata key="extruder" value="1"/>\n'
            f'    <metadata face_count="{len(tris)}"/>\n'
            f'    <part id="1" subtype="normal_part" uuid="{det_uuid(f"part_{idx}")}">\n'
            f'      <metadata key="name" value="{name}"/>\n'
            '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
            f'      <metadata key="source_file" value="{name}.stl"/>\n'
            '      <metadata key="source_object_id" value="0"/>\n'
            '      <metadata key="source_volume_id" value="0"/>\n'
            f'      <metadata key="source_offset_x" value="{cx:.6f}"/>\n'
            f'      <metadata key="source_offset_y" value="{cy:.6f}"/>\n'
            f'      <metadata key="source_offset_z" value="{cz:.6f}"/>\n'
            f'      <mesh_stat face_count="{len(tris)}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n'
            '    </part>\n'
            '  </object>'
        )
        ms_inst_lines.append(
            '    <model_instance>\n'
            f'      <metadata key="object_id" value="{wrapper_id}"/>\n'
            '      <metadata key="instance_id" value="0"/>\n'
            f'      <metadata key="identify_id" value="{identify_id}"/>\n'
            '    </model_instance>'
        )
        ms_asm_lines.append(
            f'   <assemble_item object_id="{wrapper_id}" instance_id="0" '
            f'transform="1 0 0 0 1 0 0 0 1 {cx:.6f} {cy:.6f} {cz:.6f}" offset="0 0 0" />'
        )

    model_rels_lines.append("</Relationships>\n")
    build_lines.append(" </build>")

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
        + "\n".join(res_lines)
        + "\n </resources>\n"
        + "\n".join(build_lines)
        + "\n</model>\n"
    )

    model_settings_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<config>\n'
        + "\n".join(ms_obj_lines)
        + "\n  <plate>\n"
        '    <metadata key="plater_id" value="1"/>\n'
        f'    <metadata key="plater_name" value="{title}"/>\n'
        '    <metadata key="locked" value="false"/>\n'
        '    <metadata key="filament_map_mode" value="Auto For Flush"/>\n'
        '    <metadata key="filament_maps" value="1"/>\n'
        '    <metadata key="filament_volume_maps" value="0"/>\n'
        '    <metadata key="thumbnail_file" value="Metadata/plate_1.png"/>\n'
        '    <metadata key="thumbnail_no_light_file" value="Metadata/plate_no_light_1.png"/>\n'
        '    <metadata key="top_file" value="Metadata/top_1.png"/>\n'
        + "\n".join(ms_inst_lines)
        + "\n  </plate>\n"
        "  <assemble>\n"
        + "\n".join(ms_asm_lines)
        + "\n  </assemble>\n"
        "</config>\n"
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

    all_x0 = min(b[0] for _, b in plate_bboxes)
    all_y0 = min(b[1] for _, b in plate_bboxes)
    all_x1 = max(b[2] for _, b in plate_bboxes)
    all_y1 = max(b[3] for _, b in plate_bboxes)
    assert all_x0 >= 2.0 and all_y0 >= 2.0 and all_x1 <= 254.0 and all_y1 <= 254.0, (
        f"3MF plate bounds [{all_x0:.1f},{all_y0:.1f}..{all_x1:.1f},{all_y1:.1f}] exceed P1S 256x256 mm!"
    )

    plate_1_json = json.dumps({
        "bbox_all": [round(all_x0, 3), round(all_y0, 3), round(all_x1, 3), round(all_y1, 3)],
        "bbox_objects": [
            {
                "area": round((bx1 - bx0) * (by1 - by0), 2),
                "bbox": [round(bx0, 3), round(by0, 3), round(bx1, 3), round(by1, 3)],
                "id": 100 + i,
                "layer_height": float(project_cfg["layer_height"]),
                "name": nm,
            }
            for i, (nm, (bx0, by0, bx1, by1)) in enumerate(plate_bboxes, start=1)
        ],
        "bed_type": "textured_plate",
        "filament_colors": project_cfg.get("filament_multi_colour", [hex_color]),
        "filament_ids": project_cfg.get("filament_ids", ["GFA01"]),
        "first_extruder": 0,
        "is_seq_print": False,
        "nozzle_diameter": 0.4,
        "version": 2,
    }, indent=2)

    thumb_512 = _make_thumbnail_png_bytes(plate_bboxes, hex_color, title, (512, 512))
    thumb_128 = _make_thumbnail_png_bytes(plate_bboxes, hex_color, title, (128, 128))

    out_3mf_path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out_3mf_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        zf.writestr("[Content_Types].xml", content_types_xml)
        zf.writestr("_rels/.rels", root_rels_xml)
        zf.writestr("3D/3dmodel.model", top_model_xml)
        zf.writestr("3D/_rels/3dmodel.model.rels", "\n".join(model_rels_lines))
        for fn, xml_txt in object_files.items():
            zf.writestr(fn, xml_txt)
        zf.writestr("Metadata/project_settings.config", json.dumps(project_cfg, indent=4, sort_keys=True))
        zf.writestr("Metadata/model_settings.config", model_settings_xml)
        zf.writestr("Metadata/slice_info.config", slice_info_xml)
        zf.writestr("Metadata/plate_1.json", plate_1_json)
        zf.writestr("Metadata/filament_sequence.json", '{"plate_1":{"nozzle_sequence":[],"optimal_assignment":[],"sequence":[]}}')
        zf.writestr("Metadata/plate_1.png", thumb_512)
        zf.writestr("Metadata/plate_no_light_1.png", thumb_512)
        zf.writestr("Metadata/top_1.png", thumb_512)
        zf.writestr("Metadata/plate_1_small.png", thumb_128)

    # Privacy & integrity self-audit on generated .3mf archive
    with zipfile.ZipFile(out_3mf_path, "r") as zf:
        for n in zf.namelist():
            raw = zf.read(n)
            assert b"c:\\users\\" not in raw.lower(), f"Local path leak in {out_3mf_path.name}:{n}"
            assert b"2408266783" not in raw, f"Legacy user ID leak in {out_3mf_path.name}:{n}"

    return {
        "file": str(out_3mf_path.name),
        "size-kb": round(out_3mf_path.stat().st_size / 1024.0, 1),
        "objects-count": len(prepared_objects),
        "total-triangles": sum(len(o["tris"]) for o in prepared_objects),
        "plate-bbox-mm": [round(all_x0, 2), round(all_y0, 2), round(all_x1, 2), round(all_y1, 2)],
        "filament-settings-id": project_cfg["filament_settings_id"],
        "nozzle-temp-c": project_cfg["nozzle_temperature"],
        "bed-temp-c": project_cfg["textured_plate_temp"],
        "flow-ratio": project_cfg["filament_flow_ratio"],
        "layer-height-mm": project_cfg["layer_height"],
        "wall-loops": project_cfg["wall_loops"],
        "infill": f'{project_cfg["sparse_infill_density"]} {project_cfg["sparse_infill_pattern"]}',
    }


def generate_all_bambu_p1s_3mfs(
    centered_named_parts: list[tuple[str, Solid]],
    root_dir: Path,
) -> list[dict[str, Any]]:
    """Tessellate all 12 unified Open-X62 solids once and package all Bambu Lab P1S `.3mf` profiles."""
    out_dir = root_dir / "bambu-p1s"
    base_cfg_path = out_dir / "bambu-p1s-template-settings.json"
    base_cfg = json.loads(base_cfg_path.read_text(encoding="utf-8"))

    prepared_all: list[dict[str, Any]] = []
    for nm, solid in centered_named_parts:
        verts, tris, center, bbox_2d = _solid_to_indexed_mesh(solid, tolerance=0.015, angular_tolerance=0.1)
        prepared_all.append({
            "name": nm,
            "verts": verts,
            "tris": tris,
            "center": center,
            "bbox_2d": bbox_2d,
        })

    # Compact centered layout for the 10 small snap clips alone (for optional unfoamed LW-PLA 202C hardware plate!)
    snap_only_raw = [o for o in prepared_all if o["name"] not in ("open-x62-unibody-frame", "open-x62-18650-dorsal-deck")]
    sx_min = min(o["bbox_2d"][0] - 128.0 for o in snap_only_raw)
    sx_max = max(o["bbox_2d"][2] - 128.0 for o in snap_only_raw)
    sy_min = min(o["bbox_2d"][1] - 128.0 for o in snap_only_raw)
    sy_max = max(o["bbox_2d"][3] - 128.0 for o in snap_only_raw)
    scx, scy = 0.5 * (sx_min + sx_max), 0.5 * (sy_min + sy_max)
    prepared_snaps: list[dict[str, Any]] = []
    for o in snap_only_raw:
        ox, oy, oz = o["center"]
        bx0, by0, bx1, by1 = o["bbox_2d"]
        prepared_snaps.append({
            "name": o["name"],
            "verts": o["verts"],
            "tris": o["tris"],
            "center": (ox - scx, oy - scy, oz),
            "bbox_2d": (bx0 - scx, by0 - scy, bx1 - scx, by1 - scy),
        })

    manifests = [
        write_bambu_p1s_3mf(
            out_dir / "open-x62-asa-cf08-p1s.3mf",
            prepared_all,
            _build_project_settings(base_cfg, "asa_cf08"),
            title="Open-X62 — Polymaker Fiberon ASA-CF08 (P1S 0.4)",
            description="Unified Open-X62 12-part airframe kit pre-configured for Polymaker Fiberon ASA-CF08 (275C/100C, 0.96 flow, 3 Arachne walls, 7% Gyroid, 5mm outer brim, Supports OFF).",
            hex_color="#3A3F47",
        ),
        write_bambu_p1s_3mf(
            out_dir / "open-x62-lw-pla-p1s.3mf",
            prepared_all,
            _build_project_settings(base_cfg, "lw_pla_foamed"),
            title="Open-X62 — Inland Active-Foaming LW-PLA (P1S 0.4)",
            description="Unified Open-X62 12-part airframe kit pre-configured for Inland Active-Foaming LW-PLA (245C, 0.54 flow, 4.5 mm^3/s constant foaming, 0 Z-hop, Avoid Crossing Walls; Slot 2 pre-loaded with 202C unfoamed snap preset).",
            hex_color="#E8E8DF",
        ),
        write_bambu_p1s_3mf(
            out_dir / "open-x62-lw-pla-unfoamed-snaps-p1s.3mf",
            prepared_snaps,
            _build_project_settings(base_cfg, "lw_pla_unfoamed_snaps"),
            title="Open-X62 — LW-PLA Unfoamed Crisp Snap Clips (202C)",
            description="Optional 10-clip snap hardware plate printed at 202C (below LW-PLA foaming activation) using the SAME Inland LW-PLA spool for crisp .002in snap locking.",
            hex_color="#B8C4D0",
        ),
        write_bambu_p1s_3mf(
            out_dir / "open-x62-pla-pro-p1s.3mf",
            prepared_all,
            _build_project_settings(base_cfg, "pla_pro"),
            title="Open-X62 — Inland PLA Pro / PLA+ (P1S 0.4)",
            description="Unified Open-X62 12-part airframe kit pre-configured for Inland PLA Pro / PLA+ (215C/55C, 0.98 flow, 3 Arachne walls, 8% Gyroid, 100% fan, Supports OFF).",
            hex_color="#2A6BC2",
        ),
    ]
    (out_dir / "bambu-p1s-3mf-manifest.json").write_text(json.dumps(manifests, indent=2), encoding="utf-8")
    return manifests
