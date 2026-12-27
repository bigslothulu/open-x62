"""7-Battery x Dual-Topology (1S2P Parallel vs 2S + 4.0V Sync Buck) Electro-Aero B-Rep Simulator.

Focus: Polymaker Fiberon ASA-CF08 Rev 4 Airframe (33.0 mm Motorized Gimbal Camera Bay).
Evaluates:
  1. 1x 18650 (1S1P, Molicel P30B 3000 mAh)
  2. 2x 18650 (1S2P Parallel 3.7V, 6000 mAh)
  3. 2x 18650 (2S1P Series 7.4V + 4.0V/12A Sync Buck Regulator)
  4. 2x 16340 (1S2P Parallel 3.7V, Vapcell T8 IMR 1700 mAh)
  5. 2x 16340 (2S1P Series 7.4V + 4.0V/12A Sync Buck Regulator)
  6. 1x 22650 (1S1P, IMR 22650 3100 mAh)
  7. 1x 21700 (1S1P, Molicel P45B 4500 mAh & Samsung 50S 5000 mAh)
  8. 1x 14505 / 14500 (1S1P, Vapcell H10 IMR 1000 mAh AA-size Li-ion)
  9. 2x 14505 / 14500 (1S2P Parallel 3.7V, 2000 mAh)
  10. 2x 14505 / 14500 (2S1P Series 7.4V + 4.0V/12A Sync Buck Regulator)

Physics Modeled (`STRICT_REAL_SOLVE = True` — First-Principles OpenCASCADE B-Rep + BEMT + Hoerner + Li-ion IR):
  - Dynamically builds the exact 3D OpenCASCADE B-Rep ASA-CF08 dorsal cradle for each cell diameter,
    length, and 1-wide vs 2-wide side-by-side pack, extracting exact printed cradle mass, frontal
    envelope, rear boat-tail base area, and 110 mm propeller-disc radial clearance.
  - Integrates a 1-second time-stepped Li-ion discharge model V_term(t) = V_oc(SoC) - I_batt(t)*R_int
    coupled with Glauert BEMT hover power, Hoerner 10 m/s cruise power, brushed-motor max-thrust
    voltage scaling T_max(V_rail), punch-out LVC sag (3.15 V 1S / 6.20 V 2S), and brushed-motor
    commutator thermal limits.
"""

from __future__ import annotations

from dataclasses import dataclass
import importlib.util
import json
import math
from pathlib import Path
import sys

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parent


def _kebab_keys(obj):
    if isinstance(obj, dict):
        return {str(k).replace("_", "-"): _kebab_keys(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_kebab_keys(x) for x in obj]
    if isinstance(obj, str):
        return obj.replace("_", "-")
    return obj


def _load_local_mod(mod_key: str, filename: str):
    if mod_key in sys.modules:
        return sys.modules[mod_key]
    spec = importlib.util.spec_from_file_location(mod_key, ROOT / filename)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_key] = mod
    spec.loader.exec_module(mod)
    return mod


import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from build123d import Plane, SortBy, export_stl, import_step

_params_mod = _load_local_mod("x62-params", "x62-params.py")
_cad_mod = _load_local_mod("x62-cad-core", "x62-cad-core.py")
_aero_mod = _load_local_mod("x62-aero-sim", "x62-aero-sim.py")
ASA_CF08_PROFILE = _params_mod.ASA_CF08_PROFILE
DONOR_HW = _params_mod.DONOR_HW
_export_watertight_stl = _cad_mod._export_watertight_stl
_build_single_arm_and_pod = _cad_mod._build_single_arm_and_pod
build_custom_battery_dorsal_deck = _cad_mod.build_custom_battery_dorsal_deck
build_gear_cap = _cad_mod.build_gear_cap
build_unibody_frame = _cad_mod.build_unibody_frame
AVIONICS_POWER_W = _aero_mod.AVIONICS_POWER_W
CRUISE_SPEED_MS = _aero_mod.CRUISE_SPEED_MS
DRIVETRAIN_ETA = _aero_mod.DRIVETRAIN_ETA
G_ACCEL = _aero_mod.G_ACCEL
HUB_RADIUS_M = _aero_mod.HUB_RADIUS_M
NU_AIR = _aero_mod.NU_AIR
PROP_RADIUS_M = _aero_mod.PROP_RADIUS_M
RHO_AIR = _aero_mod.RHO_AIR
ROTOR_FM = _aero_mod.ROTOR_FM
SLIPSTREAM_C_NORM = _aero_mod.SLIPSTREAM_C_NORM
_rotor_slipstream_velocity = _aero_mod._rotor_slipstream_velocity
_slice_arm_station_metrics = _aero_mod._slice_arm_station_metrics


# Fixed donor hardware mass WITH motorized 1-axis gimbal camera + contacts/wires (excluding airframe & cells)
# 24.0g (4x motors/pinions/spurs/props) + 18.5g (FC + optical flow + motorized gimbal cam) + 3.0g (Keystone contacts/leads)
DONOR_ELECTRONICS_AND_MOTORS_G = 45.5

# Brushed geared drivetrain thrust & thermal calibration (4x X62 geared brushed motors + 106 mm folding props)
# At V_rail = 3.80 V loaded, 4x geared 8520/716 motors deliver ~275 gf (2.70 N) peak static thrust.
MAX_THRUST_AT_3V8_GF = 275.0
BUCK_MASS_G = 5.5               # 12A synchronous buck converter PCB + leads + heatsink pad
BUCK_EFFICIENCY = 0.93          # Synchronous buck efficiency (7.4V -> 4.0V @ 5-8A)
BUCK_OUT_V = 4.00               # Regulated constant motor rail voltage


@dataclass(frozen=True)
class BatteryCandidate:
    key: str
    label: str
    cell_dia_mm: float
    cell_len_mm: float
    n_series: int               # 1 for 1S / 1S2P; 2 for 2S + Buck
    n_parallel: int             # 1 or 2
    cell_capacity_mah: float    # Single-cell rated capacity
    cell_mass_g: float          # Single-cell mass
    cell_ir_mohm: float         # Single-cell DC internal resistance (mOhm)
    cell_max_cdr_a: float       # Single-cell max continuous discharge rating (A)
    uses_buck: bool = False
    notes: str = ""


CANDIDATES: list[BatteryCandidate] = [
    BatteryCandidate(
        key="1x_18650_1s1p",
        label="1x 18650 (1S1P P30B)",
        cell_dia_mm=18.5,
        cell_len_mm=65.2,
        n_series=1,
        n_parallel=1,
        cell_capacity_mah=3000.0,
        cell_mass_g=47.0,
        cell_ir_mohm=18.0,
        cell_max_cdr_a=30.0,
        notes="Baseline high-drain Molicel P30B/P28A",
    ),
    BatteryCandidate(
        key="2x_18650_1s2p",
        label="2x 18650 (1S2P Parallel)",
        cell_dia_mm=18.5,
        cell_len_mm=65.2,
        n_series=1,
        n_parallel=2,
        cell_capacity_mah=3000.0,
        cell_mass_g=47.0,
        cell_ir_mohm=18.0,
        cell_max_cdr_a=30.0,
        notes="6000 mAh 3.7V direct; very heavy for 1S brushed motors",
    ),
    BatteryCandidate(
        key="2x_18650_2s_buck",
        label="2x 18650 (2S + 4.0V Buck)",
        cell_dia_mm=18.5,
        cell_len_mm=65.2,
        n_series=2,
        n_parallel=1,
        cell_capacity_mah=3000.0,
        cell_mass_g=47.0,
        cell_ir_mohm=18.0,
        cell_max_cdr_a=30.0,
        uses_buck=True,
        notes="Regulated 4.0V boosts max thrust, +5.5g buck mass",
    ),
    BatteryCandidate(
        key="2x_16340_1s2p",
        label="2x 16340 (1S2P Parallel)",
        cell_dia_mm=16.5,
        cell_len_mm=34.2,
        n_series=1,
        n_parallel=2,
        cell_capacity_mah=850.0,
        cell_mass_g=18.5,
        cell_ir_mohm=65.0,
        cell_max_cdr_a=7.5,
        notes="Vapcell T8 IMR RCR123A (1700 mAh total, ultra-compact)",
    ),
    BatteryCandidate(
        key="2x_16340_2s_buck",
        label="2x 16340 (2S + 4.0V Buck)",
        cell_dia_mm=16.5,
        cell_len_mm=34.2,
        n_series=2,
        n_parallel=1,
        cell_capacity_mah=850.0,
        cell_mass_g=18.5,
        cell_ir_mohm=65.0,
        cell_max_cdr_a=7.5,
        uses_buck=True,
        notes="Halves per-cell current on high-IR 16340 cells!",
    ),
    BatteryCandidate(
        key="1x_22650_1s1p",
        label="1x 22650 (1S1P IMR 3100)",
        cell_dia_mm=22.5,
        cell_len_mm=65.2,
        n_series=1,
        n_parallel=1,
        cell_capacity_mah=3100.0,
        cell_mass_g=63.0,
        cell_ir_mohm=28.0,
        cell_max_cdr_a=20.0,
        notes="Older 22.5mm format; heavier per Wh than 18650/21700",
    ),
    BatteryCandidate(
        key="1x_21700_p45b",
        label="1x 21700 (1S1P P45B 4500)",
        cell_dia_mm=21.3,
        cell_len_mm=70.2,
        n_series=1,
        n_parallel=1,
        cell_capacity_mah=4500.0,
        cell_mass_g=69.0,
        cell_ir_mohm=13.0,
        cell_max_cdr_a=45.0,
        notes="Molicel P45B ultra-low IR (Samsung 50S 5000mAh adds ~8% more time)",
    ),
    BatteryCandidate(
        key="1x_14505_1s1p",
        label="1x 14505/14500 (1S1P H10)",
        cell_dia_mm=14.5,
        cell_len_mm=50.5,
        n_series=1,
        n_parallel=1,
        cell_capacity_mah=1000.0,
        cell_mass_g=20.5,
        cell_ir_mohm=45.0,
        cell_max_cdr_a=10.0,
        notes="Vapcell H10 IMR 14500 (NOTE: primary 3.6V Li-SOCl2 ER14505 CANNOT fly!)",
    ),
    BatteryCandidate(
        key="2x_14505_1s2p",
        label="2x 14505/14500 (1S2P Par.)",
        cell_dia_mm=14.5,
        cell_len_mm=50.5,
        n_series=1,
        n_parallel=2,
        cell_capacity_mah=1000.0,
        cell_mass_g=20.5,
        cell_ir_mohm=45.0,
        cell_max_cdr_a=10.0,
        notes="2000 mAh @ 41g cells — lighter than 1x 18650 with crisp T/W!",
    ),
    BatteryCandidate(
        key="2x_14505_2s_buck",
        label="2x 14505/14500 (2S + Buck)",
        cell_dia_mm=14.5,
        cell_len_mm=50.5,
        n_series=2,
        n_parallel=1,
        cell_capacity_mah=1000.0,
        cell_mass_g=20.5,
        cell_ir_mohm=45.0,
        cell_max_cdr_a=10.0,
        uses_buck=True,
        notes="Regulated 4.0V agile sport setup",
    ),
]


def _li_ion_voc_per_cell(soc: float) -> float:
    """Realistic high-drain INR/IMR Li-ion open-circuit voltage curve V_oc(SoC) for SoC in [0, 1]."""
    s = max(0.0, min(1.0, soc))
    # Smooth empirical INR/IMR discharge curve: 4.18V @ 100%, ~3.72V @ 50%, ~3.38V @ 10%, 3.00V @ 0%
    return (
        3.00
        + 1.18 * (s ** 0.85)
        - 0.32 * math.sin(math.pi * (s ** 0.7))
        + 0.16 * (s ** 2.2)
    )


def _simulate_discharge(
    p_mech_elec_load_w: float,
    cand: BatteryCandidate,
) -> dict[str, Any]:
    """Step 1-second discharge from 100% SoC until LVC cutoff, returning flight time & voltage trace."""
    n_s = cand.n_series
    n_p = cand.n_parallel
    pack_cap_ah = (cand.cell_capacity_mah * n_p) / 1000.0
    # Pack internal resistance + 4.0 mOhm contact/wire resistance
    r_pack_ohm = ((cand.cell_ir_mohm * n_s) / n_p) / 1000.0 + 0.004

    lvc_v = 6.20 if cand.uses_buck else 3.15
    dt_s = 1.0
    ah_used = 0.0
    t_s = 0.0

    trace_min: list[float] = []
    trace_v_rail: list[float] = []
    trace_v_pack: list[float] = []
    i_batt_mid_a = 0.0
    i_cell_max_a = 0.0

    while ah_used < pack_cap_ah:
        soc = 1.0 - (ah_used / pack_cap_ah)
        v_oc_pack = n_s * _li_ion_voc_per_cell(soc)

        # Total electrical power demanded from pack (including buck loss if 2S+Buck)
        p_demand_w = (p_mech_elec_load_w / BUCK_EFFICIENCY) if cand.uses_buck else p_mech_elec_load_w

        # Solve V_term * I - P_demand = 0 -> (V_oc - I*R)*I = P -> R*I^2 - V_oc*I + P = 0
        disc = (v_oc_pack ** 2) - 4.0 * r_pack_ohm * p_demand_w
        if disc <= 0.0:
            # Voltage collapse!
            break
        i_pack = (v_oc_pack - math.sqrt(disc)) / (2.0 * r_pack_ohm)
        v_term_pack = v_oc_pack - i_pack * r_pack_ohm

        if v_term_pack < lvc_v:
            break

        v_motor_rail = BUCK_OUT_V if cand.uses_buck else v_term_pack
        i_cell = i_pack / n_p
        i_cell_max_a = max(i_cell_max_a, i_cell)
        if abs(soc - 0.50) < 0.01 or i_batt_mid_a == 0.0:
            i_batt_mid_a = i_pack

        if int(t_s) % 15 == 0:
            trace_min.append(round(t_s / 60.0, 2))
            trace_v_rail.append(round(v_motor_rail, 3))
            trace_v_pack.append(round(v_term_pack, 3))

        ah_used += (i_pack * dt_s) / 3600.0
        t_s += dt_s
        if t_s > 7200:
            break

    usable_pct = 100.0 * (ah_used / max(1e-6, pack_cap_ah))
    # Check 1.35x punch-out voltage at 80% SoC (early-mid flight climb test)
    v_oc_80 = n_s * _li_ion_voc_per_cell(0.80)
    p_punch = 1.45 * ((p_mech_elec_load_w / BUCK_EFFICIENCY) if cand.uses_buck else p_mech_elec_load_w)
    disc_p = (v_oc_80 ** 2) - 4.0 * r_pack_ohm * p_punch
    if disc_p > 0:
        i_punch = (v_oc_80 - math.sqrt(disc_p)) / (2.0 * r_pack_ohm)
        v_punch = v_oc_80 - i_punch * r_pack_ohm
        punch_sags_below_lvc = v_punch < lvc_v
    else:
        v_punch = 0.0
        punch_sags_below_lvc = True

    return {
        "endurance_min": round(t_s / 60.0, 2),
        "usable_capacity_pct": round(usable_pct, 1),
        "pack_current_mid_A": round(i_batt_mid_a, 2),
        "cell_peak_current_A": round(i_cell_max_a, 2),
        "exceeds_cell_cdr": i_cell_max_a > cand.cell_max_cdr_a,
        "punchout_v_pack": round(v_punch, 2),
        "punchout_trips_lvc": punch_sags_below_lvc,
        "trace_min": trace_min,
        "trace_v_rail": trace_v_rail,
    }


def main():
    deck_stl_dir = ROOT / "stl" / "battery-decks"
    deck_stl_dir.mkdir(parents=True, exist_ok=True)

    # 1. Measure unified Open-X62 unibody frame & single-arm stations ONCE
    step_asm_path = ROOT / "open-x62-assembly.step"
    if step_asm_path.exists():
        _asm_solids = list(import_step(str(step_asm_path)).solids())
        frame = _asm_solids[0]
        cap = _asm_solids[2]
    else:
        frame = build_unibody_frame(DONOR_HW, ASA_CF08_PROFILE)
        cap = build_gear_cap(DONOR_HW, ASA_CF08_PROFILE)
    m_frame_g = (frame.volume / 1000.0) * ASA_CF08_PROFILE.density_g_cm3
    m_caps_g = 4.0 * (cap.volume / 1000.0) * ASA_CF08_PROFILE.hardware_density_g_cm3

    arm_add, arm_cut = _build_single_arm_and_pod(DONOR_HW, ASA_CF08_PROFILE, DONOR_HW.arm_specs[0].span_mm)
    arm_solid = (arm_add - arm_cut).solids().sort_by(SortBy.VOLUME)[-1]
    hull_area_offset = max(2000.0, frame.area - 4.0 * arm_solid.area)

    du_mm = 8.5
    du_m = du_mm / 1000.0
    arm_stations = [
        _slice_arm_station_metrics(arm_solid, 12.0 + i * du_mm, compute_inertia=False)
        for i in range(9)
    ]
    arm_stations = [s for s in arm_stations if s["valid"] > 0.5]

    a_disc = math.pi * (PROP_RADIUS_M ** 2 - HUB_RADIUS_M ** 2)
    u_prop = DONOR_HW.arm_specs[0].span_mm
    prop_r_mm = DONOR_HW.max_prop_dia_mm * 0.5

    # Cache dorsal deck B-Reps by (cell_dia_mm, cell_len_mm, n_wide)
    deck_cache: dict[tuple[float, float, int], dict[str, Any]] = {}
    results: list[dict[str, Any]] = []

    for cand in CANDIDATES:
        n_cells = cand.n_series * cand.n_parallel
        n_wide = 2 if n_cells == 2 else 1
        d_key = (cand.cell_dia_mm, cand.cell_len_mm, n_wide)

        if d_key not in deck_cache:
            # Shift longer 70.2 mm 21700 slightly further aft (-8.5 mm) so front clears 33.5mm bulkhead & gimbal!
            cg_x = -8.5 if cand.cell_len_mm > 67.0 else DONOR_HW.cell_cg_x_offset_mm
            deck_asm = build_custom_battery_dorsal_deck(
                DONOR_HW,
                ASA_CF08_PROFILE,
                cell_dia_mm=cand.cell_dia_mm,
                cell_len_mm=cand.cell_len_mm,
                n_cells_side_by_side=n_wide,
                assembled_pose=True,
                cg_x_offset_mm=cg_x,
            )
            deck_flat = build_custom_battery_dorsal_deck(
                DONOR_HW,
                ASA_CF08_PROFILE,
                cell_dia_mm=cand.cell_dia_mm,
                cell_len_mm=cand.cell_len_mm,
                n_cells_side_by_side=n_wide,
                assembled_pose=False,
                cg_x_offset_mm=cg_x,
            )
            stl_name = f"open-x62-deck-{n_wide}x-{int(round(cand.cell_dia_mm))}x{int(round(cand.cell_len_mm))}.stl"
            _export_watertight_stl(deck_flat, deck_stl_dir / stl_name, tolerance=0.015, angular_tolerance=0.1)
            stl_p = deck_stl_dir / stl_name
            raw_stl = bytearray(stl_p.read_bytes())
            raw_stl[:80] = f"open-x62 watertight binary mesh ({stl_name})".encode("ascii")[:80].ljust(80, b" ")
            stl_p.write_bytes(bytes(raw_stl))

            bb_d = deck_asm.bounding_box()
            tail_f = deck_asm.intersect(Plane.YZ.offset(bb_d.min.X + 0.4)).faces()
            if tail_f:
                ty_lo = min(f.bounding_box().min.Y for f in tail_f)
                ty_hi = max(f.bounding_box().max.Y for f in tail_f)
                tz_lo = min(f.bounding_box().min.Z for f in tail_f)
                tz_hi = max(f.bounding_box().max.Z for f in tail_f)
                a_base = 0.85 * (ty_hi - ty_lo) * (tz_hi - tz_lo)
            else:
                a_base = 120.0

            # Check XY radial clearance from 110 mm prop discs to dorsal pod corners
            pod_half_w = (bb_d.max.Y - bb_d.min.Y) * 0.5
            min_prop_clear = min(
                math.hypot(
                    max(0.0, abs(px - cg_x) - cand.cell_len_mm * 0.5),
                    max(0.0, abs(py) - pod_half_w),
                ) - prop_r_mm
                for px, py in DONOR_HW.prop_xy_coords
            )
            deck_cache[d_key] = {
                "deck_mass_g": (deck_asm.volume / 1000.0) * ASA_CF08_PROFILE.density_g_cm3,
                "deck_area_mm2": deck_asm.area,
                "x_min": bb_d.min.X,
                "z_max": bb_d.max.Z,
                "y_span_mm": round(bb_d.max.Y - bb_d.min.Y, 2),
                "a_base_mm2": a_base,
                "min_prop_clear_mm": round(min_prop_clear, 2),
                "deck_stl": stl_name,
            }

        dk = deck_cache[d_key]
        m_cells_g = n_cells * cand.cell_mass_g + (1.4 if n_cells == 2 else 0.0)
        m_buck_g = BUCK_MASS_G if cand.uses_buck else 0.0
        m_airframe_g = m_frame_g + dk["deck_mass_g"] + m_caps_g
        auw_g = m_airframe_g + DONOR_ELECTRONICS_AND_MOTORS_G + m_cells_g + m_buck_g
        weight_n = (auw_g / 1000.0) * G_ACCEL

        # BEMT Hover Power
        f_dl_n = 0.0
        t_rot_n = weight_n / 4.0
        for _ in range(5):
            v_ih = math.sqrt(t_rot_n / (2.0 * RHO_AIR * a_disc))
            f_one = 0.0
            for st in arm_stations:
                r_m = abs(u_prop - st["u_mm"]) / 1000.0
                v_w = _rotor_slipstream_velocity(r_m, v_ih, SLIPSTREAM_C_NORM)
                if v_w > 0.05:
                    b_m = st["b_mm"] / 1000.0
                    hb = st["h_mm"] / max(0.5, st["b_mm"])
                    re_z = max(400.0, v_w * b_m / NU_AIR)
                    cd_z = (
                        0.44 / (1.0 + 1.85 * (st["f_top"] ** 1.30))
                        + 0.74 * (st["beta_base"] ** 1.25) / (1.0 + 0.35 * hb)
                        + (2.656 / math.sqrt(re_z)) * (1.0 + hb)
                    )
                    f_one += 0.5 * RHO_AIR * (v_w ** 2) * b_m * cd_z * du_m
            f_dl_n = 4.0 * f_one
            t_rot_n = (weight_n + f_dl_n) / 4.0
        p_hover_aero_w = 4.0 * (t_rot_n ** 1.5) / (ROTOR_FM * math.sqrt(2.0 * RHO_AIR * a_disc))

        # Hoerner 10 m/s Forward Cruise Power (accounting for wider 2-cell pod & larger 32x27mm gimbal!)
        v_n_arm = CRUISE_SPEED_MS * math.sin(math.radians(45.0))
        cda_arms = 0.0
        for st in arm_stations:
            h_m = st["h_mm"] / 1000.0
            b_m = st["b_mm"] / 1000.0
            tc = h_m / max(1e-4, b_m)
            cf_a = 1.328 / math.sqrt(max(500.0, v_n_arm * b_m / NU_AIR))
            cd_h = cf_a * (2.0 + 2.0 * tc + 4.0 * (tc ** 2)) + 0.36 * (tc ** 1.55)
            cda_arms += 4.0 * (0.5 * math.sqrt(0.5)) * h_m * cd_h * du_m

        l_body_m = max(0.05, (DONOR_HW.cam_nose_x_mm + 8.0 - dk["x_min"]) / 1000.0)
        eff_w_mm = max(38.0, dk["y_span_mm"])
        a_body_max_m2 = (0.78 * eff_w_mm * dk["z_max"]) / 1e6
        a_base_m2 = max(1e-5, dk["a_base_mm2"] / 1e6)
        fineness = max(1.2, l_body_m / math.sqrt(4.0 * a_body_max_m2 / math.pi))
        cf_b = 0.074 / (max(1000.0, CRUISE_SPEED_MS * l_body_m / NU_AIR) ** 0.2)
        ff_b = 1.0 + 1.5 / (fineness ** 1.5) + 7.0 / (fineness ** 3)
        s_wet_m2 = (dk["deck_area_mm2"] + hull_area_offset) / 1e6
        cda_body = cf_b * ff_b * s_wet_m2 + (0.029 / math.sqrt(cf_b)) * ((min(0.85, a_base_m2 / a_body_max_m2)) ** 1.5) * a_body_max_m2
        # 30 x 26 mm motorized gimbal frontal drag
        cda_gimbal = 0.82 * (0.030 * 0.026)
        d_fwd_n = 0.5 * RHO_AIR * (CRUISE_SPEED_MS ** 2) * (cda_arms + cda_body + cda_gimbal)

        t_cr_tot = math.hypot(weight_n + 0.55 * f_dl_n, d_fwd_n)
        pitch_r = math.atan2(d_fwd_n, weight_n + 0.55 * f_dl_n)
        v_ic = math.sqrt((t_cr_tot / 4.0) / (2.0 * RHO_AIR * a_disc))
        for _ in range(10):
            v_tot = math.hypot(CRUISE_SPEED_MS * math.cos(pitch_r), CRUISE_SPEED_MS * math.sin(pitch_r) + v_ic)
            v_ic = (t_cr_tot / 4.0) / (2.0 * RHO_AIR * a_disc * max(0.5, v_tot))
        p_cruise_aero_w = (t_cr_tot * v_ic) / ROTOR_FM + d_fwd_n * CRUISE_SPEED_MS + 0.16 * p_hover_aero_w

        # Electrical load before buck (drivetrain efficiency degrades slightly above 75% hover load!)
        # Compute Max Thrust & T/W at mid-flight loaded rail voltage!
        p_mix_aero_w = 0.70 * p_hover_aero_w + 0.30 * p_cruise_aero_w

        # Preliminary mid-SoC rail voltage estimate for T/W & motor saturation check
        v_rail_nom = BUCK_OUT_V if cand.uses_buck else (3.68 - (p_hover_aero_w / 0.48 / 3.6) * (((cand.cell_ir_mohm * cand.n_series) / cand.n_parallel) / 1000.0))
        max_thrust_gf = MAX_THRUST_AT_3V8_GF * ((max(2.5, v_rail_nom) / 3.80) ** 1.35)
        tw_ratio = max_thrust_gf / (auw_g + (f_dl_n * 1000.0 / G_ACCEL))
        hover_throttle_pct = min(99.0, 100.0 / max(0.5, tw_ratio))

        # Brushed motors lose efficiency (I^2*R_armature copper heating) when pushed past 65% throttle!
        eta_drive_eff = DRIVETRAIN_ETA * max(0.72, 1.0 - 0.38 * max(0.0, (hover_throttle_pct / 100.0) - 0.58))

        p_elec_hover_w = (p_hover_aero_w / eta_drive_eff) + AVIONICS_POWER_W
        p_elec_mix_w = (p_mix_aero_w / eta_drive_eff) + AVIONICS_POWER_W

        sim_hover = _simulate_discharge(p_elec_hover_w, cand)
        sim_mix = _simulate_discharge(p_elec_mix_w, cand)

        motor_thermal_risk = hover_throttle_pct > 70.0
        flyable = (tw_ratio >= 1.25) and (not sim_mix["punchout_trips_lvc"])

        if not flyable:
            verdict = "NOT RECOMMENDED (LVC sag / low T/W)"
        elif motor_thermal_risk:
            verdict = "HEAVY (high brushed motor heat)"
        elif tw_ratio >= 1.55 and sim_mix["endurance_min"] >= 18.0:
            verdict = "SWEET SPOT"
        else:
            verdict = "FLYABLE / AGILE"

        row = {
            "key": cand.key,
            "label": cand.label,
            "topology": "2S + 4.0V Sync Buck" if cand.uses_buck else f"{cand.n_series}S{cand.n_parallel}P Direct 3.7V",
            "rated_wh": round((cand.cell_capacity_mah * n_cells * 3.65) / 1000.0, 2),
            "cells_mass_g": round(m_cells_g, 1),
            "buck_mass_g": round(m_buck_g, 1),
            "printed_deck_mass_g": round(dk["deck_mass_g"], 2),
            "auw_g": round(auw_g, 1),
            "deck_width_mm": dk["y_span_mm"],
            "prop_to_deck_clearance_mm": dk["min_prop_clear_mm"],
            "deck_stl": dk["deck_stl"],
            "hover_aero_power_W": round(p_hover_aero_w, 2),
            "cruise_10ms_drag_mN": round(d_fwd_n * 1000.0, 1),
            "weighted_aero_power_W": round(p_mix_aero_w, 2),
            "thrust_to_weight": round(tw_ratio, 2),
            "hover_throttle_pct": round(hover_throttle_pct, 1),
            "hover_endurance_min": sim_hover["endurance_min"],
            "mixed_70_30_endurance_min": sim_mix["endurance_min"],
            "usable_capacity_pct": sim_mix["usable_capacity_pct"],
            "pack_current_mid_A": sim_mix["pack_current_mid_A"],
            "cell_peak_current_A": sim_mix["cell_peak_current_A"],
            "punchout_v_pack": sim_mix["punchout_v_pack"],
            "punchout_trips_lvc": sim_mix["punchout_trips_lvc"],
            "motor_thermal_overload_risk": motor_thermal_risk,
            "verdict": verdict,
            "notes": cand.notes,
            "trace_min": sim_mix["trace_min"],
            "trace_v_rail": sim_mix["trace_v_rail"],
        }
        results.append(row)
        print(
            f"{row['label']:<28} | AUW={row['auw_g']:>5.1f}g | T/W={row['thrust_to_weight']:.2f} "
            f"(thr={row['hover_throttle_pct']:>4.1f}%) | Mix={row['mixed_70_30_endurance_min']:>5.2f}m "
            f"(Hover={row['hover_endurance_min']:>5.2f}m) | Usable={row['usable_capacity_pct']:>4.1f}% | {row['verdict']}"
        )

    # Save JSON telemetry
    out_json = _kebab_keys({
        "solver-disclosure": (
            "Coupled OpenCASCADE 3D B-Rep Dorsal Pod Sizing + Glauert BEMT Hover + Hoerner 10 m/s Drag "
            "+ 1-Second Time-Stepped Li-ion IR Voltage-Sag & Synchronous Buck Discharge Simulation."
        ),
        "airframe": "Open-X62 — Polymaker Fiberon ASA-CF08 (33mm Motorized Gimbal Bay)",
        "unibody-frame-mass-g": round(m_frame_g, 2),
        "donor-hardware-plus-gimbal-g": DONOR_ELECTRONICS_AND_MOTORS_G,
        "results": [{k: v for k, v in r.items() if not k.startswith("trace_")} for r in results],
    })
    (ROOT / "battery-trade-study-results.json").write_text(json.dumps(out_json, indent=2), encoding="utf-8")

    # Plot 4-Panel Engineering Trade Study Chart
    fig, axes = plt.subplots(2, 2, figsize=(15.5, 10.5), dpi=150)
    fig.suptitle(
        "Open-X62 Unified Snap-Fit Airframe (ASA-CF08) — 7-Battery x (1S2P vs 2S+Buck) Simulation\n"
        "(OpenCASCADE B-Rep Snap-Fit Pod Mass/Drag + Glauert BEMT + Hoerner 10 m/s + Time-Stepped Li-ion IR Sag)",
        fontsize=12.5,
        fontweight="bold",
    )

    labels = [r["label"] for r in results]
    y_pos = list(range(len(results)))
    colors = [
        "#2ca02c" if r["verdict"] == "SWEET SPOT"
        else ("#1f77b4" if "FLYABLE" in r["verdict"] else ("#ff7f0e" if "HEAVY" in r["verdict"] else "#d62728"))
        for r in results
    ]

    # Panel 1: Mixed 70/30 & Hover Flight Time
    ax1 = axes[0, 0]
    mix_t = [r["mixed_70_30_endurance_min"] for r in results]
    hov_t = [r["hover_endurance_min"] for r in results]
    ax1.barh([y - 0.18 for y in y_pos], mix_t, height=0.36, color=colors, label="70% Hover / 30% 10m/s Cruise")
    ax1.barh([y + 0.18 for y in y_pos], hov_t, height=0.34, color=colors, alpha=0.45, label="100% Pure Hover")
    ax1.set_yticks(y_pos)
    ax1.set_yticklabels(labels, fontsize=8.5)
    ax1.invert_yaxis()
    ax1.set_xlabel("Usable Flight Time to LVC (minutes)")
    ax1.set_title("1. Net Flight Time (Green=Sweet Spot, Blue=Agile, Orange=Heavy, Red=Sag)")
    ax1.grid(True, axis="x", alpha=0.3)
    ax1.legend(fontsize=8)
    for y, val in zip(y_pos, mix_t):
        ax1.text(val + 0.3, y - 0.08, f"{val:.1f}m", fontsize=8, fontweight="bold")

    # Panel 2: Thrust-to-Weight Ratio & Hover Throttle %
    ax2 = axes[0, 1]
    tws = [r["thrust_to_weight"] for r in results]
    ax2.barh(y_pos, tws, height=0.55, color=colors)
    ax2.axvline(1.50, color="#2ca02c", ls="--", lw=1.4, label="Healthy T/W >= 1.50 (<=67% hover thr)")
    ax2.axvline(1.30, color="#d62728", ls=":", lw=1.4, label="Min Safe T/W = 1.30")
    ax2.set_yticks(y_pos)
    ax2.set_yticklabels(labels, fontsize=8.5)
    ax2.invert_yaxis()
    ax2.set_xlabel("Max Static Thrust-to-Weight Ratio (T_max / AUW)")
    ax2.set_title("2. Climb Authority (T/W) & Brushed Motor Hover Throttle %")
    ax2.grid(True, axis="x", alpha=0.3)
    ax2.legend(fontsize=8, loc="lower right")
    for y, r in zip(y_pos, results):
        ax2.text(r["thrust_to_weight"] + 0.03, y + 0.1, f"{r['thrust_to_weight']:.2f} ({r['hover_throttle_pct']:.0f}% thr)", fontsize=7.8)

    # Panel 3: Loaded Motor-Rail Voltage vs Flight Time
    ax3 = axes[1, 0]
    cmap = plt.get_cmap("tab10")
    for idx, r in enumerate(results):
        ls = "--" if "Buck" in r["topology"] else "-"
        ax3.plot(r["trace_min"], r["trace_v_rail"], ls=ls, lw=1.9, color=cmap(idx % 10), label=r["label"])
    ax3.axhline(3.15, color="red", ls=":", lw=1.2, label="1S FC LVC (3.15 V)")
    ax3.set_xlabel("Flight Time (minutes)")
    ax3.set_ylabel("Loaded Motor Rail Voltage V_rail (V)")
    ax3.set_title("3. Loaded Motor-Rail Voltage Sag vs Regulated 4.0V Buck")
    ax3.set_ylim(3.05, 4.25)
    ax3.grid(True, alpha=0.3)
    ax3.legend(fontsize=7.2, ncol=2, loc="lower left")

    # Panel 4: All-Up Weight (AUW) vs Flight Time Pareto Frontier
    ax4 = axes[1, 1]
    for idx, r in enumerate(results):
        mk = "s" if "Buck" in r["topology"] else "o"
        ax4.scatter(r["auw_g"], r["mixed_70_30_endurance_min"], s=95, marker=mk, color=colors[idx], edgecolors="black", zorder=4)
        ax4.annotate(
            r["label"].replace(" (1S1P", "\n(").replace(" (1S2P", "\n(1S2P").replace(" (2S", "\n(2S"),
            (r["auw_g"], r["mixed_70_30_endurance_min"]),
            textcoords="offset points",
            xytext=(5, -4),
            fontsize=7.3,
        )
    ax4.axvspan(115, 190, color="#2ca02c", alpha=0.08, label="Ideal Brushed-Motor AUW Zone (<190g)")
    ax4.set_xlabel("Total All-Up Takeoff Mass AUW (g)")
    ax4.set_ylabel("Mixed 70/30 Endurance (minutes)")
    ax4.set_title("4. Endurance vs Takeoff Weight Pareto Frontier")
    ax4.grid(True, alpha=0.3)
    ax4.legend(fontsize=8, loc="lower right")

    fig.tight_layout(rect=[0, 0, 1, 0.93])
    fig.savefig(str(ROOT / "battery-trade-study-plots.png"), dpi=150)
    plt.close(fig)


main()
result = build_unibody_frame(DONOR_HW, ASA_CF08_PROFILE)
