"""Shared parametric hardware & material configuration for Open-X62 (Unified Geometry + Multi-Filament Profiles).

Architecture:
  - Unified Airframe Geometry (`UNIFIED_X62_PROFILE`): One identical, caliper-verified, 100% tool-free snap-fit 3D model
    for all filaments — filament differences are handled cleanly via embedded Bambu Lab P1S `.3mf` print profiles!
  - Supported & Tested Filaments on Unified Geometry:
      1. Polymaker Fiberon ASA-CF08 (high-modulus carbon-fiber ASA, HDT 103 C)
      2. Inland Active-Foaming LW-PLA (245 C @ 0.54 flow foamed airframe + optional 202 C @ 0.98 flow crisp unfoamed snaps)
      3. Inland PLA Pro / PLA+ (high-toughness ductile PLA+, 60 MPa tensile, 29% elongation, zero-enclosure printing)
  - Power Architecture (LOCKED): Single 1x 18650 (1S1P direct 3.7 V high-drain Li-ion, e.g. Molicel P30B / P28A).
"""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ArmSpec:
    """Single H-trapezoid arm kinematics from fuselage shoulder root to vertical prop shaft."""

    name: str
    root_x_mm: float
    root_y_mm: float
    prop_x_mm: float
    prop_y_mm: float

    @property
    def dx_mm(self) -> float:
        return self.prop_x_mm - self.root_x_mm

    @property
    def dy_mm(self) -> float:
        return self.prop_y_mm - self.root_y_mm

    @property
    def span_mm(self) -> float:
        return math.hypot(self.dx_mm, self.dy_mm)

    @property
    def angle_deg(self) -> float:
        return math.degrees(math.atan2(self.dy_mm, self.dx_mm))


@dataclass(frozen=True)
class DonorHardwareConfig:
    """1:1 photo-calibrated Relidol X62 H-trapezoid + 90-deg 720 gearbox + rectangular-slot gimbal + belly cam."""

    # --- Stock Relidol X62 H-Trapezoid Rotor Layout (Fits Bambu Lab P1S 256x256 mm flat!) ---
    front_prop_x_mm: float = 70.5             # +70.5 mm forward of 4-rotor CG
    rear_prop_x_mm: float = -70.5             # -70.5 mm aft of 4-rotor CG (141.0 mm fore-aft pitch)
    front_prop_y_mm: float = 92.5             # +/-92.5 mm port/starboard (185.0 mm front span)
    rear_prop_y_mm: float = 84.0              # +/-84.0 mm port/starboard (168.0 mm rear span)
    front_arm_root_x_mm: float = 28.5         # Front H-fuselage shoulder anchor X
    front_arm_root_y_mm: float = 16.0         # Front H-fuselage shoulder anchor Y
    rear_arm_root_x_mm: float = -26.0         # Rear H-fuselage shoulder anchor X
    rear_arm_root_y_mm: float = 16.0          # Rear H-fuselage shoulder anchor Y

    max_prop_dia_mm: float = 108.0            # Stock X62 folding prop is ~103-106 mm
    nozzle_dia_mm: float = 0.40               # Bambu Lab P1S 0.4 mm hardened steel nozzle

    # --- Caliper-Measured 90-Deg Gearbox (.690" x .445") + 4x .0875" Tabs + 3x .044" Stub Pins + .394" Motor ---
    gearbox_drum_nom_od_mm: float = 17.526    # .690" caliper OD
    gearbox_drum_bore_dia_mm: float = 17.78   # .700" (+0.25 mm crisp slip-fit bore)
    gearbox_drum_height_mm: float = 11.35     # .445" (11.303 mm) + 0.05 mm -> Z_split = 12.75 mm
    gearbox_side_tab_dia_mm: float = 2.223    # .0875" peripheral tab diameter (4x around housing)
    gearbox_side_tab_protrude_mm: float = 1.422  # .056" radial stick-out from .690" drum (r_tip = 10.185 mm)
    gearbox_top_boss_nom_dia_mm: float = 7.899   # .311" upper center boss diameter
    gearbox_top_boss_h_mm: float = 2.184         # .086" upper center boss height
    gearbox_top_collar_clear_dia_mm: float = 8.35  # Clears .311" (7.90 mm) boss while clamping r=4.2..9.6 mm!
    gearbox_stub_pin_nom_dia_mm: float = 1.118   # .044" top stub pin diameter (3x around .311" boss)
    gearbox_stub_pin_h_mm: float = 1.067         # .042" top stub pin height
    gearbox_stub_pin_orbit_r_mm: float = 6.096   # .240" radial distance from gearbox center
    gearbox_stub_pin_hole_dia_mm: float = 1.55   # Indexing holes in top snap-cap receiving the 3 stub pins!
    # Local pod angles (motor extends along -X = 180 deg): 0 deg (+X opposite motor) & +/-90 deg (+/-Y two sides) = 90/180/270 deg from motor!
    gearbox_stub_pin_angles_deg: tuple[float, float, float] = (0.0, 90.0, -90.0)
    gearbox_shaft_dia_mm: float = 3.556          # .140" D-shaft OD (.235" = 5.97 mm tall above .311" boss)
    gearbox_shaft_flat_w_mm: float = 2.946       # .116" across two flats
    gearbox_bottom_hole_dia_mm: float = 5.60     # Bottom center relief & anti-slide skid key socket
    horiz_sleeve_nom_od_mm: float = 10.008    # .394" caliper motor-housing sleeve OD
    horiz_sleeve_bore_w_mm: float = 10.25     # .4035" (+0.24 mm slip-fit U-channel width)
    horiz_sleeve_floor_step_mm: float = 0.25  # Near-flush (+0.25 mm) motor bottom above drum floor
    horiz_sleeve_inboard_len_mm: float = 27.20 # Prop shaft to rear of motor end-bell
    wire_drop_bay_inboard_mm: float = 30.20   # Open-top solder-tab & motor-wire drop pocket behind end-bell
    pod_drum_smooth_od_r_mm: float = 11.80    # Smooth single-radius Ø23.60 mm pod drum (1.315 mm wall over all 4 .0875" tabs, zero bumps!)
    pod_drum_slim_od_r_mm: float = 11.80      # Unified continuous bitangent radius correlating cleanly with top snap-cap!
    arm_dcell_floor_mm: float = 1.20          # Lightened 1.20 mm floor inside hollow arm D-cells (keeps global floor_mm=1.40!)
    pod_clamp_cap_thickness_mm: float = 1.90  # Tight 3-zone snap-fit top clamp cap thickness
    snap_fit_tight_gap_mm: float = 0.05       # .002" tight zero-slop seated snap clearance!
    gear_cap_screw_pilot_dia_mm: float = 1.45
    gear_cap_screw_clear_dia_mm: float = 1.90

    # --- LOCKED Dorsal CG Battery Architecture: Single 1x 18650 (1S1P Direct 3.7 V) ---
    locked_battery_config: str = "1x-18650-1s1p"
    cell_18650_dia_mm: float = 18.50
    cell_18650_len_mm: float = 65.20
    cell_18650_bore_dia_mm: float = 18.85
    cell_18650_bay_len_mm: float = 69.20
    cell_snap_opening_w_mm: float = 17.20
    cell_cg_x_offset_mm: float = -7.5         # Balances X=+55.0 mm front gimbal & clears FPC bay!
    contact_slot_w_mm: float = 10.4
    contact_slot_t_mm: float = 1.50
    contact_slot_h_mm: float = 12.0
    strap_slot_w_mm: float = 11.0
    strap_slot_h_mm: float = 2.4

    # --- Deepened & Widened Dual-PCB Central Lower Avionics Bay (1.80 mm Sealed Sidewalls + Flared Top Rim) ---
    hull_x_min_mm: float = -36.5
    hull_x_max_mm: float = 33.5               # Front bulkhead (21.5 mm behind X=+55.0 gimbal pivot!)
    hull_outer_wid_mm: float = 41.50          # Unchanged outer top envelope (locks dovetails & fused front stops!)
    fc_bay_x_min_mm: float = -34.5            # 66.0 mm clear lower length (2.00 mm sealed front & rear bulkheads!)
    fc_bay_x_max_mm: float = 31.5
    fc_bay_wid_mm: float = 37.9               # 1.80 mm sealed lower walls (+4.3 mm wider side wire gutters!)
    fc_bay_rim_wid_mm: float = 34.6           # 45-deg self-supporting upper rim flange supporting Z=h_deck dovetails
    fc_deck_clear_h_mm: float = 20.60         # Raised +2.00 mm (h_deck = 22.00 mm) for generous inter-board wire room!

    # Lower Camera Board (XR872AT): .711" x 1.102" x .184" (PCB = .040"), open-sky rear u.FL + full-width underside ZIF/ribbon clearance!
    cam_pcb_wid_y_mm: float = 18.059          # .711"
    cam_pcb_len_x_mm: float = 27.991          # 1.102"
    cam_pcb_max_h_mm: float = 4.674           # .184" thickest component height
    cam_pcb_thick_mm: float = 1.016           # .040" bare board thickness
    cam_pcb_center_x_mm: float = 4.50         # Spans X = -9.50 .. +18.50 mm (rear u.FL at X=-7.0 is 100% open to sky!)
    cam_pcb_shelf_z_mm: float = 5.15          # 3.95 mm (.156") unobstructed bottom clearance over Z=1.20 pocket for underside white ZIFs!

    # Upper Motor Controller Board (XQ-LS-X68RX): .990" x 1.940" x .409" (PCB = .036") — ROTATED 180 DEG (+X = JST, -X = ANT/LED)!
    fc_pcb_wid_y_mm: float = 25.146           # .990"
    fc_pcb_len_x_mm: float = 49.276           # 1.940"
    fc_pcb_max_h_mm: float = 10.389           # .409" thickest height
    fc_pcb_thick_mm: float = 0.914            # .036" bare board thickness
    fc_pcb_hole_dia_mm: float = 1.600         # .063" through-hole diameter (8x)
    fc_pcb_center_x_mm: float = -1.50         # Spans X = -26.14 (ANT/LED rear) .. +23.14 mm (JST front) inside [-34.5, +31.5]
    fc_pcb_shelf_z_mm: float = 11.50          # 5.33 mm (.210") above cam PCB & 5.40 mm above integrated belly cam bezel!
    # Fit-tested & homography-verified (dx, dy) offsets (mm) of the 8x .063" holes relative to FC board center
    # in 180-deg rotated stock orientation (+X = white JST front, -X = ANT/LED rear, +Y = Port 28-61/GCDV edge, -Y = Stbd -B+ edge),
    # with longitudinal pair-to-pair distance increased another +.010" (+0.26 mm -> 21.22 mm inner-to-inner, 26.57 mm center-to-center):
    fc_pcb_hole_offsets_mm: tuple[tuple[float, float], ...] = (
        (-20.71, +9.15),
        (-15.06, +9.15),
        (-20.71, -9.10),
        (-15.06, -9.10),
        (+6.16, +9.15),
        (+11.21, +9.15),
        (+6.16, -9.10),
        (+11.21, -9.10),
    )

    # --- Second Downward-Looking 8x8 mm Square CMOS Camera Bezel Pocket (Fix A: Integrated XY Snap Arms, Z_max = 6.10 mm!) ---
    down_cam_x_mm: float = -18.8              # Rear-belly centerline
    down_cam_pocket_sq_mm: float = 8.55       # User confirmed: "the square pocket was perfect sized"
    down_cam_wall_t_mm: float = 2.025         # Reference wall width
    down_cam_wall_h_mm: float = 3.60          # Reference bezel pocket height
    down_cam_lens_dia_mm: float = 6.00        # .236" (>= .230" requested!) through-floor lens aperture
    down_cam_screw_offset_mm: float = 5.75
    down_cam_integrated_snaps: bool = True    # Fix A: rear 45-deg fixed hood + twin continuous-CF XY cantilever snap arms (no loose clip!)

    # --- Dorsal Deck Mounting Reference ---
    deck_post_x_mm: float = 44.0
    deck_post_y_mm: float = 32.0
    deck_screw_pilot_mm: float = 1.75
    deck_screw_clear_mm: float = 2.25

    # --- Caliper-Exact Gimbal Fork (.972" Body, Port .375"/.240" Stepped Pin, Stbd .212" Hub + .130"x.040" Tang) ---
    cam_body_nom_w_mm: float = 24.689         # .972" main gimbal body width (excluding side pins)
    cam_total_span_nom_mm: float = 34.798     # 1.370" total measurement over both mounting diameters & body
    cam_ear_inner_gap_mm: float = 25.60       # +0.455 mm per side around .972" (24.69 mm) main gimbal body!
    cam_nose_x_mm: float = 55.0               # 21.5 mm ahead of X=+33.5 bulkhead for -FPC168A golden ribbon loop
    cam_pivot_z_mm: float = 15.0              # Pivot axis Z above Z=0 bed
    # Port (+Y, Left) stepped cylindrical trunnion (.375" dia out to .177", .240" dia out to .254"):
    cam_port_wide_nom_dia_mm: float = 9.525   # .375" wide trunnion diameter
    cam_port_wide_reach_mm: float = 4.496     # .177" distance from .972" body
    cam_port_pin_nom_dia_mm: float = 6.096    # .240" outer pin diameter
    cam_port_pin_reach_mm: float = 6.452      # .254" stick-out from .972" body
    cam_port_wide_saddle_dia_mm: float = 9.80 # +0.275 mm crisp cradle bore for .375" collar
    cam_port_pin_saddle_dia_mm: float = 6.35  # +0.254 mm crisp cradle bore for .240" pin
    cam_port_ear_thickness_mm: float = 7.35   # Y = +12.80 .. +20.15 mm at upper pin boss (tapered 2.95 mm lower foot & domed cap!)
    # Starboard (-Y, Right) white servo horn (.212" hub sticking out .130", .130"x.040" tang, .410" over dia):
    cam_stbd_hub_nom_dia_mm: float = 5.385    # .212" white round hub diameter
    cam_stbd_hub_stickout_mm: float = 3.302   # .130" lateral stick-out from gimbal body
    cam_stbd_over_dia_mm: float = 10.414      # .410" total radial height over .212" diameter (7.72 mm below center!)
    cam_stbd_tang_nom_w_mm: float = 3.302     # .130" fore-aft width of white tang
    cam_stbd_tang_nom_t_mm: float = 1.016     # .040" thickness of white tang
    cam_stbd_hub_recess_dia_mm: float = 5.66  # +0.275 mm crisp cradle bore for .212" white hub
    cam_stbd_rect_slot_len_x_mm: float = 3.56 # +0.26 mm zero-slop fore-aft pitch lock for .130" (3.30 mm) tang!
    cam_stbd_rect_slot_wid_y_mm: float = 1.70 # Y = -14.40 .. -16.10 mm (captures .040" tang cleanly at outer tip!)
    cam_stbd_rect_slot_center_y_mm: float = -15.25 # Leaves 1.60 mm solid inner wall (-12.80..-14.40)!
    cam_stbd_rect_slot_top_z_mm: float = 12.35     # Below .212" round hub (Z_pivot - 2.65 mm)
    cam_stbd_rect_slot_floor_z_mm: float = 6.20    # 6.15 mm deep (clears Z = 15.0 - 7.72 = 7.28 mm tang tip!)
    cam_stbd_ear_thickness_mm: float = 4.65        # Narrowed Y = -12.80 .. -17.45 mm (1.35 mm sleek wall outside hub/tang!)
    cam_ear_thickness_mm: float = 4.65
    taper_gimbal_fork_struts: bool = True     # Sleek narrowed rear fork struts flaring smoothly into rounded pedestals!
    gimbal_strut_taper_t_mm: float = 2.95     # Narrowed 2.95 mm rear strut thickness (inner face locked at |Y|=12.80 mm!)
    cam_keeper_screw_dx_mm: float = 6.70
    cam_body_test_w_mm: float = 24.9
    cam_body_test_h_mm: float = 25.0
    cam_body_test_d_mm: float = 25.6

    # --- Center-Snap + 2x Anti-Spin Peg Landing Skids (12 mm height, zero external pod claws!) ---
    skid_drop_h_mm: float = 12.0
    skid_center_socket_x_mm: float = 3.64     # Center dovetail snap socket X width (slip-fits 3.40 mm foot)
    skid_center_socket_y_neck_mm: float = 5.80 # Center snap neck Y opening at Z=0..0.40 mm (flares 45 deg to 7.80 mm at Z=1.40!)
    skid_antispin_peg_y_mm: float = 6.65      # +/-6.65 mm lateral anti-spin peg center on pod solid spokes
    skid_antispin_socket_y_mm: float = 2.00   # Anti-spin socket Y width (slip-fits 1.76 mm foot pegs)

    @property
    def wheelbase_diag_mm(self) -> float:
        return math.hypot(
            self.front_prop_x_mm - self.rear_prop_x_mm,
            self.front_prop_y_mm + self.rear_prop_y_mm,
        )

    @property
    def prop_radius_from_cg_mm(self) -> float:
        return 0.5 * self.wheelbase_diag_mm

    @property
    def arm_specs(self) -> tuple[ArmSpec, ...]:
        """Ordered (FL, RL, RR, FR) where +X = Forward, +Y = Port/Left, -Y = Starboard/Right."""
        return (
            ArmSpec("FL", self.front_arm_root_x_mm, +self.front_arm_root_y_mm, self.front_prop_x_mm, +self.front_prop_y_mm),
            ArmSpec("RL", self.rear_arm_root_x_mm,  +self.rear_arm_root_y_mm,  self.rear_prop_x_mm,  +self.rear_prop_y_mm),
            ArmSpec("RR", self.rear_arm_root_x_mm,  -self.rear_arm_root_y_mm,  self.rear_prop_x_mm,  -self.rear_prop_y_mm),
            ArmSpec("FR", self.front_arm_root_x_mm, -self.front_arm_root_y_mm, self.front_prop_x_mm, -self.front_prop_y_mm),
        )

    @property
    def prop_xy_coords(self) -> list[tuple[float, float]]:
        return [(a.prop_x_mm, a.prop_y_mm) for a in self.arm_specs]


@dataclass(frozen=True)
class MaterialVariantProfile:
    """Material-specific structural & aerodynamic tuning for FDM on Bambu Lab P1S."""

    name: str
    material_label: str
    density_g_cm3: float
    hardware_density_g_cm3: float
    youngs_modulus_mpa: float
    hdt_c: float
    wall_mm: float
    floor_mm: float
    arm_root_w_mm: float
    arm_tip_w_mm: float
    arm_root_h_mm: float
    arm_tip_h_mm: float
    wire_channel_w_mm: float
    wire_channel_h_mm: float
    enable_truss_cutouts: bool
    enable_fc_side_slots: bool
    dorsal_deck_wall_mm: float
    dorsal_deck_base_mm: float
    pod_wall_mm: float
    arm_shear_web_mm: float
    lower_bevel_mm: float
    dorsal_nose_cone_mm: float
    dorsal_tail_cone_mm: float
    crown_shoulder_ratio: float
    dorsal_tail_scale: float
    color_rgba: tuple[float, float, float, float]


@dataclass(frozen=True)
class FilamentMaterialSpec:
    """Datasheet-backed mechanical & Bambu Lab P1S process parameters for printing the unified Open-X62 model."""

    key: str
    label: str
    vendor: str
    filament_type: str
    spool_density_g_cm3: float
    printed_airframe_density_g_cm3: float
    printed_hardware_density_g_cm3: float
    youngs_modulus_airframe_mpa: float
    youngs_modulus_hardware_mpa: float
    tensile_strength_xy_mpa: float
    interlayer_strength_z_mpa: float
    yield_strain_pct: float
    elongation_break_pct: float
    hdt_045mpa_c: float
    nozzle_temp_c: int
    nozzle_temp_initial_c: int
    bed_temp_textured_pei_c: int
    flow_ratio: float
    max_volumetric_speed_mm3_s: float
    layer_height_mm: float
    wall_loops: int
    top_shell_layers: int
    bottom_shell_layers: int
    infill_pct: int
    fan_min_pct: int
    fan_max_pct: int
    bridge_fan_pct: int
    aux_fan_pct: int
    nozzle_type: str
    brim_type: str
    brim_width_mm: float
    outer_wall_speed_mm_s: int
    inner_wall_speed_mm_s: int
    infill_speed_mm_s: int
    retraction_mm: float
    z_hop_mm: float
    hex_color: str
    bambu_3mf_filename: str
    bambu_filament_slot: int


DONOR_HW = DonorHardwareConfig()

# Single Unified Open-X62 Geometry Profile (identical CAD geometry across ASA-CF08, Foaming LW-PLA & Inland PLA Pro!)
UNIFIED_X62_PROFILE = MaterialVariantProfile(
    name="open-x62",
    material_label="Open-X62 Unified Airframe (ASA-CF08 / Foaming LW-PLA / Inland PLA Pro)",
    density_g_cm3=1.09,
    hardware_density_g_cm3=1.09,
    youngs_modulus_mpa=3612.0,
    hdt_c=103.0,
    wall_mm=1.40,          # Uniform >=1.25 mm normal wall on single-cell aero teardrop arms (3 Arachne walls!)
    floor_mm=1.40,         # Global Z reference for hull/pod/snap grooves!
    arm_root_w_mm=9.8,     # Narrow aero teardrop arm root (-17% prop downwash blockage!)
    arm_tip_w_mm=9.4,      # Narrow aero teardrop mid/tip width (flares cleanly to 12.6 mm at smooth pod blend!)
    arm_root_h_mm=13.4,    # Tall vertical beam keeps bending stiffness high (I ~ h^3)
    arm_tip_h_mm=12.75,    # Matches Z=12.75 mm (.445" = 11.30 mm) gearbox top split-plane!
    wire_channel_w_mm=3.5,
    wire_channel_h_mm=3.6,
    enable_truss_cutouts=False,
    enable_fc_side_slots=False,
    dorsal_deck_wall_mm=1.60,
    dorsal_deck_base_mm=1.30,
    pod_wall_mm=1.65,
    arm_shear_web_mm=0.0,        # Single-cell closed torsion box (unobstructed wire bore & zero internal retractions!)
    lower_bevel_mm=0.80,
    dorsal_nose_cone_mm=2.00,
    dorsal_tail_cone_mm=9.00,
    crown_shoulder_ratio=0.46,
    dorsal_tail_scale=0.45,
    color_rgba=(0.14, 0.15, 0.17, 1.0),
)

# Material-specific evaluation profiles sharing 100% identical geometry to UNIFIED_X62_PROFILE!
ASA_CF08_PROFILE = MaterialVariantProfile(
    **{**UNIFIED_X62_PROFILE.__dict__, "name": "asa-cf08", "material_label": "Polymaker Fiberon ASA-CF08"}
)

LW_PLA_PROFILE = MaterialVariantProfile(
    **{
        **UNIFIED_X62_PROFILE.__dict__,
        "name": "lw-pla",
        "material_label": "Inland Active-Foaming LW-PLA (245C / 0.54 Flow)",
        "density_g_cm3": 0.659,          # 1.22 g/cm^3 spool * 0.54 active-foaming flow ratio at 245 C!
        "hardware_density_g_cm3": 1.196, # Unfoamed 202 C / 0.98 flow crisp snap clips (same LW-PLA spool!)
        "youngs_modulus_mpa": 980.0,
        "hdt_c": 54.0,
        "color_rgba": (0.90, 0.90, 0.88, 1.0),
    }
)

PLA_PRO_PROFILE = MaterialVariantProfile(
    **{
        **UNIFIED_X62_PROFILE.__dict__,
        "name": "pla-pro",
        "material_label": "Inland PLA Pro (PLA+)",
        "density_g_cm3": 1.24,
        "hardware_density_g_cm3": 1.24,
        "youngs_modulus_mpa": 3150.0,
        "hdt_c": 53.0,
        "color_rgba": (0.12, 0.35, 0.66, 1.0),
    }
)

FILAMENT_SPECS: tuple[FilamentMaterialSpec, ...] = (
    FilamentMaterialSpec(
        key="asa-cf08",
        label="Polymaker Fiberon ASA-CF08",
        vendor="Polymaker",
        filament_type="ASA-CF",
        spool_density_g_cm3=1.09,
        printed_airframe_density_g_cm3=1.09 * 0.96,
        printed_hardware_density_g_cm3=1.09 * 0.96,
        youngs_modulus_airframe_mpa=3612.0,
        youngs_modulus_hardware_mpa=3612.0,
        tensile_strength_xy_mpa=45.0,
        interlayer_strength_z_mpa=24.0,
        yield_strain_pct=1.65,
        elongation_break_pct=5.9,
        hdt_045mpa_c=103.0,
        nozzle_temp_c=275,
        nozzle_temp_initial_c=275,
        bed_temp_textured_pei_c=100,
        flow_ratio=0.96,
        max_volumetric_speed_mm3_s=12.0,
        layer_height_mm=0.16,
        wall_loops=3,
        top_shell_layers=5,
        bottom_shell_layers=5,
        infill_pct=8,
        fan_min_pct=10,
        fan_max_pct=15,
        bridge_fan_pct=35,
        aux_fan_pct=0,
        nozzle_type="hardened_steel",
        brim_type="auto_brim",
        brim_width_mm=3.0,
        outer_wall_speed_mm_s=65,
        inner_wall_speed_mm_s=135,
        infill_speed_mm_s=160,
        retraction_mm=0.8,
        z_hop_mm=0.4,
        hex_color="#24272C",
        bambu_3mf_filename="open-x62-p1s.3mf",
        bambu_filament_slot=1,
    ),
    FilamentMaterialSpec(
        key="lw-pla-hybrid-snaps",
        label="Inland Active-Foaming LW-PLA (245C Foamed Airframe + 202C Unfoamed Snaps)",
        vendor="Inland",
        filament_type="PLA-Aero",
        spool_density_g_cm3=1.22,
        printed_airframe_density_g_cm3=1.22 * 0.54,
        printed_hardware_density_g_cm3=1.22 * 0.98,
        youngs_modulus_airframe_mpa=980.0,
        youngs_modulus_hardware_mpa=2350.0,
        tensile_strength_xy_mpa=21.5,
        interlayer_strength_z_mpa=14.5,
        yield_strain_pct=2.20,
        elongation_break_pct=8.0,
        hdt_045mpa_c=54.0,
        nozzle_temp_c=245,
        nozzle_temp_initial_c=235,
        bed_temp_textured_pei_c=60,
        flow_ratio=0.54,
        max_volumetric_speed_mm3_s=3.8,
        layer_height_mm=0.16,
        wall_loops=3,
        top_shell_layers=5,
        bottom_shell_layers=5,
        infill_pct=8,
        fan_min_pct=20,
        fan_max_pct=30,
        bridge_fan_pct=45,
        aux_fan_pct=0,
        nozzle_type="hardened_steel",
        brim_type="auto_brim",
        brim_width_mm=3.0,
        outer_wall_speed_mm_s=55,
        inner_wall_speed_mm_s=55,
        infill_speed_mm_s=55,
        retraction_mm=0.6,
        z_hop_mm=0.0,
        hex_color="#E6E6DC",
        bambu_3mf_filename="open-x62-p1s.3mf",
        bambu_filament_slot=2,
    ),
    FilamentMaterialSpec(
        key="lw-pla-all-foamed",
        label="Inland Active-Foaming LW-PLA (100% Foamed Single Plate 245C)",
        vendor="Inland",
        filament_type="PLA-Aero",
        spool_density_g_cm3=1.22,
        printed_airframe_density_g_cm3=1.22 * 0.54,
        printed_hardware_density_g_cm3=1.22 * 0.54,
        youngs_modulus_airframe_mpa=980.0,
        youngs_modulus_hardware_mpa=980.0,
        tensile_strength_xy_mpa=21.5,
        interlayer_strength_z_mpa=14.5,
        yield_strain_pct=2.20,
        elongation_break_pct=8.0,
        hdt_045mpa_c=54.0,
        nozzle_temp_c=245,
        nozzle_temp_initial_c=235,
        bed_temp_textured_pei_c=60,
        flow_ratio=0.54,
        max_volumetric_speed_mm3_s=3.8,
        layer_height_mm=0.16,
        wall_loops=3,
        top_shell_layers=5,
        bottom_shell_layers=5,
        infill_pct=8,
        fan_min_pct=20,
        fan_max_pct=30,
        bridge_fan_pct=45,
        aux_fan_pct=0,
        nozzle_type="hardened_steel",
        brim_type="auto_brim",
        brim_width_mm=3.0,
        outer_wall_speed_mm_s=55,
        inner_wall_speed_mm_s=55,
        infill_speed_mm_s=55,
        retraction_mm=0.6,
        z_hop_mm=0.0,
        hex_color="#E6E6DC",
        bambu_3mf_filename="open-x62-p1s.3mf",
        bambu_filament_slot=2,
    ),
    FilamentMaterialSpec(
        key="pla-pro",
        label="Inland PLA Pro (PLA+)",
        vendor="Inland",
        filament_type="PLA",
        spool_density_g_cm3=1.24,
        printed_airframe_density_g_cm3=1.24 * 0.98,
        printed_hardware_density_g_cm3=1.24 * 0.98,
        youngs_modulus_airframe_mpa=3150.0,
        youngs_modulus_hardware_mpa=3150.0,
        tensile_strength_xy_mpa=60.0,
        interlayer_strength_z_mpa=38.0,
        yield_strain_pct=2.35,
        elongation_break_pct=29.0,
        hdt_045mpa_c=53.0,
        nozzle_temp_c=215,
        nozzle_temp_initial_c=220,
        bed_temp_textured_pei_c=55,
        flow_ratio=0.98,
        max_volumetric_speed_mm3_s=18.0,
        layer_height_mm=0.16,
        wall_loops=3,
        top_shell_layers=5,
        bottom_shell_layers=5,
        infill_pct=8,
        fan_min_pct=100,
        fan_max_pct=100,
        bridge_fan_pct=100,
        aux_fan_pct=70,
        nozzle_type="hardened_steel",
        brim_type="auto_brim",
        brim_width_mm=3.0,
        outer_wall_speed_mm_s=65,
        inner_wall_speed_mm_s=135,
        infill_speed_mm_s=160,
        retraction_mm=0.8,
        z_hop_mm=0.4,
        hex_color="#1E5AA8",
        bambu_3mf_filename="open-x62-p1s.3mf",
        bambu_filament_slot=3,
    ),
)
