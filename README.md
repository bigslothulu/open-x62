# Open-X62 — Unified Parametric Unibody Conversion for the Relidol X62 Camera Drone

![Open-X62 Full Airframe Studio Hero](./open-x62-hero.png)

**Open-X62** is a support-free (`Z = 0` flat bed), **100% tool-free plastic snap-fit** parametric [Build123d](https://github.com/gumyr/build123d) / OpenCASCADE quadcopter airframe engineered for the **Bambu Lab P1S (`256 × 256 × 256 mm`)**. It converts a folding **Relidol X62** 1S brushed geared camera drone into an ultralight, high-stiffness fixed-arm unibody **with zero firmware changes and zero assembly screws**.

> Plain-text build & assembly documentation is also included in [`README.txt`](./README.txt).

- **One Unified 3D Model Across All Filaments**: A single caliper-verified 12-part CAD geometry ([`open-x62-assembly.step`](./open-x62-assembly.step) and [`stl/open-x62-*.stl`](./stl)) is shared across every material — filament differences are pre-configured via ready-to-slice **Bambu Lab P1S `.3mf` project files** in [`bambu-p1s/`](./bambu-p1s) with all recommended filament & process settings already embedded.
- **Zero Firmware Edits**: Preserves stock H-trapezoid rotor shaft coordinates (`Front: (+70.5, ±92.5) mm`, `Rear: (-70.5, ±84.0) mm`, `225.91 mm` diagonal wheelbase).
- **Locked Power Architecture**: **Single `1× 18650` (`1S1P` direct `3.7 V` high-drain Li-ion, e.g. Molicel P30B / P28A)**.
- **Watertight Meshes**: Every `.stl` and `.3mf` object mesh is verified at build time for **`0` open edges, `0` non-manifold edges, and `0` degenerate triangles**.

---

## 1. Ready-to-Slice Bambu Lab P1S `.3mf` Projects (`bambu-p1s/`)

Open any `.3mf` directly in **Bambu Studio** — all 12 parts are individually selectable objects pre-arranged flat on `Z = 0` on a `Bambu Lab P1S 0.4 nozzle` (`Textured PEI Plate`) with full filament and process overrides embedded:

| Bambu Studio `.3mf` Project | Target Filament | Embedded Nozzle / Bed / Flow | Embedded Process & Cooling Settings |
| :--- | :--- | :---: | :--- |
| **[`open-x62-asa-cf08-p1s.3mf`](./bambu-p1s/open-x62-asa-cf08-p1s.3mf)** | **Polymaker Fiberon ASA-CF08** | `275 °C` / `100 °C` / `0.96` (`12 mm³/s`) | `0.16 mm` layers, `3` Arachne walls, `7%` Gyroid, `0–15%` fan (`0%` aux, enclosed chamber), `5 mm` outer brim, Hardened Steel, **Supports OFF** |
| **[`open-x62-lw-pla-p1s.3mf`](./bambu-p1s/open-x62-lw-pla-p1s.3mf)** | **Inland Active-Foaming LW-PLA** | `245 °C` (`235 °C` L1) / `60 °C` / **`0.54`** (`4.5 mm³/s`) | `0.20 mm` layers, `3` Arachne walls, `8%` Gyroid, constant `50–60 mm/s` foaming speed, **Avoid Crossing Walls ON**, `0` Z-hop, `20–30%` fan (`0%` aux), **Supports OFF** *(Slot 2 pre-loaded with `202 °C` unfoamed snap profile)* |
| **[`open-x62-lw-pla-unfoamed-snaps-p1s.3mf`](./bambu-p1s/open-x62-lw-pla-unfoamed-snaps-p1s.3mf)** | **Inland LW-PLA (Unfoamed `202 °C` Snaps)** | `202 °C` / `55 °C` / **`0.98`** (`12 mm³/s`) | Companion 10-clip snap-hardware plate printed **below LW-PLA's `215 °C` foaming threshold** using the *same spool* for crisp `.002"` snap locking |
| **[`open-x62-pla-pro-p1s.3mf`](./bambu-p1s/open-x62-pla-pro-p1s.3mf)** | **Inland PLA Pro (PLA+)** | `215 °C` (`220 °C` L1) / `55 °C` / `0.98` (`18 mm³/s`) | `0.16 mm` layers, `3` Arachne walls, `8%` Gyroid, `80 / 160 mm/s` walls, `100%` part fan + `70%` aux fan (vent door/top glass), no brim, **Supports OFF** |

---

## 2. 3-Filament Structural, Snap-Fit & `1× 18650` Flight Verification Suite

![Open-X62 3-Filament Test Suite](./material-comparison-plots.png)

Evaluated on the exact 12-solid OpenCASCADE B-Rep (`63.089 cm³` total solid volume + `86.5 g` fixed donor X62 drivetrain, gimbal, dual PCBs & Molicel P30B `18650` cell; full data in [`material-comparison-results.json`](./material-comparison-results.json)):

| Engineering Test Metric | Polymaker Fiberon ASA-CF08 | Inland LW-PLA (Foamed + `202 °C` Snaps) | Inland LW-PLA (`100%` Foamed) | Inland PLA Pro (PLA+) |
| :--- | :---: | :---: | :---: | :---: |
| **Sliced 12-Part Kit Mass** | **`39.16 g`** | **`27.39 g`** (`-30%`) | **`25.11 g`** (`-36%`) | **`45.81 g`** (`+17%`) |
| **All-Up Flight Weight (`AUW`)** | `125.66 g` | `113.89 g` | `111.61 g` | `132.31 g` |
| **Arm Tip Stiffness (`k`, sliced)** | **`19.82 N/mm`** | `5.38 N/mm` | `5.38 N/mm` | **`17.29 N/mm`** |
| **1st Arm Bending Natural Freq** | **`278.9 Hz`** | `147.2 Hz` | `147.2 Hz` | **`259.0 Hz`** |
| **`4G` Pull-Out Bending Safety Factor** | `62.93×` | `33.17×` | `33.85×` | **`79.68×`** |
| **Min Snap-Fit Elastic Yield FoS** | `1.15×` | `1.53×` | `1.53×` | **`1.63×`** |
| **Snap Fracture Ductility Margin** | `4.1–9.4×` | `5.6–12.7×` | `5.6–12.7×` | **`20.2–46.0×`** |
| **`1× 18650` Hover Time (to `3.15 V`)** | `30.83 min` | **`36.18 min`** | **`37.37 min`** | `28.28 min` |
| **Mixed `70%` Hover / `30%` Cruise** | `34.33 min` | **`40.06 min`** | **`41.32 min`** | `31.59 min` |
| **Peak `1S` Thrust-to-Weight (`TWR`)** | `2.16 : 1` | **`2.39 : 1`** | **`2.44 : 1`** | `2.06 : 1` |
| **`0.45 MPa` HDT (Hot-Car Safe?)** | **`103 °C` (Yes)** | `54 °C` (Flight OK, no hot car) | `54 °C` (Flight OK, no hot car) | `53 °C` (Flight OK, no hot car) |

### Which Filament Should You Pick?
- **Polymaker Fiberon ASA-CF08**: Best all-around flagship build — highest stiffness (`19.8 N/mm`), `30.8 min` hover, and `103 °C` heat resistance that survives hot car trunks in summer.
- **Inland Active-Foaming LW-PLA**: Maximum endurance & agility — shaves `~12–14 g` off the airframe for **`36.2–37.4 min` hover (`40+ min` mixed cruise)** and `2.4:1` TWR; printing the 10 small clips at `202 °C` unfoamed keeps every `.002"` snap crisp.
- **Inland PLA Pro (PLA+)**: Easiest open-chamber print & toughest crash/snap durability — delivers **`87%` of carbon-fiber ASA's stiffness (`17.3 N/mm`)** with a **`79.7×` `4G` load safety factor** and **`20–46×` ductile snap fracture margin**, at only a `2.5 min` hover penalty.

---

## 3. Unified CAD Geometry Highlights & Sub-Assembly Previews

### Smooth Single-Radius `Ø23.60 mm` Motor Pods, Side + End-of-Arm Windows & Exterior Fillets
![Smooth Motor Pods, Windows & Exterior Fillets](./x62-rev13-smooth-pod-and-fillets-preview.png)

### Center-Snap + Anti-Spin Pegged Landing Feet & Spoked Pod Floors
![Center-Snap Pegged Landing Feet](./x62-rev13-center-snap-feet-preview.png)

### Dual-PCB Avionics Bay, `3.95 mm` Underside ZIF Clearance, Full-Width Ribbon Corridor & Symmetrical XY Leaf-Spring Snaps
![Avionics Bay & XY Board Snaps](./x62-rev13-bay-and-belly-cam-preview.png)

### Tapered Front Gimbal Fork (`.972"` Body, Stepped Port Trunnion & Starboard Rectangular Tang Slot)
![Tapered Gimbal Fork Mounts](./x62-rev13-gimbal-mount-preview.png)

### Historical Aero-Structural Optimization & Multi-Cell Li-Ion Trade Study
| 4-Iteration BEMT + Hoerner Aero Optimization | 10-Configuration Li-Ion Cell Endurance Trade Study |
| :---: | :---: |
| ![4-Iter Aero Optimization](./aero-optimization-4iter-plots.png) | ![Battery Trade Study](./battery-trade-study-plots.png) |

---

## 4. Unified Watertight STLs (`stl/`) & Rebuilding from Source

- **Single-Plate Complete 12-Part STL (`248.55 × 208.59 × 26.20 mm`)**: [`stl/open-x62-full-plate-p1s.stl`](./stl/open-x62-full-plate-p1s.stl)
- **Individual Sub-Parts**:
  - [`stl/open-x62-unibody-frame.stl`](./stl/open-x62-unibody-frame.stl)
  - [`stl/open-x62-18650-dorsal-deck.stl`](./stl/open-x62-18650-dorsal-deck.stl)
  - [`stl/open-x62-90deg-pod-clamp-caps-x4.stl`](./stl/open-x62-90deg-pod-clamp-caps-x4.stl)
  - [`stl/open-x62-snap-landing-skids-x4.stl`](./stl/open-x62-snap-landing-skids-x4.stl)
  - [`stl/open-x62-gimbal-retainer-caps-x2.stl`](./stl/open-x62-gimbal-retainer-caps-x2.stl)
- **Full 12-Solid CAD Assembly STEP**: [`open-x62-assembly.step`](./open-x62-assembly.step)

```bash
python build-open-x62.py
python run-material-comparison-tests.py
```
