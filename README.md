# Open-X62 — Unified Parametric Unibody Conversion for the Relidol X62 Camera Drone

![Open-X62 Full Airframe Studio Hero](./open-x62-hero.png)

**Open-X62** is a support-free (`Z = 0` flat bed), **100% tool-free plastic snap-fit** parametric [Build123d](https://github.com/gumyr/build123d) / OpenCASCADE quadcopter airframe engineered for the **Bambu Lab P1S (`256 × 256 × 256 mm`)**. It converts a folding **Relidol X62** 1S brushed geared camera drone into an ultralight, high-stiffness fixed-arm unibody **with zero firmware changes and zero assembly screws**.

> Plain-text build & assembly documentation is also included in [`README.txt`](./README.txt).

- **One Unified 3D Model + One Unified `.3mf` Project**: A single caliper-verified 12-part CAD geometry ([`open-x62-assembly.step`](./open-x62-assembly.step) and [`stl/open-x62-*.stl`](./stl)) and a single ready-to-slice **Bambu Lab P1S `.3mf` project** ([`bambu-p1s/open-x62-p1s.3mf`](./bambu-p1s/open-x62-p1s.3mf)) carry the complete full plate plus **all 3 tuned filament profiles pre-loaded in Slots `1`, `2`, and `3`**.
- **Zero Firmware Edits**: Preserves stock H-trapezoid rotor shaft coordinates (`Front: (+70.5, ±92.5) mm`, `Rear: (-70.5, ±84.0) mm`, `225.91 mm` diagonal wheelbase).
- **Locked Power Architecture**: **Single `1× 18650` (`1S1P` direct `3.7 V` high-drain Li-ion, e.g. Molicel P30B / P28A)**.
- **Watertight Meshes**: Every `.stl` and `.3mf` object mesh is verified at build time for **`0` open edges, `0` non-manifold edges, and `0` degenerate triangles**.

---

## 1. All-in-One Ready-to-Slice Bambu Lab P1S Project ([`bambu-p1s/open-x62-p1s.3mf`](./bambu-p1s/open-x62-p1s.3mf))

Open **[`bambu-p1s/open-x62-p1s.3mf`](./bambu-p1s/open-x62-p1s.3mf)** directly in **Bambu Studio**. It embeds the complete 12-part single-plate [`open-x62-full-plate-p1s.stl`](./stl/open-x62-full-plate-p1s.stl) (`248.55 × 208.59 × 26.20 mm`) centered flat on `Z = 0` at `(128, 128)` on a `Bambu Lab P1S 0.4 nozzle` (`Hardened Steel`, `Textured PEI Plate`, `0.16 mm` layers, `3` Arachne walls, `8%` Gyroid, Avoid Crossing Walls ON, `3 mm` auto-brim, **Supports OFF**) with **all 3 filament profiles pre-loaded into the Filament Rack** — press `1`, `2`, or `3` on the plate object to switch filament and click **Slice**:

| Filament Slot in [`open-x62-p1s.3mf`](./bambu-p1s/open-x62-p1s.3mf) | Target Filament | Embedded Nozzle / Bed / Flow | Embedded Volumetric Cap, Cooling & Retraction |
| :---: | :--- | :---: | :--- |
| **Slot `1`** *(default)* | **Polymaker Fiberon ASA-CF08** | `275 °C` / `100 °C` / `0.96` | `12 mm³/s`, `10–15%` fan (`0%` first `4` layers, `35%` bridge, `0%` aux, enclosed chamber), `0.8 mm` retract, `0.4 mm` Z-hop |
| **Slot `2`** | **Inland Active-Foaming LW-PLA** | `245 °C` (`235 °C` L1) / `60 °C` / **`0.54`** | **`3.8 mm³/s`** (auto-locks `0.16 mm` extrusion to constant `~55 mm/s` uniform foaming!), `20–30%` fan (`0%` aux), `0.6 mm` retract, **`0` Z-hop** |
| **Slot `3`** | **Inland PLA Pro (PLA+)** | `215 °C` (`220 °C` L1) / `55 °C` / `0.98` | `18 mm³/s`, `100%` part fan + `70%` aux fan after layer `1` (vent P1S door/top glass), `0.8 mm` retract, `0.4 mm` Z-hop |

---

## 2. 3-Filament Structural, Snap-Fit & `1× 18650` Flight Verification Suite

![Open-X62 3-Filament Test Suite](./material-comparison-plots.png)

Evaluated on the exact 12-solid OpenCASCADE B-Rep (`61.386 cm³` total solid volume + `86.5 g` fixed donor X62 drivetrain, gimbal, dual PCBs & Molicel P30B `18650` cell; full data in [`material-comparison-results.json`](./material-comparison-results.json)):

| Engineering Test Metric | Slot `1`: Polymaker Fiberon ASA-CF08 | Slot `2`: Inland LW-PLA (Foamed + `202 °C` Snaps) | Slot `2`: Inland LW-PLA (`100%` Foamed) | Slot `3`: Inland PLA Pro (PLA+) |
| :--- | :---: | :---: | :---: | :---: |
| **Sliced 12-Part Kit Mass** | **`39.55 g`** | **`27.02 g`** (`-32%`) | **`24.90 g`** (`-37%`) | **`45.93 g`** (`+16%`) |
| **All-Up Flight Weight (`AUW`)** | `126.05 g` | `113.52 g` | `111.40 g` | `132.43 g` |
| **Arm Tip Stiffness (`k`, sliced)** | **`19.82 N/mm`** | `5.38 N/mm` | `5.38 N/mm` | **`17.29 N/mm`** |
| **1st Arm Bending Natural Freq** | **`278.9 Hz`** | `147.2 Hz` | `147.2 Hz` | **`259.0 Hz`** |
| **`4G` Pull-Out Bending Safety Factor** | `62.73×` | `33.28×` | `33.91×` | **`79.62×`** |
| **Min Snap-Fit Elastic Yield FoS** | `1.15×` | `1.53×` | `1.53×` | **`1.63×`** |
| **Snap Fracture Ductility Margin** | `4.1–15.3×` | `5.6–20.7×` | `5.6–20.7×` | **`20.2–75.2×`** |
| **`1× 18650` Hover Time (to `3.15 V`)** | `30.68 min` | **`36.37 min`** | **`37.47 min`** | `28.25 min` |
| **Mixed `70%` Hover / `30%` Cruise** | `34.18 min` | **`40.23 min`** | **`41.42 min`** | `31.57 min` |
| **Peak `1S` Thrust-to-Weight (`TWR`)** | `2.16 : 1` | **`2.40 : 1`** | **`2.44 : 1`** | `2.05 : 1` |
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

### Dual-PCB Avionics Bay, `3.95 mm` Underside ZIF Clearance, Soft-Give `0.89 mm`-Overlap FC XY Flexures & Camera Board XY Snaps
![Avionics Bay & XY Board Snaps](./x62-rev13-bay-and-belly-cam-preview.png)

### Narrowed & Smoothed Front Gimbal Fork + Flush Continuous-Dome Camera Snap Keepers
![Narrowed & Smoothed Gimbal Fork Mounts](./x62-rev13-gimbal-mount-preview.png)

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
