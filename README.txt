================================================================================
OPEN-X62 — Unified Parametric Unibody Conversion for the Relidol X62 Drone
================================================================================

1. OVERVIEW & UNIFIED GEOMETRY ARCHITECTURE
-------------------------------------------
Open-X62 is an open-source, parametric Build123d / OpenCASCADE 3D-printable
unibody quadcopter frame that converts a folding Relidol X62 1S brushed geared
camera drone into a lightweight, high-stiffness fixed-arm unibody airframe:

  * Single Unified 3D Model + Single 3-Filament `.3mf`: One identical,
    caliper-exact, watertight 12-part CAD geometry (`open-x62-assembly.step` &
    `stl/open-x62-*`) and ONE ready-to-slice Bambu Lab P1S project file
    (`bambu-p1s/open-x62-p1s.3mf`) containing the complete full plate plus all
    3 calibrated filament profiles in Slots 1, 2, and 3!
  * Zero Firmware Changes: Preserves stock H-trapezoid rotor shaft coordinates
    — Front (+70.5, +/-92.5) mm, Rear (-70.5, +/-84.0) mm, 225.91 mm diagonal
    wheelbase — so factory flight-controller PID/mixer gains fly untouched.
  * 100% Tool-Free Plastic Snap-Fit Assembly: Every removable part (1x 18650
    dorsal battery deck, 4x motor pod clamp caps, 2x front gimbal keeper clips,
    4x center-snap anti-spin landing feet, downward optical-flow camera, and
    both stacked PCBs) locks via continuous-fiber XY flex snaps or 45-deg
    dovetails. Zero assembly screws required.
  * Support-Free Single-Plate FDM Printing: Pre-oriented flat on Z = 0 with
    <= 45-deg self-supporting Gothic roofs and bed-level flex U-slots. All 12
    parts fit on one Bambu Lab P1S (256 x 256 mm) plate (248.55 x 208.59 mm)
    with supports DISABLED.
  * Locked Power Architecture: Single 1x 18650 (1S1P direct 3.7 V high-drain
    unprotected Li-ion cell, e.g., Molicel P30B or P28A).


2. ALL-IN-ONE BAMBU LAB P1S (.3MF) PROJECT (`bambu-p1s/open-x62-p1s.3mf`)
-------------------------------------------------------------------------
`bambu-p1s/open-x62-p1s.3mf` embeds the complete `open-x62-full-plate-p1s.stl`
full plate centered flat on Z = 0 at (128, 128) on a Bambu Lab P1S (0.4 mm
Hardened Steel nozzle, Textured PEI Plate, 0.16 mm layers, 3 Arachne walls,
5 top/5 bottom shells, 8% Gyroid infill, Avoid Crossing Walls ON, 3 mm auto
brim, Prime Tower OFF, Supports OFF) with all 3 filament profiles pre-loaded
into the Bambu Studio Filament Rack — press `1`, `2`, or `3` on the object:

  Slot 1 (Default) — Polymaker Fiberon ASA-CF08 @Open-X62 P1S 0.4
     * Nozzle / Bed: 275 C nozzle | 100 C Textured PEI (preheat P1S 15-20 min)
     * Flow / Speed: 0.96 flow | 12 mm^3/s max | 65 mm/s outer / 135 mm/s inner
     * Cooling / Retract: 0% fan first 4 layers, 10-15% fan (35% bridge), 0%
       aux fan, 0.8 mm retraction @ 30 mm/s, 0.4 mm Z-hop.

  Slot 2 — Inland Active-Foaming LW-PLA @Open-X62 P1S 0.4
     * Nozzle / Bed: 245 C foaming nozzle (235 C layer 1) | 60 C Textured PEI
     * Flow / Speed: 0.54 flow (~1.85x active foam expansion) | 3.8 mm^3/s cap
       (automatically locks 0.16 mm extrusion to ~55 mm/s constant foaming!)
     * Anti-Stringing / Cooling: 0.0 mm Z-hop, 0.6 mm retraction @ 35 mm/s,
       20-30% part fan (45% bridge), 0% aux fan, Avoid Crossing Walls ON.

  Slot 3 — Inland PLA Pro (PLA+) @Open-X62 P1S 0.4
     * Nozzle / Bed: 215 C nozzle (220 C layer 1) | 55 C Textured PEI (vent door)
     * Flow / Speed: 0.98 flow | 18 mm^3/s max | 65 mm/s outer / 135 mm/s inner
     * Cooling / Retract: 100% part fan + 70% aux fan after layer 1, 0.8 mm
       retraction @ 35 mm/s, 0.4 mm Z-hop.


3. 3-FILAMENT STRUCTURAL, SNAP-FIT & 1S 18650 FLIGHT TEST SUMMARY
-----------------------------------------------------------------
(Unified 61.386 cm^3 B-Rep + 86.5 g fixed donor drivetrain/avionics/P30B 18650)

  Metric                    Slot 1 ASA-CF08    Slot 2 LW (Hyb)   Slot 2 LW (100%)   Slot 3 PLA Pro
  ------------------------  ----------------   ---------------   ----------------   --------------
  Sliced 12-Part Kit Mass        39.55 g           27.02 g           24.90 g            45.93 g
  All-Up Weight (w/ 18650)      126.05 g          113.52 g          111.40 g           132.43 g
  Arm Tip Stiffness (k)       19.82 N/mm         5.38 N/mm         5.38 N/mm         17.29 N/mm
  1st Arm Bending Freq          278.9 Hz          147.2 Hz          147.2 Hz           259.0 Hz
  4G Pull-Out Stress FoS         62.73 x           33.28 x           33.91 x            79.62 x
  Min Snap Elastic FoS            1.15 x            1.53 x            1.53 x             1.63 x
  Snap Fracture Margin        4.1-15.3 x        5.6-20.7 x        5.6-20.7 x        20.2-75.2 x
  1x 18650 Hover Time          30.68 min         36.37 min         37.47 min          28.25 min
  Mixed 70/30 Flight Time      34.18 min         40.23 min         41.42 min          31.57 min
  Peak 1S Thrust-to-Weight       2.16 : 1          2.40 : 1          2.44 : 1           2.05 : 1
  0.45 MPa HDT (Hot Car)     103 C (SAFE)       54 C (No)         54 C (No)          53 C (No)


4. CALIPER-VERIFIED DONOR HARDWARE COMPATIBILITY
------------------------------------------------
  * 4x 90-Degree Geared Motor Modules: .394" (10.01 mm) horizontal 720 motor +
    .690" x .445" vertical crown-gearbox drum with 4x .0875" peripheral tabs,
    .311" upper boss, and 3x .044" stub pins at r=.240" (90/180/270 deg).
    Smooth single-radius 23.60 mm OD pods feature filleted Gothic cooling
    windows on both flanks AND at the outer end of each arm.
  * 1x Front Motorized Camera Gimbal: .972" main body (25.60 mm clear fork gap),
    Port .375"/.240" stepped trunnion, Starboard .212" white servo hub +
    .130" x .040" anti-rotation tang in a 3.56 x 1.70 mm vertical slot, with
    narrowed/sculpted 2.95 mm lower fork pedestals and flush-fitting 15.40 mm
    continuous-dome snap keeper caps.
  * 1x Downward Belly CMOS Camera: 8.0 x 8.0 mm module in an 8.55 x 8.55 mm
    pocket (X=-18.8 mm), .236" (6.00 mm) lens hole, 5.76 mm ribbon slot, and
    integrated continuous-fiber XY snap arms.
  * 2x Stacked Avionics Boards (37.9 x 66.0 x 20.6 mm Sealed Central Bay):
      - Lower XR872AT Camera PCB (.711" x 1.102" x .040") at Z = 5.15 mm:
        3.95 mm (.156") flat bottom clearance over Z = 1.20 mm pocket for both
        underside white ZIF connectors, 19.10 mm (> .711" full board width)
        unobstructed front & rear ribbon corridors + 21.6 mm bulkhead window,
        and symmetrical Port & Starboard 21.0 mm double-anchored XY leaf-spring
        push-down snaps (zero tilting, clear of u.FL, crystal & soldered wires).
      - Upper 180-deg-rotated XQ-LS-X68RX FC PCB (.990" x 1.940" x .036") at
        Z = 11.50 mm (+X = JST front, -X = ANT/LED rear): 8x .063" tapered
        locating pegs + 4x 10.6 mm continuous-fiber XY cantilever corner
        flexures (soft ~3.8 N/mm give, 0.89 mm deep PCB overlap) + ~5.4 mm side
        wiring gutters.


5. REPOSITORY FILE STRUCTURE
----------------------------
  README.txt ................................ Plain-text project & build manual
  README.md ................................. Markdown documentation & visuals
  bambu-p1s/
    open-x62-p1s.3mf ........................ All-in-one full-plate 3-filament P1S project
    bambu-p1s-3mf-manifest.json ............. Summary of embedded 3MF slots & plate
    bambu-p1s-template-settings.json ........ Base 581-key Bambu P1S schema
  stl/ (Unified Watertight Binary STLs — 0 Open Edges, All Filaments):
    open-x62-full-plate-p1s.stl ............. Complete 12-part single-plate STL
    open-x62-unibody-frame.stl .............. Main unibody frame + 4 arms/pods
    open-x62-18650-dorsal-deck.stl .......... Slide-on 1x 18650 dorsal cradle
    open-x62-90deg-pod-clamp-caps-x4.stl .... 4x 3-pin indexed top motor caps
    open-x62-snap-landing-skids-x4.stl ...... 4x center-snap pegged landing feet
    open-x62-gimbal-retainer-caps-x2.stl .... Port + Starboard gimbal snap clips
    battery-decks/open-x62-deck-*.stl ....... Alternate cell decks from study
  open-x62-assembly.step .................... Unified 12-solid ISO-10303 STEP
  x62-params.py ............................. Unified CAD & 3-filament specs
  x62-cad-core.py ........................... Build123d B-Rep & watertight STL
  build-open-x62.py ......................... Unified STEP/STL/3MF build script
  build-bambu-3mfs.py ....................... Native Bambu Studio 3MF generator
  run-material-comparison-tests.py .......... 3-filament structural/flight suite
  material-comparison-results.json .......... Full 3-filament test metrics JSON
  material-comparison-plots.png ............. 4-panel 3-filament test summary


6. TOOL-FREE SNAP-FIT ASSEMBLY SEQUENCE
---------------------------------------
  1. Downward Belly Camera: Route FPC ribbon forward through the 5.76 mm gap
     and press the 8x8 mm camera down until both integrated XY snap arms click.
  2. Motor & Gimbal Wiring: Fish the 4 motor wire pairs through the hollow
     single-cell arms into the central bay; pass front gimbal ribbon + servo
     wires through the front bulkhead aperture.
  3. Lower Camera Board (XR872AT): Connect front & rear ribbons underneath the
     board, place the board level over the 4 corner guides, and press straight
     down until both Port & Starboard 21 mm XY leaf-spring snaps click at
     Z = 5.15 mm (3.95 mm clear underneath for the white ZIF connectors).
  4. Upper Flight Controller (XQ-LS-X68RX): Orient white JST FORWARD (+X) and
     ANT/LED AFT (-X). Align the 8x .063" holes over the 8 tapered pegs at
     Z = 11.50 mm and press down past the 4 soft-give continuous-fiber XY
     corner flexures (0.89 mm PCB catch overlap).
  5. 90-Deg Motor & Gearbox Pods (4x): Seat each .690" drum + .394" motor into
     its cradle, align the top cap's 3 holes over the 3x .044" stub pins, hook
     the front toe under the outer hood, and snap the rear pinch prongs shut.
  6. Front Gimbal: Drop Port stepped pin into Port saddle and Starboard white
     hub + tang into Starboard vertical slot; snap both arched keepers on.
  7. Center-Snap Feet (4x): Push each A-frame foot up into the bottom center
     inverted-dovetail socket + twin +/-6.65 mm anti-spin peg sockets.
  8. Dorsal 1x 18650 Deck: Slide forward onto the 4 hull dovetails until seated
     against the front stop buttresses and both rear XY latches click locked.


7. REBUILDING CAD, .3MFs & MATERIAL TESTS FROM SOURCE
-----------------------------------------------------
  python build-open-x62.py
  python run-material-comparison-tests.py
================================================================================
