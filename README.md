# Autonomous Landslide & Flash-Flood Early Warning Grid (ALF-EWG)

**Subject:** CIC-211 — Object-Oriented Programming Using C++  
**Selected Project:** Option 1 — Autonomous Landslide & Flash-Flood Early Warning Grid (ALF-EWG)

---

## Overview

ALF-EWG is a console-based C++17 simulation of a real-time disaster monitoring and early-warning system designed for vulnerable mountainous corridors such as the Himalayan belt. It models solar-powered IoT telemetry nodes equipped with rainfall gauges, soil moisture detectors, seismic geophones, acoustic tiltmeters, and river-level sonar sensors to compute hazard indices, trigger regional sirens, prioritize evacuations, and persist incident history in binary files.

## Project Objective

To demonstrate practical mastery of Object-Oriented Programming (OOP) in ISO C++17—covering core call semantics, encapsulation, dynamic memory management, operator overloading, virtual diamond inheritance, containership, runtime polymorphism, custom exceptions, STL containers/algorithms, functors, custom stream manipulators, and binary file persistence with transactional rollback.

---

## Main Features

- **Station Management:** Register stations interactively or via stream extraction (`>>`), view live grid status, and calibrate geocoordinates.
- **Multi-Sensor Hazard Modeling:** Compute landslide and flash-flood hazard indices (0–100) using overloaded `computeHazardIndex()` functions and inline mathematical utilities.
- **Automated Threshold & Siren Control:** Classify readings into `NORMAL`, `WATCH`, `WARNING`, and `CRITICAL`, automatically activating regional sirens (`EarlyWarningSiren`) and logging incidents.
- **Evacuation Routing & Cluster Aggregation:** Sort stations by hazard priority (`operator>`), generate evacuation order using `EvacuationPriorityFunctor`, and aggregate regional clusters with `+`.
- **Polymorphic Sensor Network Sweep:** Poll heterogeneous sensor nodes (`AutonomousHybridProbe`, `RiverSonarGaugeNode`) through `std::vector<BaseSensorNode*>`.
- **Internal Hardware Auditing:** Inspect raw private ADC voltage, calibration drift, checksums, and fault counts using the friend class `TelemetryAuditor`.
- **Binary Persistence & Transactional Rollback:** Save/load stations, telemetry, incidents, and alert dispatch records to `alf_ewg_state.bin` with checksum validation and `seekg()`/`seekp()` rollback support.
- **Built-in Sample Data & Self-Tests:** Includes 5 realistic Himalayan stations (`H01`–`H05`) and an automated verification suite.

---

## Hazard Calculation Formulas

1. **Rainfall + Slope Overload:** Combines normalized rainfall intensity (`rainfallMmHr / 120.0`) with terrain gravitational shear (`sin(slopeAngleDeg)`), weighted 60% / 40%.
2. **Soil Saturation + Seismic Vibration Overload:** Combines pore-pressure saturation (`soilSaturationPct / 90.0`) with normalized seismic frequency (`vibrationHz / 80.0`), weighted 55% / 45%.
3. **Full Multi-Sensor Composite:** Blends landslide risk (rainfall/slope, soil/vibration, and acoustic tiltmeter readings) with non-linear exponential river surge risk (`exponentialFloodSurge(riverLevelM, riverDangerLevelM)`), producing a clamped 0–100 Hazard Index:
   - `< 35.0` → `NORMAL`
   - `35.0 – 54.99` → `WATCH`
   - `55.0 – 74.99` → `WARNING`
   - `>= 75.0` → `CRITICAL` (triggers siren & incident log)

---

## Technologies Used

- **Language:** Standard ISO C++17 (no external libraries or GUI frameworks)
- **Standard Library:** `<vector>`, `<map>`, `<algorithm>`, `<fstream>`, `<sstream>`, `<iomanip>`, `<exception>`, `<cmath>`

---

## OOP Concepts Demonstrated

- **Unit I (Foundations & Call Semantics):** Namespaces (`DisasterCore::Sensors`, `DisasterCore::Alerts`), `inline` mathematical helpers, overloaded `computeHazardIndex()`, call-by-reference (`updateTelemetryByRef()`, `transformGeoCoordinates()`), return-by-reference (`accumulateTelemetryState()`, `accessCoordinates()`), and `friend class TelemetryAuditor`.
- **Unit II (Encapsulation, Dynamic Memory & Operators):** `SensorStation`, `EarlyWarningSiren`, `TelemetryBuffer` with dynamic constructor, deep copy constructor, copy assignment, explicit destructor, `const`-correctness, `static` active station and global alert trackers, and overloaded `+`, `>`, `<<`, and `>>` operators.
- **Unit III (Inheritance, Containership & Polymorphism):** Abstract `BaseSensorNode` composing `PowerSubsystem` (containership), virtual diamond inheritance (`DisasterTelemetryDevice` → `SolarPoweredNode` & `WirelessLoRaTransceiver` → `AutonomousHybridProbe`), virtual destructors, and runtime polymorphism via `std::vector<BaseSensorNode*>`.
- **Unit IV (Streams, Exceptions & STL):** Custom exceptions (`SensorFailureException`, `TelemetryChecksumMismatch`, `ThresholdOverflowException`), binary `std::fstream` persistence with `seekg()`/`seekp()` transactional rollback, `std::vector`, `std::map`, `std::sort`, `std::for_each`, `EvacuationPriorityFunctor`, and custom stream manipulators (`alertTableHeader`, `alertTableDivider`).

---

## Program Workflow

1. Launch the executable and choose **Option 14** to populate sample Himalayan stations (`H01`–`H05`) or **Option 1** to register custom stations.
2. Enter or update telemetry (**Option 3**) or run a polymorphic network sweep (**Option 9**).
3. Evaluate thresholds (**Option 5**), inspect active sirens and functor-sorted evacuation priority (**Option 7**), and audit internal metrics (**Option 10**).
4. Persist state to disk (**Option 12**) and restore it in future sessions (**Option 13**).

---

## Compilation & Execution (Windows)

### Compile
```bash
g++ -std=c++17 -Wall -Wextra -pedantic main.cpp -o alf_ewg.exe
```

### Run
```powershell
.\alf_ewg.exe
```

---

## Menu Usage Guide

| Option | Action |
| :--- | :--- |
| `1` | Register a new sensor station (interactive prompts or `>>` stream input) |
| `2` | View all registered stations, active count, and global alert level |
| `3` | Enter or update sensor telemetry for a specific station |
| `4` | Test overloaded `computeHazardIndex()` models or calibrate coordinates |
| `5` | Evaluate thresholds across all stations and log warnings/critical alerts |
| `6` | Manually activate or deactivate a regional siren |
| `7` | View regional sirens, formatted alert dispatch table, and evacuation priority |
| `8` | Sort stations by hazard priority (`>`) and aggregate top cluster (`+`) |
| `9` | Perform a live sensor network sweep via `BaseSensorNode*` polymorphism |
| `10` | Generate private hardware audit report via `TelemetryAuditor` |
| `11` | View logged emergency incident history |
| `12` | Save state to `alf_ewg_state.bin` and verify transactional `seekg`/`seekp` commit |
| `13` | Load previously saved state from `alf_ewg_state.bin` |
| `14` | Load sample Himalayan demonstration stations (`H01`–`H05`) |
| `15` | Run the built-in unit & integration self-test suite |
| `0` | Exit the application |

---

## Binary File Persistence

System state is saved to `alf_ewg_state.bin` using fixed-size binary records preceded by a validated `BinaryFileHeader` (`ALFEWG17` magic signature, record counts, transaction flag, and FNV-1a checksums). During in-place record updates (`transactionalUpdateStationRecord`), `seekg()` reads a backup copy and `seekp()` marks the transaction in progress; if post-write checksum verification fails, `seekp()` restores the backup record and resets the header cleanly.

---

## Running the Sample Demonstration

1. Start `.\alf_ewg.exe`.
2. Enter `14` to load Himalayan stations `H01`–`H05` (demonstrating Normal, Warning, and Critical conditions, automatic siren activation, and incident logging).
3. Enter `2`, `7`, `8`, `9`, and `10` to inspect stations, evacuation routing, cluster aggregation, polymorphic sweep, and hardware audit output.
4. Enter `12` to save state, `13` to reload it, and `15` to run all built-in self-tests.
