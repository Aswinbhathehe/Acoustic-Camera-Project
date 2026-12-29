# Acoustic Camera Project (OELP)

An end-to-end **Acoustic Camera** system that localizes sound sources using **Time-Domain Delay-and-Sum (TDS)** beamforming and **SRP-PHAT** (Steered Response Power with Phase Transform). The repository spans the full hardware-software stack:

1. **Array Geometry & Algorithm Prototyping (MATLAB):** Comparing microphone array counts (30, 42, 47, 96 mics), Fermat spiral frequency sweeps, and iterative TDS/SRP-PHAT simulations.
2. **Fixed-Point Hardware Translation (Integer MATLAB + Verilog RTL):** A no-builtin, integer-based MATLAB reference algorithm paired with synthesizable Verilog modules targeting FPGA deployment (Digilent Zybo Z7-10).
3. **PCB Hardware Design (KiCad + Python + FreeRouting):** Custom 4-layer PCBs for both a **12-microphone** test array (`Acoustic_Cam_12M_Z10`) and a **30-microphone** full array (`Acoustic_Cam_30M_Z10`) using `SPH1668LM4H-1` MEMS microphones, complete with fabrication Gerbers and routing automation scripts.

---

## Tech Stack

- **Simulation & Signal Processing:** MATLAB (`.m`, `.csv`)
- **FPGA / RTL:** Verilog (`.v`) and Memory Initialization Files (`.mem`)
- **PCB Design & Fabrication:** KiCad (`.kicad_pro`, `.kicad_sch`, `.kicad_pcb`, `.kicad_dru`, `.kicad_sym`, `.kicad_mod`), FreeRouting (`.dsn`, `.ses`, `.rules`), and Gerber/Drill files (`.gbr`, `.drl`, `.gbrjob`)
- **Automation / Layout Scripting:** Python (`.py`)
- **Documentation:** Word (`.docx`), PDF (`.pdf`), Markdown (`.md`)

---

## Repository Structure & File-by-File Guide

### 1. Root Directory — MATLAB Simulations & Documentation

| File | What It Does |
| :--- | :--- |
| `.gitignore` | Git ignore rules for excluding temporary or untracked files. |
| `README.md` | Original short project README. |
| `Acoustic_Tracking_SRP_PHAT_Explanation.docx` | Technical write-up explaining acoustic tracking with the SRP-PHAT algorithm. |
| `TDS_Beamforming_Flowchart.pdf` | Flowchart illustrating the Time-Domain Delay-and-Sum beamforming pipeline. |
| `src signal.pdf` | Empty placeholder PDF (0 bytes) for source signal documentation. |
| `Compare_96_vs_42_Mics.m` | MATLAB study comparing beamforming performance between 96-microphone and 42-microphone arrays. |
| `Compare_96_vs_47_Mics.m` | MATLAB study comparing beamforming performance between 96-microphone and 47-microphone arrays. |
| `Fermat_Spiral_FreqSweep.m` | Sweeps operating frequency across a Fermat spiral microphone array geometry to analyze resolution/sidelobe behavior. |
| `sweep_results.csv` | Saved numerical output data from frequency sweep testing. |
| `TDS2.m` | Iterative Time-Domain Delay-and-Sum (TDS) beamforming simulation script. |
| `TDS_trial.m` | Experimental trial script for testing variations of the TDS beamforming logic. |
| `tds_antigrav1.m` | Largest root-level TDS simulation script (~22.5 KB), likely containing the most detailed simulation/plotting setup. |
| `untitled2.m` | Auxiliary/scratch MATLAB script. |
| `coeffs_rom.mem` | Root copy of the precomputed ROM coefficient file (~647 KB) matching the copy inside `Int based _ No builtin/`. |

### 2. `more_matlab_codes_14_11/` — Additional MATLAB Tests

| File | What It Does |
| :--- | :--- |
| `TDS_30M_test.m` | MATLAB test script configured specifically for the **30-microphone** TDS beamforming setup. |
| `freq_sweep_test.m` | Standalone frequency sweep test script evaluating array response across frequencies. |

### 3. `Int based _ No builtin/` — Integer MATLAB & FPGA Verilog RTL

| File | What It Does |
| :--- | :--- |
| `TDS_Beamforming_ALgo.m` | Integer-based MATLAB implementation of TDS beamforming that avoids high-level built-in functions so its arithmetic maps directly to fixed-point FPGA hardware. |
| `beamformer_controller.v` | Top-level Verilog control module coordinating memory reads, delay-line addressing, interpolation, and beamforming summation. |
| `coeff_rom.v` | Verilog ROM wrapper that exposes precomputed steering/delay coefficients to the beamformer. |
| `coeffs_rom.mem` | Memory initialization file (~647 KB) storing precomputed delay/coefficient lookup tables for `coeff_rom.v`. |
| `das_beamformer.v` | Verilog Delay-and-Sum (DAS) core performing multi-channel accumulation for each steered direction. |
| `delay_line.v` | Verilog sample buffer/delay line that retains incoming microphone samples for time-alignment across channels. |
| `q8_interpolator.v` | Verilog **Q8 fixed-point** fractional interpolator estimating sample values between integer clock ticks for finer angular resolution. |

### 4. `Acoustic_cam/` — Main KiCad Hardware Project & Python Scripts

| File / Folder | What It Does |
| :--- | :--- |
| `Acoustic cam.kicad_pro`, `.kicad_sch`, `.kicad_pcb`, `.kicad_prl` | Original KiCad project, schematic, PCB layout, and local project settings. |
| `Acoustic_cam.kicad_sym` / `Acoustic_cam.bak` | Custom KiCad schematic symbol library (and backup). |
| `Acoustic_cam.pretty/SPH1668LM4H-1.kicad_mod` | Custom PCB footprint for the **SPH1668LM4H-1** MEMS microphone. |
| `fermat.py` | Python helper script for generating Fermat spiral coordinates for microphone placement in KiCad. To be used in KiCAD terminal. |
| `fermat_capacitors.py` | Python helper script for placing decoupling capacitors along the Fermat spiral layout. |
| `fp-lib-table`, `sym-lib-table`, `fp-info-cache` | KiCad footprint/symbol library mappings and footprint cache. |
| `Acoustic cam-backups/` | Timestamped automatic KiCad project backup archives. |
| `New_Schematic_30M.zip` | Archived copy of the 30-microphone schematic/project files. |
| `Acoustic_cam_PCB.zip` (in root) | Archived snapshot of the PCB project. |

### 5. `Acoustic_cam/New_Schematics_14-11/` — Revised 12M & 30M Z10 PCBs

Both sub-projects target the **Zybo Z7-10 (`Z10`)** and share the same toolchain workflow (KiCad → FreeRouting `.dsn`/`.ses` → 4-layer Gerbers: `F_Cu`, `In1_Cu`, `In2_Cu`, `B_Cu`, masks, paste, silkscreen, edge cuts, and PTH/NPTH drills):

- **`Acoustic_Cam_12M_Z10/Acoustic_Cam_12M_Z10/` (12-Microphone Test PCB):**
  - KiCad files (`Acoustic_Cam_12M_Z10.kicad_pro`, `.kicad_sch`, `.kicad_pcb`, `.kicad_dru`, `.kicad_prl`), custom `SPH1668LM4H-1.kicad_mod` footprint, and `DRC.rpt`.
  - FreeRouting files (`Acoustic_Cam_12M_Z10.dsn`, `.ses`, `.rules`, `freerouting.dsn`, `temp-freerouting.dsn`, `SMALL_PCB_Acoustic_Cam_12M_Z10.dsn`, `2SMALL_PCB_Acoustic_Cam_12M_Z10.dsn`).
  - `mic_to_pin_remap.csv` & `relabel_data_nets.py`: Pin-mapping table and Python automation script for relabeling microphone data nets.
  - `Gerbers/` & `Small_12M_PCB_Gerber.zip`: Fabrication-ready 4-layer Gerber and drill outputs.
- **`Acoustic_Cam_30M_Z10/` (30-Microphone Full PCB):**
  - KiCad files (`Acoustic_Cam_30M_Z10.kicad_pro`, `.kicad_sch`, `.kicad_pcb`, `.kicad_dru`, `.kicad_prl`), custom `SPH1668LM4H-1.kicad_mod` footprint, and `DRC.rpt`.
  - FreeRouting files (`Acoustic_Cam_30M_Z10.dsn`, `.ses`, `.rules`, `freerouting.dsn`, `temp-freerouting.dsn`, plus intermediate `.dsn`/`.ses` routing exports).
  - `mic_to_pin_remap.csv` & `relabel_data_nets.py`: Pin-mapping table and Python script for relabeling microphone data nets.
  - `Gerbers/` & `Gerbers.zip`: Fabrication-ready 4-layer Gerber and drill outputs.

---

## How the Codebase Fits Together (And How the Variants Differ)

1. **Algorithm Exploration (Root & `more_matlab_codes_14_11/`):**
   - You start with high-level, floating-point MATLAB scripts to choose the microphone count and spiral geometry (`Compare_96_vs_42_Mics.m`, `Compare_96_vs_47_Mics.m`, `Fermat_Spiral_FreqSweep.m`, `freq_sweep_test.m`).
   - Iterative beamforming scripts (`TDS2.m`, `TDS_trial.m`, `tds_antigrav1.m`, `TDS_30M_test.m`) test Time-Domain Delay-and-Sum localization at 30 microphones and beyond.
2. **Hardware-Friendly Bridge (`Int based _ No builtin/TDS_Beamforming_ALgo.m`):**
   - Unlike the root MATLAB scripts that rely on floating-point math and built-in functions, this script implements the same TDS algorithm using integer arithmetic and explicit logic so its behavior mirrors an FPGA datapath.
3. **FPGA RTL Pipeline (`Int based _ No builtin/*.v`):**
   - `delay_line.v` buffers incoming microphone streams.
   - `coeff_rom.v` loads precomputed delay/steering tables from `coeffs_rom.mem` so the FPGA avoids computing distances and square roots at runtime.
   - `q8_interpolator.v` performs Q8 fixed-point fractional interpolation between discrete samples for smoother angular steering.
   - `das_beamformer.v` accumulates the time-aligned channels to produce the steered response.
   - `beamformer_controller.v` orchestrates scanning, ROM addressing, delay-line reads, and beamformer triggers.
4. **Physical PCB Realization (`Acoustic_cam/`):**
   - `fermat.py` and `fermat_capacitors.py` automate Fermat spiral component placement, while `relabel_data_nets.py` + `mic_to_pin_remap.csv` handle net relabeling for routing into the Zybo Z7-10 connector pinout.
   - The **12M** board serves as a smaller test PCB; the **30M** board scales the same 4-layer architecture up to 30 `SPH1668LM4H-1` MEMS microphones.

---

## Setup Steps

1. **Clone the repository:**
   ```bash
   git clone <your-repo-url>
   cd Acoustic_Cam_OELP
