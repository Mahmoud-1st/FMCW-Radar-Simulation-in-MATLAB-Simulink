# FMCW Radar Simulation in MATLAB & Simulink

A complete end-to-end **Frequency-Modulated Continuous Wave (FMCW)** radar simulation and signal processing pipeline built for **MATLAB R2024a** using **base Simulink only**—requiring **no additional toolboxes** (no DSP, Communications, or Radar Toolbox needed).

## Project Overview

The project models a $77\text{ GHz}$ automotive FMCW radar chain from waveform generation to multi-target range and radial velocity estimation:

1. **Transmitter (`Transmitter`):** Generates a complex baseband FMCW chirp signal.
2. **Target & Propagation Channel (`Target_Channel`):** Simulates round-trip propagation delay and Doppler shift for $N$ point targets using a stop-and-hop model, plus additive complex white Gaussian noise (**Complex AWGN**).
3. **Receiver (`Receiver`):** Performs dechirp (stretch-processing) mixing by multiplying the received signal with the complex conjugate of the transmitted chirp to produce the intermediate frequency ($s_{\text{IF}}$) beat signal.
4. **Signal Processing (`Signal_Processing`):**
   * Applies a Hann window and computes the **Range FFT** across fast-time samples for each chirp.
   * Applies a Hann window and computes the **Doppler FFT** across slow-time chirps over a Coherent Processing Interval (**CPI**) to form the **Range-Doppler Map (RDM)** restricted to physical non-negative ranges ($R \ge 0$).
   * Extracts target peaks and converts bin indices into physical range ($\text{m}$) and radial velocity ($\text{m/s}$).
5. **Post-Processing & Sensitivity Analysis:** Detects multiple targets, compares estimates against ground truth, and runs Monte-Carlo parameter sweeps for chirp bandwidth ($B$), chirp duration ($T_{\text{chirp}}$), and Doppler velocity aliasing.

## Repository Structure

| File | Description |
| :--- | :--- |
| `fmcw_params.m` | Central configuration script defining physical constants, radar waveform parameters, target table, timing, and automatic range/Doppler aliasing checks. |
| `build_fmcw_radar_model.m` | Programmatic Simulink API builder that constructs `FMCW_Radar_Model.slx` from scratch and sets up `PreLoadFcn` callbacks. |
| `fmcw_radar_analysis.m` | Main execution and analysis script that runs the Simulink model (or a vectorized MATLAB fallback), performs multi-target peak detection, runs sensitivity sweeps, and generates plots. |

## Requirements

* **MATLAB R2024a** (or compatible release)
* **Base Simulink** only (no extra toolboxes required)

## How to Run the Simulation

You do not need to open the files in the editor in any particular order, but you should follow this **execution order**:

1. **Set the Working Directory:**
   * Place `fmcw_params.m`, `build_fmcw_radar_model.m`, and `fmcw_radar_analysis.m` in the same folder and set it as your **Current Folder** in MATLAB.
2. **Configure Parameters (Optional):**
   * Edit `fmcw_params.m` to customize the target scenario (`targetTable`), noise level (`noiseStd`), or radar waveform parameters, then save the file.
3. **Build the Simulink Model (First Run or Structural Changes):**
   * Run `build_fmcw_radar_model.m` to generate and save `FMCW_Radar_Model.slx` in the current folder.
4. **Run the Full Simulation & Analysis:**
   * Run `fmcw_radar_analysis.m` (`Run` or `F5`).
   * The script automatically loads the parameters, simulates `FMCW_Radar_Model.slx`, extracts the Range-Doppler Map, prints the target estimation comparison table, and generates four analysis figures.

> **Note:** If `FMCW_Radar_Model.slx` has not been built yet, `fmcw_radar_analysis.m` automatically falls back to its built-in vectorized MATLAB reference simulator.

## Tunable vs. Structural Parameters

Parameters in `fmcw_params.m` fall into two categories:

* **Tunable Parameters (`fc`, `B`, `Tchirp`, `c`, `targetTable`, `noiseStd`):** Affect numerical values and axis scaling only. After editing them, simply re-run `fmcw_radar_analysis.m`—**no rebuild** of the `.slx` model is required.
* **Structural Parameters (`Fs`, `Nc`, and derived `Ns`):** Fix the internal buffer and FFT dimensions inside the Simulink `MATLAB Function` blocks. If you modify `Fs` or `Nc`, you **must re-run `build_fmcw_radar_model.m`** before running `fmcw_radar_analysis.m`.
