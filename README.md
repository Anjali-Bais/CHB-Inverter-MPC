# Design and MPC of a Cascaded H-Bridge Multilevel Inverter

## Overview
This project implements a five-level Cascaded H-Bridge (CHB) multilevel inverter controlled using Finite Control Set Model Predictive Control (FCS-MPC) in MATLAB/Simulink.

## Objective
To design and simulate a multilevel inverter system capable of:
- Generating a five-level stepped output voltage using two series-connected H-bridge cells
- Tracking a sinusoidal load current reference with low harmonic distortion
- Eliminating conventional PI controllers and PWM modulators using direct state selection

## Tools Used
- MATLAB/Simulink (Simscape Electrical)
- Finite Control Set Model Predictive Control (FCS-MPC)
- FFT Harmonic Analysis
  
## Simulation Model
5-Level Cascaded H-Bridge (CHB) Inverter Using Model Predictive Current Control (MPC)

## Specifications
- Topology: 2-cell cascaded H-bridge (5-level)
- Output voltage levels: 0 V, ±100 V, ±200 V
- DC sources: 100 V per cell
- Load: R = 10 Ω, L = 20 mH
- Reference current: 15 A peak, 50 Hz
- Sampling time: 20 µs
- Switching penalty (λ): 0.02

![Simulink Model](simulink_model.png)

## Methodology
At every 20 µs sampling interval, the controller executes four steps:
1. Measures the instantaneous load current i(k) through a zero-order hold.
2. Predicts the next load current i(k+1) for each candidate voltage level using the discrete RL load model:
   `i(k+1) = (1 - R*Ts/L)*i(k) + (Ts/L)*v(k)`
3. Evaluates a cost function that penalizes tracking error and bridge state changes (with one-sample delay compensation):
   `J = |i_ref(k+2) - i_pred(k+2)| + λ*n_changes`
4. Applies the switching state with the lowest cost directly to the 8 inverter switches.

## Results
- Load current fundamental: 15.00 A (peak)
- Load current THD: 0.10%
- Inverter output voltage fundamental: 177.16 V (peak)
- Inverter output voltage THD: 1.22%

Note: THD is calculated up to the 50th harmonic (2.5 kHz) and excludes higher-frequency switching ripple.

### Load Current Tracking
![Current Tracking](current_tracking.png)
![Current FFT](current_fft.png)

### Inverter Output Voltage
![Voltage Waveform](voltage_scope.png)
![Voltage FFT](voltage_fft.png)

## Repository Files
- `build_chb_mpc_circuit.m` — Script to build, simulate, and compute THD automatically
- `chb_mpc.m` — FCS-MPC controller function with delay compensation
- `chb_mpc_circuit.slx` — Switch-level Simscape Electrical model

## Documentation
- [Project Report (PDF)](CHB_MPC_report.pdf)
- [Conference Digest Paper (PDF)](CHB_MPC_paper.pdf)

## Team
- Anjali Bais
- Diksha Mane
- Shriya Nerlikar

Guide: 
Dr. Mohd Alam, 
Department of Electrical Engineering, 
VNIT Nagpur
