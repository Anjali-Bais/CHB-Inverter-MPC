# Design and MPC of a Cascaded H-Bridge Multilevel Inverter

## Overview
This project implements a five-level Cascaded H-Bridge (CHB) multilevel inverter controlled using Model Predictive Control (MPC) in MATLAB/Simulink.

## Objective
To design and simulate a multilevel inverter system capable of:
- Generating a five-level stepped output voltage using two series-connected H-bridge cells
- Tracking a sinusoidal load current reference with low harmonic distortion
- Eliminating conventional PI controllers and PWM modulators using direct state selection

## Tools Used
- MATLAB/Simulink
- Model Predictive Control (MPC)
- FFT Harmonic Analysis

## Specifications
- Topology: 2-cell cascaded H-bridge (5-level)
- Output voltage levels: 0 V, ±100 V, ±200 V
- DC sources: 100 V per cell
- Load: R = 10 Ω, L = 20 mH
- Reference current: 15 A peak, 50 Hz
- Sampling time: 20 µs
- Switching penalty (λ): 0.02

![Simulink Model](results/simulink_model.png)

## Methodology
At every 20 µs sampling interval, the controller executes four steps:
1. Measures the instantaneous load current i(k).
2. Predicts the next load current i(k+1) for each voltage level using the equation:
   `i(k+1) = (1 - R*Ts/L)*i(k) + (Ts/L)*v(k)`
3. Evaluates a cost function that penalizes tracking error and switch changes:
   `J = |i_ref(k+1) - i(k+1)| + λ*n_changes`
4. Applies the voltage level with the lowest cost directly to the inverter switches.

## Results
- Load current fundamental: 15.00 A (peak)
- Load current THD: 0.10%
- Inverter output voltage fundamental: 177.16 V (peak)
- Inverter output voltage THD: 1.22%

Note: THD is calculated up to the 50th harmonic (2.5 kHz) and excludes higher-frequency switching ripple.

### Load Current Tracking
![Current Tracking](results/current_tracking.png)
![Current FFT](results/current_fft.png)

### Inverter Output Voltage
![Voltage Waveform](results/voltage_scope.png)
![Voltage FFT](results/voltage_fft.png)

## Documentation
- [Project Report](docs/CHB_MPC_report.pdf)

## Team
- Anjali Bais
- Diksha Mane
- Shriya Nerlikar

Guide: 
Dr. Mohd Alam, 
Department of Electrical Engineering, 
VNIT Nagpur
