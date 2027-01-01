# Vision-Guided Cooperative Mobile Manipulation Using Laguerre-Based MPC

This repository contains the MATLAB simulation scripts, Python monocular perception pipeline, and benchmark data supporting the manuscript:
**"A unified control architecture for vision-guided cooperative mobile manipulation using Laguerre-based MPC."**

## Repository Structure
- `matlab/` — Closed-loop UGV + dual-arm LTV-LMPC simulation, consensus-weight ablation study, multi-run repeatability script, and 3-controller benchmark (PD + Gravity Comp., Conventional DMPC, Proposed Laguerre DMPC).
- `python/` — Real-time YOLOv8 object detection (COCO `cell phone` class), OpenCV `solvePnP` 3D localization, confidence-adaptive spatial filtering, and UDP telemetry broadcaster (Port `5005`).
- `results/` — Logged metrics and plots for Section 6.

## Software & Hardware Requirements
- **MATLAB R2024a** (or compatible) with the Optimization Toolbox
- **Python 3.9+** with `ultralytics`, `opencv-python`, and `numpy`
- **Webcam** and a **physical mobile phone** (required for Hardware-in-the-Loop vision mode)

## How to Run

### 1. Hardware-in-the-Loop (HIL) Vision Mode
> **Important:** The Python vision script **must be started first** before launching the MATLAB simulation.

1. **Start the Python Perception Pipeline:**
   - Connect a webcam and run the Python script in `python/`.
   - The script loads YOLOv8 (`cell phone` class from the COCO dataset) and begins broadcasting target telemetry over UDP (`127.0.0.1:5005`).
2. **Launch the MATLAB HIL Simulation:**
   - With the Python script running, start the main HIL simulation script in `matlab/`.
   - Initially, the UGV enters a scanning state waiting for a valid detection.
3. **Present the Target Object (Mobile Phone):**
   - Hold a physical mobile phone in front of the webcam so YOLOv8 detects it and streams its 3D PnP coordinates to MATLAB.
   - **Keep the mobile phone visible in front of the camera** as the UGV navigates toward it and avoids obstacles, **until the UGV comes to a stop in front of the object and the dual arms grasp it**. Once the object is grasped and control has handed over to the manipulation sequence, the phone can be removed from the camera view.

### 2. Headless Benchmarks & Ablation Studies (MATLAB Only)
- Run the ablation, repeatability, and controller-comparison scripts in `matlab/` to reproduce the quantitative results in **Tables S4–S6** and **Fig. S12** without requiring a live webcam feed.
