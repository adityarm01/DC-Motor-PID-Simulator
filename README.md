# DC Motor PID Simulator

A Python-based DC motor simulation project that demonstrates closed-loop speed control using a PID controller. The project models DC motor electrical and mechanical dynamics, simulates controller behavior, evaluates performance, and provides an interactive dashboard using Streamlit.

## Project Overview

This project simulates the behavior of a separately excited DC motor and explores how Proportional (P), Integral (I), and Derivative (D) control actions affect motor speed regulation.

The simulator allows users to experiment with controller gains and load torque, observe motor responses, and analyze control-system performance.

## Features

- Mathematical modeling of DC motor electrical and mechanical dynamics.
- Numerical simulation using SciPy.
- Discrete PID controller implementation.
- Output voltage saturation and conditional integration anti-windup.
- Adjustable target speed, PID gains, and load torque.
- Performance analysis:
  - Rise time
  - Percentage overshoot
  - Settling time
  - Steady-state error
- Interactive Streamlit dashboard.
- Speed, armature current, and control voltage visualization.

## Mathematical Model

The motor is represented by two coupled differential equations.

**1. Armature Voltage Equation**

\[
V_a = R_a i_a + L_a\frac{di_a}{dt} + K_e\omega
\]

**2. Mechanical Torque Equation**

\[
J\frac{d\omega}{dt} = K_t i_a - B\omega - T_L
\]

Where:

| Symbol | Description | Unit |
|---|---|---|
| \(V_a\) | Armature voltage | V |
| \(i_a\) | Armature current | A |
| \(R_a\) | Armature resistance | Ω |
| \(L_a\) | Armature inductance | H |
| \(K_e\) | Back EMF constant | V·s/rad |
| \(K_t\) | Torque constant | N·m/A |
| \(\omega\) | Angular speed | rad/s |
| \(J\) | Rotor inertia | kg·m² |
| \(B\) | Viscous friction coefficient | N·m·s/rad |
| \(T_L\) | Load torque | N·m |

## Technologies Used

- Python
- NumPy
- SciPy
- Matplotlib
- Plotly
- Pandas
- Streamlit

## Project Structure

```text
DC-Motor-PID-Simulator/
│
├── simulation/
│   ├── __init__.py
│   ├── motor.py
│   ├── pid.py
│   └── metrics.py
│
├── app.py
├── main.py
├── main_load_test.py
├── requirements.txt
└── .gitignore
```

## Installation and Setup

### 1. Clone the repository

```bash
git clone https://github.com/adityarm01/DC-Motor-PID-Simulator.git
```

### 2. Navigate to the project directory

```bash
cd DC-Motor-PID-Simulator
```

### 3. Create a virtual environment

```bash
python -m venv .venv
```

### 4. Activate the virtual environment

**Windows PowerShell:**

```powershell
.venv\Scripts\Activate.ps1
```

### 5. Install dependencies

```bash
pip install -r requirements.txt
```

### 6. Run the Streamlit dashboard

```bash
python -m streamlit run app.py
```

The dashboard will open in your browser, usually at:

`http://localhost:8501`

## Performance Analysis

The simulator evaluates the controller using standard control-system performance metrics:

- **Rise Time:** Time required for the motor speed to rise from 10% to 90% of the target.
- **Overshoot:** Maximum amount by which the response exceeds the target.
- **Settling Time:** Time required for the response to enter and remain within the 2% tolerance band.
- **Steady-State Error:** Difference between the target speed and final measured speed.

## Learning Objectives

This project explores:

- DC motor modeling and simulation.
- Electrical and mechanical system dynamics.
- PID controller design and tuning.
- Closed-loop feedback control.
- Load disturbance response.
- Control-system performance evaluation.
- Python-based engineering visualization.

## Future Improvements

- Advanced PID tuning methods.
- Disturbance rejection analysis.
- Comparison of different control strategies.
- Improved interactive dashboard.
- Export simulation results and performance reports.

## Author

**Aditya Mahamulkar**

GitHub: https://github.com/adityarm01

---

*Developed as an engineering simulation project to explore DC motor dynamics and PID-based speed control.*