
import streamlit as st
import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots
from scipy.integrate import solve_ivp

from simulation.motor import DCMotor
from simulation.pid import PIDController
from simulation.metrics import (
    calculate_rise_time,
    calculate_overshoot,
    calculate_settling_time,
    calculate_steady_state_error,
)


# --------------------------------------------------
# PAGE CONFIGURATION
# --------------------------------------------------

st.set_page_config(
    page_title="DC Motor PID Simulator",
    page_icon="⚙️",
    layout="wide"
)

st.title("⚙️ DC Motor PID Simulator")
st.write(
    "Interactive simulation of DC motor speed control "
    "using a PID controller."
)


# --------------------------------------------------
# SIDEBAR: SIMULATION PARAMETERS
# --------------------------------------------------

st.sidebar.header("Simulation Parameters")

target_speed = st.sidebar.slider(
    "Target Speed (rad/s)",
    1.0, 20.0, 8.0, 0.5
)

kp = st.sidebar.slider(
    "Proportional Gain (Kp)",
    0.0, 20.0, 3.0, 0.1
)

ki = st.sidebar.slider(
    "Integral Gain (Ki)",
    0.0, 30.0, 8.0, 0.5
)

kd = st.sidebar.slider(
    "Derivative Gain (Kd)",
    0.0, 2.0, 0.05, 0.01
)

load_torque = st.sidebar.slider(
    "Load Torque (N.m)",
    0.0, 2.0, 0.5, 0.1
)

simulation_time = st.sidebar.slider(
    "Simulation Time (seconds)",
    2.0, 15.0, 5.0, 1.0
)

st.sidebar.caption("Motor supply voltage limit: 48 V")


# --------------------------------------------------
# MOTOR AND PID SIMULATION
# --------------------------------------------------

motor = DCMotor()

pid = PIDController(
    kp=kp,
    ki=ki,
    kd=kd,
    min_output=0.0,
    max_output=48.0
)

dt = 0.01

times = np.arange(
    0,
    simulation_time + dt,
    dt
)

current = 0.0
speed = 0.0

current_history = [current]
speed_history = [speed]
voltage_history = [0.0]

for time in times[:-1]:

    voltage = pid.compute(
        setpoint=target_speed,
        measured_value=speed,
        dt=dt
    )

    def motor_model(t, state):
        i, omega = state

        return motor.derivatives(
            current=i,
            speed=omega,
            voltage=voltage,
            load_torque=load_torque
        )

    solution = solve_ivp(
        motor_model,
        [time, time + dt],
        [current, speed],
        t_eval=[time + dt]
    )

    current = solution.y[0, -1]
    speed = solution.y[1, -1]

    current_history.append(current)
    speed_history.append(speed)
    voltage_history.append(voltage)


# Convert lists to NumPy arrays
speed_history = np.array(speed_history)
current_history = np.array(current_history)
voltage_history = np.array(voltage_history)

# Convert rad/s to RPM
speed_rpm = speed_history * 60 / (2 * np.pi)
target_rpm = target_speed * 60 / (2 * np.pi)


# --------------------------------------------------
# PERFORMANCE METRICS
# --------------------------------------------------

rise_time = calculate_rise_time(
    times, speed_history, target_speed
)

overshoot = calculate_overshoot(
    speed_history, target_speed
)

settling_time = calculate_settling_time(
    times, speed_history, target_speed
)

steady_state_error = calculate_steady_state_error(
    speed_history, target_speed
)

error_rpm = steady_state_error * 60 / (2 * np.pi)


# --------------------------------------------------
# DISPLAY SELECTED PARAMETERS
# --------------------------------------------------

st.subheader("Simulation Parameters")

col1, col2, col3 = st.columns(3)

col1.metric("Target Speed", f"{target_rpm:.2f} RPM")
col2.metric("Load Torque", f"{load_torque:.2f} N.m")
col3.metric("Final Speed", f"{speed_rpm[-1]:.2f} RPM")


# --------------------------------------------------
# PERFORMANCE DASHBOARD
# --------------------------------------------------

st.subheader("Performance Metrics")

m1, m2, m3, m4 = st.columns(4)

m1.metric(
    "Rise Time",
    f"{rise_time:.2f} s" if rise_time is not None else "Not reached"
)

m2.metric(
    "Overshoot",
    f"{overshoot:.2f} %"
)

m3.metric(
    "Settling Time",
    f"{settling_time:.2f} s" if settling_time is not None else "Not settled"
)

m4.metric(
    "Steady-State Error",
    f"{error_rpm:.4f} RPM"
)


# --------------------------------------------------
# INTERACTIVE GRAPHS
# --------------------------------------------------

st.subheader("Motor Response")

fig = make_subplots(
    rows=3,
    cols=1,
    shared_xaxes=True,
    subplot_titles=(
        "Motor Speed",
        "Armature Current",
        "Controller Voltage"
    ),
    vertical_spacing=0.12
)

# Speed graph
fig.add_trace(
    go.Scatter(
        x=times,
        y=speed_rpm,
        name="Actual Speed",
        line=dict(width=2)
    ),
    row=1,
    col=1
)

fig.add_trace(
    go.Scatter(
        x=times,
        y=np.full(len(times), target_rpm),
        name="Target Speed",
        line=dict(dash="dash")
    ),
    row=1,
    col=1
)

# Current graph
fig.add_trace(
    go.Scatter(
        x=times,
        y=current_history,
        name="Armature Current",
        line=dict(width=2)
    ),
    row=2,
    col=1
)

# Voltage graph
fig.add_trace(
    go.Scatter(
        x=times,
        y=voltage_history,
        name="Motor Voltage",
        line=dict(width=2)
    ),
    row=3,
    col=1
)

fig.update_xaxes(title_text="Time (seconds)", row=3, col=1)
fig.update_yaxes(title_text="Speed (RPM)", row=1, col=1)
fig.update_yaxes(title_text="Current (A)", row=2, col=1)
fig.update_yaxes(title_text="Voltage (V)", row=3, col=1)

fig.update_layout(
    height=850,
    title_text="DC Motor Closed-Loop Response",
    hovermode="x unified"
)

st.plotly_chart(fig, use_container_width=True)


# --------------------------------------------------
# SIMULATION SUMMARY
# --------------------------------------------------

st.subheader("Simulation Summary")

st.write(f"**Proportional Gain:** {kp}")
st.write(f"**Integral Gain:** {ki}")
st.write(f"**Derivative Gain:** {kd}")
st.write(f"**Final Motor Current:** {current_history[-1]:.3f} A")
st.write(f"**Final Motor Voltage:** {voltage_history[-1]:.3f} V")
