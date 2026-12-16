from simulation.metrics import (
    calculate_rise_time,
    calculate_overshoot,
    calculate_settling_time,
    calculate_steady_state_error,
)
import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp

from simulation.motor import DCMotor
from simulation.pid import PIDController


# Experiment settings
target_speed = 8.0       # rad/s
load_torque = 0.5        # N.m
simulation_time = 5.0    # seconds
dt = 0.01                # seconds

# Controller configurations
controllers = {
    "P": (3.0, 0.0, 0.0),
    "PI": (3.0, 8.0, 0.0),
    "PID": (3.0, 8.0, 0.05),
}

results = {}

# Run each controller independently
for name, gains in controllers.items():

    motor = DCMotor()

    pid = PIDController(
        kp=gains[0],
        ki=gains[1],
        kd=gains[2],
        min_output=0.0,
        max_output=48.0,
    )

    current = 0.0
    speed = 0.0

    times = np.arange(
        0,
        simulation_time + dt,
        dt
    )

    speed_history = []
    voltage_history = []
    current_history = []

    for time in times:

        voltage = pid.compute(
            setpoint=target_speed,
            measured_value=speed,
            dt=dt,
        )

        def motor_model(t, state):
            i, omega = state

            return motor.derivatives(
                current=i,
                speed=omega,
                voltage=voltage,
                load_torque=load_torque,
            )

        solution = solve_ivp(
            motor_model,
            [time, time + dt],
            [current, speed],
            t_eval=[time + dt],
        )

        current = solution.y[0, -1]
        speed = solution.y[1, -1]

        speed_history.append(speed)
        voltage_history.append(voltage)
        current_history.append(current)

    results[name] = {
        "speed": np.array(speed_history),
        "voltage": np.array(voltage_history),
        "current": np.array(current_history),
    }


# Convert target speed from rad/s to RPM
target_rpm = target_speed * 60 / (2 * np.pi)

# Plot speed comparison
plt.figure(figsize=(10, 5))

for name, data in results.items():
    speed_rpm = data["speed"] * 60 / (2 * np.pi)

    plt.plot(times, speed_rpm, label=name)

plt.axhline(
    target_rpm,
    linestyle="--",
    label="Target Speed"
)

plt.xlabel("Time (seconds)")
plt.ylabel("Speed (RPM)")
plt.title("P vs PI vs PID Controller Comparison")
plt.legend()
plt.grid(True)
plt.show()


# Print final speed for each controller
print("\nCONTROLLER COMPARISON")

for name, data in results.items():

    final_speed_rpm = (
        data["speed"][-1] * 60 / (2 * np.pi)
    )

    error_rpm = target_rpm - final_speed_rpm

    print(f"\n{name} Controller")
    print(f"Final Speed: {final_speed_rpm:.2f} RPM")
    print(f"Steady-State Error: {error_rpm:.2f} RPM")

print("\nPERFORMANCE METRICS COMPARISON")
print("=" * 55)

for name, data in results.items():

    speed = data["speed"]

    rise_time = calculate_rise_time(
        times, speed, target_speed
    )

    overshoot = calculate_overshoot(
        speed, target_speed
    )

    settling_time = calculate_settling_time(
        times, speed, target_speed
    )

    steady_state_error = calculate_steady_state_error(
        speed, target_speed
    )

    # Convert speed error from rad/s to RPM
    error_rpm = steady_state_error * 60 / (2 * np.pi)

    print(f"\n{name} Controller")
    print("-" * 30)

    print(f"Rise Time: {rise_time if rise_time is not None else 'Not reached'}")
    print(f"Overshoot: {overshoot:.2f} %")

    print(
        f"Settling Time: "
        f"{settling_time if settling_time is not None else 'Not settled'}"
    )

    print(f"Steady-State Error: {error_rpm:.4f} RPM")
