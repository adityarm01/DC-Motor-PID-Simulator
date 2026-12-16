
import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp

from simulation.motor import DCMotor
from simulation.pid import PIDController

# 1. Create motor and PID controller
motor = DCMotor()

pid = PIDController(
    kp=3.0,
    ki=8.0,
    kd=0.05,
    min_output=0.0,
    max_output=48.0
)

# 2. Simulation settings
target_speed = 8.0       # rad/s
load_torque = 0.5        # N.m

simulation_time = 5.0    # seconds
dt = 0.01                # controller update interval

time_points = np.arange(
    0.0,
    simulation_time + dt,
    dt
)

# 3. Initial motor conditions
current = 0.0
speed = 0.0

# Store simulation results
current_history = []
speed_history = []
voltage_history = []

# 4. Closed-loop simulation
for i in range(len(time_points) - 1):

    current_time = time_points[i]

    # PID calculates voltage using measured motor speed
    voltage = pid.compute(
        setpoint=target_speed,
        measured_value=speed,
        dt=dt
    )

    # Integrate motor dynamics during this control interval
    def motor_dynamics(t, state):
        motor_current, motor_speed = state

        di_dt, domega_dt = motor.derivatives(
            current=motor_current,
            speed=motor_speed,
            voltage=voltage,
            load_torque=load_torque
        )

        return [di_dt, domega_dt]

    result = solve_ivp(
        motor_dynamics,
        (current_time, current_time + dt),
        [current, speed],
        t_eval=[current_time + dt]
    )

    if not result.success:
        raise RuntimeError("Motor simulation failed")

    # Update motor state
    current = result.y[0, -1]
    speed = result.y[1, -1]

    # Record results
    current_history.append(current)
    speed_history.append(speed)
    voltage_history.append(voltage)

# 5. Prepare results for plotting
time = time_points[1:]

current_history = np.array(current_history)
speed_history = np.array(speed_history)
voltage_history = np.array(voltage_history)

speed_rpm = speed_history * 60 / (2 * np.pi)
target_rpm = target_speed * 60 / (2 * np.pi)

# 6. Display final results
print("\nCLOSED-LOOP PID SIMULATION")
print("--------------------------")
print(f"Target Speed: {target_rpm:.2f} RPM")
print(f"Final Speed: {speed_rpm[-1]:.2f} RPM")
print(f"Final Current: {current_history[-1]:.3f} A")
print(f"Final Voltage: {voltage_history[-1]:.3f} V")
# 8. Calculate performance metrics

absolute_error = np.abs(target_rpm - speed_rpm)

# Rise time: time to move from 10% to 90% of target
ten_percent = 0.10 * target_rpm
ninety_percent = 0.90 * target_rpm

t_10 = time[np.argmax(speed_rpm >= ten_percent)]
t_90 = time[np.argmax(speed_rpm >= ninety_percent)]

rise_time = t_90 - t_10

# Maximum overshoot
maximum_speed = np.max(speed_rpm)

overshoot = max(
    0.0,
    (maximum_speed - target_rpm) / target_rpm * 100
)

# Settling time: first time after which error stays
# within 2% of target for the rest of simulation
tolerance = 0.02 * target_rpm

settling_time = None

for i in range(len(time)):
    if np.all(absolute_error[i:] <= tolerance):
        settling_time = time[i]
        break

print("\nPERFORMANCE METRICS")
print("-------------------")
print(f"Rise Time: {rise_time:.3f} seconds")
print(f"Overshoot: {overshoot:.2f} %")

if settling_time is not None:
    print(f"Settling Time: {settling_time:.3f} seconds")
else:
    print("Settling Time: Not reached during simulation")

print(f"Steady-State Error: {absolute_error[-1]:.4f} RPM")
# 7. Plot motor response
plt.figure(figsize=(10, 8))

plt.subplot(3, 1, 1)
plt.plot(time, speed_rpm, label="Actual Speed")
plt.axhline(
    y=target_rpm,
    color="red",
    linestyle="--",
    label="Target Speed"
)
plt.title("Closed-Loop DC Motor Speed Response")
plt.ylabel("Speed (RPM)")
plt.legend()
plt.grid(True)

plt.subplot(3, 1, 2)
plt.plot(time, current_history)
plt.title("Armature Current")
plt.ylabel("Current (A)")
plt.grid(True)

plt.subplot(3, 1, 3)
plt.plot(time, voltage_history)
plt.title("PID Controller Output")
plt.xlabel("Time (seconds)")
plt.ylabel("Voltage (V)")
plt.grid(True)

plt.tight_layout()
plt.show()
