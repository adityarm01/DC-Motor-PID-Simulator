class PIDController:
    def __init__(self, kp, ki, kd, min_output=0.0, max_output=48.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.min_output = min_output
        self.max_output = max_output

        self.integral = 0.0
        self.previous_error = None

    def compute(self, setpoint, measured_value, dt):
        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        error = setpoint - measured_value

        # Proportional contribution
        proportional = self.kp * error

        # Derivative contribution
        if self.previous_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.previous_error) / dt

        derivative_output = self.kd * derivative

        # Calculate a candidate integral
        candidate_integral = self.integral + error * dt
        integral_output = self.ki * candidate_integral

        # Calculate the unsaturated output
        raw_output = (
            proportional
            + integral_output
            + derivative_output
        )

        # Basic integral anti-windup
        if raw_output > self.max_output and error > 0:
            pass
        elif raw_output < self.min_output and error < 0:
            pass
        else:
            self.integral = candidate_integral

        # Recalculate using the accepted integral
        output = (
            proportional
            + self.ki * self.integral
            + derivative_output
        )

        # Apply voltage limits
        output = max(
            self.min_output,
            min(self.max_output, output)
        )

        self.previous_error = error

        return output