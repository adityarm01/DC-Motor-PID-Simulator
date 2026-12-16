
def calculate_rise_time(time, speed, target_speed):
    """
    Calculate 10%-90% rise time.

    Parameters:
        time: Time array in seconds.
        speed: Motor speed array in rad/s.
        target_speed: Desired motor speed in rad/s.

    Returns:
        Rise time in seconds, or None if thresholds
        are not reached.
    """

    lower_threshold = 0.10 * target_speed
    upper_threshold = 0.90 * target_speed

    lower_indices = [
        i for i, value in enumerate(speed)
        if value >= lower_threshold
    ]

    upper_indices = [
        i for i, value in enumerate(speed)
        if value >= upper_threshold
    ]

    if not lower_indices or not upper_indices:
        return None

    time_10 = time[lower_indices[0]]
    time_90 = time[upper_indices[0]]

    return time_90 - time_10

def calculate_overshoot(speed, target_speed):
    """
    Calculate percentage overshoot.

    Parameters:
        speed: Motor speed array in rad/s.
        target_speed: Desired motor speed in rad/s.

    Returns:
        Percentage overshoot.
    """

    maximum_speed = max(speed)

    overshoot = (
        (maximum_speed - target_speed)
        / abs(target_speed)
    ) * 100

    return max(0.0, overshoot)

def calculate_settling_time(time, speed, target_speed):
    """
    Calculate settling time using a 2% tolerance band.

    Returns:
        Settling time in seconds, or None if the
        response does not settle during simulation.
    """

    tolerance = 0.02 * abs(target_speed)

    lower_limit = target_speed - tolerance
    upper_limit = target_speed + tolerance

    for i in range(len(speed)):
        remaining_speed = speed[i:]

        if all(
            lower_limit <= value <= upper_limit
            for value in remaining_speed
        ):
            return time[i]

    return None

def calculate_steady_state_error(speed, target_speed):
    """
    Calculate absolute steady-state speed error.

    Returns:
        Absolute error in rad/s.
    """

    final_speed = speed[-1]

    error = abs(target_speed - final_speed)

    return error
