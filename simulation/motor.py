
class DCMotor:
    def __init__(
        self,
        armature_resistance=2.0,
        armature_inductance=0.5,
        torque_constant=0.1,
        back_emf_constant=0.1,
        rotor_inertia=0.02,
        viscous_friction=0.2,
    ):
        self.Ra = armature_resistance
        self.La = armature_inductance
        self.Kt = torque_constant
        self.Ke = back_emf_constant
        self.J = rotor_inertia
        self.B = viscous_friction

    def derivatives(self, current, speed, voltage, load_torque=0.0):
        di_dt = (
            voltage - self.Ra * current - self.Ke * speed
        ) / self.La

        domega_dt = (
            self.Kt * current - self.B * speed - load_torque
        ) / self.J

        return di_dt, domega_dt
