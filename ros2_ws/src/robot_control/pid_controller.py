class PIDController:
    def __init__(self, kp, ki, kd, output_min=0.0, output_max=100.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.output_min = output_min
        self.output_max = output_max

        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, setpoint, measurement, dt):
        error = setpoint - measurement

        self.integral += error * dt
        derivative = (error - self.previous_error) / dt

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        output = max(self.output_min, min(output, self.output_max))

        self.previous_error = error
        return output


if __name__ == "__main__":
    pid = PIDController(kp=2.0, ki=0.5, kd=0.1)

    setpoint = 100.0
    measurement = 80.0
    dt = 0.1

    output = pid.compute(setpoint, measurement, dt)

    print("=== SIMULASI PID DENGAN BATAS OUTPUT ===")
    print(f"Setpoint    : {setpoint}")
    print(f"Measurement : {measurement}")
    print(f"PID Output  : {output:.2f}")
