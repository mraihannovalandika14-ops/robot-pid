class MotorSimulation:
    def __init__(self, time_constant=0.5):
        self.speed = 0.0
        self.time_constant = time_constant

    def update(self, control_output, dt):
        self.speed += (
            (control_output - self.speed)
            / self.time_constant
        ) * dt

        return self.speed


if __name__ == "__main__":
    motor = MotorSimulation()

    print("=== SIMULASI MOTOR ===")

    for step in range(10):
        speed = motor.update(100.0, 0.1)
        print(f"Step {step + 1}: Kecepatan motor = {speed:.2f}")
