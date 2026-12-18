"""Shared physical and experiment configuration. Angles are degrees at the UI boundary."""
from dataclasses import asdict, dataclass
import math


@dataclass
class Config:
    m: float = 2.63
    L: float = 18.937 * 0.0254
    d: float = 7.112 * 0.0254
    I: float = 0.0657
    g: float = 9.81
    F_max: float = 1.5 * 9.81  # N per propeller, absolute ceiling
    servo_speed_deg_s: float = 240.0
    servo_travel_deg: float = 270.0
    deg_per_us: float = 0.150
    servo_min_deg: float = 0.0
    servo_max_deg: float = 270.0
    thrust_offset: float = -math.pi
    front_thrust_to_wall: bool = False  # constrain front thrust to world +x
    start_angle_deg: float = 40.0
    end_angle_deg: float = 45.0
    settling_time: float = 1.0
    error_tolerance: float = 0.02
    initial_velocity_deg_s: float = 0.0
    duration: float = 5.0
    control_freq: int = 20
    physics_freq: int = 1000
    Fw_min: float = 5.0
    Nf_min: float = 5.0
    floor_penalty: float = 0.05
    motor_tau_up: float = 0.10
    motor_tau_down: float = 0.10
    mode: str = "realistic"  # ideal, realistic, replay
    manual_gains: bool = False
    Kp_manual: float = 0.0
    Kd_manual: float = 0.0
    ideal_disable_servo_rate: bool = True

    @property
    def I_eff(self):
        return self.I + self.m * self.L**2 / 4

    @property
    def control_dt(self):
        return 1.0 / self.control_freq

    @property
    def physics_dt(self):
        return 1.0 / self.physics_freq

    @property
    def servo_speed(self):
        return math.radians(self.servo_speed_deg_s)

    @property
    def servo_min(self):
        return math.radians(self.servo_min_deg)

    @property
    def servo_max(self):
        return math.radians(self.servo_max_deg)

    def validate(self):
        if min(self.m, self.L, self.I, self.g) <= 0 or not 0 < self.d < self.L / 2:
            raise ValueError("Physical mass, length, inertia and gravity must be positive; motor offset must fit chassis")
        if not (0 < self.start_angle_deg < 90 and 0 < self.end_angle_deg < 90):
            raise ValueError("Start and target must be strictly between 0 and 90 degrees")
        if not (0 < self.error_tolerance < 1 and self.settling_time > 0 and self.duration > 0):
            raise ValueError("Tolerance must be 0–1; settling time and duration must be positive")
        if self.control_freq < 1 or self.physics_freq < 1 or self.physics_freq % self.control_freq:
            raise ValueError("Physics frequency must be divisible by controller frequency")
        if not (0 < self.F_max <= 14.715 + 1e-9):
            raise ValueError("Per-propeller thrust cannot exceed 1.5 kgf (14.715 N)")
        if not (0 <= self.servo_min_deg < self.servo_max_deg <= self.servo_travel_deg <= 270):
            raise ValueError("Servo bounds must fit within 0–270 degrees")
        if self.servo_speed_deg_s <= 0 or self.deg_per_us <= 0:
            raise ValueError("Servo speed and pulse conversion must be positive")
        if min(self.motor_tau_up, self.motor_tau_down, self.floor_penalty, self.Fw_min, self.Nf_min) < 0:
            raise ValueError("Time constants, penalty and contact minima cannot be negative")
        if self.mode not in ("ideal", "realistic", "replay"):
            raise ValueError("Unknown simulation mode")
        if self.manual_gains and (self.Kp_manual < 0 or self.Kd_manual < 0):
            raise ValueError("Manual gains cannot be negative")
        return self

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, data):
        return cls(**{key: value for key, value in data.items() if key in cls.__dataclass_fields__}).validate()
