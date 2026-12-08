"""Deterministic four-wheel longitudinal model for traction-control HIL tests.

Units are SI internally (m, s, kg, N, W, K/°C); km/h only at the interface.
Parameter sources are listed in planta/PARAMETROS.md.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
import random
from typing import Any


@dataclass(frozen=True)
class VehicleProfile:
    key: str
    name: str
    code: str
    drivetrain: str
    mass_kg: float
    max_power_kw: float
    max_torque_nm: float
    max_speed_kph: float
    wheelbase_m: float
    track_m: float
    drag_area: float
    downforce_coeff: float
    wheel_radius_m: float
    driven: tuple[bool, bool, bool, bool]


PROFILES: dict[str, VehicleProfile] = {
    "formula": VehicleProfile("formula", "Formula Prototype", "FP-24", "RWD", 800.0,
                              745.0, 780.0, 345.0, 3.60, 2.00, 0.82, 3.2, 0.36,
                              (False, False, True, True)),
    "gt3": VehicleProfile("gt3", "GT3 Endurance", "GT3-24", "RWD", 1285.0,
                          430.0, 650.0, 285.0, 2.65, 1.72, 0.92, 1.25, 0.34,
                          (False, False, True, True)),
    "rally": VehicleProfile("rally", "Rally AWD", "RX-24", "AWD", 1230.0,
                            280.0, 520.0, 205.0, 2.53, 1.62, 0.78, 0.32, 0.33,
                            (True, True, True, True)),
}


SCENARIOS: dict[str, dict[str, Any]] = {
    "wet_exit": {"name": "Wet exit", "mu": (0.62, 0.62, 0.58, 0.58), "throttle": 78.0},
    "launch": {"name": "Launch", "mu": (1.05, 1.05, 1.02, 1.02), "throttle": 100.0},
    "split_mu": {"name": "Split μ", "mu": (0.90, 0.32, 0.88, 0.28), "throttle": 72.0},
    "ice_patch": {"name": "Ice patch", "mu": (0.82, 0.82, 0.18, 0.18), "throttle": 65.0},
}


GRAVITY = 9.80665            # m/s², standard gravity (CGPM 1901)
AIR_DENSITY = 1.225          # kg/m³, ISA sea level
ROLLING_COEFF = 0.014        # -, car tyre on asphalt (Gillespie: 0.010–0.015)
SLIP_SPEED_FLOOR = 1.0       # m/s, same floor the ECU uses in the slip ratio

# Lumped thermal model of the tyre tread surface layer.
TREAD_HEAT_CAPACITY = 950.0  # J/K ≈ 0.5 kg of rubber × 1.9 kJ/(kg·K)
TREAD_HEAT_SHARE = 0.5       # fraction of slip power that heats the tread
TREAD_COOLING = 60.0         # W/K, convection + conduction to carcass/road
AMBIENT_C = 25.0             # °C
TYRE_OVERHEAT_C = 140.0      # °C, physical-failure threshold (blistering)
TYRE_RECOVER_C = 110.0       # °C, back inside the operating window
OVERHEAT_GRIP_FACTOR = 0.70  # μ multiplier while a tyre is overheated

# Plant flags sent to the ECU in the HIL plant-state message.
FLAG_LOW_MU_EVENT = 1 << 0   # sporadic event: low-grip patch or injected slip
FLAG_TYRE_OVERHEAT = 1 << 1  # physical failure: driven tyre above 140 °C
# Extra (airbag): deceleration while the car crushes against the obstacle.
CRASH_DECEL = 250.0          # m/s², ~25 g, order of a severe frontal impact

FLAG_ECU_TIMEOUT = 1 << 2    # plant received no TSC1 for more than 100 ms


# Scripted lap for the automatic driver: (length m, target km/h, wheel angle °).
# Corner speeds follow v = sqrt(a_lat · R) with R = wheelbase / tan(δ); every
# slow corner is followed by a full-throttle exit, where traction control works.
LAP_SEGMENTS: tuple[tuple[float, float, float], ...] = (
    (520.0, 330.0, 0.0),     # main straight
    (230.0, 95.0, 0.0),      # braking for T1
    (120.0, 95.0, -5.0),     # T1, medium left
    (220.0, 260.0, -1.5),    # T1 exit
    (380.0, 300.0, 0.0),     # back straight
    (240.0, 70.0, 0.0),      # braking for the hairpin
    (110.0, 70.0, 13.0),     # hairpin right
    (200.0, 230.0, 3.0),     # hairpin exit
    (420.0, 310.0, 0.0),
    (160.0, 140.0, 0.0),     # braking
    (180.0, 140.0, -2.6),    # fast left
    (240.0, 280.0, 0.0),     # run to the line
)
LAP_LENGTH_M = sum(segment[0] for segment in LAP_SEGMENTS)


def lap_target(position_m: float) -> tuple[float, float]:
    """Target speed (km/h) and wheel angle (°) at a lap position."""
    position = position_m % LAP_LENGTH_M
    for length, target_kph, steer_deg in LAP_SEGMENTS:
        if position < length:
            return target_kph, steer_deg
        position -= length
    return LAP_SEGMENTS[-1][1], LAP_SEGMENTS[-1][2]


@dataclass
class WheelState:
    code: str
    name: str
    speed_kph: float = 0.0
    slip_pct: float = 0.0
    temperature_c: float = 72.0
    suspension_mm: float = 24.0
    normal_load_n: float = 0.0
    friction: float = 1.0
    driven: bool = False
    overheated: bool = False


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class VehicleModel:
    def __init__(self, profile_key: str = "formula", scenario_key: str = "wet_exit") -> None:
        self.random = random.Random(431)
        self.profile = PROFILES[profile_key]
        self.scenario_key = scenario_key
        self.running = True
        self.elapsed_s = 0.0
        self.distance_m = 0.0
        self.lap = 1
        self.vehicle_speed_mps = 0.0
        self.acceleration_mps2 = 0.0
        self.lateral_g = 0.0
        self.yaw_rate_dps = 0.0
        self.engine_rpm = 3200.0
        self.gear = 1
        self.throttle_pct = SCENARIOS[scenario_key]["throttle"]
        self.brake_pct = 0.0
        self.steering_deg = 0.0
        self.torque_limit_pct = 100.0
        self.control_active = False
        self.failsafe_active = False
        self.control_source = "VIRTUAL ECU"
        self.driver_torque_pct = 0.0
        self.actual_torque_pct = 0.0
        self.slip_state = [0.0, 0.0, 0.0, 0.0]
        self.injected_slip_s = 0.0
        self._virtual_integral = 0.0
        self.sequence = 0
        self.flags = 0
        self.autopilot = True
        self.ecu_timeout = False
        self.overheat_events = 0
        self.crashed = False
        self.wheels = [
            WheelState("FL", "Front left", temperature_c=60.0),
            WheelState("FR", "Front right", temperature_c=60.0),
            WheelState("RL", "Rear left", temperature_c=60.0),
            WheelState("RR", "Rear right", temperature_c=60.0),
        ]
        self._apply_profile()

    def _apply_profile(self) -> None:
        static_load = self.profile.mass_kg * GRAVITY / 4.0
        for wheel, driven in zip(self.wheels, self.profile.driven, strict=True):
            wheel.driven = driven
            wheel.normal_load_n = static_load

    def set_profile(self, key: str) -> None:
        if key not in PROFILES:
            raise ValueError(f"unknown profile: {key}")
        previous_speed = self.vehicle_speed_mps
        self.profile = PROFILES[key]
        self._apply_profile()
        self.vehicle_speed_mps = min(previous_speed, self.profile.max_speed_kph / 3.6)

    def set_scenario(self, key: str) -> None:
        if key not in SCENARIOS:
            raise ValueError(f"unknown scenario: {key}")
        self.scenario_key = key
        self.throttle_pct = float(SCENARIOS[key]["throttle"])

    def reset(self) -> None:
        profile_key, scenario_key = self.profile.key, self.scenario_key
        self.__init__(profile_key, scenario_key)

    def inject_slip(self, duration_s: float = 1.8) -> None:
        self.injected_slip_s = max(self.injected_slip_s, duration_s)

    def crash(self) -> None:
        """Impact: the car stops and stays stopped until clear_crash()."""
        self.crashed = True
        self.failsafe_active = True      # virtual ECU: torque limit 0 %
        self.injected_slip_s = 0.0

    def clear_crash(self) -> None:
        self.crashed = False
        self.failsafe_active = False
        self.autopilot = True
        self.brake_pct = 0.0

    def _ice_patch_active(self) -> bool:
        return self.scenario_key == "ice_patch" and 3.0 < self.elapsed_s % 9.0 < 5.6

    def _road_friction(self) -> list[float]:
        base = list(SCENARIOS[self.scenario_key]["mu"])
        if self.scenario_key == "ice_patch" and not self._ice_patch_active():
            base = [0.82, 0.82, 0.78, 0.78]
        if self.injected_slip_s > 0:
            for index, driven in enumerate(self.profile.driven):
                if driven:
                    base[index] = min(base[index], 0.20)
        for index, wheel in enumerate(self.wheels):
            if wheel.overheated:
                base[index] *= OVERHEAT_GRIP_FACTOR
        return base

    def _virtual_controller(self, max_slip: float, dt: float) -> None:
        engage, release = 0.12, 0.08
        if self.failsafe_active:
            self.control_active = True
            self.torque_limit_pct = 0.0
            return
        if not self.control_active and max_slip >= engage:
            self.control_active = True
        elif self.control_active and max_slip <= release:
            self.control_active = False
        if self.control_active:
            error = max(0.0, max_slip - release)
            self._virtual_integral = clamp(self._virtual_integral + 80.0 * error * dt, 0.0, 100.0)
            reduction = 8.0 + 220.0 * error + self._virtual_integral
            self.torque_limit_pct = clamp(self.throttle_pct - reduction, 0.0, self.throttle_pct)
        else:
            self._virtual_integral = 0.0
            self.torque_limit_pct = 100.0

    def _drive_autopilot(self, dt: float) -> None:
        """Simple driver: P speed tracking on the scripted lap, smooth steering."""
        target_kph, steer_deg = lap_target(self.distance_m)
        speed_kph = self.vehicle_speed_mps * 3.6
        error = target_kph - speed_kph
        self.throttle_pct = clamp(error * 6.0 + 40.0, 0.0, 100.0) if error > 0 else 0.0
        self.brake_pct = clamp((-error - 4.0) * 5.0, 0.0, 100.0)
        self.steering_deg += (steer_deg - self.steering_deg) * min(1.0, dt * 3.0)

    def step(self, dt: float, external_torque_limit: float | None = None,
             external_active: bool = False, ecu_timeout: bool = False) -> None:
        """Advance the plant by dt seconds.

        external_torque_limit is the TSC1 engine-torque cap in percent (None
        selects the built-in virtual ECU). As in SAE J1939 TSC1 limit mode, it
        caps the torque; it does not scale the driver demand.
        """
        if not self.running:
            return
        if self.crashed:
            self.throttle_pct = 0.0
            self.brake_pct = 100.0
            self.steering_deg = 0.0
            self.vehicle_speed_mps = max(0.0, self.vehicle_speed_mps - CRASH_DECEL * dt)
        elif self.autopilot:
            self._drive_autopilot(dt)
        self.elapsed_s += dt
        self.sequence += 1
        self.injected_slip_s = max(0.0, self.injected_slip_s - dt)
        profile = self.profile
        frictions = self._road_friction()

        driven_slips = [self.slip_state[i] for i, driven in enumerate(profile.driven) if driven]
        max_driven_slip = max(driven_slips, default=0.0)
        if external_torque_limit is None:
            self.control_source = "VIRTUAL ECU"
            self._virtual_controller(max_driven_slip, dt)
        else:
            self.control_source = "STM32G431"
            self.control_active = external_active
            self.torque_limit_pct = clamp(external_torque_limit, 0.0, 100.0)

        self.ecu_timeout = ecu_timeout
        speed = self.vehicle_speed_mps
        throttle = clamp(self.throttle_pct / 100.0, 0.0, 1.0)
        torque_cap = clamp(self.torque_limit_pct / 100.0, 0.0, 1.0)
        torque_fraction = min(throttle, torque_cap)
        self.driver_torque_pct = self.throttle_pct
        self.actual_torque_pct = 100.0 * torque_fraction

        drive_power_w = profile.max_power_kw * 1000.0 * torque_fraction
        drive_force = drive_power_w / max(speed, 8.0)
        drive_force = min(drive_force, profile.max_torque_nm * 13.0 / profile.wheel_radius_m * torque_fraction)
        aero_drag = 0.5 * AIR_DENSITY * profile.drag_area * speed * speed
        rolling = ROLLING_COEFF * profile.mass_kg * GRAVITY
        brake_force = (self.brake_pct / 100.0) * profile.mass_kg * 12.5

        driven_indices = [i for i, driven in enumerate(profile.driven) if driven]
        driven_mu = sum(frictions[i] for i in driven_indices) / max(1, len(driven_indices))
        driven_weight_share = 0.58 if profile.drivetrain == "RWD" else 1.0
        downforce_n = profile.downforce_coeff * speed * speed
        grip_force = driven_mu * (profile.mass_kg * GRAVITY * driven_weight_share + downforce_n * driven_weight_share)
        excess_ratio = max(0.0, (drive_force - grip_force) / max(grip_force, 1.0))
        target_base_slip = clamp(excess_ratio * 0.34, 0.0, 0.75)

        longitudinal_force = min(drive_force, grip_force) - aero_drag - rolling - brake_force
        acceleration = longitudinal_force / profile.mass_kg
        if speed <= 0.01 and acceleration < 0:
            acceleration = 0.0
        self.acceleration_mps2 += (acceleration - self.acceleration_mps2) * min(1.0, dt * 8.0)
        self.vehicle_speed_mps = clamp(speed + acceleration * dt, 0.0, profile.max_speed_kph / 3.6)
        self.distance_m += self.vehicle_speed_mps * dt
        self.lap = int(self.distance_m // LAP_LENGTH_M) + 1

        steering_rad = math.radians(self.steering_deg)
        self.yaw_rate_dps = math.degrees(self.vehicle_speed_mps / profile.wheelbase_m * math.tan(steering_rad))
        self.lateral_g = clamp(self.vehicle_speed_mps * math.radians(self.yaw_rate_dps) / GRAVITY, -4.8, 4.8)

        front_share = 0.45 - clamp(self.acceleration_mps2 / GRAVITY * 0.08, -0.08, 0.08)
        left_share = 0.50 + clamp(self.lateral_g * 0.045, -0.16, 0.16)
        load_shares = (
            front_share * left_share, front_share * (1.0 - left_share),
            (1.0 - front_share) * left_share, (1.0 - front_share) * (1.0 - left_share),
        )
        total_load = profile.mass_kg * GRAVITY + downforce_n

        for index, wheel in enumerate(self.wheels):
            asymmetry = 1.0 + (0.08 if index % 2 == 0 else -0.04)
            target_slip = target_base_slip * asymmetry if wheel.driven else 0.002 * abs(self.steering_deg)
            if self.injected_slip_s > 0 and wheel.driven:
                target_slip = max(target_slip, 0.32 * asymmetry)
            response = 8.5 if target_slip > self.slip_state[index] else 4.5
            self.slip_state[index] += (target_slip - self.slip_state[index]) * min(1.0, dt * response)
            corner_variation = 1.0 + (0.0025 if index in (0, 2) else -0.0025) * self.steering_deg
            slip_speed = self.slip_state[index] * max(self.vehicle_speed_mps, SLIP_SPEED_FLOOR)
            wheel.speed_kph = (self.vehicle_speed_mps + slip_speed) * 3.6 * corner_variation
            wheel.slip_pct = self.slip_state[index] * 100.0
            wheel.normal_load_n = total_load * load_shares[index]
            wheel.friction = frictions[index]
            # Tread heating: friction force × sliding speed, minus cooling.
            friction_force = frictions[index] * wheel.normal_load_n
            slip_power = friction_force * abs(slip_speed) if wheel.driven else 0.0
            heat_in = TREAD_HEAT_SHARE * slip_power
            heat_out = TREAD_COOLING * (wheel.temperature_c - AMBIENT_C)
            wheel.temperature_c += (heat_in - heat_out) / TREAD_HEAT_CAPACITY * dt
            if not wheel.overheated and wheel.temperature_c >= TYRE_OVERHEAT_C:
                wheel.overheated = True
                self.overheat_events += 1
            elif wheel.overheated and wheel.temperature_c <= TYRE_RECOVER_C:
                wheel.overheated = False
            pitch = self.acceleration_mps2 / GRAVITY * (8.0 if index >= 2 else -8.0)
            roll = self.lateral_g * (5.0 if index % 2 == 0 else -5.0)
            road = math.sin(self.elapsed_s * 7.0 + index * 1.7) * (2.0 if profile.key == "rally" else 0.7)
            wheel.suspension_mm = clamp(24.0 + pitch + roll + road, 5.0, 55.0)

        self.flags = 0
        if self.injected_slip_s > 0 or self._ice_patch_active():
            self.flags |= FLAG_LOW_MU_EVENT
        if any(wheel.overheated for wheel in self.wheels):
            self.flags |= FLAG_TYRE_OVERHEAT
        if self.ecu_timeout:
            self.flags |= FLAG_ECU_TIMEOUT

        speed_fraction = self.vehicle_speed_mps * 3.6 / max(profile.max_speed_kph, 1.0)
        self.gear = int(clamp(math.floor(speed_fraction * 8.0) + 1, 1, 8))
        gear_wave = (speed_fraction * 8.0) % 1.0
        self.engine_rpm = clamp(3500.0 + gear_wave * 8000.0, 3000.0, 12000.0 if profile.key == "formula" else 9000.0)

    def snapshot(self) -> dict[str, Any]:
        profile = asdict(self.profile)
        profile["driven"] = list(self.profile.driven)
        front_load = self.wheels[0].normal_load_n + self.wheels[1].normal_load_n
        rear_load = self.wheels[2].normal_load_n + self.wheels[3].normal_load_n
        return {
            "running": self.running,
            "elapsed_s": self.elapsed_s,
            "distance_m": self.distance_m,
            "lap": self.lap,
            "profile": profile,
            "scenario": {"key": self.scenario_key, **SCENARIOS[self.scenario_key]},
            "vehicle_speed_kph": self.vehicle_speed_mps * 3.6,
            "engine_rpm": self.engine_rpm,
            "gear": self.gear,
            "throttle_pct": self.throttle_pct,
            "brake_pct": self.brake_pct,
            "steering_deg": self.steering_deg,
            "torque_limit_pct": self.torque_limit_pct,
            "driver_torque_pct": self.driver_torque_pct,
            "actual_torque_pct": self.actual_torque_pct,
            "control_active": self.control_active,
            "failsafe_active": self.failsafe_active,
            "control_source": self.control_source,
            "longitudinal_g": self.acceleration_mps2 / GRAVITY,
            "lateral_g": self.lateral_g,
            "yaw_rate_dps": self.yaw_rate_dps,
            "road_friction": min(wheel.friction for wheel in self.wheels),
            "front_load_kn": front_load / 1000.0,
            "rear_load_kn": rear_load / 1000.0,
            "wheels": [asdict(wheel) for wheel in self.wheels],
            "sequence": self.sequence,
            "plant_flags": self.flags,
            "autopilot": self.autopilot,
            "lap_position_m": self.distance_m % LAP_LENGTH_M,
            "lap_length_m": LAP_LENGTH_M,
            "low_mu_event": bool(self.flags & FLAG_LOW_MU_EVENT),
            "tyre_overheat": bool(self.flags & FLAG_TYRE_OVERHEAT),
            "overheat_events": self.overheat_events,
            "crashed": self.crashed,
        }

