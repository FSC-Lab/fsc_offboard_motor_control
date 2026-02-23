#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from px4_msgs.msg import OffboardControlMode, ActuatorMotors


def clip(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def _param_is_set(p) -> bool:
    return p.type_ != p.Type.NOT_SET


def get_list_param(node: Node, name: str, n: int, default_list):
    """
    Read per-rotor params with support for:
      1) list param:    <name>: [v1, v2, v3, v4]
      2) scalar param:  <name>: v         -> replicated to length n
      3) legacy params: <name>1.. <name>4 -> used if any are set
    """
    p = node.get_parameter(name)
    if _param_is_set(p):
        val = p.value
        if isinstance(val, (list, tuple)):
            if len(val) != n:
                raise ValueError(f"Parameter '{name}' must have length {n}, got {len(val)}")
            return [float(x) for x in val]
        return [float(val)] * n

    vals = []
    any_set = False
    for i in range(1, n + 1):
        pi = node.get_parameter(f"{name}{i}")
        if _param_is_set(pi):
            any_set = True
            vals.append(float(pi.value))
        else:
            vals.append(float(default_list[i - 1]))

    if any_set:
        return vals

    return [float(x) for x in default_list]


class QuadMotorDirect(Node):
    """
    Direct actuator motor publisher for a quadrotor.

    mode:
      - "thrust":     signal in Newtons; normalize via tmax_rotor
      - "normalized": signal directly in [0..1] (clamped)

    signal_type:
      - "constant", "ramp", "sine", "step"

    Safety:
      - max_normalized_output clamps motor command to <= e.g. 0.7

    PX4 message details:
      - ActuatorMotors.control is in [-1, 1]
      - NaN maps to disarmed (stop motors) for channels you don't use
    """

    def __init__(self):
        super().__init__('quad_motor_direct')
        self.N = 4
        self.NU = 12  # ActuatorMotors.NUM_CONTROLS

        # --- Core params ---
        self.declare_parameter('rate_hz', 100.0)
        self.declare_parameter('mode', 'thrust')               # 'thrust' or 'normalized'
        self.declare_parameter('tmax_rotor', 12.0)             # N (thrust mode only)
        self.declare_parameter('signal_type', 'constant')      # constant|ramp|sine|step
        self.declare_parameter('ramp_time', 0.5)               # soft-start multiplier (0->1)
        self.declare_parameter('max_normalized_output', 0.7)   # clamp in (0,1]
        self.declare_parameter('reversible_flags', 0)          # uint16 bitset; usually 0 for quads

        # Base setpoints (legacy scalar per motor)
        self.declare_parameter('T1', 0.0)
        self.declare_parameter('T2', 0.0)
        self.declare_parameter('T3', 0.0)
        self.declare_parameter('T4', 0.0)
        self.declare_parameter('u1', 0.0)
        self.declare_parameter('u2', 0.0)
        self.declare_parameter('u3', 0.0)
        self.declare_parameter('u4', 0.0)

        # Base setpoints (preferred list style)
        self.declare_parameter('T', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('u', [0.0, 0.0, 0.0, 0.0])

        # --- Ramp params (mode units) ---
        self.declare_parameter('ramp_start', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('ramp_end',   [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('ramp_duration', 2.0)

        # --- Sine params (mode units) ---
        self.declare_parameter('sine_bias',         [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('sine_amplitude',    [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('sine_frequency_hz', [1.0, 1.0, 1.0, 1.0])
        self.declare_parameter('sine_phase_deg',    [0.0, 0.0, 0.0, 0.0])

        # --- Step params (mode units) ---
        self.declare_parameter('step_low',  [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('step_high', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('step_time', 1.0)

        # Read core params
        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.mode = str(self.get_parameter('mode').value).strip().lower()
        self.tmax = float(self.get_parameter('tmax_rotor').value)
        self.signal_type = str(self.get_parameter('signal_type').value).strip().lower()
        self.ramp_time = float(self.get_parameter('ramp_time').value)
        self.max_u = float(self.get_parameter('max_normalized_output').value)
        self.reversible_flags = int(self.get_parameter('reversible_flags').value) & 0xFFFF

        # Validate
        if self.rate_hz <= 1.0:
            raise ValueError("rate_hz must be > 1 Hz")
        if self.mode not in ('thrust', 'normalized'):
            raise ValueError("mode must be 'thrust' or 'normalized'")
        if self.mode == 'thrust' and self.tmax <= 0.0:
            raise ValueError("tmax_rotor must be > 0 for thrust mode")
        if self.signal_type not in ('constant', 'ramp', 'sine', 'step'):
            raise ValueError("signal_type must be one of: constant, ramp, sine, step")
        if not (0.0 < self.max_u <= 1.0):
            raise ValueError("max_normalized_output must be in (0, 1]")

        # Publishers: RELATIVE names so namespace works with launch
        self.pub_mode = self.create_publisher(OffboardControlMode, 'fmu/in/offboard_control_mode', 10)
        self.pub_mot  = self.create_publisher(ActuatorMotors,       'fmu/in/actuator_motors', 10)

        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(1.0 / self.rate_hz, self.tick)

        self.get_logger().info(
            f"quad_motor_direct started | ns='{self.get_namespace()}'\n"
            f"mode={self.mode}, signal_type={self.signal_type}, rate={self.rate_hz:.1f} Hz, "
            f"soft_ramp={self.ramp_time:.2f}s, max_u={self.max_u:.2f}, reversible_flags=0x{self.reversible_flags:04x}"
        )

        # Precompute NaN fill for unused motors
        self.nan = float('nan')

    def _base_targets_mode_units(self):
        if self.mode == 'normalized':
            u_list = get_list_param(self, 'u', self.N, [0.0]*self.N)
            u_legacy = [
                float(self.get_parameter('u1').value),
                float(self.get_parameter('u2').value),
                float(self.get_parameter('u3').value),
                float(self.get_parameter('u4').value),
            ]
            if any(abs(x) > 1e-12 for x in u_legacy):
                return u_legacy
            return u_list

        T_list = get_list_param(self, 'T', self.N, [0.0]*self.N)
        T_legacy = [
            float(self.get_parameter('T1').value),
            float(self.get_parameter('T2').value),
            float(self.get_parameter('T3').value),
            float(self.get_parameter('T4').value),
        ]
        if any(abs(x) > 1e-12 for x in T_legacy):
            return T_legacy
        return T_list

    def _signal_targets_mode_units(self, t: float):
        st = self.signal_type

        if st == 'constant':
            return self._base_targets_mode_units()

        if st == 'ramp':
            start = get_list_param(self, 'ramp_start', self.N, [0.0]*self.N)
            end   = get_list_param(self, 'ramp_end',   self.N, [0.0]*self.N)
            duration = float(self.get_parameter('ramp_duration').value)
            alpha = 1.0 if duration <= 0.0 else clip(t / duration, 0.0, 1.0)
            return [s + alpha * (e - s) for s, e in zip(start, end)]

        if st == 'sine':
            bias  = get_list_param(self, 'sine_bias',         self.N, [0.0]*self.N)
            amp   = get_list_param(self, 'sine_amplitude',    self.N, [0.0]*self.N)
            freq  = get_list_param(self, 'sine_frequency_hz', self.N, [1.0]*self.N)
            phase = get_list_param(self, 'sine_phase_deg',    self.N, [0.0]*self.N)
            out = []
            for b, a, f, ph in zip(bias, amp, freq, phase):
                w = 2.0 * math.pi * float(f)
                ph_rad = math.radians(float(ph))
                out.append(float(b) + float(a) * math.sin(w * t + ph_rad))
            return out

        if st == 'step':
            low  = get_list_param(self, 'step_low',  self.N, [0.0]*self.N)
            high = get_list_param(self, 'step_high', self.N, [0.0]*self.N)
            t_step = float(self.get_parameter('step_time').value)
            return low if t < t_step else high

        return self._base_targets_mode_units()

    def _to_normalized_u(self, mode_units_vals):
        if self.mode == 'normalized':
            # clamp to [0, max_u]
            return [clip(float(v), 0.0, self.max_u) for v in mode_units_vals]
        # thrust mode -> normalized
        return [clip(float(v) / self.tmax, 0.0, self.max_u) for v in mode_units_vals]

    def tick(self):
        now = self.get_clock().now()
        t_us = int(now.nanoseconds / 1000)
        t = (now - self.start_time).nanoseconds * 1e-9

        # 1) Offboard direct actuator mode
        oc = OffboardControlMode()
        oc.timestamp = t_us
        oc.direct_actuator = True
        self.pub_mode.publish(oc)

        # 2) Soft-start multiplier (0->1)
        soft = 1.0 if self.ramp_time <= 0.0 else clip(t / self.ramp_time, 0.0, 1.0)

        # 3) Generate signal and clamp
        vals_mode = self._signal_targets_mode_units(t)
        u = self._to_normalized_u(vals_mode)
        u_cmd = [clip(soft * ui, 0.0, self.max_u) for ui in u]

        # 4) Publish ActuatorMotors with proper fields
        mot = ActuatorMotors()
        mot.timestamp = t_us
        mot.timestamp_sample = t_us  # direct command; same is acceptable
        mot.reversible_flags = self.reversible_flags

        # Fill all 12 channels with NaN (disarmed), then set the first 4
        ctrl = [float('nan')] * self.NU
        ctrl[0] = float(u_cmd[0]*0)
        ctrl[1] = float(u_cmd[1]*0)
        ctrl[2] = float(u_cmd[2]*0)
        ctrl[3] = float(u_cmd[3])
        mot.control = ctrl

        self.pub_mot.publish(mot)


def main():
    rclpy.init()
    node = QuadMotorDirect()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()