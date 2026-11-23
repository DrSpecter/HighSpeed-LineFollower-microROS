#!/usr/bin/env python3
"""Line follower live telemetry dashboard (v2 firmware) — run after sourcing ROS 2 Humble.

Matches line_follower_microros_v2.ino:
  - no battery topic
  - motor PWM is signed (negative = wheel in reverse / pivot turn)
  - PID error is in sensor spacings (-2..+2), derivative in spacings/second
  - /telemetry/line_position is still in the old -200..+200 units
"""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, Float32MultiArray, Float32

MAX_PWM = 255
MAX_REVERSE = 120   # keep in sync with the firmware
MAX_STEER = 200.0   # keep in sync with the firmware


def bar(v, mx, w=14):
    f = max(0.0, min(1.0, v / mx)) if mx > 0 else 0.0
    n = int(round(f * w))
    return "█" * n + "░" * (w - n)


def sbar(v, neg_max, pos_max, nw, pw):
    """Bipolar bar: reverse to the left of '│', forward to the right."""
    if v >= 0:
        n = int(round(min(1.0, v / pos_max) * pw)) if pos_max > 0 else 0
        neg = "░" * nw
        pos = "█" * n + "░" * (pw - n)
    else:
        n = int(round(min(1.0, -v / neg_max) * nw)) if neg_max > 0 else 0
        neg = "░" * (nw - n) + "█" * n
        pos = "░" * pw
    return neg + "│" + pos


def line_marker(pos_spacings, w=21):
    """Shows where the line is under the array: far left … centre … far right."""
    idx = int(round((max(-2.0, min(2.0, pos_spacings)) + 2.0) / 4.0 * (w - 1)))
    return "".join("●" if i == idx else ("┊" if i == (w - 1) // 2 else "·") for i in range(w))


class Dashboard(Node):
    def __init__(self):
        super().__init__("lf_dashboard")
        Q = 20
        self.create_subscription(Int16MultiArray,   "/telemetry/motor_pwm",    self.on_mot,   Q)
        self.create_subscription(Int16MultiArray,   "/telemetry/line_sensors", self.on_sens,  Q)
        self.create_subscription(Float32MultiArray, "/telemetry/pid",          self.on_pid,   Q)
        self.create_subscription(Float32MultiArray, "/telemetry/pid_gains",    self.on_gains, Q)
        self.create_subscription(Float32, "/telemetry/line_position", self.on_pos,   Q)
        self.create_subscription(Float32, "/telemetry/imu_pitch",     self.on_pitch, Q)
        self.create_subscription(Float32MultiArray, "/telemetry/imu_cal",     self.on_cal,   Q)
        self.mot = [0, 0, 0]; self.sens = [1] * 5; self.pid = [0.0] * 7
        self.gains = [0.0] * 3; self.pos = 0.0; self.pitch = 0.0; self.cal = None
        self.last = time.time()
        self.create_timer(0.1, self.render)

    def on_mot(self, m):   self.mot = (list(m.data) + [0, 0, 0])[:3]; self.last = time.time()
    def on_sens(self, m):  self.sens = (list(m.data) + [1] * 5)[:5]
    def on_pid(self, m):   self.pid = (list(m.data) + [0.0] * 7)[:7]
    def on_gains(self, m): self.gains = (list(m.data) + [0.0] * 3)[:3]
    def on_pos(self, m):   self.pos = m.data
    def on_pitch(self, m): self.pitch = m.data
    def on_cal(self, m):   self.cal = (list(m.data) + [0.0] * 6)[:6]  # state, held_s, req_s, dev, band, offset

    def cal_text(self):
        if self.cal is None:
            return "waiting for IMU status..."
        state, held, req, dev, band, off = self.cal
        if state == 1:
            return (f"CALIBRATING  {bar(held, req)} {held:4.1f}/{req:.0f} s   "
                    f"dev {dev:.1f}° (range ±{band:.1f}°)  KEEP IT STILL")
        if state == 2:
            return f"✔ CALIBRATED  pitch zeroed (offset {off:+.1f}°) — following line"
        return "no IMU / calibration disabled"

    def render(self):
        L, R, spd = self.mot
        err, integ, deriv, P, I, D, steer = self.pid
        kp, ki, kd = self.gains
        cells = " ".join("█" if s == 0 else "·" for s in self.sens)   # 0 = black = line
        raws = " ".join(str(s) for s in self.sens)
        stale = time.time() - self.last
        lost = all(s == 1 for s in self.sens)
        pos_sp = self.pos / 100.0   # old ±200 units -> spacings

        def tag(v):
            return " REV" if v < 0 else "    "

        print("\033[2J\033[H", end="")
        print("═" * 62)
        print("  LINE FOLLOWER — LIVE TELEMETRY", "  [NO DATA — agent/robot?]" if stale > 2.0 else "")
        print("═" * 62)
        print(f" MOTORS   L {sbar(L, MAX_REVERSE, MAX_PWM, 6, 18)} {L:+4d}{tag(L)}")
        print(f"          R {sbar(R, MAX_REVERSE, MAX_PWM, 6, 18)} {R:+4d}{tag(R)}")
        print(f"          speed {spd:3d}    pitch {self.pitch:+6.1f} deg")
        print(f" IMU      {self.cal_text()}")
        print(f" SENSORS  [{cells}]   raw: {raws}" + ("   LINE LOST" if lost else ""))
        print(f" LINE     {line_marker(pos_sp)}   pos {self.pos:+7.1f} (±200)")
        print(f" PID      Kp {kp:6.2f}   Ki {ki:7.3f}   Kd {kd:6.3f}")
        print(f"          error {err:+6.2f} sp   integral {integ:+6.3f}   deriv {deriv:+7.2f} sp/s")
        print(f"          P {P:+8.1f}   I {I:+8.1f}   D {D:+8.1f}")
        print(f" STEER    {sbar(steer, MAX_STEER, MAX_STEER, 10, 10)} {steer:+7.1f}  (L<-  ->R, clamped ±{MAX_STEER:.0f})")
        print("─" * 62)
        print(" e-stop: ros2 topic pub --once /robot/enable std_msgs/msg/Bool '{data: false}'")
        print(" resume: ros2 topic pub --once /robot/enable std_msgs/msg/Bool '{data: true}'")
        print(" tune  : ros2 topic pub --rate 1 /pid/set_gains \\")
        print("        std_msgs/msg/Float32MultiArray '{data: [60.0, 0.0, 0.9]}'  [Kp, Ki, Kd]")
        print("        (new scale: error in sensor spacings, Kd per second — old gains won't work)")


def main():
    rclpy.init()
    node = Dashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
