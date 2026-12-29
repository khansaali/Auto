import csv
import os
import time
from pathlib import Path

import mujoco
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String, Float64
from ament_index_python.packages import get_package_share_directory


CONTEXT_LIMITS = {
    "egg": 1.8,       # low force cap, illustrative units N
    "cup": 5.0,
    "box": 12.0,
    "ball": 6.0,
}
SLIP_RATIO_THRESHOLD = 0.55


class HandSimNode(Node):
    def __init__(self):
        super().__init__("shared_autonomy_hand")
        self.declare_parameter("headless", True)
        self.declare_parameter("log_csv", "/tmp/hand_trial.csv")
        self.headless = bool(self.get_parameter("headless").value
                             )
        self.log_path = str(self.get_parameter("log_csv").value)
        model_path = os.path.join(get_package_share_directory("shared_autonomy_hand"),
                                  "models", "gripper.xml")
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.user_power = 0.45
        self.object_context = "egg"
        self.grip_target = 0.0
        self.last_contact = 0.0
        self.last_slip_risk = 0.0
        self.decision = "waiting for commands"
        self.start_time = time.monotonic()

        self.create_subscription(String, "/user_intent", self.intent_cb, 10)
        self.create_subscription(String, "/object_context", self.context_cb, 10)
        self.contact_pub = self.create_publisher(Float64, "/tactile/contact", 10)
        self.slip_pub = self.create_publisher(Float64, "/tactile/slip_risk", 10)
        self.decision_pub = self.create_publisher(String, "/controller/decision", 10)
        self.state_pub = self.create_publisher(String, "/hand/state", 10)

        self._open_log()
        self.timer = self.create_timer(self.model.opt.timestep * 5, self.step)
        self.get_logger().info(f"Loaded headless MuJoCo model: {model_path}")
        self.get_logger().info("ROS topics active; no GLFW viewer is created.")

    def _open_log(self):
        os.makedirs(os.path.dirname(self.log_path) or ".", exist_ok=True)
        self.log_file = open(self.log_path, "w", newline="")
        self.writer = csv.writer(self.log_file)
        self.writer.writerow(["time_s", "context", "user_power", "grip_target",
                              "contact_normal_N", "tangential_N", "slip_ratio",
                              "slip_risk", "decision"])

    def intent_cb(self, msg):
        try:
            key, value = msg.data.strip().split(",", 1)
            if key.strip().lower() != "power":
                raise ValueError("expected power,<0..1>")
            self.user_power = min(1.0, max(0.0, float(value)))
            self.decision = f"user intent accepted: power={self.user_power:.2f}"
        except (ValueError, TypeError):
            self.get_logger().warning("Invalid /user_intent. Use 'power,0.6'.")

    def context_cb(self, msg):
        context = msg.data.strip().lower()
        if context not in CONTEXT_LIMITS:
            self.get_logger().warning("Context must be egg, cup, box, or ball.")
            return
        self.object_context = context
        # Reopen and close again gently, so a previous object's grip is not carried over.
        self.grip_target = 0.0
        self.last_contact = 0.0
        self.decision = f"context={context}, force ceiling={CONTEXT_LIMITS[context]} N"

    def _contact_metrics(self):
        normal_total = 0.0
        tangent_total = 0.0
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            names = [mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, int(g))
                     for g in (contact.geom1, contact.geom2)]
            if "object_geom" not in names or not any(n in ("left_pad", "right_pad") for n in names):
                continue
            force6 = np.zeros(6, dtype=float)
            mujoco.mj_contactForce(self.model, self.data, i, force6)
            normal_total += abs(float(force6[0]))
            tangent_total += (float(force6[1]) ** 2 + float(force6[2]) ** 2) ** 0.5
        ratio = tangent_total / max(normal_total, 1e-5)
        return normal_total, tangent_total, ratio

    def step(self):
        # Move the grip gradually towards the request, never pushing past the force cap.
        max_close = 0.04
        ramp = 0.0001  # max change in finger position per control step (m)
        force_cap = CONTEXT_LIMITS[self.object_context]
        requested = self.user_power * max_close
        desired = min(max_close, requested * min(1.0, force_cap / 6.0 + 0.25))
        limited = self.last_contact > force_cap
        if limited:
            self.grip_target = max(0.0, min(desired, self.grip_target - ramp))
        elif desired < self.grip_target:
            self.grip_target = desired
        elif self.last_contact < 0.95 * force_cap:
            self.grip_target = min(desired, self.grip_target + ramp)
        self.data.ctrl[:] = self.grip_target
        # The timer period is 5 physics timesteps, so advance 5 to run in real time.
        mujoco.mj_step(self.model, self.data, nstep=5)

        normal, tangent, ratio = self._contact_metrics()
        self.last_contact = normal
        slip_risk = 1.0 if (normal > 0.05 and ratio > SLIP_RATIO_THRESHOLD) else 0.0
        # Shared assistance: increment closure slightly if risk appears, bounded by context.
        if slip_risk and self.user_power < 0.95 and force_cap > 2.0:
            self.user_power = min(0.95, self.user_power + 0.002)
            self.decision = f"slip-risk proxy high; assist increased command, context={self.object_context}"
        elif limited:
            self.decision = f"force limit reached; opening slightly, context={self.object_context}"
        else:
            self.decision = f"shared control active; context={self.object_context}"

        for pub, value in ((self.contact_pub, normal), (self.slip_pub, slip_risk)):
            msg = Float64()
            msg.data = float(value)
            pub.publish(msg)
        decision_msg = String()
        decision_msg.data = self.decision
        self.decision_pub.publish(decision_msg)
        state = String()
        state.data = (f"context={self.object_context}; user_power={self.user_power:.3f}; "
                      f"grip_target={self.grip_target:.4f}; contact_N={normal:.4f}; "
                      f"tangent_N={tangent:.4f}; slip_ratio={ratio:.3f}")
        self.state_pub.publish(state)
        elapsed = time.monotonic() - self.start_time
        self.writer.writerow([f"{elapsed:.3f}", self.object_context, f"{self.user_power:.3f}",
                              f"{self.grip_target:.4f}", f"{normal:.5f}",
                              f"{tangent:.5f}", f"{ratio:.4f}", int(slip_risk),
                              self.decision])
        if int(elapsed) % 5 == 0:
            self.log_file.flush()

    def destroy_node(self):
        try:
            self.log_file.flush()
            self.log_file.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HandSimNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
