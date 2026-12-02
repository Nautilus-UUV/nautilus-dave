"""ACU sim bridge: the control stack's /acu/* wire <-> Gazebo ACU joints.

Plays the CU board for the attitude control unit, like bcu_sim_bridge does
for the BCU:

- ``/acu/pitch`` (Int16 mm) and ``/acu/roll`` (Int16 cdeg) are converted to
  the SDF joint frames (conversions below) and relayed to the
  JointPositionControllers on every message. No shaping: the SDF's PID moves
  the joint. Like the STM, a command stands until superseded; before the
  first command nothing is sent and the joints hold their SDF start.
- ``/acu/feedback/offset`` (Float32, pitch travel in METRES in the wire
  convention: -0.1195 full front .. 0 full aft) and ``/acu/feedback/angle``
  (Float32, roll in RADIANS) report the actual joint positions from
  Gazebo's joint state at ``feedback_rate_hz``. These are the steady
  "ping back" streams liveness_node watches. Comms-gated like every other
  bridged telemetry stream.

Conversions. The wire (``py_pkg.robot_specs``) carries pitch as travel in
``[-ACU_PITCH_MAX_TRAVEL_M, 0]``, MORE NEGATIVE = MASS FURTHER FORWARD. The
SDF's ``ACU_pitch_joint`` is centred instead, ``+-PITCH_HALF_STROKE_M`` with
+ = forward (model frame forward-right-down, nose = +x), so

    joint_m = -(wire_m + PITCH_HALF_STROKE_M)

maps wire -0.1195 m (full front) -> +0.05975 and wire 0 (full aft) ->
-0.05975. ``ACU_roll_joint`` turns about body +x and needs only a unit
conversion: a positive command moves the hanging roll mass to -y (left), the
direction that makes acu_node's roll loop stabilizing (its command follows
the sign of the measured roll).
"""

import math

from py_pkg.math_utils import clamp
from py_pkg.robot_specs import (
    ACU_PITCH_MAX_TRAVEL_M,
    ACU_PITCH_MM_PER_M,
    ACU_ROLL_CDEG_PER_DEG,
    ACU_ROLL_MAX_ANGLE_DEG,
)
from py_pkg.scenarios.spec.rig import SimSpec
from py_pkg.uuv_ros_core import UUVTopics, create_subscription_for_topic
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float64

from ..constants import SimTopics
from .bridge_base import SimBridgeNode, run_bridge

PITCH_JOINT = "ACU_pitch_joint"
ROLL_JOINT = "ACU_roll_joint"

# Half of ACU_pitch_joint's travel in glider_nautilus/model.sdf: its
# <lower>/<upper> are -/+ this value. Change both together.
PITCH_HALF_STROKE_M = ACU_PITCH_MAX_TRAVEL_M / 2

# Wire pitch range in mm (the control stack's convention).
PITCH_WIRE_MIN_MM = -ACU_PITCH_MAX_TRAVEL_M * ACU_PITCH_MM_PER_M  # full front
PITCH_WIRE_MAX_MM = 0.0  # full aft
ROLL_WIRE_LIMIT_CDEG = ACU_ROLL_MAX_ANGLE_DEG * ACU_ROLL_CDEG_PER_DEG


def pitch_wire_to_joint(wire_mm: float) -> tuple[float, bool]:
    """Wire pitch (mm, control-stack convention) -> joint target (m).

    Out-of-range commands are clamped to the travel; the flag says so.
    """
    clamped = clamp(wire_mm, PITCH_WIRE_MIN_MM, PITCH_WIRE_MAX_MM)
    wire_m = clamped / ACU_PITCH_MM_PER_M
    return -(wire_m + PITCH_HALF_STROKE_M), clamped != wire_mm


def pitch_joint_to_wire_m(joint_m: float) -> float:
    """Joint position (m) -> pitch travel in the wire convention, in METRES.

    Inverse of ``pitch_wire_to_joint`` (before the mm scaling): -0.1195 is
    full front, 0 is full aft. This is the ACU_FEEDBACK_OFFSET value.
    """
    return -joint_m - PITCH_HALF_STROKE_M


def roll_wire_to_joint(wire_cdeg: float) -> tuple[float, bool]:
    """Wire roll (centidegrees) -> joint target (rad); flag = was clamped."""
    clamped = clamp(wire_cdeg, -ROLL_WIRE_LIMIT_CDEG, ROLL_WIRE_LIMIT_CDEG)
    return math.radians(clamped / ACU_ROLL_CDEG_PER_DEG), clamped != wire_cdeg


class ACUSimBridge(SimBridgeNode):
    def __init__(self):
        super().__init__("nautilus_acu_bridge")

    def setup_bridges(self):
        sim_def = SimSpec()
        self.declare_parameter("model_name", sim_def.model_name)
        # Needed for the /world/<world>/model/<model>/joint_state topic.
        self.declare_parameter("world_name", sim_def.world_name)
        self.declare_parameter("feedback_rate_hz", 10.0)

        model_name = self.get_parameter("model_name").value
        world_name = self.get_parameter("world_name").value

        # Latest joint positions from Gazebo; None until the first message.
        self._pitch_joint_m: float | None = None
        self._roll_joint_rad: float | None = None

        # ==============
        # Commands: control stack -> Gazebo joints (plant path, never gated)
        # ==============
        self.sim_pitch_pub = self.create_publisher(
            Float64, SimTopics.ACU_PITCH_CMD.format(model_name=model_name), 10
        )
        self.sim_roll_pub = self.create_publisher(
            Float64, SimTopics.ACU_ROLL_CMD.format(model_name=model_name), 10
        )
        create_subscription_for_topic(self, UUVTopics.ACU_PITCH, self._on_pitch)
        create_subscription_for_topic(self, UUVTopics.ACU_ROLL, self._on_roll)

        # ==============
        # Feedback: Gazebo joint state -> /acu/feedback/* (comms-gated)
        # ==============
        self.declare_comms_drop()
        self.feedback_offset_pub = self.create_bridged_publisher(
            UUVTopics.ACU_FEEDBACK_OFFSET
        )
        self.feedback_angle_pub = self.create_bridged_publisher(
            UUVTopics.ACU_FEEDBACK_ANGLE
        )
        self.create_subscription(
            JointState,
            SimTopics.JOINT_STATE.format(world_name=world_name, model_name=model_name),
            self._on_joint_state,
            10,
        )
        rate = float(self.get_parameter("feedback_rate_hz").value)
        self.create_timer(1.0 / rate, self._publish_feedback)

        self.get_logger().info(
            f"Nautilus ACU Bridge: {UUVTopics.ACU_PITCH} + {UUVTopics.ACU_ROLL} "
            f"-> {PITCH_JOINT} + {ROLL_JOINT}"
        )

    # --- commands ---------------------------------------------------------

    def _on_pitch(self, msg):
        joint_m, clamped = pitch_wire_to_joint(float(msg.data))
        if clamped:
            self.get_logger().warn(
                f"{UUVTopics.ACU_PITCH}={msg.data} mm is outside the ACU travel; "
                f"clamped (joint target {joint_m:+.5f} m)",
                throttle_duration_sec=5.0,
            )
        self.sim_pitch_pub.publish(Float64(data=joint_m))

    def _on_roll(self, msg):
        joint_rad, clamped = roll_wire_to_joint(float(msg.data))
        if clamped:
            self.get_logger().warn(
                f"{UUVTopics.ACU_ROLL}={msg.data} cdeg is outside +-30 deg; "
                f"clamped (joint target {joint_rad:+.4f} rad)",
                throttle_duration_sec=5.0,
            )
        self.sim_roll_pub.publish(Float64(data=joint_rad))

    # --- feedback ---------------------------------------------------------

    def _on_joint_state(self, msg: JointState) -> None:
        # Look up by name: the message also carries every fixed joint, and the
        # ordering is not guaranteed.
        for name, position in zip(msg.name, msg.position):
            if name == PITCH_JOINT:
                self._pitch_joint_m = float(position)
            elif name == ROLL_JOINT:
                self._roll_joint_rad = float(position)

    def _publish_feedback(self) -> None:
        if self._pitch_joint_m is not None:
            self.feedback_offset_pub.publish(
                Float32(data=pitch_joint_to_wire_m(self._pitch_joint_m))
            )
        if self._roll_joint_rad is not None:
            # Joint roll is already the wire's roll in radians.
            self.feedback_angle_pub.publish(Float32(data=self._roll_joint_rad))


def main(args=None):
    run_bridge(ACUSimBridge, args)


if __name__ == "__main__":
    main()
