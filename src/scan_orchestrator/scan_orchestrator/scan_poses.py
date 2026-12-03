"""
Utilidades puras para las poses de escaneo (sin rclpy, se prueban con pytest).

Aquí va lo que se puede calcular sin ROS en marcha; el nodo solo llama a estas funciones.
"""

from collections.abc import Sequence

from moveit_msgs.msg import Constraints, JointConstraint

# Orden de articulaciones que espera el controlador del UR10e
UR_JOINTS = [
    'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
    'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
]


def joint_goal_to_constraints(positions: Sequence[float], tolerance: float,
                              names: Sequence[str] = UR_JOINTS) -> Constraints:
    """Convierte posiciones articulares (rad) y una tolerancia en un Constraints de MoveIt."""
    goal = Constraints()
    for joint_name, position in zip(names, positions, strict=True):
        jc = JointConstraint()
        jc.joint_name = joint_name
        jc.position = position
        jc.tolerance_above = tolerance
        jc.tolerance_below = tolerance
        jc.weight = 1.0
        goal.joint_constraints.append(jc)
    return goal
