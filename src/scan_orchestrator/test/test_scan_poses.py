"""Tests de las funciones puras de scan_poses (sin ROS en marcha, solo los mensajes)."""

from moveit_msgs.msg import Constraints
import pytest

from scan_orchestrator.scan_poses import joint_goal_to_constraints, UR_JOINTS

# pose_1 de scan_bringup/config/orchestrator.yaml
POSE_1 = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
TOL = 0.01


def test_returns_constraints_with_one_joint_constraint_per_joint():
    goal = joint_goal_to_constraints(POSE_1, TOL)

    assert isinstance(goal, Constraints)
    assert len(goal.joint_constraints) == 6
    # Para un objetivo articular, el resto de restricciones van vacías
    assert goal.position_constraints == []
    assert goal.orientation_constraints == []


def test_names_and_positions_match_in_order():
    goal = joint_goal_to_constraints(POSE_1, TOL)

    names = [jc.joint_name for jc in goal.joint_constraints]
    positions = [jc.position for jc in goal.joint_constraints]
    assert names == UR_JOINTS
    assert positions == POSE_1


def test_tolerance_and_weight_applied_to_all_joints():
    goal = joint_goal_to_constraints(POSE_1, TOL)

    for jc in goal.joint_constraints:
        assert jc.tolerance_above == TOL
        assert jc.tolerance_below == TOL
        assert jc.weight == 1.0


@pytest.mark.parametrize('bad_pose', [
    [0.0] * 5,  # falta una articulación
    [0.0] * 7,  # sobra una
    [],         # vacía
])
def test_wrong_length_raises(bad_pose):
    with pytest.raises(ValueError):
        joint_goal_to_constraints(bad_pose, TOL)
