import math
import random

import pytest

from herover.pose_filter import TwistEstimator, body_transform, body_twist, quat_mul, rotate


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


ORIGIN = (0.0, 0.0, 0.0)
Q0 = yaw_quat(0.0)


def test_rotate_yaw():
    assert rotate(yaw_quat(math.pi / 2), (1.0, 0.0, 0.0)) == pytest.approx((0.0, 1.0, 0.0))


@pytest.mark.parametrize('yaw, step, v_body', [
    (0.0, (0.1, 0.0, 0.0), (0.1, 0.0, 0.0)),           # facing +x, moving +x: forward
    (0.0, (0.0, 0.1, 0.0), (0.0, 0.1, 0.0)),           # facing +x, moving +y: strafe left
    (math.pi / 2, (0.0, 0.1, 0.0), (0.1, 0.0, 0.0)),   # facing +y, moving +y: forward
    (math.pi / 2, (0.1, 0.0, 0.0), (0.0, -0.1, 0.0)),  # facing +y, moving +x: strafe right
    (math.pi, (-0.1, 0.0, 0.0), (0.1, 0.0, 0.0)),      # facing -x, moving -x: forward
    # Rigid body yaw -120 deg while the robot drives along world +x: what
    # herover_1 showed on 2026-11-24, with its Motive x axis 120 deg off.
    (-2 * math.pi / 3, (0.1, 0.0, 0.0), (-0.05, 0.1 * math.sin(math.pi / 3), 0.0)),
])
def test_linear_velocity_is_body_frame(yaw, step, v_body):
    q = yaw_quat(yaw)
    v, w = body_twist(ORIGIN, q, step, q, 1.0)
    assert v == pytest.approx(v_body, abs=1e-12)
    assert w == pytest.approx(ORIGIN, abs=1e-12)


def _matrix(q):
    """Body -> world rotation matrix of unit quaternion (x, y, z, w), written out."""
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def test_linear_velocity_matches_rotation_matrix():
    # Independent check on random 3D poses: v_body = R(q)^T v_world.
    rng = random.Random(1)
    for _ in range(500):
        q = [rng.gauss(0.0, 1.0) for _ in range(4)]
        n = math.sqrt(sum(c * c for c in q))
        q = tuple(c / n for c in q)
        step = tuple(rng.uniform(-0.1, 0.1) for _ in range(3))
        r = _matrix(q)
        expected = tuple(sum(r[i][j] * step[i] for i in range(3)) / 0.5 for j in range(3))
        v, _ = body_twist(ORIGIN, q, step, q, 0.5)
        assert v == pytest.approx(expected, abs=1e-12)


def test_angular_velocity_is_body_frame():
    # Yawed 90 deg and rolling about its own x axis (world y): body wx.
    q0 = yaw_quat(math.pi / 2)
    roll_about_world_y = (0.0, math.sin(0.05), 0.0, math.cos(0.05))
    _, w = body_twist(ORIGIN, q0, ORIGIN, quat_mul(roll_about_world_y, q0), 0.1)
    assert w == pytest.approx((1.0, 0.0, 0.0), abs=1e-9)


@pytest.mark.parametrize('yaw0, yaw1, wz', [
    (0.0, 0.1, 1.0),                   # CCW
    (0.0, -0.1, -1.0),                 # CW
    (math.pi - 0.05, -math.pi + 0.05, 1.0),  # CCW across +-pi
])
def test_yaw_rate(yaw0, yaw1, wz):
    v, w = body_twist(ORIGIN, yaw_quat(yaw0), ORIGIN, yaw_quat(yaw1), 0.1)
    assert w == pytest.approx((0.0, 0.0, wz), abs=1e-9)


def test_quaternion_sign_flip_is_no_rotation():
    q = yaw_quat(0.3)
    neg = tuple(-c for c in q)
    v, w = body_twist(ORIGIN, q, ORIGIN, neg, 0.01)
    assert w == pytest.approx(ORIGIN, abs=1e-9)


def test_estimator_first_pose_is_zero_then_measures():
    est = TwistEstimator(tau=0.05, max_gap=0.5)
    assert est.update(0.0, ORIGIN, Q0) == (ORIGIN, ORIGIN)
    v, w = est.update(0.01, (0.001, 0.0, 0.0), Q0)  # first difference is used as is
    assert v == pytest.approx((0.1, 0.0, 0.0))


def test_estimator_filters():
    est = TwistEstimator(tau=0.05, max_gap=0.5)
    est.update(0.0, ORIGIN, Q0)
    est.update(0.01, (0.001, 0.0, 0.0), Q0)          # 0.1 m/s
    v, _ = est.update(0.02, (0.003, 0.0, 0.0), Q0)   # 0.2 m/s raw
    a = 0.01 / (0.05 + 0.01)
    assert v[0] == pytest.approx(0.1 + a * 0.1)


def test_estimator_converges_on_arc():
    # 1 s of 240 Hz mocap: driving forward along a 0.3 m radius circle at
    # 0.5 rad/s, heading along the path, so the body twist is constant.
    est = TwistEstimator(tau=0.05, max_gap=0.5)
    r, rate = 0.3, 0.5
    for i in range(241):
        t = i / 240
        a = rate * t
        v, w = est.update(t, (r * math.sin(a), r * (1 - math.cos(a)), 0.0), yaw_quat(a))
    assert v == pytest.approx((r * rate, 0.0, 0.0), abs=1e-3)
    assert w == pytest.approx((0.0, 0.0, rate), abs=1e-9)


def test_estimator_restarts_after_gap():
    est = TwistEstimator(tau=0.05, max_gap=0.5)
    est.update(0.0, ORIGIN, Q0)
    est.update(0.01, (0.001, 0.0, 0.0), Q0)
    assert est.update(2.0, (5.0, 0.0, 0.0), Q0) == (ORIGIN, ORIGIN)  # not 2.5 m/s
    v, _ = est.update(2.01, (5.0, 0.002, 0.0), Q0)  # fresh first difference
    assert v == pytest.approx((0.0, 0.2, 0.0))


def test_estimator_ignores_stale_stamp():
    est = TwistEstimator(tau=0.05, max_gap=0.5)
    est.update(0.0, ORIGIN, Q0)
    before = est.update(0.01, (0.001, 0.0, 0.0), Q0)
    assert est.update(0.01, (9.0, 9.0, 0.0), Q0) == before
    assert est.update(0.005, (9.0, 9.0, 0.0), Q0) == before
    assert est.prev[0] == 0.01


@pytest.mark.parametrize('p, q', [
    ((math.nan, 0.0, 0.0), Q0),
    (ORIGIN, (0.0, 0.0, 0.0, 0.0)),
    (ORIGIN, (math.nan, 0.0, 0.0, 1.0)),
])
def test_estimator_rejects_bad_pose(p, q):
    est = TwistEstimator(tau=0.05, max_gap=0.5)
    est.update(0.0, ORIGIN, Q0)
    assert est.update(0.01, p, q) is None
    assert est.prev[0] == 0.0


def test_body_transform():
    # Real ROS messages: needs a sourced ROS 2 (as importing the module does).
    from geometry_msgs.msg import Pose
    from std_msgs.msg import Header
    header = Header(frame_id='world')
    header.stamp.sec, header.stamp.nanosec = 12, 345
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = 1.0, -2.0, 0.1
    pose.orientation.z, pose.orientation.w = yaw_quat(0.7)[2], yaw_quat(0.7)[3]
    tf = body_transform(header, 'herover_1', pose)
    assert (tf.header.frame_id, tf.child_frame_id) == ('world', 'herover_1')
    assert (tf.header.stamp.sec, tf.header.stamp.nanosec) == (12, 345)
    tr, rot = tf.transform.translation, tf.transform.rotation
    assert (tr.x, tr.y, tr.z) == (1.0, -2.0, 0.1)
    assert (rot.x, rot.y, rot.z, rot.w) == pytest.approx(yaw_quat(0.7))


@pytest.fixture
def pose_filter():
    # A real node: needs a sourced ROS 2 and motion_capture_tracking_interfaces.
    import rclpy
    from herover.pose_filter import PoseFilterNode
    rclpy.init()
    node = PoseFilterNode()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_body_with_invalid_name_is_skipped(pose_filter):
    # 2026-12-04: a body with no name on /poses killed pose_filter ('//odom').
    from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray
    msg = NamedPoseArray()
    msg.header.frame_id = 'world'
    msg.header.stamp.sec = 1
    for name in ('', 'herover-3', '3robot', 'herover_1'):
        msg.poses.append(NamedPose(name=name))
    pose_filter.callback(msg)
    msg.header.stamp.sec = 2
    pose_filter.callback(msg)
    assert pose_filter.bodies[''] is None
    assert pose_filter.bodies['herover-3'] is None
    assert pose_filter.bodies['3robot'] is None
    assert pose_filter.bodies['herover_1'].twist.prev[0] == 2.0
