import unittest
import numpy as np

from foundationpose_robot_bridge.pose_motion import predict_pose


def pose(x, stamp, angle=0):
    c, s = np.cos(angle), np.sin(angle)
    return dict(position=np.array([x, 0., 0.]), timestamp_ns=int(stamp * 1e9),
                rotation=np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]]))


class PoseMotionTest(unittest.TestCase):
    def test_smooth_lift_is_not_jitter(self):
        first, second, third = pose(0, 1), pose(.05, 1.2), pose(.1, 1.4)
        prediction = predict_pose(first, second, third["timestamp_ns"])
        np.testing.assert_allclose(prediction[0], third["position"])

    def test_smooth_rotation(self):
        a, b, c = pose(0, 1, .1), pose(0, 1.2, .2), pose(0, 1.4, .3)
        np.testing.assert_allclose(predict_pose(a, b, c["timestamp_ns"])[1], c["rotation"], atol=1e-12)

    def test_dropout_cannot_extrapolate_without_bound(self):
        self.assertIsNone(predict_pose(pose(0, 1), pose(.01, 1.1), int(2e9)))
        self.assertIsNone(predict_pose(pose(0, 1), pose(.01, 1.1), int(1.05e9)))
        self.assertIsNone(predict_pose(pose(0, 1), pose(.01, 1), int(1.1e9)))
        self.assertIsNone(predict_pose(None, pose(.01, 1), int(1.1e9)))

    def test_camera_offset_is_still_disagreement(self):
        predicted = predict_pose(pose(0, 1), pose(.04, 1.2), int(1.4e9))[0]
        self.assertLess(np.linalg.norm(pose(.08, 1.4)["position"] - predicted), .03)
        self.assertGreater(np.linalg.norm(pose(.17, 1.4)["position"] - predicted), .03)


if __name__ == "__main__":
    unittest.main()
