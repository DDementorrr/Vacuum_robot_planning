#!/usr/bin/env python3
"""验证机体外参按完整刚体变换处理，不施加水平姿态约束。"""
import importlib.util
import math
from pathlib import Path
import unittest

import numpy as np
from tf.transformations import quaternion_from_euler

spec=importlib.util.spec_from_file_location("lio_bridge",Path(__file__).resolve().parents[1]/"scripts/lio_pose_bridge.py")
bridge=importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


class TransformContract(unittest.TestCase):
    def test_rotating_lever_arm(self):
        map_imu=bridge.transform([1,2,3],quaternion_from_euler(0,math.pi/2,0))
        imu_base=bridge.transform([0,0,0.4],[0,0,0,1])
        np.testing.assert_allclose((map_imu@imu_base)[:3,3],[1.4,2,3],atol=1e-10)

    def test_upside_down_preserved(self):
        pose=bridge.transform([0,0,2],quaternion_from_euler(math.pi,0,0))
        np.testing.assert_allclose(pose[:3,2],[0,0,-1],atol=1e-10)
        np.testing.assert_allclose(pose@np.linalg.inv(pose),np.eye(4),atol=1e-10)

    def test_invalid_input_rejected(self):
        for position,quaternion in (([0,0,0],[0,0,0,0]),([float('nan'),0,0],[0,0,0,1])):
            with self.assertRaises(ValueError): bridge.transform(position,quaternion)


if __name__=="__main__":
    unittest.main()
