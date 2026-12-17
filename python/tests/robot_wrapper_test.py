import unittest
import placo
import os
import shutil
import tempfile
import numpy as np
from placo_utils.tf import tf

this_dir = os.path.dirname(os.path.realpath(__file__))


class TestWrapper(unittest.TestCase):
    def setUp(self):
        self.robot = placo.RobotWrapper(f"{this_dir}/quadruped/robot.urdf", placo.Flags.collision_as_visual)

    def test_wrapper(self):
        """
        Performs basic checks on the wrapper
        """
        # Testing frames presence
        expected_frames = ["body", "trunk", "tip"]
        found_frames = list(self.robot.frame_names())
        for frame in expected_frames:
            self.assertTrue(frame in found_frames, msg=f"Frame {frame} should be in the quadruped URDF")

        # Checking DoF size (with floating base)
        self.assertEqual(12 + 7, len(self.robot.state.q))
        self.assertEqual(12 + 6, len(self.robot.state.qd))
        self.robot.update_kinematics()

        T_world_body = self.robot.get_T_world_frame("body")
        T_world_tip = self.robot.get_T_world_frame("tip")
        body_world = T_world_body[:3, 3]
        leg_world = T_world_tip[:3, 3]

        # Checking frames orientations
        self.assertAlmostEqual(np.linalg.norm(T_world_body - np.eye(4)), 0.0, msg="Body frame should be identity")
        self.assertAlmostEqual(np.linalg.norm(T_world_tip[:3, :3] - np.eye(3)), 0.0, msg="Leg tip frame is identity")

        # Checking a known distance
        self.assertAlmostEqual(np.linalg.norm(leg_world - body_world), 0.253, 2, msg="Distance from body to leg tip")

        # Testing T_a_b consistency
        T_body_tip = np.linalg.inv(T_world_body) @ T_world_tip
        self.assertAlmostEqual(
            np.linalg.norm(T_body_tip - self.robot.get_T_a_b("body", "tip")), 0.0, msg="Body frame should be identity"
        )

    def test_wrapper_content(self):
        """
        Testing loading a robot from an URDF stream instead of URDF file
        """
        urdf = """
        <robot name="test">
            <link name="base">
            </link>
        </robot>
        """
        robot = placo.RobotWrapper(f"", placo.Flags.collision_as_visual, urdf)

        self.assertEqual(7, len(robot.state.q))

    def test_change_dof(self):
        """
        Moving one DoF and checking that the tip leg indeed moves
        """
        self.assertAlmostEqual(self.robot.get_joint("leg3_a"), 0.0, msg="leg3_a should initially be 0")

        T_world_tip1 = self.robot.get_T_world_frame("tip")[:3, 3]
        self.robot.set_joint("leg3_a", 1.0)
        self.robot.update_kinematics()
        T_world_tip2 = self.robot.get_T_world_frame("tip")[:3, 3]

        self.assertAlmostEqual(self.robot.get_joint("leg3_a"), 1.0, msg="leg3_a should be 1")

        self.assertTrue(
            np.linalg.norm(T_world_tip1 - T_world_tip2) > 0.05, msg="Moving leg3a via set_joint should move the leg tip"
        )

    def test_change_state(self):
        """
        We also move one DoF but by accessing state().q
        """
        T_world_tip1 = self.robot.get_T_world_frame("tip")[:3, 3]

        offset = self.robot.get_joint_offset("leg3_a")
        q = self.robot.state.q
        q[offset] = 1
        self.robot.state.q = q
        self.robot.update_kinematics()

        T_world_tip2 = self.robot.get_T_world_frame("tip")[:3, 3]

        self.assertTrue(
            np.linalg.norm(T_world_tip1 - T_world_tip2) > 0.05, msg="Moving leg3a via state().q should move the leg tip"
        )

    def test_set_fbase(self):
        """
        We set the floating base to one target frame and check that the frame is indeed where we wanted it to be
        """
        T_world_body = tf.translation_matrix((0.1, 0.2, 0.3)) @ tf.rotation_matrix(1.0, [0.0, 0.0, 1.0])

        self.assertNotAlmostEqual(
            np.linalg.norm(self.robot.get_T_world_frame("body") - T_world_body), 0.0, msg="Body frame should be identity"
        )
        self.robot.set_T_world_frame("body", T_world_body)

        self.robot.update_kinematics()
        self.assertAlmostEqual(
            np.linalg.norm(self.robot.get_T_world_frame("body") - T_world_body), 0.0, msg="Body frame should be identity"
        )


    def test_jacobian_time_variation(self):
        """
        update_kinematics gives the same placements and jacobians with or without the time variation of the jacobians,
        which is computed when enabled (and is enabled by the dynamics solver)
        """
        rng = np.random.default_rng(0)
        robot = self.robot
        for joint in robot.joint_names():
            robot.set_joint(joint, rng.uniform(-1.0, 1.0))
            robot.set_joint_velocity(joint, rng.uniform(-1.0, 1.0))
        frames = ["body", "trunk", "tip", "leg", "leg_2"]

        results = []
        for flag in [False, True]:
            robot.compute_jacobian_time_variation = flag
            robot.update_kinematics()
            results.append(
                [robot.get_T_world_frame(f) for f in frames]
                + [robot.frame_jacobian(f, "world") for f in frames]
                + [robot.com_world()]
            )
        for a, b in zip(*results):
            self.assertTrue(np.allclose(a, b, atol=0, rtol=0))

        # Time variation vs finite differences: dJ/dt ~ (J(q + dt qd) - J(q)) / dt
        dt = 1e-7
        q, qd = robot.state.q.copy(), robot.state.qd.copy()
        for frame in frames:
            robot.state.q = q
            robot.update_kinematics()
            J = robot.frame_jacobian(frame, "world")
            dJ = robot.frame_jacobian_time_variation(frame, "world")
            robot.integrate(dt)
            robot.update_kinematics()
            J2 = robot.frame_jacobian(frame, "world")
            self.assertTrue(np.allclose((J2 - J) / dt, dJ, atol=1e-5), msg=frame)
        robot.state.q = q

        # The dynamics solver enables it
        other = placo.RobotWrapper(f"{this_dir}/quadruped/robot.urdf", placo.Flags.ignore_collisions)
        self.assertFalse(other.compute_jacobian_time_variation)
        placo.DynamicsSolver(other)
        self.assertTrue(other.compute_jacobian_time_variation)

    def test_compact_jacobians(self):
        """
        Compact Jacobians (and their time variations) are the full ones restricted to the given columns, which can be
        the frame support (outside of which the full Jacobian is zero) or any superset of it
        """
        rng = np.random.default_rng(1)
        robot = self.robot
        robot.compute_jacobian_time_variation = True
        for joint in robot.joint_names():
            robot.set_joint(joint, rng.uniform(-1.0, 1.0))
            robot.set_joint_velocity(joint, rng.uniform(-1.0, 1.0))
        # Floating base velocity too (the time variations depend on the velocity of the frames)
        qd = robot.state.qd.copy()
        qd[:6] = rng.uniform(-1.0, 1.0, 6)
        robot.state.qd = qd
        self.assertTrue(np.all(robot.state.qd[:6] != 0))
        robot.update_kinematics()
        all_columns = np.arange(robot.model.nv, dtype=np.int32)

        for frame in ["body", "trunk", "tip", "leg", "leg_2"]:
            support = robot.frame_support(frame)
            J = robot.frame_jacobian(frame, "world")
            outside = np.setdiff1d(all_columns, support)
            self.assertTrue(np.all(J[:, outside] == 0), msg=frame)

            for reference in ["world", "local", "local_world_aligned"]:
                J = robot.frame_jacobian(frame, reference)
                dJ = robot.frame_jacobian_time_variation(frame, reference)
                for columns in [support, all_columns]:
                    msg = f"{frame} {reference} {len(columns)} columns"
                    self.assertTrue(np.allclose(robot.compact_frame_jacobian(frame, reference, columns), J[:, columns],
                                                atol=1e-12), msg=msg)
                    self.assertTrue(np.allclose(robot.compact_frame_jacobian_time_variation(frame, reference, columns),
                                                dJ[:, columns], atol=1e-12), msg=msg)

    def load_collision_pairs(self, content: str):
        """
        Loads collision pairs from a JSON file with the given content, returns the resulting pairs
        """
        with tempfile.TemporaryDirectory() as directory:
            filename = f"{directory}/collisions.json"
            with open(filename, "w") as file:
                file.write(content)
            self.robot.load_collision_pairs(filename)

        return sorted(tuple(sorted(pair)) for pair in self.robot.collision_model.collision_pairs)

    def test_load_collision_pairs(self):
        """
        Collision pairs can be given as indices of collision objects or as names of bodies
        """
        robot = placo.RobotWrapper(f"{this_dir}/quadruped/robot.urdf")
        self.robot = robot
        objects = robot.collision_model.objects
        frame_names = list(robot.frame_names())
        bodies = [frame_names[obj.parent_frame] for obj in objects]

        # Indices
        self.assertEqual(self.load_collision_pairs("[[0, 3], [1, 2], [3, 0]]"), [(0, 3), (1, 2)])

        # Body names: all the pairs between the objects of both bodies
        body1, body2 = bodies[0], next(body for body in bodies if body != bodies[0])
        expected = sorted(
            tuple(sorted((k1, k2)))
            for k1 in range(len(objects))
            if bodies[k1] == body1
            for k2 in range(len(objects))
            if bodies[k2] == body2
        )
        self.assertEqual(self.load_collision_pairs(f'[["{body1}", "{body2}"]]'), expected)

        # Errors
        with self.assertRaisesRegex(RuntimeError, "can't be loaded"):
            self.load_collision_pairs(f'[["{body1}", "unknown_body"]]')
        with self.assertRaisesRegex(RuntimeError, "array of int or strings"):
            self.load_collision_pairs(f'[[0, "{body1}"]]')
        with self.assertRaisesRegex(RuntimeError, "invalid pair"):
            self.load_collision_pairs(f"[[0, {len(objects)}]]")
        with self.assertRaisesRegex(RuntimeError, "Can't parse collision pairs file"):
            self.load_collision_pairs("[[0, 3]")
        with self.assertRaisesRegex(RuntimeError, "should be an array of pairs"):
            self.load_collision_pairs('{"pairs": [[0, 3]]}')

    def test_collisions_json(self):
        """
        A collisions.json file next to the URDF is loaded with the robot
        """
        with tempfile.TemporaryDirectory() as directory:
            shutil.copytree(f"{this_dir}/quadruped", directory, dirs_exist_ok=True)
            with open(f"{directory}/collisions.json", "w") as file:
                file.write("[[0, 3], [1, 2]]")
            robot = placo.RobotWrapper(f"{directory}/robot.urdf")

        self.assertEqual(sorted(tuple(sorted(pair)) for pair in robot.collision_model.collision_pairs), [(0, 3), (1, 2)])


if __name__ == "__main__":
    unittest.main()
