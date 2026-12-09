"""Robot definitions (H: joint axes, P: offsets, base-aligned zero pose) of the manipulators
used in the paper evaluation (UR5, Puma, Spherical, 3-Parallel, IRB 6640, Panda)."""
import numpy as np

ex, ey, ez, zv = np.eye(3)[0], np.eye(3)[1], np.eye(3)[2], np.zeros(3)

ROBOTS = {
    # IK-Geo definitions (rpiRobotics/ik-geo matlab/robot_examples, ikfast/*.xml), as used in the paper
    "UR5": (np.array([ez, ey, ey, ey, -ez, ey]),
            np.array([0.089159 * ez, 0.1358 * ey, -0.1197 * ey + 0.425 * ex, 0.3922 * ex,
                      0.093 * ey - 0.0946 * ez, zv, 0.0823 * ey]), None),
    # Puma 560 as in the upstream C++ system test ik_test_puma
    "Puma": (np.array([ez, -ey, -ey, ez, -ey, ez]),
             np.array([0.54864 * ez, -0.14224 * ey + 0.07493 * ez, 0.4318 * ex - 0.0254 * ey,
                       0.0381 * ey + 0.3517 * ez, 0.080299 * ez, 0.05334 * ez, zv]), None),
    "Spherical": (np.array([ey, ez, ey, ex, ey, ex]),
                  np.array([zv, ex + ez, ex + ez, ex + ez, zv, zv, ex]), None),
    "3-Parallel": (np.array([ez, ex, ex, ex, ez, ex]),
                   np.array([ez, ey, ey, ey, ey, ey + ex, ex]), None),
    "IRB6640": (np.array([ez, ey, ey, ex, ey, ex]),
                np.array([zv, 0.32 * ex + 0.78 * ez, 1.075 * ez, 1.1425 * ex + 0.2 * ez, zv, zv,
                          0.2 * ex]), None),
    # Franka Panda (upstream C++ test kinematics), 7R; joint 7 (index 6) locked at 0 as in
    # examples/load_urdf_7dof.py. (Locking joint 4 at 0 as in the C++ test makes axes 3 and 5
    # collinear -> singular for every pose.)
    "Panda": (np.array([ez, ey, ez, -ey, ez, -ey, -ez]),
              np.array([0.333 * ez, zv, 0.316 * ez, 0.0825 * ex, -0.0825 * ex + 0.384 * ez,
                        zv, 0.088 * ex, zv]), (6, 0.0)),
}
