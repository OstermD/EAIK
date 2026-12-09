"""Write URDF files for the paper robots (the upstream examples reference Puma560.urdf and
panda.urdf, which are not in the repository). Each revolute joint i has origin xyz = P[i]
(base-aligned frames, rpy = 0) and axis = H[i]; P[n] becomes a fixed tool joint."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robots import ROBOTS

NAMES = {"Puma": "Puma560.urdf", "Panda": "panda.urdf", "UR5": "ur5.urdf",
         "Spherical": "spherical.urdf", "3-Parallel": "3parallel.urdf", "IRB6640": "irb6640.urdf"}

def urdf(name, H, P):
    v = lambda a: " ".join(f"{x:.9g}" for x in a)
    s = [f'<?xml version="1.0"?>\n<robot name="{name}">', '  <link name="link0"/>']
    for i, (h, p) in enumerate(zip(H, P)):
        s.append(f'  <link name="link{i+1}"/>')
        s.append(f'  <joint name="joint{i+1}" type="revolute"><parent link="link{i}"/>'
                 f'<child link="link{i+1}"/><origin xyz="{v(p)}" rpy="0 0 0"/><axis xyz="{v(h)}"/>'
                 f'<limit lower="-6.2832" upper="6.2832" effort="100" velocity="1"/></joint>')
    n = len(H)
    s.append('  <link name="tool"/>')
    s.append(f'  <joint name="tool_joint" type="fixed"><parent link="link{n}"/><child link="tool"/>'
             f'<origin xyz="{v(P[n])}" rpy="0 0 0"/></joint>')
    s.append('</robot>\n')
    return "\n".join(s)

if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "."
    for k, (H, P, _) in ROBOTS.items():
        with open(os.path.join(out, NAMES[k]), "w") as f:
            f.write(urdf(k, H, P))
        print("wrote", os.path.join(out, NAMES[k]))
