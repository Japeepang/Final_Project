"""Check both demos after sourcing the workspace. No display required."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import xacro
from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, str(Path(__file__).parent / 'src/arm_demo/scripts'))
from pick_place import PANS, Panda, UR5e, cube_center, read_chain, tool_frame, trajectory, station_angles, trip


def check(robot, xml):
    chain = read_chain(xml, robot)
    stations = [cube_center(robot, chain, robot.pose(p, False)) for p in PANS]
    assert min(point[2] for point in stations) > robot.side / 2
    joints = {j.get('name'): j for j in ET.fromstring(xml).findall('joint')}
    limits = [joints[name].find('limit') for name in robot.names]
    lower, upper, speed = (np.array([float(l.get(key)) for l in limits])
                           for key in ('lower', 'upper', 'velocity'))

    # Sample a round trip, including the change of direction and the loop seam.
    previous = None
    dt = 0.01
    for t in np.linspace(0, 24, 2401):
        q, station, phase = trajectory(t, robot)
        assert np.all((q >= lower) & (q <= upper)), (t, phase, q)
        grasp = cube_center(robot, chain, q)
        cube = grasp if station is None else stations[station]
        assert grasp[2] >= stations[0][2] - 1e-6
        if previous is not None:
            last_q, last_cube = previous
            assert np.all(np.abs(q - last_q) <= speed * dt + 1e-8), (t, phase)
            assert np.linalg.norm(cube - last_cube) < 0.01, (t, phase)
        previous = q, cube
        if robot is Panda:
            # The two fingers must stay aligned with the cube throughout transfer.
            rotation = tool_frame(chain, q)[:3, :3]
            assert np.allclose(rotation, np.diag([1, -1, -1]), atol=1e-8)
            gap = 2 * q[-1]
            if station is None:
                assert np.isclose(gap, robot.side)
            elif phase in ('Approach', 'Retreat'):
                assert np.isclose(gap, 0.08)
            else:
                assert robot.side - 1e-8 <= gap <= 0.08

    for t, i in [(2, 0), (3, 0), (10, 1), (11, 1), (14, 1), (15, 1), (22, 0), (23, 0)]:
        np.testing.assert_allclose(cube_center(robot, chain, trajectory(t, robot)[0]), stations[i])
    for count in range(1, 7):
        pans = station_angles(count)
        points = [cube_center(robot, chain, robot.pose(p, False)) for p in pans]
        assert len(set(pans)) == count + 1
        route = list(range(count + 1)) + list(range(count - 1, -1, -1))
        for step, (source, target) in enumerate(zip(route, route[1:])):
            assert trip(step * 12, count) == (source, target)
            for offset, index in [(3, source), (10, target)]:
                q, _, _ = trajectory(step * 12 + offset, robot, pans)
                np.testing.assert_allclose(cube_center(robot, chain, q), points[index])
            for offset in range(12):
                q, _, _ = trajectory(step * 12 + offset, robot, pans)
                assert np.all((q >= lower) & (q <= upper))
    print(f"PASS {robot.__name__}: 1–6 destinations and return routes")
    print(f'PASS {robot.__name__}: joint limits, round trip, pickup, release and cube continuity')


ur = Path(get_package_share_directory('ur_description'))
check(UR5e, xacro.process_file(str(ur / 'urdf/ur.urdf.xacro'),
                               mappings={'name': 'ur', 'ur_type': 'ur5e'}).toxml())
panda = Path(get_package_share_directory('moveit_resources_panda_description'))
check(Panda, (panda / 'urdf/panda.urdf').read_text())
print('PASS Panda: jaw alignment, 80 mm open and 44 mm holding the cube')
