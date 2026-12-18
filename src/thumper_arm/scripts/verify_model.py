#!/usr/bin/env python3
"""
Offline checks of the thumper_arm description (no simulator needed).

    ros2 run thumper_arm verify_model
    ros2 run thumper_arm verify_model --urdf /tmp/thumper_arm.urdf --samples 20000

What is verified:

  1. every link has a physically valid inertial (positive mass, positive
     definite tensor that satisfies the triangle inequality);
  2. joint limits and axes of the arm are sane, and the wheel joints named by the
     ArduPilotPlugin controls exist;
  3. static stability: for random arm poses inside the joint limits (and all
     limit corners) the centre of mass of the whole robot stays inside the
     support polygon of the wheels by at least --tip-margin metres;
  4. clearance: in the same poses no arm collision shape touches the rover, the
     ground, or a non-neighbouring arm link (shapes are inflated by --clearance).

The exit status is non-zero when a check fails.
"""

import argparse
import itertools
import math
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

ARM_PREFIX = 'arm_'
# the URDF root is base_footprint, so the ground is the z = 0 plane of every pose
GROUND_Z = 0.0
# links that are neighbours through the very thin hand link
THROUGH_HAND = {('arm_wrist_link', 'arm_flange_link')}


def rotation_rpy(roll, pitch, yaw):
    """Return the rotation matrix of URDF fixed-axis roll-pitch-yaw angles."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def rotation_axis(axis, angle):
    """Return the rotation matrix for `angle` radians about the unit `axis`."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    v = 1.0 - c
    return np.array([
        [x * x * v + c, x * y * v - z * s, x * z * v + y * s],
        [x * y * v + z * s, y * y * v + c, y * z * v - x * s],
        [x * z * v - y * s, y * z * v + x * s, z * z * v + c]])


def transform(rot, xyz):
    """Return a 4x4 homogeneous matrix."""
    mat = np.eye(4)
    mat[:3, :3] = rot
    mat[:3, 3] = xyz
    return mat


def floats(text, default='0 0 0'):
    """Parse a whitespace separated list of floats."""
    return [float(v) for v in (text or default).split()]


def origin_matrix(element):
    """Return the transform of an <origin> element (identity if missing)."""
    if element is None:
        return np.eye(4)
    return transform(rotation_rpy(*floats(element.get('rpy'))), floats(element.get('xyz')))


class Shape:
    """Collision primitive expressed in its link frame."""

    def __init__(self, kind, size, pose):
        self.kind = kind
        self.size = size
        self.pose = pose

    def inside(self, points, margin=0.0):
        """Return a boolean mask of world-less `points` (link frame) inside the shape."""
        inv = np.linalg.inv(self.pose)
        local = points @ inv[:3, :3].T + inv[:3, 3]
        if self.kind == 'box':
            half = np.array(self.size) / 2.0 + margin
            return np.all(np.abs(local) <= half, axis=1)
        if self.kind == 'cylinder':
            radius, length = self.size
            return ((np.hypot(local[:, 0], local[:, 1]) <= radius + margin)
                    & (np.abs(local[:, 2]) <= length / 2.0 + margin))
        return np.linalg.norm(local, axis=1) <= self.size[0] + margin

    def samples(self, step):
        """Return volume sample points of the shape in the link frame."""
        if self.kind == 'box':
            half = np.array(self.size) / 2.0
        elif self.kind == 'cylinder':
            half = np.array([self.size[0], self.size[0], self.size[1] / 2.0])
        else:
            half = np.array([self.size[0]] * 3)
        axes = [np.linspace(-h, h, max(2, int(round(2 * h / step)) + 1)) for h in half]
        grid = np.array(list(itertools.product(*axes)))
        local = Shape(self.kind, self.size, np.eye(4))
        grid = grid[local.inside(grid, 1e-9)]
        return grid @ self.pose[:3, :3].T + self.pose[:3, 3]


class Robot:
    """Kinematic tree, inertials and collision shapes parsed from a URDF."""

    def __init__(self, urdf_text):
        root = ET.fromstring(urdf_text)
        self.root_xml = root
        self.links = {}
        self.joints = {}
        for link in root.findall('link'):
            self.links[link.get('name')] = link
        for joint in root.findall('joint'):
            self.joints[joint.get('name')] = {
                'type': joint.get('type'),
                'parent': joint.find('parent').get('link'),
                'child': joint.find('child').get('link'),
                'origin': origin_matrix(joint.find('origin')),
                'axis': floats(joint.find('axis').get('xyz'), '1 0 0')
                if joint.find('axis') is not None else [1.0, 0.0, 0.0],
                'limit': joint.find('limit'),
            }
        children = {j['child'] for j in self.joints.values()}
        roots = [name for name in self.links if name not in children]
        if len(roots) != 1:
            raise SystemExit(f'URDF must have exactly one root link, found {roots}')
        self.root = roots[0]
        self.order = self._topological_order()
        self.movable = [n for n, j in self.joints.items()
                        if j['type'] in ('revolute', 'continuous')]
        self.arm_joints = [n for n in self.movable if n.startswith(ARM_PREFIX)]

    def _topological_order(self):
        order, queue = [], [self.root]
        by_parent = {}
        for name, joint in self.joints.items():
            by_parent.setdefault(joint['parent'], []).append(name)
        while queue:
            link = queue.pop(0)
            order.append(link)
            queue.extend(self.joints[j]['child'] for j in by_parent.get(link, []))
        return order

    def limits(self, name):
        """Return (lower, upper) of a joint."""
        limit = self.joints[name]['limit']
        if limit is None or limit.get('lower') is None:
            return -math.pi, math.pi
        return float(limit.get('lower')), float(limit.get('upper'))

    def forward(self, q):
        """Return {link: 4x4 pose in the root frame} for joint values `q`."""
        poses = {self.root: np.eye(4)}
        parent_of = {j['child']: (n, j) for n, j in self.joints.items()}
        for link in self.order[1:]:
            name, joint = parent_of[link]
            pose = poses[joint['parent']] @ joint['origin']
            if joint['type'] in ('revolute', 'continuous') and name in q:
                axis = np.array(joint['axis'], dtype=float)
                axis /= np.linalg.norm(axis)
                pose = pose @ transform(rotation_axis(axis, q[name]), [0, 0, 0])
            poses[link] = pose
        return poses

    def inertial(self, link):
        """Return (mass, com xyz in link frame, 3x3 tensor in link frame) or None."""
        element = self.links[link].find('inertial')
        if element is None:
            return None
        mass = float(element.find('mass').get('value'))
        origin = origin_matrix(element.find('origin'))
        i = element.find('inertia')
        ixx, iyy, izz, ixy, ixz, iyz = (
            float(i.get(k)) for k in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'))
        tensor = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        return mass, origin[:3, 3], origin[:3, :3] @ tensor @ origin[:3, :3].T

    def shapes(self, link):
        """Return the collision primitives of a link."""
        found = []
        for col in self.links[link].findall('collision'):
            pose = origin_matrix(col.find('origin'))
            geom = col.find('geometry')[0]
            if geom.tag == 'box':
                found.append(Shape('box', floats(geom.get('size')), pose))
            elif geom.tag == 'cylinder':
                found.append(Shape('cylinder', [float(geom.get('radius')),
                                                float(geom.get('length'))], pose))
            elif geom.tag == 'sphere':
                found.append(Shape('sphere', [float(geom.get('radius'))], pose))
        return found

    def center_of_mass(self, q):
        """Return (total mass, CoM in the root frame)."""
        poses = self.forward(q)
        total, moment = 0.0, np.zeros(3)
        for link, pose in poses.items():
            data = self.inertial(link)
            if data is None:
                continue
            mass, com, _ = data
            total += mass
            moment += mass * (pose[:3, :3] @ com + pose[:3, 3])
        return total, moment / total


def convex_hull(points):
    """Return the convex hull of 2-D points (monotone chain), counter-clockwise."""
    pts = sorted(set(map(tuple, points)))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def margin_to_polygon(point, hull):
    """Return the signed distance from `point` to the hull (positive inside)."""
    best = math.inf
    for a, b in zip(hull, hull[1:] + hull[:1]):
        ex, ey = b[0] - a[0], b[1] - a[1]
        length = math.hypot(ex, ey)
        best = min(best, (ex * (point[1] - a[1]) - ey * (point[0] - a[0])) / length)
    return best


class Report:
    """Collects PASS/FAIL lines."""

    def __init__(self):
        self.failed = False

    def check(self, ok, text):
        """Print one result line."""
        print(('PASS  ' if ok else 'FAIL  ') + text)
        self.failed |= not ok


def check_inertials(robot, report):
    """Check every inertial block."""
    bad = []
    total = 0.0
    for link in robot.links:
        data = robot.inertial(link)
        if data is None:
            continue
        mass, _, tensor = data
        total += mass
        eig = np.linalg.eigvalsh(tensor)
        if not (mass > 0 and eig[0] > 0 and eig[0] + eig[1] >= eig[2] * (1 - 1e-6)):
            bad.append(link)
    no_inertial = [name for name in robot.links
                   if robot.inertial(name) is None and name not in (robot.root, 'arm_tool_link')]
    report.check(not bad, f'inertia tensors valid on all links with mass ({total:.2f} kg total)'
                 + (f', bad: {bad}' if bad else ''))
    report.check(not no_inertial, 'every link except the frames has an <inertial>'
                 + (f', missing: {no_inertial}' if no_inertial else ''))


def check_joints(robot, urdf_text, report):
    """Check axes, limits and the names referenced by the plugins."""
    problems = []
    for name in robot.arm_joints:
        lower, upper = robot.limits(name)
        limit = robot.joints[name]['limit']
        axis = np.linalg.norm(robot.joints[name]['axis'])
        if not (lower < upper and float(limit.get('effort')) > 0
                and float(limit.get('velocity')) > 0 and abs(axis - 1.0) < 1e-6):
            problems.append(name)
    report.check(not problems, f'{len(robot.arm_joints)} arm joints have valid axes and limits'
                 + (f', bad: {problems}' if problems else ''))
    wanted = set(re.findall(r'<jointName>(\w+)</jointName>', urdf_text))
    wanted |= {m for m in re.findall(r'<joint name="(\w+)">', urdf_text)}
    missing = sorted(wanted - set(robot.joints))
    report.check(not missing, f'{len(wanted)} joints named by the plugins exist'
                 + (f', missing: {missing}' if missing else ''))
    fixed = [n for n, j in robot.joints.items() if n == 'arm_mount' and j['type'] == 'fixed']
    report.check(bool(fixed), 'arm_mount is a fixed joint '
                 f'{robot.joints["arm_mount"]["parent"]} -> {robot.joints["arm_mount"]["child"]}')


def support_polygon(robot):
    """Return the convex hull of the wheel contact patches in the base frame."""
    poses = robot.forward({})
    points = []
    for name in robot.joints:
        if not name.endswith('_wheel_joint'):
            continue
        centre = poses[robot.joints[name]['child']][:3, 3]
        for dy in (-0.031, 0.031):
            points.append((centre[0], centre[1] + dy))
    return convex_hull(points)


def sample_pose(robot, rng, corner=None):
    """Return a random arm pose inside the joint limits."""
    q = {}
    for index, name in enumerate(robot.arm_joints):
        lower, upper = robot.limits(name)
        if corner is not None:
            q[name] = upper if (corner >> index) & 1 else lower
        else:
            q[name] = rng.uniform(lower, upper)
    return q


def check_stability(robot, report, samples, tip_margin, home):
    """Check the static tipping margin over the arm workspace."""
    hull = support_polygon(robot)
    rng = np.random.default_rng(1)
    poses = [home] + [sample_pose(robot, rng, c) for c in range(2 ** len(robot.arm_joints))]
    poses += [sample_pose(robot, rng) for _ in range(samples)]
    worst, worst_pose = math.inf, None
    for q in poses:
        _, com = robot.center_of_mass(q)
        margin = margin_to_polygon(com[:2], hull)
        if margin < worst:
            worst, worst_pose = margin, q
    _, com_home = robot.center_of_mass(home)
    print(f'      home pose CoM x={com_home[0]:+.3f} y={com_home[1]:+.3f} '
          f'z={com_home[2]:+.3f} (base frame), margin '
          f'{margin_to_polygon(com_home[:2], hull):.3f} m')
    report.check(worst >= tip_margin,
                 f'static tipping margin >= {tip_margin:.3f} m over {len(poses)} poses '
                 f'(worst {worst:.3f} m)')
    if worst < tip_margin:
        print('      worst pose:', {k: round(v, 2) for k, v in worst_pose.items()})


def suspension_states(robot):
    """Return rover joint dicts: nominal, fully compressed and fully extended."""
    states = [{}]
    for sign in (1.0, -1.0):
        state = {}
        for name in robot.movable:
            if name.endswith('_suspension_joint'):
                lower, upper = robot.limits(name)
                side = 1.0 if name[1] == 'l' else -1.0
                state[name] = side * sign * min(abs(lower), abs(upper))
        states.append(state)
    return states


class Clearance:
    """Contact tests of the arm collision shapes for one arm pose."""

    def __init__(self, robot, clearance):
        self.robot = robot
        self.clearance = clearance
        self.rover_links = [n for n in robot.links if not n.startswith(ARM_PREFIX)]
        self.arm_links = [n for n in robot.links
                          if n.startswith(ARM_PREFIX) and robot.shapes(n)]
        self.rover_fk = [robot.forward(state) for state in suspension_states(robot)]
        self.rover = [(link, shape) for link in self.rover_links
                      for shape in robot.shapes(link)]
        self.samples = {link: [s.samples(0.02) for s in robot.shapes(link)]
                        for link in self.arm_links}
        index = {name: i for i, name in enumerate(self.arm_links)}
        self.neighbours = {(a, b) for a, b in itertools.combinations(self.arm_links, 2)
                           if abs(index[a] - index[b]) < 2} | THROUGH_HAND

    def evaluate(self, q):
        """Return (lowest height above ground, rover contacts, self contacts)."""
        fk = self.robot.forward(q)
        world = {}
        for link in self.arm_links:
            pose = fk[link]
            world[link] = [pts @ pose[:3, :3].T + pose[:3, 3] for pts in self.samples[link]]
        lowest = min(p[:, 2].min() for pts in world.values() for p in pts) - GROUND_Z

        rover_contacts = []
        for link in self.arm_links:
            # the pedestal is bolted to the plate: it only has to avoid the wheels
            gap = 0.003 if link == 'arm_base_link' else self.clearance
            pts = np.vstack(world[link])
            for rover_pose in self.rover_fk:
                for rover_link, shape in self.rover:
                    if link == 'arm_base_link' and rover_link == 'top_plate_link':
                        continue
                    pose = rover_pose[rover_link]
                    local = (pts - pose[:3, 3]) @ pose[:3, :3]
                    inv = np.linalg.inv(shape.pose)
                    local = local @ inv[:3, :3].T + inv[:3, 3]
                    if Shape(shape.kind, shape.size, np.eye(4)).inside(local, gap).any():
                        rover_contacts.append((link, rover_link))

        self_contacts = []
        for a, b in itertools.combinations(self.arm_links, 2):
            if (a, b) in self.neighbours:
                continue
            pts_a = np.vstack(world[a])
            pose = fk[b]
            local = (pts_a - pose[:3, 3]) @ pose[:3, :3]
            if any(shape.inside(local, self.clearance).any() for shape in self.robot.shapes(b)):
                self_contacts.append((a, b))
        return lowest, rover_contacts, self_contacts


def rounded(q):
    """Return a joint dict with short numbers for printing."""
    return {k: round(v, 2) for k, v in q.items()}


def check_clearance(robot, report, samples, clearance, home):
    """Check arm shapes against the rover, the ground and each other."""
    tester = Clearance(robot, clearance)
    rng = np.random.default_rng(2)
    poses = [home] + [sample_pose(robot, rng, c) for c in range(2 ** len(robot.arm_joints))]
    poses += [sample_pose(robot, rng) for _ in range(samples)]

    hits = {'rover': 0, 'ground': 0, 'self': 0}
    pairs = {}
    first = {}
    lowest = math.inf
    for q in poses:
        low, rover_contacts, self_contacts = tester.evaluate(q)
        lowest = min(lowest, low)
        if low < clearance:
            hits['ground'] += 1
            first.setdefault('ground', q)
        for key, contacts in (('rover', rover_contacts), ('self', self_contacts)):
            if contacts:
                hits[key] += 1
                first.setdefault(key, q)
            for pair in set(contacts):
                pairs[pair] = pairs.get(pair, 0) + 1

    report.check(hits['ground'] == 0,
                 f'arm stays {clearance * 100:.0f} cm above the ground in {len(poses)} poses '
                 f'(lowest point {lowest:.3f} m)')
    report.check(hits['rover'] == 0,
                 f'arm keeps {clearance * 100:.0f} cm from the rover (wheels at nominal, '
                 f'compressed and extended suspension) in {len(poses)} poses')
    report.check(hits['self'] == 0,
                 f'no self-intersection of non-neighbouring arm links in {len(poses)} poses')
    for pair, count in sorted(pairs.items(), key=lambda item: -item[1])[:6]:
        print(f'      contact {pair[0]} / {pair[1]}: {count} poses')
    for key, value in first.items():
        print(f'      first {key} hit:', rounded(value))


def check_poses_file(robot, report, path, clearance, tip_margin):
    """Check the named poses and the moves between them (arm_poses.yaml)."""
    import yaml
    with open(path, encoding='utf-8') as handle:
        config = yaml.safe_load(handle)
    joints = config['joints']
    wrong = sorted(set(joints) ^ set(robot.arm_joints))
    report.check(not wrong, 'arm_poses.yaml lists exactly the arm joints'
                 + (f', mismatch: {wrong}' if wrong else ''))
    outside = []
    for name, values in config['poses'].items():
        for joint, value in zip(joints, values):
            lower, upper = robot.limits(joint)
            if not lower <= value <= upper:
                outside.append(f'{name}.{joint}={value}')
    report.check(not outside, f'{len(config["poses"])} named poses are inside the joint limits'
                 + (f', outside: {outside}' if outside else ''))

    tester = Clearance(robot, clearance)
    hull = support_polygon(robot)
    moves = {('home', config['sequences']['demo'][0])}
    for items in config['sequences'].values():
        moves.update(zip(items, items[1:]))
    problems = []
    worst = math.inf
    for start, end in sorted(moves):
        q0 = np.array(config['poses'][start], dtype=float)
        q1 = np.array(config['poses'][end], dtype=float)
        for fraction in np.linspace(0.0, 1.0, 41):
            q = dict(zip(joints, q0 + fraction * (q1 - q0)))
            low, rover_contacts, self_contacts = tester.evaluate(q)
            _, com = robot.center_of_mass(q)
            worst = min(worst, margin_to_polygon(com[:2], hull))
            if low < clearance or rover_contacts or self_contacts:
                problems.append(f'{start}->{end} at {fraction:.2f}')
                break
    report.check(not problems, f'{len(moves)} moves between poses are collision free'
                 + (f', problems: {problems}' if problems else ''))
    report.check(worst >= tip_margin,
                 f'tipping margin along all moves >= {tip_margin:.3f} m (worst {worst:.3f} m)')


def load_urdf(args):
    """Return the URDF text from a file, or expand the installed xacro."""
    if args.urdf:
        with open(args.urdf, encoding='utf-8') as handle:
            return handle.read()
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory('thumper_arm')
    return subprocess.run(['xacro', f'{share}/urdf/thumper_arm.urdf.xacro'] + args.xacro_args,
                          check=True, capture_output=True, text=True).stdout


def main(argv=None):
    """Run all checks."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--urdf', help='expanded URDF file (default: expand the installed xacro)')
    parser.add_argument('--samples', type=int, default=1500, help='random arm poses')
    parser.add_argument('--tip-margin', type=float, default=0.04,
                        help='required distance of the CoM from the support polygon edge, m')
    parser.add_argument('--clearance', type=float, default=0.01,
                        help='required free distance between shapes, m')
    parser.add_argument('--poses-file', help='arm_poses.yaml to verify as well')
    parser.add_argument('--home', type=float, nargs=6, metavar='Q',
                        default=[0.0] * 6, help='home pose of the six arm joints')
    parser.add_argument('xacro_args', nargs='*', help='extra name:=value for xacro')
    args = parser.parse_args(argv)

    text = load_urdf(args)
    robot = Robot(text)
    home = dict(zip(robot.arm_joints, args.home))
    report = Report()
    check_inertials(robot, report)
    check_joints(robot, text, report)
    check_stability(robot, report, args.samples, args.tip_margin, home)
    check_clearance(robot, report, args.samples, args.clearance, home)
    if args.poses_file:
        check_poses_file(robot, report, args.poses_file, args.clearance, args.tip_margin)
    print('RESULT: ' + ('FAILED' if report.failed else 'all checks passed'))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
