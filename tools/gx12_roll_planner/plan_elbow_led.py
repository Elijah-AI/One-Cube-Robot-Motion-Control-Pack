"""Plan an offline GX12-02 turnover with fixed leg posture during the flip."""
import argparse
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from cartesian import CartesianPlanner, FLOOR_Z, NAMES, endseed, lowseed, smooth, so3_jinv


# Pose at the end of the vertical lift, in robot.NAMES order (radians).
LIFT_SEED = np.array([
    -1.292401988, 2.65755172466, -0.94987408473, 0.04301579904,
    -1.22990982932, -1.58331425741, 0.44168604067, -0.6760489568,
    -0.46693766835, 0.44808442677, 0.21284605922, 0.95812048395,
    -1.61239613437, 0.47864210992, -0.55602039265, -0.66557330775,
    0.37390654428, 0.129460579,
])
START_LEGS = np.array([-1.09153403, 2.8120402, -.9014223])
INSERTED_LEGS = np.array([-1.10591768, 2.90193021, -.92692272])
HORIZONTAL_PAIR = np.array([0, .030, 0])


class ElbowPlanner(CartesianPlanner):
    def __init__(self, urdf, package):
        super().__init__(urdf, package)
        self.endseed = endseed
        self.elbow_ids = [self.model.joint('Joint4_' + side).id for side in ('R', 'L')]
        self.elbow_indices = [NAMES.index('Joint4_' + side) for side in ('R', 'L')]
        self.arm_bodies = [
            [self.model.body(f'Link{k}_{side}').id for k in (2, 4, 7)]
            for side in ('R', 'L')
        ]

    def forearm_residuals(self, bodies, weight):
        """Drive the forearm toward horizontal and upper arm–forearm angle toward 90°."""
        shoulder, elbow, wrist = self.d.xpos[bodies]
        forearm, upper = wrist - elbow, shoulder - elbow
        forearm_length, upper_length = np.linalg.norm(forearm), np.linalg.norm(upper)
        v, u = forearm / forearm_length, upper / upper_length
        body_jacs = []
        for body in bodies:
            jac = np.empty((3, self.model.nv))
            mj.mj_jacBody(self.model, self.d, jac, None, body)
            body_jacs.append(jac[:, self.vi])
        dv, du = body_jacs[2] - body_jacs[1], body_jacs[0] - body_jacs[1]
        cosine = u @ v
        residuals = [[.15 * weight * v[2]], [.10 * weight * cosine]]
        rows = [
            .15 * weight * (dv[2] - v[2] * (v @ dv)) / forearm_length,
            .10 * weight * ((v - cosine*u) @ du / upper_length + (u - cosine*v) @ dv / forearm_length),
        ]
        return residuals, rows

    def solve_point(self, seed, position, pitch, flex, legs, level, guide):
        """Choose an elbow-led redundancy posture, then reproject the two TCPs."""
        rotation = Rotation.from_rotvec([0, pitch, 0]).as_matrix()
        identity = np.eye(len(NAMES))
        cache = {}
        self.locked_legs = legs

        def evaluate(q):
            if 'q' in cache and np.array_equal(q, cache['q']):
                return cache['residual'], cache['jac']
            points = self.forward(q)
            residuals, rows, point_jacs = [], [], []
            for side, site in enumerate(self.sites):
                error = Rotation.from_matrix(self.d.site_xmat[site].reshape(3, 3) @ rotation.T).as_rotvec()
                jp = np.zeros((3, self.model.nv))
                jr = np.zeros_like(jp)
                mj.mj_jacSite(self.model, self.d, jp, jr, site)
                point_jacs.append(jp[:, self.vi])
                residuals.append(error)
                rows.append(so3_jinv(error) @ jr[:, self.vi])
                # Align the world-space elbow hinge with the common roll pitch axis.
                axis = self.d.xaxis[self.elbow_ids[side]].copy()
                bodies = self.arm_bodies[side]
                mj.mj_jacBody(self.model, self.d, None, jr, bodies[1])
                residuals.append(.08 * (axis - [0, 1, 0]))
                rows.append(.08 * np.cross(jr[:, self.vi].T, axis).T)
                if level:
                    r, j = self.forearm_residuals(bodies, level)
                    residuals.extend(r)
                    rows.extend(j)
                joint = self.elbow_indices[side]
                residuals.append([.05 * (q[joint] - flex)])
                rows.append(.05 * identity[joint:joint + 1])
            residuals.extend([4 * (points.mean(axis=0) - position), 8 * (points[1] - points[0] - HORIZONTAL_PAIR)])
            rows.extend([4 * (point_jacs[0] + point_jacs[1]) / 2, 8 * (point_jacs[1] - point_jacs[0])])
            residuals.append(.002 * (q - guide))
            rows.append(.002 * identity)
            clearance, jac = self.clearance.residuals(self.d)
            residuals.append(clearance)
            rows.append(jac)
            com_jac = np.empty((3, self.model.nv))
            mj.mj_jacSubtreeCom(self.model, self.d, com_jac, self.base)
            forward_com = self.d.subtree_com[self.base, 0] - .19
            residuals.append([2 * max(0, forward_com)])
            rows.append(2 * com_jac[0, self.vi] if forward_com > 0 else np.zeros(len(q)))
            cache.update(q=q.copy(), residual=np.concatenate(residuals), jac=np.vstack(rows))
            return cache['residual'], cache['jac']

        shape = self.bounded_step(evaluate, seed, 90)
        return self.solve_cartesian(position, pitch, shape, shape, tracking=.001)

    def plan(self, x, endpoint, output_dir):
        grip = np.array([x, 0, FLOOR_Z + .170 - .065])
        lifted = grip + [0, 0, .30]
        times = np.arange(201) * .2
        lift_index = 70
        coarse = np.empty((len(times), len(NAMES)))
        legs = LIFT_SEED[:3]
        coarse[lift_index] = self.solve_point(LIFT_SEED, lifted, np.pi/2, -.31, legs, 0, LIFT_SEED)
        terminal = self.solve_point(endseed, endpoint, 0, -1.65, legs, 1, endseed)
        # Grow both branches from the same lift posture to avoid a leg jump at t=14.
        for k in range(lift_index + 1, len(times)):
            f = smooth((times[k] - 14) / 25)
            p = (1-f)*lifted + f*endpoint
            guide = (1-f)*LIFT_SEED + f*terminal
            coarse[k] = self.solve_point(coarse[k-1], p, (1-f)*np.pi/2, -.31-1.34*f, legs, f*f, guide)
        for k in range(lift_index - 1, -1, -1):
            t = times[k]
            f, g = smooth((t-4)/10), smooth(t/4)
            if t < 4:
                p = grip + [0, 0, .065*(1-g)]
                support = (1-g)*START_LEGS + g*INSERTED_LEGS
            else:
                p = (1-f)*grip + f*lifted
                support = (1-f)*INSERTED_LEGS + f*legs
            guide = (1-f)*lowseed + f*LIFT_SEED
            coarse[k] = self.solve_point(coarse[k+1], p, np.pi/2, -.31, support, 0, guide)

        # Filter only the redundancy guide, then project back to the full Cartesian task.
        fine_times = np.arange(401) * .1
        interpolated = CubicSpline(times, coarse, bc_type='clamped')(fine_times)
        guides = gaussian_filter1d(interpolated, .65/.1, axis=0, mode='nearest')
        projected = []
        for t, knot, guide in zip(fine_times, interpolated, guides):
            self.locked_legs = knot[:3] if t <= 14 else legs
            p, pitch, _ = self.target(t, x, FLOOR_Z, .30, endpoint, .170, .065)
            projected.append(self.solve_cartesian(p, pitch, guide, guide, tracking=.001))
        self.export_knots(fine_times, projected, x, endpoint, output_dir)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, required=True, help='Calibrated GX12-02 roll-tool URDF.')
    parser.add_argument('--description-dir', type=Path, help='Model package root containing meshes/.')
    parser.add_argument('--output-dir', type=Path, required=True, help='Output directory for CSV and motion.json.')
    parser.add_argument('--x', type=float, default=.72, help='Initial midpoint X in base_link (m).')
    parser.add_argument('--end-x', type=float, default=1.10, help='Terminal midpoint X in base_link (m).')
    parser.add_argument('--end-z', type=float, default=.84, help='Terminal midpoint Z in base_link (m).')
    args = parser.parse_args()
    if not np.isfinite([args.x, args.end_x, args.end_z]).all():
        parser.error('Coordinates must be finite.')
    urdf = args.urdf.expanduser().resolve()
    if not urdf.is_file():
        parser.error(f'URDF does not exist: {urdf}')
    package = (args.description_dir or urdf.parent.parent).expanduser().resolve()
    if not (package / 'meshes').is_dir():
        parser.error(f'Missing meshes/ under {package}; specify --description-dir.')
    args.output_dir.mkdir(parents=True, exist_ok=True)
    ElbowPlanner(urdf, package).plan(args.x, np.array([args.end_x, 0., args.end_z]), args.output_dir)


if __name__ == '__main__':
    main()
