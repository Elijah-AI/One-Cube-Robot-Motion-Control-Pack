"""Generate an offline symmetric 18-joint trajectory for the calibrated GX12-02 roll grippers."""
import argparse
from pathlib import Path
import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from cartesian import CartesianPlanner, endseed, so3_jinv

class SymmetricPlanner(CartesianPlanner):

    def __init__(self, urdf, package):
        super().__init__(urdf, package)
        self.side_ids = [[self.model.body(f'Link{k}_{side}').id for k in (2, 4, 7)] for side in ('R', 'L')]
        self.identity = np.eye(len(self.qi))

    def landmarks(self, ids):
        xyz = self.d.xpos[ids].copy()
        J = []
        for bid in ids:
            j = np.zeros((3, self.model.nv))
            mj.mj_jacBody(self.model, self.d, j, None, bid)
            J.append(j[:, self.vi])
        return (xyz, np.array(J))

    def shape(self, p, pitch, guide, seed, level):
        goal = Rotation.from_rotvec([0, pitch, 0]).as_matrix()
        cache = {}

        def evaluate(q):
            if 'q' in cache and np.array_equal(q, cache['q']):
                return (cache['f'], cache['j'])
            pts = self.forward(q)
            jp = []
            rows = []
            res = []
            for site in self.sites:
                r = Rotation.from_matrix(self.d.site_xmat[site].reshape(3, 3) @ goal.T).as_rotvec()
                J = np.zeros((3, self.model.nv))
                W = np.zeros_like(J)
                mj.mj_jacSite(self.model, self.d, J, W, site)
                jp.append(J[:, self.vi])
                res.append(0.6 * r)
                rows.append(0.6 * so3_jinv(r) @ W[:, self.vi])
            midpoint_weights = np.ones(3) * 2
            res.extend([midpoint_weights * (pts.mean(axis=0) - p), 5 * (pts[1] - pts[0] - [0, 0.03, 0])])
            rows.extend([midpoint_weights[:, None] * 0.5 * (jp[0] + jp[1]), 5 * (jp[1] - jp[0])])
            (f, j) = self.clearance.residuals(self.d)
            res.extend([f, 0.001 * (q - guide), 0.00015 * (q - seed)])
            rows.extend([j, 0.001 * self.identity, 0.00015 * self.identity])
            comj = np.zeros((3, self.model.nv))
            mj.mj_jacSubtreeCom(self.model, self.d, comj, self.base)
            cx = self.d.subtree_com[self.base, 0] - 0.19
            res.append([max(0, cx) * 2])
            rows.append(2 * comj[0, self.vi] if cx > 0 else np.zeros(len(q)))
            if level > 0:
                arm = []
                for ids in self.side_ids:
                    ((a, b, w), (A, B, W)) = self.landmarks(ids)
                    u = a - b
                    v = w - b
                    du = A - B
                    dv = W - B
                    lu = np.linalg.norm(u)
                    lv = np.linalg.norm(v)
                    u = u / lu
                    v = v / lv
                    # A level forearm has v[2] == 0; a 90-degree bend has u·v == 0.
                    cosine = u @ v
                    res.extend([[level * 0.09 * v[2]], [level * 0.06 * cosine]])
                    rows.extend([level * 0.09 * (dv[2] - v[2] * (v @ dv)) / lv,
                        level * 0.06 * ((v - cosine * u) @ du / lu + (u - cosine * v) @ dv / lv)])
                    arm.append((b, B))
                (b0, B0) = arm[0]
                (b1, B1) = arm[1]
                mirror = np.array([1, -1, 1])
                res.append(level * 0.12 * (b1 - mirror * b0))
                rows.append(level * 0.12 * (B1 - mirror[:, None] * B0))
            cache.update(q=q.copy(), f=np.concatenate(res), j=np.vstack(rows))
            return (cache['f'], cache['j'])
        opt = least_squares(lambda q: evaluate(q)[0], np.clip(seed, self.lo + 1e-08, self.hi - 1e-08),
            jac=lambda q: evaluate(q)[1], bounds=(self.lo, self.hi), max_nfev=180, ftol=1e-10, gtol=1e-09,
            xtol=1e-10)
        return opt.x

    def solve_symmetric(self, p, pitch, guide, seed):
        # Insert and lift with vertical TCP axes, then phase in elbow shaping.
        progress = np.clip(1 - pitch / (np.pi / 2), 0, 1)
        if progress < 1e-07:
            return self.solve_cartesian(p, pitch, guide, seed)
        shaped = self.shape(p, pitch, guide, seed, progress ** 2)
        # Project the shaped posture back onto the higher-priority TCP constraints.
        return self.solve_cartesian(p, pitch, shaped, shaped, 0.004)

    def plan(self, x, endpoint, output_dir):
        self.endseed = self.shape(endpoint, 0, endseed, endseed, 1)
        self.generate(x, endpoint, output_dir)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, required=True, help='Calibrated GX12-02 roll-tool URDF.')
    parser.add_argument('--description-dir', type=Path,
        help='onecube_robot_description package root containing meshes/ (default: parent of urdf/).')
    parser.add_argument('--output-dir', type=Path, required=True,
        help='Directory for offline trajectory.csv and motion.json.')
    parser.add_argument('--x', type=float, default=0.64, help='Initial midpoint X in base_link (m).')
    parser.add_argument('--end-x', type=float, default=0.8, help='Terminal midpoint X in base_link (m).')
    parser.add_argument('--end-z', type=float, default=0.95, help='Terminal midpoint Z in base_link (m).')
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
    planner = SymmetricPlanner(urdf, package)
    planner.plan(args.x, np.array([args.end_x, 0.0, args.end_z]), args.output_dir)
if __name__ == '__main__':
    main()
