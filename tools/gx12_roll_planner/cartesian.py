"""Cartesian task, bounded IK and dense FK validation for the symmetric roll planner."""
from pathlib import Path
from tempfile import NamedTemporaryFile
import hashlib
import json
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from scipy.interpolate import CubicSpline
from robot import NAMES, scene, compile_tree
from clearance import Clearance
FLOOR_Z = -0.050000097
TOLERANCES = {'midpoint_mm': 1.0, 'pair_vector_mm': 0.1, 'absolute_orientation_deg': 0.25}

# Nominal redundant postures in NAMES order, radians.
lowseed = np.array([-1.0845296551, 2.7879680881, -0.8904543538, 0.0426892242, -1.2752965975, -1.6721912536,
    0.4802576714, -0.5538003073, -0.516002335, 0.4126428393, -0.258037992, 1.04818879, -1.719453336,
    0.4629413128, -0.3828214034, -0.6262037456, 0.3338938785, 0.517734969])
liftseed = np.array([-1.1502136881, 2.4208205594, -0.8873779311, 0.0365047121, -1.1095041946, -1.5703187658,
    0.4536920661, -0.6858848659, -0.4506357958, 0.4548521961, 0.362612433, 0.8293169804, -1.5890212798,
    0.4742122787, -0.5807061843, -0.6733685269, 0.3829217955, -0.0158295881])
endseed = np.array([-1.1502136881, 2.4208205594, -0.8873779311, -0.1598754814, -1.247098007, -1.7676416024,
    0.7417824918, -1.6222593847, -1.8111357376, 1.0210109161, 0.158018591, 0.3227611099, -0.5359642973,
    0.2626826703, -1.7941902123, -0.2201146295, 0.5021125948, 1.0922119862])

def smooth(a):
    a = np.clip(a, 0, 1)
    return a ** 3 * (10 - 15 * a + 6 * a * a)

def so3_jinv(e):
    a = np.linalg.norm(e)
    h = np.array([[0, -e[2], e[1]], [e[2], 0, -e[0]], [-e[1], e[0], 0]])
    k = 1 / 12 if a < 0.0001 else (1 - 0.5 * a / np.tan(0.5 * a)) / a ** 2
    return np.eye(3) - 0.5 * h + k * h @ h

class CartesianPlanner:
    """One calibrated robot model and the independent state of one planning run."""

    def __init__(self, urdf, package):
        self.model = compile_tree(scene(urdf))
        self.d = mj.MjData(self.model)
        self.joints = [self.model.joint(n).id for n in NAMES]
        self.qi = self.model.jnt_qposadr[self.joints]
        self.vi = self.model.jnt_dofadr[self.joints]
        (self.lo, self.hi) = self.model.jnt_range[self.joints].T.copy()
        self.lo += np.deg2rad(0.6)
        self.hi -= np.deg2rad(0.6)
        self.sites = [self.model.site('tcp_' + s).id for s in ('R', 'L')]
        self.base = self.model.body('base_link').id
        self.clearance = Clearance(self.model, self.vi, urdf, package)
        self.clearance.margin = 0.014
        self.locked_legs = None
        self.urdf_sha256 = hashlib.sha256(urdf.read_bytes()).hexdigest()

    def forward(self, q):
        self.d.qpos[self.qi] = q
        mj.mj_forward(self.model, self.d)
        return self.d.site_xpos[self.sites].copy()

    def elbow(self, side):
        (a, b, c) = [self.d.xpos[self.model.body(f'Link{k}_{side}').id] for k in (2, 4, 7)]
        return np.rad2deg(np.arccos(np.clip((a - b) @ (c - b) / np.linalg.norm(a - b) / np.linalg.norm(c - b), -1,
            1)))

    def target(self, t, x, support_z, lift_m, endpoint, width, insertion):
        grip = np.array([x, 0, support_z + width - insertion])
        lifted = grip + [0, 0, lift_m]
        if t <= 4:
            f = smooth(t / 4)
            return (grip + [0, 0, insertion * (1 - f)], np.pi / 2, lowseed)
        if t <= 14:
            f = smooth((t - 4) / 10)
            return ((1 - f) * grip + f * lifted, np.pi / 2, (1 - f) * lowseed + f * liftseed)
        f = smooth((t - 14) / 25)
        return ((1 - f) * lifted + f * endpoint, (1 - f) * np.pi / 2, (1 - f) * liftseed + f * self.endseed)

    def solve_cartesian(self, p, pitch, guide, seed, tracking=0.0015):
        A = Rotation.from_rotvec([0, pitch, 0]).as_matrix()
        eye = np.eye(len(seed))
        cache = {}

        def evaluate(q):
            if 'q' in cache and np.array_equal(q, cache['q']):
                return (cache['f'], cache['j'])
            pts = self.forward(q)
            jp = []
            rows = []
            residual = []
            for site in self.sites:
                r = Rotation.from_matrix(self.d.site_xmat[site].reshape(3, 3) @ A.T).as_rotvec()
                J = np.zeros((3, self.model.nv))
                W = np.zeros_like(J)
                mj.mj_jacSite(self.model, self.d, J, W, site)
                jp.append(J[:, self.vi])
                residual.append(0.3 * r)
                rows.append(0.3 * so3_jinv(r) @ W[:, self.vi])
            residual.extend([pts.mean(axis=0) - p, 3 * (pts[1] - pts[0] - [0, 0.03, 0])])
            rows.extend([0.5 * (jp[0] + jp[1]), 3 * (jp[1] - jp[0])])
            (f, j) = self.clearance.residuals(self.d)
            residual.extend([f, tracking * (q - guide), 0.0002 * (q - seed)])
            rows.extend([j, tracking * eye, 0.0002 * eye])
            jac = np.zeros((3, self.model.nv))
            mj.mj_jacSubtreeCom(self.model, self.d, jac, self.base)
            # Penalize forward travel of the unloaded robot COM beyond 190 mm.
            cx = self.d.subtree_com[self.base, 0] - 0.19
            residual.append([max(0, cx) * 2])
            rows.append(2 * jac[0, self.vi] if cx > 0 else np.zeros(len(q)))
            cache.update(q=q.copy(), f=np.concatenate(residual), j=np.vstack(rows))
            return (cache['f'], cache['j'])
        return self.bounded_step(evaluate, seed, 150)

    def bounded_step(self, evaluate, seed, max_nfev):
        # Use exactly the original Cartesian fit in the unconstrained case.
        if self.locked_legs is None:
            opt = least_squares(lambda q: evaluate(q)[0], np.clip(seed, self.lo+1e-8, self.hi-1e-8),
                                jac=lambda q:evaluate(q)[1], bounds=(self.lo,self.hi), max_nfev=max_nfev,
                                ftol=1e-10, gtol=1e-9, xtol=1e-10)
            return opt.x
        # Eliminate the fixed support joints from both the state and task Jacobian.
        def expand(upper):
            return np.r_[self.locked_legs, upper]
        opt = least_squares(lambda upper: evaluate(expand(upper))[0], np.clip(seed[3:], self.lo[3:]+1e-8, self.hi[3:]-1e-8),
                            jac=lambda upper: evaluate(expand(upper))[1][:, 3:],
                            bounds=(self.lo[3:], self.hi[3:]), max_nfev=max_nfev, ftol=1e-10, gtol=1e-9, xtol=1e-10)
        return expand(opt.x)

    def generate(self, x, endpoint, output_dir):
        (support_z, lift_m, width, insertion) = (FLOOR_Z, 0.3, 0.17, 0.065)
        times = np.linspace(0, 40, 401)
        qs = []
        seed = lowseed.copy()
        for t in times:
            (p, pitch, guide) = self.target(t, x, support_z, lift_m, endpoint, width, insertion)
            seed = self.solve_symmetric(p, pitch, guide, seed)
            pts = self.forward(seed)
            R_goal = Rotation.from_rotvec([0, pitch, 0]).as_matrix()
            errors = {'midpoint_mm': float(1000 * np.linalg.norm(pts.mean(axis=0) - p)),
                'pair_vector_mm': float(1000 * np.linalg.norm(pts[1] - pts[0] - [0, 0.03, 0])),
                'absolute_orientation_deg': max((np.rad2deg(Rotation.from_matrix(self.d.site_xmat[site].reshape(3,
                3) @ R_goal.T).magnitude()) for site in self.sites))}
            if any((not np.isfinite(v) or v > TOLERANCES[k] for (k, v) in errors.items())):
                output_dir.mkdir(parents=True, exist_ok=True)
                report = output_dir / 'failed_kinematics.json'
                report.write_text(json.dumps(dict(t_s=t, kinematic_pass=False, kinematic_errors=errors,
                    kinematic_tolerances=TOLERANCES), indent=2) + '\n')
                raise SystemExit('IK could not reach the requested target at ' + str(t) + ' s. See ' + str(report))
            qs.append(seed.copy())
            if int(t * 10) % 50 == 0:
                err = np.linalg.norm(self.forward(seed).mean(axis=0) - p) * 1000
                print('knot', t, 'error mm', err, flush=True)
        # Validate Cartesian errors again after timed spline interpolation.
        self.export_knots(times, np.array(qs), x, endpoint, output_dir)

    def export_knots(self, times, qs, x, endpoint, output_dir):
        support_z, lift_m, width, insertion = FLOOR_Z, .30, .17, .065
        all_t = np.arange(10001) * 0.004
        dense_q = CubicSpline(times, np.array(qs), bc_type='clamped')(all_t)
        out = np.column_stack((all_t, dense_q))
        vals = []
        for (t, q) in zip(all_t, dense_q):
            (p, pitch, guide) = self.target(t, x, support_z, lift_m, endpoint, width, insertion)
            pts = self.forward(q)
            delta = pts[1] - pts[0]
            c = pts.mean(axis=0)
            ax = self.d.site_xmat[self.sites[0]].reshape(3, 3)[:, 0]
            Rrel = self.d.site_xmat[self.sites[0]].reshape(3, 3).T @ self.d.site_xmat[self.sites[1]].reshape(3, 3)
            rot_target = Rotation.from_rotvec([0, pitch, 0]).as_matrix()
            orientation_error = max((np.rad2deg(Rotation.from_matrix(self.d.site_xmat[site].reshape(3,
                3) @ rot_target.T).magnitude()) for site in self.sites))
            vals.append([*c, *delta, np.linalg.norm(delta), np.linalg.norm(c - p),
                np.rad2deg(Rotation.from_matrix(Rrel).magnitude()), *ax, self.elbow('L'), self.elbow('R'),
                self.d.subtree_com[self.base, 0], orientation_error])
        vals = np.array(vals)
        idxs = [0, 1000, 3500, 9750, 10000]
        info = dict(phase_s={'insertion': [0, 4], 'lift': [4, 14], 'turn': [14, 39], 'hold': [39, 40]},
            nominal_tcp_x_m=x, ground_z_in_base_m=FLOOR_Z,
            pose_fields='midpoint xyz m; left minus right TCP xyz m; TCP spacing m; midpoint error m; TCP angular mismatch deg; right TCP +X xyz; left and right elbow degrees; robot CoM x m; maximum absolute TCP orientation error deg',
            milestones={str(all_t[i]): vals[i].tolist() for i in idxs}, min_spacing_mm=1000 * min(vals[:, 6]),
            max_spacing_mm=1000 * max(vals[:, 6]), max_dz_mm=1000 * max(abs(vals[:, 5])),
            max_center_error_mm=1000 * max(vals[:, 7]), max_rel_angle_deg=max(vals[:, 8]),
            largest_joint_velocity_rad_s=float(np.max(np.abs(np.diff(dense_q, axis=0))) / 0.004),
            min_margin_URDF_deg=float(np.rad2deg(np.minimum(dense_q - self.model.jnt_range[self.joints, 0],
            self.model.jnt_range[self.joints, 1] - dense_q).min())), samples=len(all_t))
        print(json.dumps(info, indent=1), flush=True)
        info.update(roll_support_z_m=support_z, commanded_lift_m=lift_m, commanded_endpoint_m=endpoint.tolist(),
            knots=len(times), attach_t_s=4, roll_width_m=width, insertion_m=insertion,
            max_abs_orientation_error_deg=float(max(vals[:, 15])))
        output_dir.mkdir(parents=True, exist_ok=True)
        errors = {'midpoint_mm': info['max_center_error_mm'], 'pair_vector_mm': float(np.linalg.norm(vals[:,
            3:6] - [0, 0.03, 0], axis=1).max() * 1000),
            'absolute_orientation_deg': info['max_abs_orientation_error_deg']}
        tolerances = TOLERANCES
        fails = [k for k in errors if not np.isfinite(errors[k]) or errors[k] > tolerances[k]]
        if info['min_margin_URDF_deg'] < 0:
            fails.append('joint_limits')
        info.update(kinematic_pass=not fails, kinematic_errors=errors, kinematic_tolerances=tolerances)
        if fails:
            report = output_dir / 'failed_kinematics.json'
            report.write_text(json.dumps(dict(info, violations=fails), indent=2) + '\n')
            raise SystemExit('Kinematic targets failed: ' + ', '.join(fails) + '. See ' + str(report))
        info.update(urdf_sha256=self.urdf_sha256, output_kind='offline_kinematics',
            loaded_hardware_acceptance='not_established', payload_collision_check='not_run_here')
        with NamedTemporaryFile(mode='w', dir=output_dir, delete=False) as tmp:
            np.savetxt(tmp, out, delimiter=',', header=','.join(['t'] + NAMES), comments='', fmt='%.11f')
        Path(tmp.name).replace(output_dir / 'trajectory.csv')
        (output_dir / 'motion.json').write_text(json.dumps(info, indent=2) + '\n')
