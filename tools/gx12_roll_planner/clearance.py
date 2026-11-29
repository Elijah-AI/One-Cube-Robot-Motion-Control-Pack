"""Signed distance and analytic joint derivatives for torso and upper-arm clearance."""
import coal
import mujoco
import numpy as np
import pinocchio as pin
import xml.etree.ElementTree as ET
from scipy.spatial import ConvexHull

class Clearance:
    margin = 0.01

    def __init__(self, model, columns, urdf, package):
        self.model = model
        self.columns = columns
        tree = ET.parse(urdf)
        for node in tree.findall('.//mesh'):
            uri = node.get('filename')
            if uri.startswith('package://onecube_robot_description/'):
                node.set('filename', str(package / uri.split('/', 3)[3]))
        xml = ET.tostring(tree.getroot(), encoding='unicode')
        pm = pin.buildModelFromXML(xml)
        geom = pin.buildGeomFromUrdfString(pm, xml, pin.GeometryType.COLLISION)
        (pd, gd) = (pm.createData(), geom.createData())
        pin.framesForwardKinematics(pm, pd, pin.neutral(pm))
        pin.updateGeometryPlacements(pm, pd, geom, gd)
        bodies = ['body_link'] + [f'Link{i}_{s}' for s in ('R', 'L') for i in range(2, 6)]
        self.parts = {}
        for body in bodies:
            idx = geom.getGeometryId(body + '_0')
            obj = geom.geometryObjects[idx]
            mesh = obj.geometry
            vertices = np.unique(np.array(mesh.vertices()), axis=0)
            hull = ConvexHull(vertices)
            points = coal.StdVec_Vec3s()
            faces = coal.StdVec_Triangle()
            for v in vertices[hull.vertices]:
                points.append(v)
            index = {old: new for (new, old) in enumerate(hull.vertices)}
            for ((i, j, k), eq) in zip(hull.simplices, hull.equations):
                if np.dot(np.cross(vertices[j] - vertices[i], vertices[k] - vertices[i]), eq[:3]) < 0:
                    (j, k) = (k, j)
                faces.append(coal.Triangle(index[i], index[j], index[k]))
            convex = coal.Convex(points, faces)
            pose = pd.oMf[pm.getFrameId(body)].inverse() * gd.oMg[idx]
            self.parts[body] = (model.body(body).id, convex, pose.rotation.copy(), pose.translation.copy())
        self.pairs = [('body_link', n) for n in bodies[1:]]
        self.request = coal.DistanceRequest()
        self.request.enable_signed_distance = True

    def residuals(self, data):
        tf = {}
        for (name, (idx, shape, R, x)) in self.parts.items():
            rot = data.xmat[idx].reshape(3, 3)
            tf[name] = coal.Transform3s(rot @ R, rot @ x + data.xpos[idx])
        residual = []
        jac = np.zeros((len(self.pairs), len(self.columns)))
        for (k, (a, b)) in enumerate(self.pairs):
            (ai, ag, *_) = self.parts[a]
            (bi, bg, *_) = self.parts[b]
            result = coal.DistanceResult()
            dist = coal.distance(ag, tf[a], bg, tf[b], self.request, result)
            residual.append(2 * min(0, dist - self.margin))
            if dist >= self.margin:
                continue
            (p1, p2) = (result.getNearestPoint1(), result.getNearestPoint2())
            normal = result.normal
            ja = np.zeros((3, self.model.nv))
            jb = np.zeros_like(ja)
            mujoco.mj_jac(self.model, data, ja, None, p1, ai)
            mujoco.mj_jac(self.model, data, jb, None, p2, bi)
            jac[k] = 2 * (normal @ (jb - ja))[self.columns]
        return (residual, jac)
