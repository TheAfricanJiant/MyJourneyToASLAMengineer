"""Graph SLAM: find the poses (and landmarks) that fit all links best. Sheet 10, in Python.

It is the Gauss-Newton of step 11. New: H is huge but almost empty, so it is stored as a sparse matrix.
All links are handled at once with numpy ("k" below is the number of the link), so there is no loop.
"""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

from my_robot.geometry import normalize_angle


def rotations(angles):
    c, s = np.cos(angles), np.sin(angles)
    return np.array([[c, -s], [s, c]]).transpose(2, 0, 1), np.array([[-s, -c], [c, -s]]).transpose(2, 0, 1)


def pose_pose(x1, x2, z):
    """Error and Jacobians of links between two poses. All inputs are k x 3."""
    R, dR = rotations(x1[:, 2])
    Rz, _ = rotations(z[:, 2])
    d = x2[:, :2] - x1[:, :2]
    Rz_R = np.einsum('kba,kcb->kac', Rz, R)  # Rz^T R^T
    e = np.zeros((len(z), 3))
    e[:, :2] = np.einsum('kab,kb->ka', Rz_R, d) - np.einsum('kba,kb->ka', Rz, z[:, :2])
    e[:, 2] = normalize_angle(x2[:, 2] - x1[:, 2] - z[:, 2])
    A, B = np.zeros((len(z), 3, 3)), np.zeros((len(z), 3, 3))
    A[:, :2, :2], A[:, 2, 2] = -Rz_R, -1
    A[:, :2, 2] = np.einsum('kba,kcb,kc->ka', Rz, dR, d)
    B[:, :2, :2], B[:, 2, 2] = Rz_R, 1
    return e, A, B


def pose_landmark(x, l, z):
    """Error and Jacobians of links from a pose to a landmark."""
    R, dR = rotations(x[:, 2])
    d = l - x[:, :2]
    e = np.einsum('kba,kb->ka', R, d) - z
    A = np.zeros((len(z), 2, 3))
    A[:, :, :2] = -R.transpose(0, 2, 1)
    A[:, :, 2] = np.einsum('kba,kb->ka', dR, d)
    return e, A, R.transpose(0, 2, 1)


class Links:
    """Many links of the same kind. i, j: where the two ends start in the state vector."""

    def __init__(self, function, i, j, z, omega, robust=None):
        self.function, self.i, self.j = function, np.array(i, int), np.array(j, int)
        self.z, self.omega = np.array(z, float), np.array(omega, float)
        self.robust = np.zeros(len(self.i), bool) if robust is None else np.array(robust, bool)

    def linearize(self, x):
        n2 = self.z.shape[1]  # 3 for a pose, 2 for a landmark
        at_i, at_j = self.i[:, None] + np.arange(3), self.j[:, None] + np.arange(n2)
        e, A, B = self.function(x[at_i], x[at_j], self.z)
        chi2 = np.einsum('ka,kab,kb->k', e, self.omega, e)
        return e, A, B, at_i, at_j, chi2


def optimize(x, groups, iterations=50, small=1e-4, phi=None):
    """x: all poses and landmarks in one long vector. groups: list of Links.

    phi: robust links with an error much bigger than this are trusted less (lecture 18).
    Returns the new x and the total error after every iteration.
    """
    x, history = np.array(x, float), []
    for _ in range(iterations):
        rows, columns, values, b, total = [], [], [], np.zeros(len(x)), 0.0
        for g in groups:
            e, A, B, at_i, at_j, chi2 = g.linearize(x)
            total += chi2.sum()
            s = np.ones(len(e))
            if phi is not None:
                s[g.robust] = np.minimum(1, 2 * phi / (phi + chi2[g.robust]))
            omega = g.omega * (s ** 2)[:, None, None]
            for J1, at1 in ((A, at_i), (B, at_j)):
                np.add.at(b, at1, np.einsum('kab,kac,kc->kb', J1, omega, e))          # b += J^T Omega e
                for J2, at2 in ((A, at_i), (B, at_j)):
                    block = np.einsum('kab,kac,kcd->kbd', J1, omega, J2)              # H += J^T Omega J
                    rows.append(np.repeat(at1, at2.shape[1], axis=1).ravel())
                    columns.append(np.tile(at2, at1.shape[1]).ravel())
                    values.append(block.ravel())
        history.append(total)
        first = np.arange(3)  # the first pose must stay where it is
        rows, columns, values = rows + [first], columns + [first], values + [np.full(3, 1e6)]
        H = coo_matrix((np.concatenate(values), (np.concatenate(rows), np.concatenate(columns)))).tocsc()
        dx = spsolve(H, -b)
        x += dx
        if np.abs(dx).max() < small:
            break
    history.append(sum(g.linearize(x)[-1].sum() for g in groups))
    return x, history
