"""Frozen, order-invariant contact-field research prototype."""
from pathlib import Path
import json
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.distance import cdist,pdist,squareform
from scipy.cluster.vq import kmeans2
K=200;ALPHA=.1;SEED=404;MIN_CLUSTER=10;MIN_SEPARATION=20.
MAX_ITER=10;MAX_HALVINGS=20
VERSION='v2_canonical_farthest_pair'

def radial(squared_distance, width, kernel):
    t = squared_distance / width ** 2
    if kernel == 'gaussian':
        return np.exp(-0.5 * t)
    if kernel == 'laplace':
        return np.exp(-np.sqrt(np.maximum(t, 0.0)))
    if kernel == 'imq':
        return 1.0 / np.sqrt(1.0 + t)
    if kernel == 'thinplate':
        return 0.5 * t * np.log(np.maximum(t, 1e-30))
    raise ValueError(kernel)

class KernelHeightField:

    def __init__(self, centers, width, coef, kernel):
        self.centers = centers
        self.width = float(width)
        self.coef = coef
        self.kernel = str(kernel)

    @classmethod
    def load(cls, path):
        a = np.load(path)
        return cls(a['centers'], a['width'], a['coef'], str(a['kernel']))

    def predict(self, x, return_gradient=False):
        squared = cdist(x, self.centers, 'sqeuclidean')
        k = radial(squared, self.width, self.kernel)
        y = self.coef[0] + x @ self.coef[1:6] + k @ self.coef[6:]
        if not return_gradient:
            return y
        t = squared / self.width ** 2
        if self.kernel == 'gaussian':
            factor = -k / self.width ** 2
        elif self.kernel == 'laplace':
            factor = -k / (self.width * np.maximum(np.sqrt(squared), 1e-15))
        elif self.kernel == 'imq':
            factor = -k ** 3 / self.width ** 2
        else:
            factor = (np.log(np.maximum(t, 1e-30)) + 1.0) / self.width ** 2
        weighted = factor * self.coef[6:][None, :]
        gradient = self.coef[None, 1:6] + weighted.sum(axis=1)[:, None] * x - weighted @ self.centers
        return (y, gradient)

def fit_plane(x, y, gradient, query):
    P = np.c_[np.ones(len(x)), x - query]
    A = P.T @ P
    b = P.T @ y
    A[1:, 1:] += ALPHA * len(x) * np.eye(5)
    b[1:] += ALPHA * gradient.sum(0)
    return np.linalg.solve(A, b)

class LocalTwoSheetField:

    def __init__(self, x, y, normal, usable, feature_scale=None, reference_pose=None, source='unspecified', knn_neighbors=K):
        self.knn_neighbors = int(knn_neighbors)
        assert self.knn_neighbors >= 1
        self.x = np.asarray(x, float)
        self.y = np.asarray(y, float)
        self.normal = np.asarray(normal, float).copy()
        self.usable = np.asarray(usable, bool)
        assert self.x.shape == (len(self.y), 5) and self.normal.shape == (len(self.y), 6)
        assert len(self.x) >= self.knn_neighbors and np.isfinite(self.x).all() and np.isfinite(self.y).all()
        assert np.isfinite(self.normal[self.usable]).all() and np.all(abs(self.normal[self.usable, 2]) >= 0.1)
        self.normal *= np.where(self.normal[:, 2] < 0, -1.0, 1.0)[:, None]
        self.gradient = np.zeros_like(self.x)
        self.gradient[self.usable] = -self.normal[self.usable][:, [0, 1, 3, 4, 5]] / self.normal[self.usable, 2, None]
        self.tree = cKDTree(self.x)
        self.feature_scale = feature_scale
        self.reference_pose = reference_pose
        self.source = source

    @classmethod
    def load(cls, path, knn_neighbors=None):
        with np.load(path, allow_pickle=False) as d:
            assert float(d['alpha']) == ALPHA and int(d['seed']) == SEED
            assert int(d['min_cluster']) == MIN_CLUSTER and float(d['min_separation']) == MIN_SEPARATION
            stored_k = int(d['K'])
            query_k = stored_k if knn_neighbors is None else int(knn_neighbors)
            obj = cls(d['x'], d['height'], d['normal'], d['usable'], d['feature_scale'], d['reference_pose'], str(d['source']), knn_neighbors=query_k)
            obj.stored_query_k = stored_k
            return obj

    def save(self, path):
        np.savez_compressed(path, x=self.x, height=self.y, normal=self.normal, usable=self.usable, feature_scale=self.feature_scale, reference_pose=self.reference_pose, source=self.source, K=self.knn_neighbors, alpha=ALPHA, seed=SEED, min_cluster=MIN_CLUSTER, min_separation=MIN_SEPARATION, coordinates='standardized local SE3 log; x=axes0,1,3,4,5 and height=axis2', model_scope='Full offline known contact data only; no online poses or truth')

def evaluate_fixed_planes(query_result, new_x, mode='max'):
    """Evaluate previously queried/frozen planes at the matching trial points.

    This does not rebuild neighbours/clusters. Returns height[M],slope[M,5],
    valid[M]. The max subgradient selects the first largest valid sheet at a
    tie; exact sheet intersections are nonsmooth and no unique derivative is
    asserted. mode='single' exposes the matched local-linear baseline.
    """
    new_x = np.atleast_2d(np.asarray(new_x, float))
    assert new_x.shape == query_result['center'].shape
    dx = new_x - query_result['center']
    if mode == 'single':
        h = query_result['single_offset'] + np.einsum('ni,ni->n', query_result['single_slope'], dx)
        return (h, query_result['single_slope'].copy(), query_result['single_valid'].copy())
    assert mode == 'max'
    prediction = query_result['offset'] + np.einsum('nsi,ni->ns', query_result['slope'], dx)
    prediction = np.where(query_result['valid'], prediction, -np.inf)
    active = prediction.argmax(1)
    valid = query_result['valid'].any(1)
    rows = np.arange(len(new_x))
    h = prediction[rows, active]
    slope = query_result['slope'][rows, active].copy()
    h[~valid] = np.nan
    slope[~valid] = np.nan
    return (h, slope, valid)

def fit_single_all(x, y, gradient, query):
    P = np.c_[np.ones(len(x)), x - query]
    beta = ALPHA * len(x) / len(gradient)
    A = P.T @ P
    b = P.T @ y
    A[1:, 1:] += beta * len(gradient) * np.eye(5)
    b[1:] += beta * gradient.sum(0)
    return np.linalg.solve(A, b)

def max_loss(coef, P, y, gradient, cluster, beta):
    values = P @ coef.T
    active = np.argmax(values, axis=1)
    position = float(np.sum((y - values[np.arange(len(y)), active]) ** 2))
    derivative = float(beta * np.sum((coef[cluster, 1:] - gradient) ** 2))
    return (position + derivative, position, derivative, active)

def refine_max_all(initial, x, y, gradient, cluster, query):
    P = np.c_[np.ones(len(x)), x - query]
    beta = ALPHA * len(x) / len(gradient)
    coef = initial.copy()
    (value, pos, deriv, active) = max_loss(coef, P, y, gradient, cluster, beta)
    trace = [dict(iteration=0, actual_max_loss=value, position_loss=pos, derivative_loss=deriv, step_size=0.0, backtracking_halvings=0, inactive_piece_count=int(np.sum(np.bincount(active, minlength=2) == 0)), active0=int(np.sum(active == 0)), active1=int(np.sum(active == 1)), stop_reason='initial')]
    for iteration in range(1, MAX_ITER + 1):
        proposal = coef.copy()
        inactive = 0
        for sheet in range(2):
            ia = active == sheet
            gd = gradient[cluster == sheet]
            assert len(gd) >= 10
            if not ia.any():
                inactive += 1
                proposal[sheet, 0] = coef[sheet, 0]
                proposal[sheet, 1:] = gd.mean(0)
            else:
                A = P[ia].T @ P[ia]
                b = P[ia].T @ y[ia]
                A[1:, 1:] += beta * len(gd) * np.eye(5)
                b[1:] += beta * gd.sum(0)
                proposal[sheet] = np.linalg.solve(A, b)
        accepted = False
        step = 1.0
        halvings = 0
        oldvalue = value
        for halvings in range(MAX_HALVINGS + 1):
            candidate = coef + step * (proposal - coef)
            (newvalue, newpos, newderiv, newactive) = max_loss(candidate, P, y, gradient, cluster, beta)
            if newvalue <= oldvalue:
                accepted = True
                break
            step *= 0.5
        if accepted:
            coef = candidate
            (value, pos, deriv, active) = (newvalue, newpos, newderiv, newactive)
            stop = 'small_decrease' if oldvalue - value <= 1e-12 * max(1.0, abs(oldvalue)) else 'continue'
        else:
            step = 0.0
            stop = 'no_nonincreasing_backtracking_step'
        trace.append(dict(iteration=iteration, actual_max_loss=value, position_loss=pos, derivative_loss=deriv, step_size=step, backtracking_halvings=halvings, inactive_piece_count=inactive, active0=int(np.sum(active == 0)), active1=int(np.sum(active == 1)), stop_reason=stop))
        if stop != 'continue':
            break
    if trace[-1]['stop_reason'] == 'continue':
        trace[-1]['stop_reason'] = 'iteration_budget_reached'
    return (coef, trace)

class StableLocalTwoSheetFieldV2(LocalTwoSheetField):

    @classmethod
    def from_original(cls, path):
        with np.load(path, allow_pickle=False) as data:
            assert str(data['algorithm_version']) == 'v2_all_positions'
            assert int(data['max_iterations']) == MAX_ITER
            assert int(data['max_halvings']) == MAX_HALVINGS
        return super().load(path)

    @classmethod
    def load(cls, path, knn_neighbors=None):
        with np.load(path, allow_pickle=False) as data:
            assert str(data['algorithm_version']) == VERSION
            assert int(data['max_iterations']) == MAX_ITER
            assert int(data['max_halvings']) == MAX_HALVINGS
        return super().load(path, knn_neighbors=knn_neighbors)

    def save(self, path):
        super().save(path)
        with np.load(path, allow_pickle=False) as source:
            data = {key: source[key] for key in source.files}
        data.update(algorithm_version=VERSION, max_iterations=MAX_ITER, max_halvings=MAX_HALVINGS, initializer='Numerical lexsort normal6,x5,height,usable; farthest unit-normal pair; canonical tie order; Lloyd30', objective='Unchanged V2 allK-neighbor height max loss + .1*N/Neligible fixed-cluster gradient loss')
        np.savez_compressed(path, **data)

    def canonical_order(self, ids):
        n = np.nan_to_num(self.normal[ids], nan=0.0, posinf=np.inf, neginf=-np.inf)
        keys = np.c_[n, self.x[ids], self.y[ids], self.usable[ids].astype(float)]
        return np.lexsort(tuple((keys[:, j] for j in range(keys.shape[1] - 1, -1, -1))))

    def query(self, query_x, return_neighbors=False, return_history=False):
        centers = np.atleast_2d(np.asarray(query_x, float))
        assert centers.shape[1] == 5 and np.isfinite(centers).all()
        (distances, neighbors) = self.tree.query(centers, k=self.knn_neighbors)
        return self.query_members(centers, neighbors, distances, return_neighbors=return_neighbors, return_history=return_history)

    def query_members(self, query_x, neighbors, distances, return_neighbors=False, return_history=False):
        """Fit supplied K-neighbor member sets; exposed for order-invariance auditing.

        Neighbor indices/labels are returned in the supplied order, even though
        the numerical calculation uses canonical order. Distances remain paired
        with their original members. Radius uses max, never the last row.
        """
        centers = np.atleast_2d(np.asarray(query_x, float))
        neighbors = np.asarray(neighbors, int)
        distances = np.asarray(distances, float)
        N = len(centers)
        assert centers.shape == (N, 5) and np.isfinite(centers).all()
        assert neighbors.shape == distances.shape == (N, self.knn_neighbors)
        out = dict(center=centers.copy(), offset=np.full((N, 2), np.nan), slope=np.full((N, 2, 5), np.nan), valid=np.zeros((N, 2), bool), single_offset=np.full(N, np.nan), single_slope=np.full((N, 5), np.nan), single_valid=np.zeros(N, bool), two_sheet_used=np.zeros(N, bool), eligible_count=np.zeros(N, int), cluster_count=np.zeros((N, 2), int), direction_separation_deg=np.full(N, np.nan), neighborhood_radius=distances.max(1), fallback_reason=np.full(N, '', dtype='<U32'), objective_initial=np.full(N, np.nan), objective_final=np.full(N, np.nan), update_count=np.zeros(N, int), objective_max_step_increase=np.full(N, np.nan), inactive_piece_updates=np.zeros(N, int))
        if return_neighbors:
            out.update(neighbor_indices=neighbors.copy(), neighbor_distances=distances.copy(), neighbor_cluster_labels=np.full((N, self.knn_neighbors), -2, int))
        if return_history:
            out['refinement_history'] = [None] * N
        for (row, (xq, original_ids)) in enumerate(zip(centers, neighbors)):
            order = self.canonical_order(original_ids)
            ids = original_ids[order]
            eligible = self.usable[ids]
            eids = ids[eligible]
            num = len(eids)
            out['eligible_count'][row] = num
            if not num:
                out['fallback_reason'][row] = 'no_eligible'
                continue
            (x, y, g, n) = (self.x[eids], self.y[eids], self.gradient[eids], self.normal[eids])
            assert np.max(abs(np.linalg.norm(n, axis=1) - 1.0)) < 1e-09
            labels = np.full(num, -1, int)
            reason = ''
            if num < 2 * MIN_CLUSTER:
                reason = 'fewer_than20_eligible'
            else:
                dist2 = squareform(pdist(n, metric='sqeuclidean'))
                (ii, jj) = np.triu_indices(num, 1)
                farthest = int(np.argmax(dist2[ii, jj]))
                initial = n[[ii[farthest], jj[farthest]]].copy()
                (means, labels) = kmeans2(n, initial, iter=30, minit='matrix', missing='raise')
                sizes = np.bincount(labels, minlength=2)
                out['cluster_count'][row] = sizes
                means /= np.linalg.norm(means, axis=1)[:, None]
                sep = float(np.rad2deg(np.arccos(np.clip(means[0] @ means[1], -1.0, 1.0))))
                out['direction_separation_deg'][row] = sep
                if sizes.min() < MIN_CLUSTER:
                    reason = 'cluster_size_lt10'
                elif sep < MIN_SEPARATION:
                    reason = 'separation_lt20deg'
            single = fit_single_all(self.x[ids], self.y[ids], g, xq)
            out['single_valid'][row] = True
            (out['single_offset'][row], out['single_slope'][row]) = (single[0], single[1:])
            if not reason:
                initial = np.stack([fit_plane(x[labels == j], y[labels == j], g[labels == j], xq) for j in range(2)])
                (pair, trace) = refine_max_all(initial, self.x[ids], self.y[ids], g, labels, xq)
                values = np.array([step['actual_max_loss'] for step in trace])
                increase = float(np.diff(values).max()) if len(values) > 1 else 0.0
                assert increase <= 0.0
                (out['objective_initial'][row], out['objective_final'][row]) = (values[0], values[-1])
                out['objective_max_step_increase'][row] = increase
                out['update_count'][row] = len(trace) - 1
                out['inactive_piece_updates'][row] = sum((t['inactive_piece_count'] for t in trace[1:]))
                if return_history:
                    out['refinement_history'][row] = trace
            else:
                pair = np.stack([single, single])
            (out['offset'][row], out['slope'][row]) = (pair[:, 0], pair[:, 1:])
            out['valid'][row] = [True, not bool(reason)]
            out['two_sheet_used'][row] = not bool(reason)
            out['fallback_reason'][row] = reason or 'none'
            if return_neighbors:
                canonical_labels = np.full(self.knn_neighbors, -2, int)
                canonical_labels[eligible] = labels
                out['neighbor_cluster_labels'][row, order] = canonical_labels
        return out

class ContactField:
    """Load frozen field data for one domain. Inputs must share its SE3 chart."""

    def __init__(self, model_directory, knn_neighbors=None):
        directory = Path(model_directory)
        self.local = StableLocalTwoSheetFieldV2.load(directory / 'local_field.npz', knn_neighbors=knn_neighbors)
        self.base = KernelHeightField.load(directory / 'smooth_field.npz')
        metadata = json.loads((directory / 'calibration.json').read_text())
        self.weight = float(metadata['lambda_value'])
        if not 0 <= self.weight <= 1:
            raise ValueError('Convex blend weight required')
        self.feature_scale = self.local.feature_scale
        self.reference_pose = self.local.reference_pose

    def query(self, x):
        return self.local.query(x)

    def evaluate_fixed(self, local, x, mode='max'):
        (h0, g0) = self.base.predict(x, True)
        if mode == 'base':
            return (h0, g0, np.isfinite(h0) & np.isfinite(g0).all(1))
        (h1, g1, valid) = evaluate_fixed_planes(local, x, mode)
        weight = np.where(valid, self.weight, 0.0)
        h1 = np.where(valid, h1, h0)
        g1 = np.where(valid[:, None], g1, g0)
        h = (1 - weight) * h0 + weight * h1
        g = (1 - weight[:, None]) * g0 + weight[:, None] * g1
        return (h, g, np.isfinite(h) & np.isfinite(g).all(1))
