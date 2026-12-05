#!/usr/bin/env python2
"""
Dex-Net 1.0 (ICRA 2016) headless demo, written for the OSRR replication.

1. Load the bundled bar_clamp mesh + SDF and the YuMi gripper.
2. Sample antipodal parallel-jaw grasps (dexnet.grasping.AntipodalGraspSampler).
3. Robust grasp quality under pose / friction uncertainty:
   - probability of force closure P_F (Monte-Carlo, QuasiStaticGraspQualityRV),
     used as the "ground truth" for the bandit;
   - robust Ferrari-Canny (RobustQuasiStaticQualityFunction) for the top grasps.
4. Grasp selection as a Multi-Armed Bandit: each arm is a grasp, each pull is one
   force-closure trial under sampled perturbations (Bernoulli reward). Compared:
   UniformAllocationMean (brute force), ThompsonSampling (independent
   Beta-Bernoulli) and CorrelatedThompsonSampling (Continuous Correlated Beta
   Process, i.e. MAB with correlated rewards, the paper's method).

The public repo contains the CCBP bandit but not the kernel / nearest-neighbour
classes it expects; a squared-exponential kernel on grasp features (center,
axis) and a cKDTree neighbour structure are provided below (they implement the
interface used by dexnet.learning.models.CorrelatedBetaBernoulliModel).
"""
import argparse
import logging
import os
import sys
import time

import numpy as np
import scipy.spatial

from autolab_core import YamlConfig, RigidTransform
from meshpy.obj_file import ObjFile
from meshpy.sdf_file import SdfFile

from dexnet.grasping import (GraspableObject3D, RobotGripper, AntipodalGraspSampler,
                             GraspQualityConfigFactory, GraspQualityFunctionFactory,
                             GraspableObjectPoseGaussianRV, ParallelJawGraspPoseGaussianRV,
                             ParamsGaussianRV, QuasiStaticGraspQualityRV)
from dexnet.learning import (RandomContinuousObjective, UniformAllocationMean, ThompsonSampling,
                             CorrelatedThompsonSampling, MaxIterTerminationCondition)


class GraspArm(object):
    """One bandit arm: a grasp whose pull is a single perturbed force-closure trial."""
    def __init__(self, index, grasp, q_rv):
        self.index = index
        self.grasp = grasp
        self.q_rv = q_rv
        axis = np.array(grasp.axis, dtype=float)
        if axis[np.argmax(np.abs(axis))] < 0:  # jaw axis is sign-ambiguous
            axis = -axis
        self.raw_feature = np.r_[grasp.center, axis]
        self.feature = None
        self.cache = None   # optional pre-drawn outcomes
        self.ptr = 0

    def sample(self, size=1):
        if self.cache is not None:
            v = self.cache[self.ptr % len(self.cache)]
            self.ptr += 1
            return float(v)
        return float(self.q_rv.sample() > 0)


class SquaredExponentialKernel(object):
    """k(x, y) = exp(-||f(x) - f(y)||^2 / (2 s^2)) on scaled grasp features."""
    def __init__(self, sigma=1.0):
        self.sigma = sigma

    def __call__(self, x, y):
        d2 = np.sum((x.feature - y.feature) ** 2)
        return np.exp(-d2 / (2.0 * self.sigma ** 2))

    def error_radius(self, tol):
        # distance beyond which k < tol
        return self.sigma * np.sqrt(-2.0 * np.log(tol))

    def matrix(self, cands):
        F = np.array([c.feature for c in cands])
        D2 = scipy.spatial.distance.cdist(F, F, 'sqeuclidean')
        return np.exp(-D2 / (2.0 * self.sigma ** 2))


class KDTreeNeighbors(object):
    def train(self, cands):
        self.cands = cands
        self.tree = scipy.spatial.cKDTree(np.array([c.feature for c in cands]))

    def within_distance(self, x, dist, return_indices=False):
        idx = self.tree.query_ball_point(x.feature, dist)
        if return_indices:
            return idx, [self.cands[i] for i in idx]
        return [self.cands[i] for i in idx]


def regret_curve(result, true_pf, n_iters):
    best = np.max(true_pf)
    inds = np.array([m.best_pred_ind for m in result.models])
    iters = np.array(result.iters)
    curve = np.empty(n_iters + 1)
    j = 0
    for k in range(n_iters + 1):
        while j + 1 < len(iters) and iters[j + 1] <= k:
            j += 1
        curve[k] = (best - true_pf[inds[j]]) / best
    return curve


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default='/opt/dex-net')
    ap.add_argument('--num_grasps', type=int, default=100)
    ap.add_argument('--gt_samples', type=int, default=300, help='perturbation trials per grasp (true P_F and bandit reward pool)')
    ap.add_argument('--iters', type=int, default=1000, help='bandit pulls per run')
    ap.add_argument('--trials', type=int, default=25)
    ap.add_argument('--kernel_sigma', type=float, default=1.0)
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()

    logging.getLogger().setLevel(logging.WARNING)
    os.chdir(args.root)
    np.random.seed(args.seed)
    cfg = YamlConfig('test/config.yaml')

    # ---- object and grasps -------------------------------------------------
    t0 = time.time()
    mesh = ObjFile('data/test/models/bar_clamp.obj').read()
    sdf = SdfFile('data/test/models/bar_clamp.sdf').read()
    obj = GraspableObject3D(sdf, mesh)
    gripper = RobotGripper.load('yumi_metal_spline', gripper_dir='data/grippers')
    print('[demo] object bar_clamp: %d vertices, %d triangles, SDF %s' %
          (mesh.vertices.shape[0], mesh.triangles.shape[0], str(sdf.dims_)))
    sampler = AntipodalGraspSampler(gripper, cfg)
    grasps = sampler.generate_grasps(obj, target_num_grasps=args.num_grasps)
    print('[demo] antipodal sampler: %d grasps in %.1f s' % (len(grasps), time.time() - t0))
    if len(grasps) < 10:
        print('[demo] RESULT: FAIL (too few grasps)')
        return 1

    # ---- robust force closure (P_F) ground truth ---------------------------
    rfc = dict(cfg['metrics']['robust_ferrari_canny'])
    rfc['quality_method'] = 'force_closure'
    pf_cfg = GraspQualityConfigFactory.create_config(rfc)
    obj_rv = GraspableObjectPoseGaussianRV(obj, RigidTransform(from_frame='obj', to_frame='world'),
                                           pf_cfg.obj_uncertainty)
    params_rv = ParamsGaussianRV(pf_cfg, pf_cfg.params_uncertainty)
    arms = []
    for i, g in enumerate(grasps):
        g_rv = ParallelJawGraspPoseGaussianRV(g, pf_cfg.grasp_uncertainty)
        arms.append(GraspArm(i, g, QuasiStaticGraspQualityRV(g_rv, obj_rv, params_rv, pf_cfg)))

    t0 = time.time()
    outcomes = np.zeros((len(arms), args.gt_samples))
    for a in arms:
        outcomes[a.index] = [a.sample() for _ in range(args.gt_samples)]
    true_pf = outcomes.mean(axis=1)
    t_gt = time.time() - t0
    print('[demo] P_F ground truth: %d grasps x %d perturbation samples in %.1f s (%.2f ms/sample)' %
          (len(arms), args.gt_samples, t_gt, 1e3 * t_gt / outcomes.size))
    order = np.argsort(-true_pf)
    print('[demo] P_F stats: max %.3f  median %.3f  min %.3f  (#P_F>0.5: %d)' %
          (true_pf.max(), np.median(true_pf), true_pf.min(), np.sum(true_pf > 0.5)))

    # ---- robust Ferrari-Canny on top-5 grasps ------------------------------
    rfc_cfg = GraspQualityConfigFactory.create_config(cfg['metrics']['robust_ferrari_canny'])
    rfc_fn = GraspQualityFunctionFactory.create_quality_function(obj, rfc_cfg)
    t0 = time.time()
    for r, i in enumerate(order[:5]):
        res = rfc_fn(grasps[i])
        print('[demo]  top%d grasp %3d center=%s axis=%s  P_F=%.3f  robust_ferrari_canny=%.5f (std %.5f)' %
              (r + 1, i, np.round(grasps[i].center, 4), np.round(grasps[i].axis, 3),
               true_pf[i], res.quality, res.uncertainty))
    print('[demo] robust Ferrari-Canny (%d samples each) took %.1f s' %
          (rfc_cfg.num_quality_samples, time.time() - t0))

    # ---- MAB grasp selection ----------------------------------------------
    scale = np.r_[np.full(3, 0.01), np.full(3, 0.25)]  # 1 cm center, ~15 deg axis
    for a in arms:
        a.feature = a.raw_feature / scale
    # Each arm = the empirical distribution of its real perturbation trials
    # (the same trials that define the true P_F); a pull draws one with replacement.
    pool = args.gt_samples
    pools = outcomes

    methods = ['UniformAllocation', 'ThompsonSampling', 'CorrelatedThompsonSampling']
    curves = dict((m, []) for m in methods)
    for t in range(args.trials):
        for m in methods:
            rng = np.random.RandomState(1000 + t)
            for a in arms:
                a.cache = pools[a.index][rng.randint(0, pool, size=args.iters + 10)]
                a.ptr = 0
            np.random.seed(2000 + t)
            obj_fn = RandomContinuousObjective()
            if m == 'UniformAllocation':
                solver = UniformAllocationMean(obj_fn, arms)
            elif m == 'ThompsonSampling':
                solver = ThompsonSampling(obj_fn, arms)
            else:
                solver = CorrelatedThompsonSampling(obj_fn, arms, KDTreeNeighbors(),
                                                    SquaredExponentialKernel(args.kernel_sigma))
            res = solver.solve(termination_condition=MaxIterTerminationCondition(args.iters),
                               snapshot_rate=1)
            curves[m].append(regret_curve(res, true_pf, args.iters))
    print('[demo] MAB: %d grasps, %d pulls, %d trials; normalized regret (P_F* - P_F(best predicted)) / P_F*' %
          (len(arms), args.iters, args.trials))
    checkpoints = [c for c in [10, 25, 50, 100, 200, 300, 500, 1000, 2000] if c <= args.iters]
    print('[demo] %-28s ' % 'iteration' + ' '.join('%6d' % c for c in checkpoints) + '   mean')
    mean_regret = {}
    for m in methods:
        C = np.mean(curves[m], axis=0)
        mean_regret[m] = C.mean()
        print('[demo] %-28s ' % m + ' '.join('%6.3f' % C[c] for c in checkpoints) + '  %.3f' % C.mean())

    def first_below(m, thr):
        C = np.mean(curves[m], axis=0)
        idx = np.where(C <= thr)[0]
        return int(idx[0]) if len(idx) else None
    for thr in [0.10, 0.05]:
        print('[demo] pulls until mean regret <= %.2f: ' % thr +
              ', '.join('%s=%s' % (m, first_below(m, thr)) for m in methods))

    final_cts = np.mean(curves['CorrelatedThompsonSampling'], axis=0)[-1]
    ok = (len(grasps) >= 10 and true_pf.max() > 0 and final_cts <= 0.25 and
          mean_regret['CorrelatedThompsonSampling'] <= mean_regret['UniformAllocation'])
    print('[demo] final CTS regret %.3f; mean regret CTS %.3f vs TS %.3f vs uniform %.3f' %
          (final_cts, mean_regret['CorrelatedThompsonSampling'], mean_regret['ThompsonSampling'],
           mean_regret['UniformAllocation']))
    print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
