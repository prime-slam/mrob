import numpy as np
import pytest

import mrob

def make_se3(x=0.0, y=0.0, z=0.0, rz=0.0):
    c,s = np.cos(rz), np.sin(rz)
    return mrob.SE3(np.array([  [c,-s,0.0,x],
                                [s, c,0.0,y],
                               [0.0, 0.0, 1.0, z],
                               [0.0, 0.0, 0.0, 1.0]]))

def inv_pose2d(obs):
    th = obs[2]
    return np.array([-np.cos(th)*obs[0] - np.sin(th)*obs[1],
                    np.sin(th)*obs[0] - np.cos(th)*obs[1],
                    -th])

def build_chain_2d(w, obs1=None, obs2=None, solve=False):
    if obs1 is None:
        obs1 = np.array([1.0,0.0,0.0])
    if obs2 is None:
        obs2 = np.array([1.0,0.0,0.0])

    g = mrob.FGraphDiff()
    n0 = g.add_node_pose_2d(np.array([0.0,0.0,0.0]),mrob.NODE_ANCHOR)
    n1 = g.add_node_pose_2d(np.array([1.1,0.1,0.1]))
    n2 = g.add_node_pose_2d(np.array([2.2,0.2,0.2]))

    g.add_factor_1pose_2d_diff(np.array([0.0,0.0,0.0]),n0, w)
    g.add_factor_2poses_2d_diff(obs1, n0, n1, w, False)
    g.add_factor_2poses_2d_diff(obs2, n1, n2, w, False)
    if solve:
        g.solve(mrob.FGraphDiff_LM, 50, 1e-6, 1e-10)
    return g


def test_number_factors_and_factor_ids():
    w = np.eye(3)
    g = mrob.FGraphDiff()
    n0 = g.add_node_pose_2d(np.array([0.0,0.0,0.0]),mrob.NODE_ANCHOR)
    n1 = g.add_node_pose_2d(np.array([1.0,0.0,0.0]))

    f0 = g.add_factor_1pose_2d_diff(np.array([0.0,0.0,0.0]), n0, w)
    f1 = g.add_factor_2poses_2d_diff(np.array([1.0,0.0,0.0]), n0, n1, w, False)
    assert f0 == 0
    assert f1 == 1
    assert g.number_factors() == 2
    assert g.number_nodes() == 2

def test_lm_converges_at_exact_solution():
    w = np.eye(3)
    g = mrob.FGraphDiff()
    n0 = g.add_node_pose_2d(np.array([0.0,0.0,0.0]),mrob.NODE_ANCHOR)
    n1 = g.add_node_pose_2d(np.array([1.0,0.0,0.0]))

    f0 = g.add_factor_1pose_2d_diff(np.array([0.0,0.0,0.0]), n0, w)
    f1 = g.add_factor_2poses_2d_diff(np.array([1.0,0.0,0.0]), n0, n1, w, False)

    assert g.chi2() == pytest.approx(0.0, abs=1e-15)
    assert g.solve(mrob.FGraphDiff_LM ,20,1e-6,1e-6) > 0

def test_lm_consistent_chain_converges():
    g = build_chain_2d(np.eye(3))
    iters = g.solve(mrob.FGraphDiff_LM,50,1e-6,1e-10)
    assert iters > 0
    assert g.chi2() <1e-10
    states = [s.ravel() for s in g.get_estimated_state()]
    assert states[1] == pytest.approx([1.0,0.0,0.0],abs=1e-6)
    assert states[2] == pytest.approx([2.0,0.0,0.0],abs=1e-6)


def test_w_matrix_is_symmetric():
    w = np.array([[2.0,0.5,0.1],
                [0.5,3.0,0.2],
                [0.1,0.2,4.0]])
    g = build_chain_2d(w)
    g.build_jacobians()
    wm = g.get_W_matrix().toarray()
    assert np.allclose(wm, wm.T)

def test_information_matrix_is_not_damped_after_lm():
    w = np.eye(3)
    g = build_chain_2d(w)
    g.build_jacobians()
    before = g.get_information_matrix().toarray().copy()
    g.solve(mrob.FGraphDiff_LM, 1, 1.0, 1e-10)
    after = g.get_information_matrix().toarray()

    print(before)
    print(after)

    assert np.allclose(before,after)


def test_get_dx_dz_matches_finite_difference_2d():
    w = np.array([  [2.0,0.5,0.1],
                    [0.5,3.0,0.2],
                    [0.1,0.2,4.0]])
    obs = np.array([1.0,0.0,0.0])

    g = build_chain_2d(w,obs,obs,solve=True)
    base = np.concatenate([s.ravel() for s in g.get_estimated_state()])[3:]
    analytic = g.get_dx_dz()

    eps = 1e-6
    numeric = np.zeros_like(analytic)
    for j in range(3):
        for k,which in enumerate([0,1]):
            o1 = obs.copy()
            o2 = obs.copy()
            (o1 if which == 0 else o2)[j] += eps
            gp = build_chain_2d(w,o1,o2,solve=True)
            shifted = np.concatenate([s.ravel() for s in gp.get_estimated_state()])[3:]
            numeric[:, 3+3*k+j] = (shifted - base)/eps

    assert np.linalg.norm(analytic-numeric)/np.linalg.norm(numeric) < 1e-4

def test_3d_graph_solvers():
    w = np.eye(6)
    g = mrob.FGraphDiff()
    n0 = g.add_node_pose_3d(make_se3(0.0,0.0,0.0,0.0),mrob.NODE_ANCHOR)
    n1 = g.add_node_pose_3d(make_se3(1.2,0.3,0.1,0.6))
    g.add_factor_1pose_3d_diff(make_se3(0.0,0.0,0.0,0.0),n0,w)
    g.add_factor_2poses_3d_diff(make_se3(1.0,0.0,0.0,0.5),n0,n1,w,False)
    iters = g.solve(mrob.FGraphDiff_LM, 50, 1e-6,1e-10)
    assert iters > 0
    assert g.chi2() < 1e-8

