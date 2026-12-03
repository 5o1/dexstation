"""Reprojection, observability, and gauge behavior."""
import numpy as np

from dexstation.tools.eye_to_hand.geometry import corners, transform
from dexstation.tools.eye_to_hand.solve import fit, parameters, poses, predict


def fixture(only_z=False):
    intr = dict(K=[[920, 0, 640], [0, 915, 360], [0, 0, 1]],
                D=[0.]*5, width=1280, height=720)
    model = dict(base=np.eye(4).tolist(), reference=np.eye(4).tolist(),
                 overview=transform([.15, -.14, .1, .05, -.05, .12]).tolist(),
                 **{"23": transform([.01, .002, .03, .05, -.05, .02]).tolist()})
    rng = np.random.default_rng(1223)
    palms = []
    rows = []
    for i in range(20):
        p = np.r_[rng.uniform(-.12, .12, 2), rng.uniform(.5, .8), rng.uniform(-.6, .6, 3)]
        if only_z:
            p[:5] = [0, 0, .6, 0, 0]
        matrix = transform(p)
        palms.append(matrix)
        for camera in ("reference", "overview"):
            rows.append(dict(camera=camera, id=23, pose=i+1, held_out=(i+1) % 5 == 0,
                             intrinsics=intr, T_base_link=matrix, std_px=np.full((4, 2), .12), corners=corners(.030)))
    return model, palms, rows


def add_noise(model, rows):
    rng = np.random.default_rng(307)
    names = parameters(model, "camera_fixed", "reference")
    truth = rng.normal(0, .002, 6*len(names))
    planted = poses(model, names, truth)
    for row in rows:
        row["pixels"] = predict(row, planted) + rng.normal(0, row["std_px"])
    return truth


def test_synthetic_recovery():
    model, _, rows = fixture()
    truth = add_noise(model, rows)
    result = fit(rows, model, "camera_fixed", gauge_camera="reference", camera_names=("reference", "overview"))
    assert result["status"] == "ok"
    errors = np.asarray(result["parameter_delta_m_rad"]) - truth
    sigma = np.sqrt(np.diag(result["covariance"]))
    worst = float(np.max(np.abs(errors)/sigma))
    print(f"Recovery maximum {worst:.3f} sigma; held-out RMS {result['held_out_rms_px']:.3f} px")
    assert worst < 3
    assert result["held_out_rms_px"] < .55
    alternate = fit(rows, model, "base_fixed", gauge_camera="reference", camera_names=("reference", "overview"))
    assert alternate["status"] == "ok"
    assert np.isclose(result["held_out_rms_px"], alternate["held_out_rms_px"], atol=1e-5)
    for cam in ("reference", "overview"):
        relative = [np.linalg.inv(r["poses"][cam]) @ r["poses"]["base"] for r in (result, alternate)]
        assert np.allclose(*relative, rtol=0., atol=2e-6)


def test_rotation_about_one_axis_is_ill_conditioned():
    model, _, rows = fixture(only_z=True)
    for row in rows:
        row["pixels"] = predict(row, model)
    result = fit(rows, model, "camera_fixed", gauge_camera="reference", camera_names=("reference", "overview"))
    assert result["status"] == "ill_conditioned"
    assert result["covariance"] is None


def test_plan_rejects_a_largest_count_below_the_minimum(tmp_path):
    import pytest
    from dexstation.tools.eye_to_hand import plan as planner
    with pytest.raises(ValueError, match="below the minimum"):
        planner.plan(None, side="left", cameras={}, gauge_camera="c", markers={}, arms={}, hands={},
                     obstacles=[], view_factory=None, limits=None, profile=None, settle_ms=0,
                     band_deg=0, output=tmp_path, samples=1, seed=0, max_count=planner.MIN_COUNT - 1)
