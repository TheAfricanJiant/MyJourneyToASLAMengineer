# P01 — Geometry toolkit (`robolab/geometry.py`)

**Theory:** L2 homogeneous coordinates (`slam02`). **Builds on:** — **Feeds into:** everything.

Start the shared Python package. Every later project imports from it, so test it well.

## Build
- `robolab/` package (with `pyproject.toml` or just `__init__.py`) + `tests/` using `pytest`.
- `normalize_angle(a)` → (-π, π]
- `v2t([x,y,θ])` → 3×3 homogeneous matrix, `t2v(T)` → back
- `compose(a, b)` (a ⊕ b) and `inverse(a)` for 2D poses; `relative(a, b)` = a⁻¹ ⊕ b
- `transform_points(T, pts)` for an N×2 array
- Plot helpers: `draw_robot(ax, pose)`, `draw_cov_ellipse(ax, mean, cov, p=0.95)` (port the idea of `tools/drawprobellipse.m`)

## Done when
- [ ] `t2v(v2t(p)) == p` and `compose(p, inverse(p)) == 0` pass for random poses
- [ ] Angle normalization tested at ±π boundaries
- [ ] A plot showing a robot + 95 % ellipse for a given covariance

[← Roadmap](../../README.md) · [Next: P02 →](../p02_simulator_bayes/README.md)
