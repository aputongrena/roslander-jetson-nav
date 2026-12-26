# -*- coding: utf-8 -*-
"""Offline unit tests for scripts/depth_colormap_node.py (zero numpy/cv2/ROS deps)."""
import ast
import importlib.util

from _loader import read_text, repo_path


def _load_depth_module():
    path = repo_path("scripts", "depth_colormap_node.py")
    spec = importlib.util.spec_from_file_location("depth_colormap_node", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_depth_colormap_ast_has_no_control_publishers():
    """Security invariant: read-only visualization node cannot publish chassis or servo cmds."""
    src = read_text("scripts", "depth_colormap_node.py")
    tree = ast.parse(src)
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            for forbidden in ("/cmd_vel", "/controller/cmd_vel", "bus_servo", "ServiceProxy"):
                assert forbidden not in node.value, "forbidden literal: %s" % node.value


def test_rate_limiter_enforces_5hz():
    mod = _load_depth_module()
    lim = mod.RateLimiter(max_hz=5.0)
    assert lim.allow(10.00) is True
    assert lim.allow(10.05) is False
    assert lim.allow(10.19) is False
    assert lim.allow(10.20) is True
    assert lim.allow(10.35) is False
    assert lim.allow(10.40) is True


def test_normalize_depth_mm_range_and_invalid_values():
    mod = _load_depth_module()
    # Invalid 0 / negative / NaN / Inf -> None (rendered black).
    assert mod.normalize_depth_mm(0) is None
    assert mod.normalize_depth_mm(-100) is None
    assert mod.normalize_depth_mm(float("nan")) is None
    assert mod.normalize_depth_mm(float("inf")) is None
    # Near (<= 300mm) -> 255 (warm), far (>= 3500mm) -> 0 (cool).
    assert mod.normalize_depth_mm(300) == 255
    assert mod.normalize_depth_mm(100) == 255
    assert mod.normalize_depth_mm(3500) == 0
    assert mod.normalize_depth_mm(5000) == 0
    mid = mod.normalize_depth_mm(1900)
    assert 126 <= mid <= 129


def test_pseudo_color_near_warm_far_cool_and_zero_black():
    mod = _load_depth_module()
    assert mod.pseudo_color_bgr(None) == (0, 0, 0)

    b_near, g_near, r_near = mod.pseudo_color_bgr(255)
    b_far, g_far, r_far = mod.pseudo_color_bgr(0)
    # BGR: near is warm (R >> B), far is cool (B > R).
    assert r_near > 200 and r_near > b_near
    assert b_far > r_far and b_far > 150

    grid = mod.convert_depth_grid_python([[0, 300], [1900, 3500]])
    assert grid[0][0] == (0, 0, 0)
    assert grid[0][1][2] > grid[0][1][0]  # near R > B
    assert grid[1][1][0] > grid[1][1][2]  # far B > R
