# -*- coding: utf-8 -*-
"""Offline unit tests for scripts/fpv_cockpit_server.py (mocked, no ROS/Jetson needed)."""
import ast
import importlib.util
import json
import os
import signal
import tempfile
import threading
import urllib.error
import urllib.request

import pytest

from _loader import read_text, repo_path


def _load_server_module():
    path = repo_path("scripts", "fpv_cockpit_server.py")
    spec = importlib.util.spec_from_file_location("fpv_cockpit_server", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class _FakeProc(object):
    def __init__(self, pid, exit_on_sig=True):
        self.pid = pid
        self.returncode = None
        self.exit_on_sig = exit_on_sig

    def poll(self):
        return self.returncode

    def terminate(self):
        self.returncode = 0


class _FakeLog(object):
    def __init__(self):
        self.closed = False

    def close(self):
        self.closed = True


def _make_manager(mod, mem_mb=1500.0, ext_map=None, brake_ok=True):
    events = []
    procs = {}
    next_pid = {"v": 2000}

    def fake_mem():
        return mem_mb

    def fake_scan():
        return dict(ext_map or {})

    def fake_popen(cmd, log_path):
        events.append(("popen", list(cmd), os.path.basename(log_path)))
        pid = next_pid["v"]
        next_pid["v"] += 1
        p = _FakeProc(pid)
        procs[pid] = p
        return p, _FakeLog()

    def fake_brake(frames):
        events.append(("brake", frames))
        return brake_ok

    def fake_killpg(pid, sig):
        events.append(("killpg", pid, sig))
        if pid in procs and sig in (signal.SIGINT, signal.SIGTERM):
            procs[pid].returncode = 0

    def fake_killpid(pid, sig):
        events.append(("killpid", pid, sig))

    def fake_sleep(_sec):
        pass

    mgr = mod.ModeManager(
        mem_reader=fake_mem,
        proc_scanner=fake_scan,
        popen_fn=fake_popen,
        brake_fn=fake_brake,
        killpg_fn=fake_killpg,
        killpid_fn=fake_killpid,
        pid_alive_fn=lambda _p: False,
        sleep_fn=fake_sleep,
        log_dir=tempfile.gettempdir(),
    )
    return mgr, events, procs


def test_parse_mem_available_mb():
    mod = _load_server_module()
    sample = "MemTotal:        4057680 kB\nMemAvailable:    1614172 kB\n"
    assert mod.parse_mem_available_mb(sample) == pytest.approx(1576.3, abs=0.2)
    assert mod.parse_mem_available_mb("MemTotal: 1000 kB\n") is None


def test_whitelist_rejects_shell_injection_and_unknown_modes():
    mod = _load_server_module()
    mgr, events, _ = _make_manager(mod, mem_mb=1600.0)
    bad_inputs = [
        "pixar_arm; rm -rf /",
        "yolo_tracker && id",
        "$(whoami)",
        "../etc/passwd",
        "",
        None,
        123,
        "all",  # start 不允许 all
    ]
    for bad in bad_inputs:
        code, body = mgr.start_mode(bad)
        assert code == 400
        assert body["ok"] is False
    for bad in ("pixar_arm; id", "foo", None, 456):
        code, body = mgr.stop_mode(bad)
        assert code == 400
        assert body["ok"] is False
    assert not events


def test_source_never_uses_shell_true():
    """AST invariant: no Popen/run/call with shell=True and no os.system calls."""
    src = read_text("scripts", "fpv_cockpit_server.py")
    tree = ast.parse(src)
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            if isinstance(node.func, ast.Attribute) and node.func.attr == "system":
                raise AssertionError("forbidden os.system call")
            for kw in node.keywords:
                if kw.arg == "shell":
                    assert isinstance(kw.value, ast.Constant) and kw.value.value is False


def test_mutex_prevents_pixar_and_yolo_running_together():
    mod = _load_server_module()
    mgr, events, _ = _make_manager(mod, mem_mb=1600.0)

    code, body = mgr.start_mode("pixar_arm")
    assert code == 200
    assert body["ok"] is True
    assert body["topic"] == "/pixar_arm/debug_image"

    # Attempt to start yolo_tracker while pixar_arm is active must be rejected.
    code, body = mgr.start_mode("yolo_tracker")
    assert code == 409
    assert body["ok"] is False
    assert "互斥" in body["error"]
    assert sum(1 for e in events if e[0] == "popen") == 1

    # Reverse direction with external yolo_tracker already running.
    mgr_ext, events_ext, _ = _make_manager(mod, mem_mb=1600.0, ext_map={"yolo_tracker": [5555]})
    code, body = mgr_ext.start_mode("pixar_arm")
    assert code == 409
    assert body["ok"] is False
    assert "互斥" in body["error"]
    assert not events_ext


def test_low_memory_blocks_start_with_chinese_message():
    mod = _load_server_module()
    mgr, events, _ = _make_manager(mod, mem_mb=512.0)
    for mode in ("pixar_arm", "yolo_tracker", "depth_colormap"):
        code, body = mgr.start_mode(mode)
        assert code == 503
        assert body["ok"] is False
        assert "600 MB" in body["error"]
        assert "内存不足" in body["error"]
    assert not events

    # Unreadable MemAvailable must also fail-safe deny.
    mgr_none, _, _ = _make_manager(mod, mem_mb=None)
    code, body = mgr_none.start_mode("pixar_arm")
    assert code == 503
    assert body["ok"] is False
    assert "MemAvailable" in body["error"]


def test_stop_sends_triple_zero_brake_before_killing_process_group():
    mod = _load_server_module()
    mgr, events, _ = _make_manager(mod, mem_mb=1600.0)

    code, _ = mgr.start_mode("pixar_arm")
    assert code == 200
    events.clear()

    code, body = mgr.stop_mode("pixar_arm")
    assert code == 200
    assert body["ok"] is True
    assert body["brake_frames"] == 3
    assert body["stopped"] == ["pixar_arm"]
    assert body["fallback_topic"] == "/gemini_camera/rgb/image_raw"

    # Must brake with 3 frames BEFORE sending SIGINT to process group.
    assert events[0] == ("brake", 3)
    assert events[1][0] == "killpg"
    assert events[1][2] == signal.SIGINT


def test_resolve_static_path_blocks_traversal():
    mod = _load_server_module()
    with tempfile.TemporaryDirectory() as tmp:
        page = os.path.join(tmp, "fpv_cockpit.html")
        with open(page, "w", encoding="utf-8") as fh:
            fh.write("<html></html>")
        assert mod.resolve_static_path(tmp, "/") == os.path.realpath(page)
        assert mod.resolve_static_path(tmp, "/fpv_cockpit.html") == os.path.realpath(page)
        assert mod.resolve_static_path(tmp, "/../../etc/passwd") is None
        assert mod.resolve_static_path(tmp, "/%2e%2e/secret.txt") is None
        assert mod.resolve_static_path(tmp, "/fpv_cockpit.html\x00.png") is None


def test_http_endpoints_end_to_end():
    mod = _load_server_module()
    with tempfile.TemporaryDirectory() as tmp:
        with open(os.path.join(tmp, "fpv_cockpit.html"), "w", encoding="utf-8") as fh:
            fh.write("<html><body>OK-2.1</body></html>")

        mgr, events, _ = _make_manager(mod, mem_mb=1400.0)
        handler_cls = mod.make_handler(tmp, mgr)
        server = mod.ThreadingHTTPServer(("127.0.0.1", 0), handler_cls)
        port = server.server_address[1]
        t = threading.Thread(target=server.serve_forever, daemon=True)
        t.start()
        try:
            base = "http://127.0.0.1:%d" % port
            # Static HTML 200
            with urllib.request.urlopen(base + "/fpv_cockpit.html", timeout=3) as resp:
                assert resp.status == 200
                assert b"OK-2.1" in resp.read()

            # GET /api/mode/status
            with urllib.request.urlopen(base + "/api/mode/status", timeout=3) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                assert data["ok"] is True
                assert data["mem_available_mb"] == 1400.0
                assert set(data["modes"].keys()) == {"depth_colormap", "pixar_arm", "yolo_tracker"}

            # POST /api/mode/start depth_colormap
            req = urllib.request.Request(
                base + "/api/mode/start",
                data=json.dumps({"mode": "depth_colormap"}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=3) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                assert resp.status == 200
                assert data["ok"] is True
                assert data["topic"] == "/roslander_upgrade/depth_colormap"

            # POST /api/mode/start with injection payload -> 400
            bad_req = urllib.request.Request(
                base + "/api/mode/start",
                data=json.dumps({"mode": "depth_colormap;ls"}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with pytest.raises(urllib.error.HTTPError) as exc_info:
                urllib.request.urlopen(bad_req, timeout=3)
            assert exc_info.value.code == 400

            # POST /api/mode/stop all
            stop_req = urllib.request.Request(
                base + "/api/mode/stop",
                data=json.dumps({"mode": "all"}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(stop_req, timeout=3) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                assert data["ok"] is True
                assert data["brake_frames"] == 3
                assert ("brake", 3) in events
        finally:
            server.shutdown()
            server.server_close()
            t.join(timeout=2)


def test_run_fpv_cockpit_sh_defaults_to_8889_and_uses_new_server():
    sh = read_text("scripts", "run_fpv_cockpit.sh")
    assert 'PREF_PORT="${FPV_PORT:-8889}"' in sh
    assert "fpv_cockpit_server.py" in sh
    assert "http.server" not in sh
