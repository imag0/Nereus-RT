#!/usr/bin/env python3
"""Independent Frontend Rendering & Interpolation Benchmark for NEREUS RT.

Connects headless Chrome/Edge via Chrome DevTools Protocol (zero external Python deps)
to a live NEREUS RT supervisor instance, measures rendering FPS, frame-time P95/P99,
dropped frames, JS heap memory, and OOO snapshot rejections across 6, 48, 100, 250,
and 500 target configurations, and captures mode screenshots for visual inspection.
"""
from __future__ import annotations

import base64
import hashlib
import json
import os
import pathlib
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time
import urllib.request


ROOT = pathlib.Path(__file__).resolve().parent.parent


class MiniCdpClient:
    """Minimal RFC 6455 WebSocket client over localhost for Chrome DevTools Protocol."""

    def __init__(self, ws_url: str) -> None:
        assert ws_url.startswith("ws://")
        rest = ws_url[5:]
        host_port, path = rest.split("/", 1)
        host, port_s = host_port.split(":")
        self.sock = socket.create_connection((host, int(port_s)), timeout=10.0)
        key = base64.b64encode(os.urandom(16)).decode("ascii")
        req = (
            f"GET /{path} HTTP/1.1\r\n"
            f"Host: {host_port}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        )
        self.sock.sendall(req.encode("ascii"))
        buf = b""
        while b"\r\n\r\n" not in buf:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise RuntimeError("WebSocket handshake failed")
            buf += chunk
        self._extra = buf.split(b"\r\n\r\n", 1)[1]
        self._msg_id = 0

    def _recv_exact(self, n: int) -> bytes:
        out = bytearray()
        if self._extra:
            take = min(n, len(self._extra))
            out.extend(self._extra[:take])
            self._extra = self._extra[take:]
        while len(out) < n:
            chunk = self.sock.recv(n - len(out))
            if not chunk:
                raise RuntimeError("WebSocket closed")
            out.extend(chunk)
        return bytes(out)

    def _send_text(self, text: str) -> None:
        payload = text.encode("utf-8")
        hdr = bytearray([0x81])
        mask = os.urandom(4)
        L = len(payload)
        if L < 126:
            hdr.append(0x80 | L)
        elif L < 65536:
            hdr.append(0x80 | 126)
            hdr.extend(struct.pack("!H", L))
        else:
            hdr.append(0x80 | 127)
            hdr.extend(struct.pack("!Q", L))
        hdr.extend(mask)
        masked = bytes(payload[i] ^ mask[i % 4] for i in range(L))
        self.sock.sendall(bytes(hdr) + masked)

    def _recv_frame(self) -> str:
        while True:
            b1, b2 = self._recv_exact(2)
            opcode = b1 & 0x0F
            masked = (b2 & 0x80) != 0
            L = b2 & 0x7F
            if L == 126:
                L = struct.unpack("!H", self._recv_exact(2))[0]
            elif L == 127:
                L = struct.unpack("!Q", self._recv_exact(8))[0]
            mask = self._recv_exact(4) if masked else b""
            data = self._recv_exact(L)
            if masked:
                data = bytes(data[i] ^ mask[i % 4] for i in range(L))
            if opcode == 0x8:
                raise RuntimeError("WebSocket closed by browser")
            if opcode == 0x9:
                continue
            return data.decode("utf-8", errors="replace")

    def call(self, method: str, params: dict | None = None) -> dict:
        self._msg_id += 1
        mid = self._msg_id
        self._send_text(json.dumps({"id": mid, "method": method, "params": params or {}}))
        while True:
            msg = json.loads(self._recv_frame())
            if msg.get("id") == mid:
                if "error" in msg:
                    raise RuntimeError(f"CDP error: {msg['error']}")
                return msg.get("result", {})

    def eval_js(self, expr: str):
        r = self.call("Runtime.evaluate", {"expression": expr, "returnByValue": True})
        return r.get("result", {}).get("value")

    def screenshot(self, path: pathlib.Path) -> None:
        r = self.call("Page.captureScreenshot", {"format": "png"})
        path.write_bytes(base64.b64decode(r["data"]))

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass


def find_browser() -> str | None:
    for cand in [
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
    ]:
        if pathlib.Path(cand).exists():
            return cand
    return None


def main() -> int:
    browser_exe = find_browser()
    if not browser_exe:
        print("ERROR: Neither Chrome nor Edge found on host.", file=sys.stderr)
        return 2

    sup_exe = ROOT / "build" / "windows-release" / "nereus_supervisor.exe"
    if not sup_exe.exists():
        print(f"ERROR: Missing {sup_exe}", file=sys.stderr)
        return 2

    port = 8097
    cdp_port = 9229
    env = os.environ.copy()
    env["NEREUS_RT_NS"] = f"uibench_{os.getpid()}"

    sup = subprocess.Popen(
        [
            str(sup_exe),
            "--asset-root", str(ROOT),
            "--viz-dir", str(ROOT / "visualization"),
            "--scenario", "port_approach",
            "--http-port", str(port),
            "--targets", "6",
            "--duration", "60",
        ],
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    # Wait for supervisor HTTP readiness
    for _ in range(40):
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=1.0) as r:
                d = json.loads(r.read().decode("utf-8"))
                if d.get("ownship"):
                    break
        except Exception:
            time.sleep(0.2)

    tmp_profile = tempfile.mkdtemp(prefix="nereus_cdp_")
    chrome = subprocess.Popen(
        [
            browser_exe,
            "--headless=new",
            "--disable-gpu-vsync",
            "--window-size=1600,960",
            f"--remote-debugging-port={cdp_port}",
            f"--user-data-dir={tmp_profile}",
            f"http://127.0.0.1:{port}/",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    results = []
    cdp = None
    try:
        ws_url = None
        for _ in range(40):
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{cdp_port}/json", timeout=1.0) as r:
                    tabs = json.loads(r.read().decode("utf-8"))
                    for t in tabs:
                        if t.get("type") == "page":
                            ws_url = t["webSocketDebuggerUrl"]
                            break
                if ws_url:
                    break
            except Exception:
                time.sleep(0.2)
        if not ws_url:
            raise RuntimeError("Failed to attach CDP WebSocket")

        cdp = MiniCdpClient(ws_url)
        cdp.call("Page.enable")
        cdp.call("Runtime.enable")
        cdp.call("Emulation.setDeviceMetricsOverride", {"width": 1600, "height": 960, "deviceScaleFactor": 1, "mobile": False})
        time.sleep(2.5)  # Allow SSE stream + interpolation clock lock

        # Capture visual screenshots across operational modes, themes, and post-reset continuity
        art_dir = ROOT / "artifacts"
        art_dir.mkdir(parents=True, exist_ok=True)
        cdp.eval_js("setUiMode('tactical'); setFollowMode(true); cam.scale = 0.24;")
        time.sleep(0.8)
        cdp.screenshot(art_dir / "ui_tactical.png")

        cdp.eval_js("setUiMode('engineering'); if (!layers.physics) toggleLayer('physics', null); if (!layers.plan_cond) toggleLayer('plan_cond', null); cam.scale = 0.22;")
        time.sleep(0.8)
        cdp.screenshot(art_dir / "ui_engineering.png")

        cdp.eval_js("setUiMode('demo'); jumpDemoStage(2);")
        time.sleep(1.2)
        cdp.screenshot(art_dir / "ui_demonstration.png")

        # Verify scenario reset restores valid own-ship V4 prediction & night experimental palette
        cdp.eval_js("setUiMode('tactical'); toggleNightMode(); changeScenario('crossing_lanes'); changeNavMode('experimental');")
        time.sleep(2.4)
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=2.0) as r:
            post_reset = json.loads(r.read().decode("utf-8"))
        own = post_reset.get("ownship", {})
        if not own.get("prediction_valid", False) or len(own.get("trajectory", [])) < 20:
            raise RuntimeError(f"Post-reset own-ship prediction failed: valid={own.get('prediction_valid')} len={len(own.get('trajectory', []))}")
        if own.get("executed_model") not in ("GRIFFITH_B3_Causal_C4_TCN", "GRIFFITH_B3_Causal_Ens3", "Open_Baseline_PH_B3", "V4_B3_Causal_Full_C4_TCN_Ens3"):
            raise RuntimeError(f"Expected GRIFFITH/Open_Baseline model after reset, got {own.get('executed_model')}")
        if post_reset.get("nav_mode") != "EXPERIMENTAL_AVOIDANCE":
            raise RuntimeError(f"Expected EXPERIMENTAL_AVOIDANCE nav_mode, got {post_reset.get('nav_mode')}")
        if len(own.get("layers", {}).get("plan_cond", [])) < 10:
            raise RuntimeError("Missing E4-E1 operational comparison layer after scenario reset")
        print(f"[post_reset] model={own.get('executed_model')}, nav={post_reset.get('nav_mode')}, valid={own.get('prediction_valid')}, "
              f"traj_pts={len(own.get('trajectory', []))}, plan_cond_pts={len(own.get('layers', {}).get('plan_cond', []))}, "
              f"cont_rmse={post_reset.get('continuity_rmse_m'):.3f}m, ood_gate={own.get('ood_gate'):.3f}")
        cdp.eval_js("cam.scale = 0.22;")
        time.sleep(0.6)
        cdp.screenshot(art_dir / "ui_night_experimental.png")

        # Restore daytime port_approach nominal state for FPS / frame-time measurements
        cdp.eval_js("if (isNightMode) toggleNightMode(); changeNavMode('route'); changeScenario('port_approach'); setUiMode('tactical');")
        time.sleep(1.0)

        configs = [
            ("live_6", 6, 0),
            ("live_48", 48, 0),
            ("live_128", 128, 0),
            ("stress_250", 128, 250),
            ("stress_500", 128, 500),
        ]
        for label, backend_tgt, ui_stress in configs:
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/api/fault",
                data=json.dumps({"action": "target_count", "count": backend_tgt}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            urllib.request.urlopen(req, timeout=2.0).read()
            cdp.eval_js(f"setFrontendStressTargets({ui_stress}); droppedFrames = 0; rejectedOooCount = 0;")
            time.sleep(3.5)
            st = cdp.eval_js("window.__nereusRenderStats()")
            st["label"] = label
            st["backend_targets"] = backend_tgt
            st["ui_stress_overlay"] = ui_stress
            results.append(st)
            print(f"[{label}] fps={st['fps']:.1f}, p95={st['p95_ms']:.2f}ms, p99={st['p99_ms']:.2f}ms, "
                  f"dropped={st['dropped_frames']}, ooo={st['rejected_ooo']}, targets={st['targets_rendered']}, heap={st['js_heap_mb']}MB")

        out_path = ROOT / "benchmarks" / "frontend_results.json"
        out_path.write_text(json.dumps({"browser": pathlib.Path(browser_exe).name, "results": results}, indent=2), encoding="utf-8")
        print(f"Wrote frontend benchmark report to {out_path}")
    finally:
        if cdp:
            cdp.close()
        chrome.terminate()
        sup.terminate()
        try:
            chrome.wait(timeout=3)
            sup.wait(timeout=3)
        except Exception:
            chrome.kill()
            sup.kill()
        shutil.rmtree(tmp_profile, ignore_errors=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
