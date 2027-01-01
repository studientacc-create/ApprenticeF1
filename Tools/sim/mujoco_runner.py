#!/usr/bin/env python3
"""Minimal lockstep MuJoCo runner for ApprenticeF1.

Speaks the line-based ASCII protocol defined in Sim/sim_proto.h over TCP 9870,
and exposes a lightweight TCP JSON-line control socket on port 9871 for cli.py.
"""

import argparse
import importlib
import json
import math
import queue
import re
import socket
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

PROTO_VERSION = 1
MAX_CHANNELS = 4  # matches SIM_PROTO_MAX_JOINTS / SIM_PROTO_MAX_ACTUATORS

RPM_TO_RAD_S = (2.0 * math.pi) / 60.0
RAD_S_TO_RPM = 60.0 / (2.0 * math.pi)

LED_NAME_RE = re.compile(r"^led_(\d+)$")


@dataclass
class ChannelBinding:
    idx: int
    name: str
    aid: int
    jid: int
    base_kp: float
    base_kv: float
    base_limited: bool
    base_forcerange: np.ndarray

    def joint_token(self, data: mujoco.MjData) -> str:
        pos = float(data.actuator_length[self.aid])
        vel = float(data.actuator_velocity[self.aid]) * RAD_S_TO_RPM
        eff = float(data.actuator_force[self.aid])
        return f"j{self.idx}={pos:.5f},{vel:.5f},{eff:.5f}"

    def feedback_dict(self, data: mujoco.MjData) -> dict:
        return {
            "id": self.idx,
            "name": self.name,
            "pos": float(data.actuator_length[self.aid]),
            "vel_rpm": float(data.actuator_velocity[self.aid]) * RAD_S_TO_RPM,
            "eff": float(data.actuator_force[self.aid]),
        }

    def apply_cmd(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        mode: str,
        target: float,
        eff_lim: float,
    ) -> None:
        if self.base_limited and eff_lim > 0.0:
            max_abs = max(abs(float(self.base_forcerange[0])), abs(float(self.base_forcerange[1])))
            cap = min(max_abs, eff_lim)
            model.actuator_forcerange[self.aid, 0] = -cap
            model.actuator_forcerange[self.aid, 1] = cap
        else:
            model.actuator_forcerange[self.aid] = self.base_forcerange

        if mode == "E":
            model.actuator_gainprm[self.aid, 0] = 1.0
            model.actuator_biasprm[self.aid, :3] = 0.0
            data.ctrl[self.aid] = target
        elif mode == "P":
            model.actuator_gainprm[self.aid, 0] = self.base_kp
            model.actuator_biasprm[self.aid, 0] = 0.0
            model.actuator_biasprm[self.aid, 1] = -self.base_kp
            model.actuator_biasprm[self.aid, 2] = -self.base_kv
            data.ctrl[self.aid] = target
        elif mode == "V":
            model.actuator_gainprm[self.aid, 0] = self.base_kv
            model.actuator_biasprm[self.aid, 0] = 0.0
            model.actuator_biasprm[self.aid, 1] = 0.0
            model.actuator_biasprm[self.aid, 2] = -self.base_kv
            data.ctrl[self.aid] = target * RPM_TO_RAD_S
        else:  # 'I' (idle)
            model.actuator_gainprm[self.aid, 0] = 0.0
            model.actuator_biasprm[self.aid, :3] = 0.0
            data.ctrl[self.aid] = 0.0


@dataclass
class LedBinding:
    bit: int
    gid: int
    on_rgba: np.ndarray
    off_rgba: np.ndarray

    def apply(self, model: mujoco.MjModel, out_mask: int) -> bool:
        on = bool(out_mask & (1 << self.bit))
        model.geom_rgba[self.gid] = self.on_rgba if on else self.off_rgba
        return on


def parse_ack(line: str) -> tuple[int, int, list[tuple[int, str, float, float]]]:
    toks = line.strip().split()
    if not toks:
        raise RuntimeError("Empty reply from sim_app")
    if toks[0] == "ERR":
        raise RuntimeError(f"sim_app returned error: {line.strip()}")
    if toks[0] != "A" or len(toks) < 2:
        raise RuntimeError(f"Unexpected reply from sim_app: {line.strip()}")

    t_ms = int(toks[1])
    out_mask = 0
    cmds: list[tuple[int, str, float, float]] = []

    for tok in toks[2:]:
        if tok.startswith("out="):
            out_mask = int(tok[4:], 0)
        elif tok.startswith("m") and "=" in tok:
            key, val = tok.split("=", 1)
            cid = int(key[1:])
            mode_s, target_s, lim_s = val.split(",")
            cmds.append((cid, mode_s, float(target_s), float(lim_s)))

    return t_ms, out_mask, cmds


class LineSocket:
    def __init__(self, host: str, port: int, timeout: float = 5.0, wait_forever: bool = False):
        poll_s = 2.0 if wait_forever else timeout
        self.wait_forever = wait_forever
        self.sock = socket.create_connection((host, port), timeout=poll_s)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(poll_s)
        self.buf = bytearray()

    def request(self, line: str) -> str:
        self.sock.sendall((line + "\n").encode("ascii"))
        warned = False
        while True:
            nl = self.buf.find(b"\n")
            if nl >= 0:
                reply = bytes(self.buf[:nl]).decode("ascii", errors="replace").strip()
                del self.buf[: nl + 1]
                if warned:
                    print("[resumed] sim_app responded.", flush=True)
                return reply
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                if not self.wait_forever:
                    raise
                if not warned:
                    print("[paused] Waiting for sim_app (GDB breakpoint or stall)...", flush=True)
                    warned = True
                continue
            if not chunk:
                raise ConnectionError("sim_app closed connection")
            self.buf.extend(chunk)

    def close(self) -> None:
        self.sock.close()


class CtrlServer:
    """Non-blocking TCP JSON-line server for cli.py."""

    def __init__(self, host: str, port: int, out_queue: "queue.Queue[tuple[socket.socket, dict]]"):
        self.out_queue = out_queue
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host, port))
        self.srv.listen(8)
        self.srv.setblocking(False)
        self.clients: dict[socket.socket, bytearray] = {}

    def poll(self) -> None:
        while True:
            try:
                conn, _ = self.srv.accept()
                conn.setblocking(False)
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.clients[conn] = bytearray()
            except BlockingIOError:
                break

        dead = []
        for conn, buf in self.clients.items():
            try:
                while True:
                    chunk = conn.recv(4096)
                    if not chunk:
                        dead.append(conn)
                        break
                    buf.extend(chunk)
            except BlockingIOError:
                pass
            except OSError:
                dead.append(conn)
                continue

            while True:
                nl = buf.find(b"\n")
                if nl < 0:
                    break
                raw = bytes(buf[:nl]).decode("utf-8", errors="replace").strip()
                del buf[: nl + 1]
                if raw:
                    try:
                        self.out_queue.put((conn, json.loads(raw)))
                    except json.JSONDecodeError:
                        pass

        for conn in dead:
            self.clients.pop(conn, None)
            try:
                conn.close()
            except OSError:
                pass

    def send_reply(self, conn: socket.socket, obj: dict) -> None:
        if conn not in self.clients:
            return
        try:
            conn.sendall((json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8"))
        except OSError:
            self.clients.pop(conn, None)
            try:
                conn.close()
            except OSError:
                pass

    def close(self) -> None:
        for conn in list(self.clients):
            conn.close()
        self.clients.clear()
        self.srv.close()


class ViserBridge:
    """Browser-based WebGL viewer (30 Hz updates)."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, port: int):
        viser = importlib.import_module("viser")
        self.model = model
        self.data = data
        self.server = viser.ViserServer(host="0.0.0.0", port=port)
        self.handles: list[tuple[int, object]] = []
        self.led_handles: dict[int, object] = {}
        mujoco.mj_forward(model, data)

        for gid in range(model.ngeom):
            gtype = int(model.geom_type[gid])
            rgba = model.geom_rgba[gid]
            color = (int(rgba[0] * 255), int(rgba[1] * 255), int(rgba[2] * 255))
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or f"geom_{gid}"
            path = f"/scene/{name}"
            sz = model.geom_size[gid]

            if gtype == int(mujoco.mjtGeom.mjGEOM_PLANE):
                self.server.scene.add_grid(path, width=float(sz[0] * 2), height=float(sz[1] * 2), cell_size=1.0)
                continue

            pos = data.geom_xpos[gid].astype(float)
            quat = np.empty(4, dtype=float)
            mujoco.mju_mat2Quat(quat, data.geom_xmat[gid])

            if gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
                h = self.server.scene.add_box(path, dimensions=(float(sz[0] * 2), float(sz[1] * 2), float(sz[2] * 2)), color=color, position=pos, wxyz=quat)
            elif gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
                h = self.server.scene.add_cylinder(path, radius=float(sz[0]), height=float(sz[1] * 2), color=color, position=pos, wxyz=quat)
            elif gtype == int(mujoco.mjtGeom.mjGEOM_SPHERE):
                h = self.server.scene.add_icosphere(path, radius=float(sz[0]), color=color, position=pos, wxyz=quat)
            elif gtype == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
                h = self.server.scene.add_cylinder(path, radius=float(sz[0]), height=float(sz[1] * 2), color=color, position=pos, wxyz=quat)
            else:
                continue

            if int(model.geom_bodyid[gid]) != 0:
                self.handles.append((gid, h))
            if LED_NAME_RE.match(name):
                self.led_handles[gid] = h

        print(f"viser listening on http://localhost:{port}")

    def sync(self, leds: list[LedBinding], out_mask: int) -> None:
        quat = np.empty(4, dtype=float)
        for gid, h in self.handles:
            h.position = self.data.geom_xpos[gid].astype(float)
            mujoco.mju_mat2Quat(quat, self.data.geom_xmat[gid])
            h.wxyz = quat.copy()

        for led in leds:
            h = self.led_handles.get(led.gid)
            if h is None:
                continue
            rgba = self.model.geom_rgba[led.gid]
            rgb = (int(rgba[0] * 255), int(rgba[1] * 255), int(rgba[2] * 255))
            try:
                h.color = rgb
            except Exception:
                pass


def find_channels(model: mujoco.MjModel) -> list[ChannelBinding]:
    count = min(int(model.nu), MAX_CHANNELS)
    if int(model.nu) > MAX_CHANNELS:
        print(f"warning: scene has {model.nu} actuators; binding only first {MAX_CHANNELS}", file=sys.stderr)

    channels: list[ChannelBinding] = []
    for aid in range(count):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, aid) or f"act_{aid}"
        jid = int(model.actuator_trnid[aid, 0])
        channels.append(
            ChannelBinding(
                idx=aid,
                name=name,
                aid=aid,
                jid=jid,
                base_kp=float(-model.actuator_biasprm[aid, 1]),
                base_kv=float(-model.actuator_biasprm[aid, 2]),
                base_limited=bool(model.actuator_forcelimited[aid]),
                base_forcerange=model.actuator_forcerange[aid].copy(),
            )
        )
    return channels


def find_leds(model: mujoco.MjModel) -> list[LedBinding]:
    leds: list[LedBinding] = []
    for gid in range(int(model.ngeom)):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
        m = LED_NAME_RE.match(name)
        if not m:
            continue
        bit = int(m.group(1))
        if bit >= 32:
            continue
        on_rgba = model.geom_rgba[gid].copy()
        off_rgba = on_rgba.copy()
        off_rgba[:3] *= 0.2
        leds.append(LedBinding(bit=bit, gid=gid, on_rgba=on_rgba, off_rgba=off_rgba))
    return leds


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--scene", type=Path, required=True, help="Path to MuJoCo XML scene")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9870)
    ap.add_argument("--ctrl-host", default="127.0.0.1")
    ap.add_argument("--ctrl-port", type=int, default=9871)
    ap.add_argument("--ticks", type=int, default=5, help="RTOS ticks (ms) per lockstep step")
    ap.add_argument(
        "--timeout",
        type=float,
        default=None,
        help="Lockstep TCP timeout in seconds (0 = wait indefinitely for GDB; default: 0 with viewer, 5 headless)",
    )
    ap.add_argument("--viewer", choices=("none", "viser", "native"), default="none")
    ap.add_argument("--viser-port", type=int, default=8080)
    ap.add_argument("--realtime", action="store_true")
    ap.add_argument("--max-sim-s", type=float, default=0.0)
    args = ap.parse_args()

    scene_path = args.scene.resolve()
    if not scene_path.is_file():
        print(f"error: scene file not found: {scene_path}", file=sys.stderr)
        sys.exit(1)

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    channels = find_channels(model)
    leds = find_leds(model)
    for ch in channels:
        ch.apply_cmd(model, data, "I", 0.0, 0.0)
    for led in leds:
        led.apply(model, 0)

    step_dt_s = args.ticks * 0.001
    n_substeps = max(1, round(step_dt_s / float(model.opt.timestep)))

    viewer_viser = None
    viewer_native = None
    if args.viewer == "viser":
        viewer_viser = ViserBridge(model, data, args.viser_port)
    elif args.viewer == "native":
        mj_viewer = importlib.import_module("mujoco.viewer")
        viewer_native = mj_viewer.launch_passive(model, data)

    cmd_queue: queue.Queue[tuple[socket.socket, dict]] = queue.Queue()
    ctrl_srv = CtrlServer(args.ctrl_host, args.ctrl_port, cmd_queue)

    eff_timeout = args.timeout if args.timeout is not None else (0.0 if args.viewer != "none" else 5.0)
    sim = LineSocket(args.host, args.port, timeout=eff_timeout, wait_forever=(eff_timeout <= 0.0))
    try:
        hello_reply = sim.request(f"H {PROTO_VERSION}")
        if hello_reply != f"OK {PROTO_VERSION}":
            raise RuntimeError(f"Protocol handshake failed: sent 'H {PROTO_VERSION}', got '{hello_reply}'")

        print(
            f"Lockstep running: scene={scene_path.name}, channels={len(channels)}, "
            f"leds={len(leds)}, ticks={args.ticks}ms, ctrl={args.ctrl_host}:{args.ctrl_port}, "
            f"viewer={args.viewer}"
        )

        in_mask = 0
        out_mask = 0
        last_cmds: list[tuple[int, str, float, float]] = []
        sim_ms = 0
        start_ms: int | None = None
        next_wall = time.monotonic()
        last_vis = 0.0
        running = True

        while running:
            if viewer_native is not None and not viewer_native.is_running():
                break

            ctrl_srv.poll()
            while not cmd_queue.empty():
                conn, cmd = cmd_queue.get_nowait()
                op = cmd.get("op")
                if op == "stop":
                    running = False
                    break
                elif op == "status":
                    ctrl_srv.send_reply(conn, {
                        "t_ms": sim_ms,
                        "in_mask": in_mask,
                        "out_mask": out_mask,
                        "joints": [ch.feedback_dict(data) for ch in channels],
                        "cmds": [
                            {"id": cid, "mode": m, "target": t, "eff_lim": lim}
                            for cid, m, t, lim in last_cmds
                        ],
                    })
                elif op == "set_in":
                    in_mask = int(cmd["mask"]) & 0xFFFFFFFF
                elif op == "set_bit":
                    bit = int(cmd["bit"])
                    if 0 <= bit < 32:
                        if cmd.get("value"):
                            in_mask |= 1 << bit
                        else:
                            in_mask &= ~(1 << bit)
                elif op == "shove":
                    cid = int(cmd.get("id", 0))
                    delta = float(cmd["delta"])
                    if 0 <= cid < len(channels):
                        jid = channels[cid].jid
                        jtype = int(model.jnt_type[jid])
                        if jtype in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
                            qadr = int(model.jnt_qposadr[jid])
                            val = float(data.qpos[qadr]) + delta
                            if bool(model.jnt_limited[jid]):
                                lo, hi = float(model.jnt_range[jid, 0]), float(model.jnt_range[jid, 1])
                                val = max(lo, min(hi, val))
                            data.qpos[qadr] = val
                            mujoco.mj_forward(model, data)
                elif op == "uart":
                    line = str(cmd.get("line", "")).strip()
                    if line:
                        reply = sim.request(f"U {line}")
                        ctrl_srv.send_reply(conn, {"ok": reply == "OK", "reply": reply})
                    else:
                        ctrl_srv.send_reply(conn, {"ok": False, "reply": "ERR empty"})
                elif op == "reset":
                    mujoco.mj_resetData(model, data)
                    for ch in channels:
                        ch.apply_cmd(model, data, "I", 0.0, 0.0)
                    mujoco.mj_forward(model, data)
                    in_mask = 0
                    out_mask = 0
                    last_cmds = []
                    for led in leds:
                        led.apply(model, out_mask)
                    reply = sim.request("R")
                    if reply != "OK":
                        raise RuntimeError(f"Reset failed: {reply}")

            if not running:
                break

            for _ in range(n_substeps):
                mujoco.mj_step(model, data)

            parts = [f"S {args.ticks}", f"in=0x{in_mask:x}"]
            parts.extend(ch.joint_token(data) for ch in channels)
            reply = sim.request(" ".join(parts))

            sim_ms, out_mask, last_cmds = parse_ack(reply)
            if start_ms is None:
                start_ms = sim_ms

            by_id = {ch.idx: ch for ch in channels}
            for cid, mode_ch, target, eff_lim in last_cmds:
                ch = by_id.get(cid)
                if ch is not None:
                    ch.apply_cmd(model, data, mode_ch, target, eff_lim)

            for led in leds:
                led.apply(model, out_mask)

            now = time.monotonic()
            if (now - last_vis) >= (1.0 / 30.0):
                last_vis = now
                if viewer_viser is not None:
                    viewer_viser.sync(leds, out_mask)
                if viewer_native is not None:
                    viewer_native.sync()

            if args.max_sim_s > 0.0 and (sim_ms - start_ms) >= args.max_sim_s * 1000.0:
                break

            if args.realtime:
                next_wall += step_dt_s
                rem = next_wall - time.monotonic()
                if rem > 0.0:
                    time.sleep(rem)
                elif rem < -0.1:
                    next_wall = time.monotonic()

    except KeyboardInterrupt:
        print("\nInterrupted.", file=sys.stderr)
    except socket.timeout:
        print(
            f"\nLockstep timeout after {eff_timeout:.1f}s: sim_app stopped responding "
            "(possible starving task, deadlock, configASSERT, or crash — run under gdb).",
            file=sys.stderr,
        )
        sys.exit(2)
    finally:
        ctrl_srv.close()
        sim.close()


if __name__ == "__main__":
    main()