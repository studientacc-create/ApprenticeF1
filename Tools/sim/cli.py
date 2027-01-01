#!/usr/bin/env python3
"""CLI for Tools/sim/mujoco_runner.py (port 9871)."""

import argparse
import cmd
import json
import math
import shlex
import socket
import time


class RunnerClient:
    def __init__(self, host: str, port: int):
        self.sock = socket.create_connection((host, port), timeout=5.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = bytearray()

    def send(self, obj: dict) -> None:
        self.sock.sendall((json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8"))

    def request(self, obj: dict) -> dict:
        self.send(obj)
        while True:
            nl = self.buf.find(b"\n")
            if nl >= 0:
                line = bytes(self.buf[:nl]).decode("utf-8")
                del self.buf[: nl + 1]
                return json.loads(line)
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("mujoco_runner closed connection")
            self.buf.extend(chunk)

    def close(self) -> None:
        self.sock.close()


class SimCli(cmd.Cmd):
    intro = "Sim CLI connected. Type 'help' for commands."
    prompt = "sim> "

    def __init__(self, client: RunnerClient):
        super().__init__()
        self.c = client

    def emptyline(self) -> bool:
        return False

    def onecmd(self, line: str) -> bool:
        line = line.split("#", 1)[0].strip()
        if not line:
            return False
        try:
            return super().onecmd(line)
        except Exception as exc:
            print(f"error: {exc}")
            return False

    def do_status(self, _arg: str) -> None:
        """Print simulation time, I/O masks, joints, and latest actuator commands."""
        st = self.c.request({"op": "status"})
        print(f"t={st['t_ms'] / 1000.0:.3f}s  in=0x{st['in_mask']:x}  out=0x{st['out_mask']:x}")
        cmd_map = {c["id"]: c for c in st["cmds"]}
        for j in st["joints"]:
            c = cmd_map.get(j["id"])
            cmd_txt = f"{c['mode']} tgt={c['target']:+.3f} lim={c['eff_lim']:.2f}" if c else "—"
            print(
                f"  [{j['id']}] {j['name']:10s} "
                f"pos={math.degrees(j['pos']):+7.2f}deg ({j['pos']:+.3f}rad)  "
                f"vel={j['vel_rpm']:+7.2f}rpm  eff={j['eff']:+6.2f} | {cmd_txt}"
            )

    def do_btn(self, arg: str) -> None:
        """Set one input bit: btn <bit> <0|1>"""
        toks = shlex.split(arg)
        if len(toks) != 2:
            print("usage: btn <bit> <0|1>")
            return
        self.c.send({"op": "set_bit", "bit": int(toks[0]), "value": bool(int(toks[1]))})

    def do_tap(self, arg: str) -> None:
        """Pulse an input bit HIGH then LOW: tap <bit> [hold_ms]"""
        toks = shlex.split(arg)
        if len(toks) not in (1, 2):
            print("usage: tap <bit> [hold_ms]")
            return
        bit = int(toks[0])
        hold_ms = int(toks[1]) if len(toks) == 2 else 100
        self.c.send({"op": "set_bit", "bit": bit, "value": True})
        time.sleep(max(1, hold_ms) / 1000.0)
        self.c.send({"op": "set_bit", "bit": bit, "value": False})

    def do_in(self, arg: str) -> None:
        """Set full input bitmask: in <mask> (e.g. 0x05 or 5)"""
        toks = shlex.split(arg)
        if len(toks) != 1:
            print("usage: in <mask>")
            return
        self.c.send({"op": "set_in", "mask": int(toks[0], 0)})

    def do_shove(self, arg: str) -> None:
        """Offset a joint position in degrees: shove <delta_deg> [id]"""
        toks = shlex.split(arg)
        if len(toks) not in (1, 2):
            print("usage: shove <delta_deg> [id]")
            return
        delta_rad = math.radians(float(toks[0]))
        cid = int(toks[1]) if len(toks) == 2 else 0
        self.c.send({"op": "shove", "id": cid, "delta": delta_rad})

    def do_uart(self, arg: str) -> None:
        """Send an ASCII line to simulated UART RX: uart <line> (e.g. uart kp 0.5)"""
        line = arg.strip()
        if not line:
            print("usage: uart <line>")
            return
        resp = self.c.request({"op": "uart", "line": line})
        if not resp.get("ok"):
            print(resp.get("reply", "ERR"))

    def do_reset(self, _arg: str) -> None:
        """Reset MuJoCo state and send R to sim_app."""
        self.c.send({"op": "reset"})

    def do_stop(self, _arg: str) -> bool:
        """Stop mujoco_runner.py and exit CLI."""
        self.c.send({"op": "stop"})
        return True

    def do_quit(self, _arg: str) -> bool:
        """Exit CLI (leaves mujoco_runner running)."""
        return True

    def do_exit(self, arg: str) -> bool:
        return self.do_quit(arg)

    def do_EOF(self, _arg: str) -> bool:
        print()
        return True


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9871)
    ap.add_argument("command", nargs="*", help="Optional single command to execute and exit")
    args = ap.parse_args()

    client = RunnerClient(args.host, args.port)
    try:
        shell = SimCli(client)
        if args.command:
            shell.onecmd(" ".join(shlex.quote(t) for t in args.command))
        else:
            shell.cmdloop()
    finally:
        client.close()


if __name__ == "__main__":
    main()