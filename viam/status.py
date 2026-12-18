"""Poll a local viam-server until every resource in its config is ready, then print a table.

    ~/env_viam/bin/python viam/status.py CONFIG.json [--addr 127.0.0.1:8080] [--timeout 90] [--once]

Exit 0 when every component and service named in CONFIG.json reports STATE_READY; exit 2 with the
failing resources named when the timeout passes (or at once with --once); exit 3 when the server
cannot be reached within the timeout. Resources the server never lists (an unregistered model, a
module that failed to start) count as failures too, since the machine status only carries what the
resource manager knows about. Used by viam/run.sh; needs nothing but the Viam Python SDK.
"""
import argparse, asyncio, json, os, sys, time

from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.proto.robot import ResourceStatus

STATE = {v: k.replace("STATE_", "").lower() for k, v in ResourceStatus.State.items()}


def expected_resources(config_path):
    with open(config_path) as fh:
        cfg = json.load(fh)
    want = {}
    for section, default_api in (("components", None), ("services", None)):
        for r in cfg.get(section, []):
            api = r.get("api") or f"rdk:{section[:-1]}:{r.get('type', '?')}"
            want[(api, r["name"])] = r.get("model", "")
    return cfg, want


async def snapshot(addr):
    opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True, timeout=5), refresh_interval=0)
    robot = await RobotClient.at_address(addr, opts)
    try:
        status = await robot.get_machine_status()
    finally:
        await robot.close()
    seen = {}
    for r in status.resources:
        n = r.name
        api = f"{n.namespace}:{n.type}:{n.subtype}"
        seen[(api, n.name)] = (STATE.get(r.state, str(r.state)), r.error or "")
    return seen


def table(want, seen):
    rows = []
    for (api, name), model in sorted(want.items()):
        state, err = seen.get((api, name), ("missing", "not in the machine status"))
        rows.append((name, api.split(":")[-1], model, state, err.replace("\n", " ")[:90]))
    w = [max(len(str(r[i])) for r in rows + [("name", "api", "model", "state", "error")]) for i in range(4)]
    out = [f"{'name':{w[0]}}  {'api':{w[1]}}  {'model':{w[2]}}  {'state':{w[3]}}  error"]
    for r in rows:
        out.append(f"{r[0]:{w[0]}}  {r[1]:{w[1]}}  {r[2]:{w[2]}}  {r[3]:{w[3]}}  {r[4]}")
    return "\n".join(out)


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("config")
    ap.add_argument("--addr", default=None, help="host:port; default from the config's network.bind_address")
    ap.add_argument("--timeout", type=float, default=90.0)
    ap.add_argument("--once", action="store_true", help="one snapshot, no waiting")
    ap.add_argument("--interval", type=float, default=1.0)
    a = ap.parse_args()
    cfg, want = expected_resources(a.config)
    addr = a.addr or cfg.get("network", {}).get("bind_address", "127.0.0.1:8080")
    t0 = time.monotonic(); seen = None; last_err = None
    while True:
        try:
            seen = await snapshot(addr)
        except Exception as e:  # server not up yet
            last_err = f"{type(e).__name__}: {str(e)[:120]}"
            seen = None
        if seen is not None:
            ready = all(seen.get(k, ("missing", ""))[0] == "ready" for k in want)
            if ready or a.once or time.monotonic() - t0 > a.timeout:
                print(table(want, seen))
                bad = [k[1] for k in want if seen.get(k, ("missing", ""))[0] != "ready"]
                extra = sorted(f"{api.split(':')[-1]}/{n}" for (api, n) in seen if (api, n) not in want and n != "builtin")
                print(f"RESULT status: {len(want) - len(bad)}/{len(want)} ready after {time.monotonic() - t0:.1f} s"
                      + (f"; not ready: {', '.join(bad)}" if bad else "")
                      + (f"; also present: {', '.join(extra)}" if extra else ""), flush=True)
                sys.exit(0 if not bad else 2)
        elif a.once or time.monotonic() - t0 > a.timeout:
            print(f"RESULT status: no answer from {addr} after {time.monotonic() - t0:.1f} s ({last_err})", flush=True)
            sys.exit(3)
        await asyncio.sleep(a.interval)


if __name__ == "__main__":
    asyncio.run(main())
