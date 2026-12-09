#!/usr/bin/env python3 -I
"""
run_api.py — simulation + synthesis engine for the arbiter task.

Implements the described API pipeline locally:
  * input:  a scenario with <=512 cycles of rst / m_ready and four channels of
            arrival-tagged 32-bit packet beats (see Scenario in golden_rtl.py)
  * RTL simulation: compiles rtl/arbiter.v once with sim/tb_vector.v
            (Icarus Verilog), runs one vvp per scenario in an isolated dir,
            parses true handshake events and the per-cycle trace
  * golden: cycle-accurate Python port (sim/golden_rtl.py) is differentially
            compared against the real RTL trace/events
  * checks: beat provenance / completeness / ordering, packet framing, the
            <=24-cycle deadline for the canonical four x4 simultaneous case
  * synthesis: Yosys generic flow returns latch count and flip-flop bit count

Also serves as the backend for api/server.py and can be used from the CLI.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from golden_rtl import Scenario, simulate, reconstruct_packets  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
RTL = os.environ.get("ARBITER_RTL", str(ROOT / "rtl" / "arbiter.v"))
TBV = str(ROOT / "sim" / "tb_vector.v")
BUILD = Path(os.environ.get("GSB_BUILD", "/tmp/gsb/build_api"))
VVP_EXE = BUILD / "tb_vector.vvp"

EDA_PREFIX = Path("/home/node/eda/root")


def tool_bin(name: str, env_var: str) -> str:
    if os.environ.get(env_var):
        return os.environ[env_var]
    found = shutil.which(name)
    if found:
        return found
    cand = EDA_PREFIX / "usr" / "bin" / name
    if cand.exists():
        return str(cand)
    return name


def tool_env() -> dict:
    env = os.environ.copy()
    libs = [str(EDA_PREFIX / "usr" / "lib" / "x86_64-linux-gnu"),
            str(EDA_PREFIX / "lib" / "x86_64-linux-gnu")]
    existing = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = ":".join(libs + ([existing] if existing else []))
    if EDA_PREFIX.exists():
        env["IVERILOG_PREFIX"] = str(EDA_PREFIX / "usr")
        env["PATH"] = str(EDA_PREFIX / "usr" / "bin") + ":" + env.get("PATH", "")
    return env


def compile_vector_tb(force: bool = False) -> Path:
    BUILD.mkdir(parents=True, exist_ok=True)
    if VVP_EXE.exists() and not force:
        return VVP_EXE
    iverilog = tool_bin("iverilog", "IVERILOG_BIN")
    cmd = [iverilog, "-g2005", "-Wall", "-o", str(VVP_EXE), RTL, TBV]
    p = subprocess.run(cmd, capture_output=True, text=True, env=tool_env(), timeout=180)
    if p.returncode != 0:
        raise RuntimeError(f"iverilog compile failed:\n{p.stdout}\n{p.stderr}")
    return VVP_EXE


# ---------------------------------------------------------------------------
# scenario <-> scenario.mem encoding
# ---------------------------------------------------------------------------
MAGIC = 0x5AA50001


def encode_mem(sc: Scenario) -> list:
    N = max(1, int(sc.cycles))
    words = [MAGIC, N, sum(len(c) for c in sc.beats)]
    for t in range(N):
        rst = sc.rst[t] if t < len(sc.rst) else 0
        rdy = sc.ready[t] if t < len(sc.ready) else 1
        words.append((int(rst) & 1) | ((int(rdy) & 1) << 1))
    for ch in range(4):
        for b in sc.beats[ch]:
            words.append((((ch & 0xF) << 24) | (int(b.cycle) & 0x3FF)))
            words.append(int(b.data) & 0xFFFFFFFF)
            words.append(((int(b.urg) & 1) << 1) | (int(b.tail) & 1))
    if len(words) > 8192:
        raise ValueError(f"scenario too large for tb_vector mem: {len(words)} words")
    return words


def write_mem(path: Path, words: list):
    with open(path, "w") as f:
        for w in words:
            f.write(f"{w & 0xFFFFFFFF:08X}\n")


# ---------------------------------------------------------------------------
# parse TB outputs
# ---------------------------------------------------------------------------
def parse_events(path: Path) -> list:
    out = []
    if not path.exists():
        return out
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if len(parts) < 5:
            continue
        cyc, ch, data, tail, urg = parts[:5]
        out.append({"cycle": int(cyc), "ch": int(ch),
                    "data": int(data, 16), "tail": int(tail), "urg": int(urg)})
    return out


def parse_trace(path: Path) -> dict:
    rows = {}
    if not path.exists():
        return rows
    for line in path.read_text().splitlines():
        p = line.split()
        if len(p) < 8:
            continue
        cyc = int(p[0])
        rows[cyc] = {"m_valid": int(p[1]), "m_data": int(p[2], 16),
                     "m_tail": int(p[3]), "m_urg": int(p[4]), "m_ch": int(p[5]),
                     "s_ready": int(p[6], 16), "s_valid": int(p[7], 16)}
    return rows


# ---------------------------------------------------------------------------
# spec invariant checks on the REAL RTL trace
# ---------------------------------------------------------------------------
def check_invariants(sc: Scenario, out_ev: list, in_ev: list, trace: dict) -> list:
    checks = []

    def add(name, ok, detail=""):
        checks.append({"check": name, "pass": bool(ok), "detail": detail})

    # 1) ingress beats exactly match the scenario schedule, per channel/order
    for ch in range(4):
        expected = [{"cycle": b.cycle, "data": b.data, "tail": b.tail, "urg": b.urg}
                    for b in sc.beats[ch]]
        got = [e for e in in_ev if e["ch"] == ch]
        ok = len(got) == len(expected)
        detail = f"ch{ch}: ingress {len(got)}/{len(expected)} beats"
        if ok:
            for i, (g, e) in enumerate(zip(got, expected)):
                if g["data"] != e["data"] or g["tail"] != e["tail"] or g["urg"] != e["urg"]:
                    ok = False
                    detail += f"; beat{i} mismatch got {g} exp {e}"
                    break
        add(f"ingress_exact_ch{ch}", ok, detail)

    # 2) every injected beat appears exactly once at egress with same fields,
    #    per-channel order preserved
    used = {}
    for ch in range(4):
        used[ch] = [False] * len(sc.beats[ch])
    order_ok = True
    order_detail = []
    out_by_ch = {c: [] for c in range(4)}
    for ev in out_ev:
        out_by_ch[ev["ch"]].append(ev)
    for ch in range(4):
        # match egress sequence to the channel's scheduled beats in order
        exp = sc.beats[ch]
        got = out_by_ch[ch]
        if len(got) != len(exp):
            order_ok = False
            order_detail.append(f"ch{ch}: egress {len(got)} vs injected {len(exp)}")
            continue
        for i, (g, e) in enumerate(zip(got, exp)):
            if g["data"] != e.data or g["tail"] != e.tail or g["urg"] != e.urg:
                order_ok = False
                order_detail.append(f"ch{ch} beat{i}: out {g['data']:08X}/t{g['tail']}/u{g['urg']}"
                                    f" vs in {e.data:08X}/t{e.tail}/u{e.urg}")
    add("egress_provenance_order", order_ok, "; ".join(order_detail) or "all beats matched 1:1 in order")

    # 3) packet framing: tails delimit packets, constant urg/ch, len 1..4,
    #    beat index tags contiguous when encoded
    pkts = reconstruct_packets(out_ev)
    frame_ok = True
    frame_detail = []
    for p in pkts:
        if not p["complete"]:
            frame_ok = False
            frame_detail.append(f"pkt{p['order']} ch{p['ch']} incomplete")
        if not (1 <= p["len"] <= 4):
            frame_ok = False
            frame_detail.append(f"pkt{p['order']} ch{p['ch']} len={p['len']}")
        urgs = {b["urg"] for b in p["beats"]}
        if len(urgs) != 1:
            frame_ok = False
            frame_detail.append(f"pkt{p['order']} ch{p['ch']} urg not constant")
        chs = {b["data"][23:16] for b in p["beats"]} if False else None
        for i, b in enumerate(p["beats"]):
            if (b["data"] >> 24) & 0xFF != 0xA5:
                frame_ok = False
                frame_detail.append(f"pkt{p['order']} bad magic")
            if ((b["data"] >> 16) & 0xFF) != p["ch"]:
                frame_ok = False
                frame_detail.append(f"pkt{p['order']} ch field mismatch")
            if (b["data"] & 0xFF) != i:
                frame_ok = False
                frame_detail.append(f"pkt{p['order']} bidx {b['data']&0xFF} != {i}")
            if i < p["len"] - 1 and b["tail"]:
                frame_ok = False
                frame_detail.append(f"pkt{p['order']} tail early at beat {i}")
        if p["beats"][-1]["tail"] != 1:
            frame_ok = False
    add("packet_framing", frame_ok, "; ".join(frame_detail) or f"{len(pkts)} packets well-formed")

    # 4) deadline for the canonical simultaneous four x4 scenario
    if sc.name.startswith("deadline"):
        arr = min(b.cycle for ch in sc.beats for b in ch)
        last_end = max(p["end_cycle"] for p in pkts) if pkts else -1
        # spec-faithful metric: from first cycle any channel presents a valid
        # beat (trace s_valid) to the last true tail handshake.
        first_present = min((c for c, r in trace.items() if r["s_valid"] & 0xF),
                            default=arr)
        span_tag = last_end - arr
        span_present = last_end - first_present
        add("deadline_24_from_arrival_tag", span_tag <= 24,
            f"arrival_tag={arr} last_tail_handshake_cyc={last_end} span={span_tag}")
        add("deadline_24_from_first_valid", span_present <= 24,
            f"first_s_valid_cyc={first_present} last_end={last_end} span={span_present}")

    # 5) no output valid in the first cycle after reset (trace cyc==1 is reset)
    if trace:
        c1 = trace.get(1)
        add("reset_no_valid_cyc1", c1 is not None and c1["m_valid"] == 0,
            f"cyc1 m_valid={c1['m_valid'] if c1 else 'NA'}")
    return checks, pkts


# ---------------------------------------------------------------------------
# synthesis metrics
# ---------------------------------------------------------------------------
def synthesize(rtl: str = RTL) -> dict:
    yosys = tool_bin("yosys", "YOSYS_BIN")
    script = BUILD / "synth_api.ys"
    BUILD.mkdir(parents=True, exist_ok=True)
    script.write_text(
        f"read_verilog -sv {rtl}\n"
        f"hierarchy -top arbiter\n"
        f"proc\n"
        f"opt -full\n"
        f"techmap\n"
        f"dfflegalize -cell $_DFF_P_ 0 -cell $_DFF_PP0_ 0\n"
        f"opt -full\n"
        f"check\n"
        f"stat -json\n"
    )
    p = subprocess.run([yosys, "-s", str(script)], capture_output=True,
                       text=True, env=tool_env(), timeout=300)
    log = p.stdout + p.stderr
    ff_bits = latches = 0
    cell_types = {}
    # extract the stat -json object (last top-level JSON in log)
    js = None
    start = log.rfind('{\n   "creator"')
    if start == -1:
        start = log.find('{\n  "creator"')
    if start != -1:
        depth = 0
        for i in range(start, len(log)):
            if log[i] == '{':
                depth += 1
            elif log[i] == '}':
                depth -= 1
                if depth == 0:
                    try:
                        js = json.loads(log[start:i+1])
                    except Exception:
                        js = None
                    break
    if js:
        mod = js["modules"].get("\\arbiter") or js["modules"].get("arbiter")
        if mod:
            for t, n in mod.get("num_cells_by_type", {}).items():
                cell_types[t] = n
                if "DFF" in t or "$dff" in t.lower():
                    ff_bits += n  # generic cells are 1-bit
                if "DLATCH" in t or "dlatch" in t.lower() or t == "$latch":
                    latches += n
    warnings = [ln for ln in log.splitlines() if "Warning:" in ln or "ERROR" in ln]
    return {"ff_bits": ff_bits, "latches": latches, "cell_types": cell_types,
            "warnings": warnings[:20], "returncode": p.returncode}


# ---------------------------------------------------------------------------
# full scenario run
# ---------------------------------------------------------------------------
def run_simulation(scenario: dict | Scenario, keep_dir: bool = False) -> dict:
    sc = scenario if isinstance(scenario, Scenario) else Scenario.from_dict(scenario)
    vvp = compile_vector_tb()
    rundir = Path(tempfile.mkdtemp(prefix="gsb_run_", dir=str(BUILD)))
    try:
        write_mem(rundir / "scenario.mem", encode_mem(sc))
        vvp_bin = tool_bin("vvp", "VVP_BIN")
        p = subprocess.run([vvp_bin, str(VVP_EXE)], cwd=str(rundir),
                           capture_output=True, text=True, env=tool_env(), timeout=120)
        sim_log = p.stdout + p.stderr
        out_ev = parse_events(rundir / "events.txt")
        in_ev = parse_events(rundir / "in_events.txt")
        trace = parse_trace(rundir / "trace.txt")

        K = sc.cycles + 120
        gold = simulate(sc, max_cycles=K)
        g_out = gold["out_events"]
        g_in = gold["in_events"]

        def ev_key(e):
            return (e["cycle"], e["ch"], e["data"], e["tail"], e["urg"])

        diffs = []
        if [ev_key(e) for e in out_ev] != [ev_key(e) for e in g_out]:
            for i, (a, b) in enumerate(zip(out_ev, g_out)):
                if ev_key(a) != ev_key(b):
                    diffs.append({"type": "out_event", "index": i,
                                  "rtl": a, "golden": b})
                    break
            if len(out_ev) != len(g_out):
                diffs.append({"type": "out_count", "rtl": len(out_ev),
                              "golden": len(g_out)})
        if [ev_key(e) for e in in_ev] != [ev_key(e) for e in g_in]:
            diffs.append({"type": "in_event_mismatch",
                          "rtl_n": len(in_ev), "golden_n": len(g_in)})

        # cycle trace comparison (output regs + registered ready)
        trace_diffs = 0
        trace_examples = []
        gmap = {r["cycle"]: r for r in gold["trace"]}
        for cyc, row in trace.items():
            g = gmap.get(cyc)
            if not g:
                continue
            for f_rtl, f_g in (("m_valid", "m_valid"), ("m_data", "m_data"),
                               ("m_tail", "m_tail"), ("m_urg", "m_urg"),
                               ("m_ch", "m_ch"), ("s_ready", "s_ready")):
                if row[f_rtl] != g[f_g]:
                    trace_diffs += 1
                    if len(trace_examples) < 5:
                        trace_examples.append({"cycle": cyc, "field": f_rtl,
                                               "rtl": row[f_rtl], "golden": g[f_g]})
        checks, pkts = check_invariants(sc, out_ev, in_ev, trace)
        all_pass = (p.returncode == 0 and not diffs and trace_diffs == 0
                    and all(c["pass"] for c in checks))
        result = {
            "name": sc.name,
            "cycles_input": sc.cycles,
            "sim_returncode": p.returncode,
            "sim_log_tail": [l for l in sim_log.splitlines() if "TBV" in l][-6:],
            "rtl_output_events": out_ev,
            "rtl_ingress_events": in_ev,
            "trace": [trace[c] | {"cycle": c} for c in sorted(trace)],
            "packets": pkts,
            "packet_order": [{"order": p["order"], "ch": p["ch"], "urg": p["urg"],
                              "len": p["len"], "start_cycle": p["start_cycle"],
                              "end_cycle": p["end_cycle"]} for p in pkts],
            "differential": {"event_diffs": diffs, "trace_diffs": trace_diffs,
                              "trace_examples": trace_examples},
            "checks": checks,
            "pass": all_pass,
        }
        if keep_dir:
            result["rundir"] = str(rundir)
        else:
            shutil.rmtree(rundir, ignore_errors=True)
        return result
    except Exception as ex:
        shutil.rmtree(rundir, ignore_errors=True)
        raise


# ---------------------------------------------------------------------------
# scenario builders
# ---------------------------------------------------------------------------
def tag_data(ch: int, pid: int, bidx: int) -> int:
    return (0xA5 << 24) | ((ch & 0xFF) << 16) | ((pid & 0xFF) << 8) | (bidx & 0xFF)


def deadline_scenario(urgent: bool = False, name: str = "deadline") -> dict:
    N = 40
    rst = [1, 1, 1, 0] + [0] * (N - 4)
    ready = [1] * N
    arr = 8
    chans = []
    for ch in range(4):
        beats = []
        for b in range(4):
            beats.append({"cycle": arr, "data": f"0x{tag_data(ch, 0x10+ch, b):08X}",
                          "tail": 1 if b == 3 else 0, "urg": 1 if urgent else 0})
        chans.append({"beats": beats})
    return {"name": name + ("_urg" if urgent else "_normal"), "cycles": N,
            "rst": rst, "ready": ready, "channels": chans}


def policy_handcraft_scenario() -> dict:
    """Mirrors tb_arbiter T5 through the vector API (3 waves, 10 packets)."""
    N = 160
    rst = [1, 1, 1, 0] + [0] * (N - 4)
    ready = [1] * N
    chans = [{"beats": []} for _ in range(4)]
    t = 10

    def pkt(ch, length, urg, pid, at):
        for b in range(length):
            chans[ch]["beats"].append(
                {"cycle": at, "data": f"0x{tag_data(ch, pid, b):08X}",
                 "tail": 1 if b == length - 1 else 0, "urg": int(urg)})

    # wave 1
    pkt(0, 1, 1, 40, t); pkt(1, 1, 1, 41, t)
    pkt(2, 1, 0, 42, t); pkt(3, 1, 0, 43, t)
    # wave 2 (later)
    pkt(3, 2, 1, 44, t + 30)
    pkt(0, 1, 0, 45, t + 30); pkt(1, 1, 0, 46, t + 30)
    # wave 3
    pkt(0, 1, 1, 47, t + 70); pkt(1, 1, 1, 48, t + 70)
    pkt(2, 1, 0, 49, t + 70)
    return {"name": "policy_handcraft", "cycles": N, "rst": rst,
            "ready": ready, "channels": chans}


def random_scenario(seed: int, N: int = None) -> dict:
    import random
    rnd = random.Random(seed)
    N = N or rnd.randint(60, 300)
    rst = [1, 1, 1] + [0] * (N - 3)
    mode = rnd.choice(["always", "periodic", "burst", "random"])
    ready = []
    lfsr = rnd.randint(1, 255)
    for t in range(N):
        if mode == "always":
            r = 1
        elif mode == "periodic":
            r = 1 if (t % rnd.choice([5, 7, 9])) < rnd.choice([3, 4, 5]) else 0
        elif mode == "burst":
            # stall bursts
            phase = (t // rnd.randint(4, 10)) % 4
            r = 0 if phase == 0 else 1
        else:
            lfsr = ((lfsr ^ ((lfsr & 1) * 0xB8)) >> 1) | ((lfsr & 1) << 7)
            r = (lfsr >> (rnd.randint(0, 3))) & 1
        ready.append(r)
    chans = [{"beats": []} for _ in range(4)]
    pid = 100
    for ch in range(4):
        npkt = rnd.randint(0, 3)
        t = rnd.randint(6, 14)
        for _ in range(npkt):
            length = rnd.randint(1, 4)
            urg = 1 if rnd.random() < 0.45 else 0
            gap = rnd.randint(0, 6)
            t += gap
            if t > N - 16:
                break
            # Per-packet fixed intra-packet arrival spacing (0 = all beats at
            # the same arrival cycle; 1 = one cycle apart). Monotonic in beat
            # order so the tail always remains the last beat of the packet.
            delta = rnd.choice([0, 0, 1])
            for b in range(length):
                bt = t + b * delta
                if bt >= N - 2:
                    bt = N - 2
                chans[ch]["beats"].append(
                    {"cycle": bt, "data": f"0x{tag_data(ch, pid & 0xFF, b):08X}",
                     "tail": 1 if b == length - 1 else 0, "urg": urg})
            pid += 1
            t += length + rnd.randint(2, 12)
    return {"name": f"random_{seed}", "cycles": N, "rst": rst,
            "ready": ready, "channels": chans}


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--scenario", required=True)
    r.add_argument("--out")
    r.add_argument("--synth", action="store_true")
    rp = sub.add_parser("random")
    rp.add_argument("--seed", type=int, default=1)
    rp.add_argument("--n", type=int, default=1)
    rp.add_argument("--outdir", default=str(ROOT / "reports" / "random"))
    rc = sub.add_parser("canonical")
    rc.add_argument("--outdir", default=str(ROOT / "reports"))
    args = ap.parse_args()

    compile_vector_tb()
    if args.cmd == "run":
        sc = json.load(open(args.scenario))
        res = run_simulation(sc)
        if args.synth:
            res["synthesis"] = synthesize()
        text = json.dumps(res, indent=1, default=str)
        if args.out:
            Path(args.out).write_text(text)
            print(f"wrote {args.out} pass={res['pass']}")
        else:
            print(text)
    elif args.cmd == "random":
        outdir = Path(args.outdir); outdir.mkdir(parents=True, exist_ok=True)
        summary = []
        for s in range(args.seed, args.seed + args.n):
            sc = random_scenario(s)
            res = run_simulation(sc)
            summary.append({"seed": s, "pass": res["pass"],
                            "diffs": res["differential"],
                            "checks_failed": [c for c in res["checks"] if not c["pass"]],
                            "packets": len(res["packets"]),
                            "events": len(res["rtl_output_events"])})
            (outdir / f"rand_{s}.json").write_text(json.dumps(res, indent=1, default=str))
            print(f"seed {s}: pass={res['pass']} pkts={len(res['packets'])} "
                  f"tdiff={res['differential']['trace_diffs']} "
                  f"ediff={len(res['differential']['event_diffs'])}")
        (outdir / "summary.json").write_text(json.dumps(summary, indent=1))
        nfail = sum(1 for x in summary if not x["pass"])
        print(f"RANDOM_BATCH done: {args.n - nfail}/{args.n} passed")
        sys.exit(1 if nfail else 0)
    elif args.cmd == "canonical":
        outdir = Path(args.outdir); outdir.mkdir(parents=True, exist_ok=True)
        synth = synthesize()
        bundle = {"synthesis": synth, "scenarios": {}}
        for key, sc in [("deadline_normal", deadline_scenario(False)),
                        ("deadline_urgent", deadline_scenario(True)),
                        ("policy_handcraft", policy_handcraft_scenario())]:
            res = run_simulation(sc)
            bundle["scenarios"][key] = {
                "pass": res["pass"], "packet_order": res["packet_order"],
                "checks": res["checks"], "differential": res["differential"],
                "rtl_output_events": res["rtl_output_events"],
            }
            print(f"[{key}] pass={res['pass']}")
            for c in res["checks"]:
                print(f"   {'OK ' if c['pass'] else 'FAIL'} {c['check']}: {c['detail']}")
        (outdir / "canonical_report.json").write_text(json.dumps(bundle, indent=1))
        print("SYNTH:", json.dumps({k: synth[k] for k in ('ff_bits','latches','cell_types')}))


if __name__ == "__main__":
    main()
