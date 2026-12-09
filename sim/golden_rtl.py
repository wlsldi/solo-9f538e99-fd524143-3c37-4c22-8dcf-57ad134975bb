#!/usr/bin/env python3 -I
"""
golden_rtl.py — cycle-accurate Python reference of rtl/arbiter.v plus the
reactive source model used by the generated vector testbench.

It is a faithful behavioural port of the RTL micro-architecture
(packet-boundary two-class RR arbiter, urgent streak cap, 2-word skid,
registered s_ready).  The API runner differential-checks the real Verilog
trace/events against this model and independently validates spec invariants.

Cycle convention (matches sim/tb_vector.v):
  * Edge index e is 0-based; event cycle tags are 1-based posedge counts.
  * Edge 0 uses power-up input initial values (rst=1, m_ready=1, sources idle).
  * Edge e>=1 consumes scenario row e-1 for rst / m_ready (the TB drives those
    on the preceding negedge from rst_mem/rdy_mem[cyc-1]).
  * The reactive source driver runs at the same posedge: handshake accounting
    uses the pre-edge s_ready; presentation for the next edge is then updated
    from the arrival-tagged queue.
"""
from dataclasses import dataclass, field
from typing import List, Dict, Any, Tuple, Optional

CH = 4
DW = 32


def mask(n: int, w: int) -> int:
    return n & ((1 << w) - 1)


class ArbiterRTL:
    """Cycle-accurate port of arbiter.v state and transition."""

    def __init__(self):
        self.m_valid = 0
        self.m_data = 0
        self.m_tail = 0
        self.m_urg = 0
        self.m_ch = 0
        self.b_valid = 0
        self.b_data = 0
        self.b_tail = 0
        self.b_urg = 0
        self.b_ch = 0
        self.cnt = 0
        self.g_ch = 0
        self.active = 0
        self.tail_ing = 0
        self.u_ptr = 0
        self.n_ptr = 0
        self.u_streak = 0
        self.s_ready = 0
        self.last_pre_ready = 0

    def reset(self):
        self.__init__()

    @staticmethod
    def rr_pick(ptr: int, req: int) -> int:
        res = ptr & 3
        found = False
        for k in range(4):
            if (not found) and (req & (1 << (((ptr + k) & 3)))):
                res = (ptr + k) & 3
                found = True
        return res

    def edge(self, rst: int, m_ready: int,
             s_valid: int, s_data_flat: int, s_tail: int, s_urg: int) -> Dict[str, Any]:
        """Advance one rising edge using pre-edge register state."""
        events: Dict[str, Any] = {"out_hs": None, "in_hs": []}

        if rst:
            self.reset()
            return events

        wait_u = s_valid & s_urg & 0xF
        wait_n = s_valid & (~s_urg) & 0xF
        has_u = bool(wait_u)
        has_n = bool(wait_n)
        tail_out_hs = self.m_valid and m_ready and self.m_tail

        do_sel = 0
        sel = self.g_ch
        sel_urg = 0
        decide = False
        if (not self.active) and (has_u or has_n):
            decide = True
        elif self.active and tail_out_hs and (has_u or has_n):
            decide = True
        if decide:
            if (self.u_streak >= 2) and has_n:
                sel = self.rr_pick(self.n_ptr, wait_n)
                sel_urg = 0
            elif has_u:
                sel = self.rr_pick(self.u_ptr, wait_u)
                sel_urg = 1
            else:
                sel = self.rr_pick(self.n_ptr, wait_n)
                sel_urg = 0
            do_sel = 1

        pre_ready = self.s_ready
        self.last_pre_ready = pre_ready
        push = 1 if (pre_ready & s_valid) else 0
        push_ch = self.g_ch
        push_data = (s_data_flat >> (push_ch * DW)) & ((1 << DW) - 1)
        push_tail = (s_tail >> push_ch) & 1
        push_urg = (s_urg >> push_ch) & 1
        pop = 1 if (self.m_valid and m_ready) else 0

        if push:
            events["in_hs"].append({"ch": push_ch, "data": push_data,
                                    "tail": push_tail, "urg": push_urg})
        if pop and self.m_valid:
            events["out_hs"] = {"ch": self.m_ch, "data": self.m_data,
                                "tail": self.m_tail, "urg": self.m_urg}

        # skid update
        if pop and push:
            if self.b_valid:
                self.m_valid, self.m_data = 1, self.b_data
                self.m_tail, self.m_urg, self.m_ch = self.b_tail, self.b_urg, self.b_ch
                self.b_valid, self.b_data = 1, push_data
                self.b_tail, self.b_urg, self.b_ch = push_tail, push_urg, push_ch
            else:
                self.m_valid, self.m_data = 1, push_data
                self.m_tail, self.m_urg, self.m_ch = push_tail, push_urg, push_ch
                self.b_valid = 0
        elif pop:
            if self.b_valid:
                self.m_valid, self.m_data = 1, self.b_data
                self.m_tail, self.m_urg, self.m_ch = self.b_tail, self.b_urg, self.b_ch
                self.b_valid = 0
            else:
                self.m_valid = 0
        elif push:
            if not self.m_valid:
                self.m_valid, self.m_data = 1, push_data
                self.m_tail, self.m_urg, self.m_ch = push_tail, push_urg, push_ch
            else:
                self.b_valid, self.b_data = 1, push_data
                self.b_tail, self.b_urg, self.b_ch = push_tail, push_urg, push_ch

        cnt_pre = self.cnt
        if push and not pop:
            self.cnt = mask(cnt_pre + 1, 2)
        elif (not push) and pop:
            self.cnt = mask(cnt_pre - 1, 2)

        # cnt_after mirrors the RTL combinational wire computed from PRE-edge cnt
        cnt_after = cnt_pre
        if push and not pop:
            cnt_after = mask(cnt_pre + 1, 2)
        elif (not push) and pop:
            cnt_after = mask(cnt_pre - 1, 2)

        if do_sel:
            self.active = 1
            self.g_ch = sel
            self.tail_ing = 0
            self.s_ready = 1 << sel
            if sel_urg:
                self.u_ptr = mask(sel + 1, 2)
                self.u_streak = 2 if self.u_streak >= 2 else self.u_streak + 1
            else:
                self.n_ptr = mask(sel + 1, 2)
                self.u_streak = 0
        elif self.active and tail_out_hs:
            self.active = 0
            self.s_ready = 0
        elif self.active:
            if push and push_tail:
                self.tail_ing = 1
                self.s_ready &= ~(1 << self.g_ch) & 0xF
            elif not self.tail_ing:
                if cnt_after <= 1:
                    self.s_ready |= 1 << self.g_ch
                else:
                    self.s_ready &= ~(1 << self.g_ch) & 0xF
            else:
                self.s_ready &= ~(1 << self.g_ch) & 0xF
        else:
            self.s_ready = 0

        return events

    def snapshot(self) -> Dict[str, Any]:
        return {"m_valid": self.m_valid, "m_data": self.m_data,
                "m_tail": self.m_tail, "m_urg": self.m_urg, "m_ch": self.m_ch,
                "s_ready": self.s_ready, "cnt": self.cnt,
                "active": self.active, "g_ch": self.g_ch,
                "u_ptr": self.u_ptr, "n_ptr": self.n_ptr,
                "u_streak": self.u_streak}


@dataclass
class Beat:
    cycle: int
    data: int
    tail: int
    urg: int


@dataclass
class Scenario:
    name: str = "scenario"
    cycles: int = 512
    rst: List[int] = field(default_factory=list)
    ready: List[int] = field(default_factory=list)
    beats: List[List[Beat]] = field(default_factory=lambda: [[], [], [], []])

    @staticmethod
    def from_dict(d: Dict[str, Any]) -> "Scenario":
        sc = Scenario(name=d.get("name", "scenario"),
                      cycles=int(d.get("cycles", 512)))
        sc.rst = [int(x) for x in d.get("rst", [])]
        sc.ready = [int(x) for x in d.get("ready", [])]
        chans = d.get("channels", [{"beats": []} for _ in range(4)])
        for ch in range(4):
            lst = []
            for b in chans[ch].get("beats", []):
                data = b["data"]
                if isinstance(data, str):
                    data = int(data, 16)
                lst.append(Beat(int(b.get("cycle", 0)), int(data) & 0xFFFFFFFF,
                                int(b.get("tail", 0)), int(b.get("urg", 0))))
            sc.beats[ch] = lst  # preserve authoritative beat/packet order;
            # arrival cycle only gates when a beat becomes presentable.
        return sc

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name, "cycles": self.cycles,
            "rst": self.rst, "ready": self.ready,
            "channels": [{"beats": [
                {"cycle": b.cycle, "data": f"0x{b.data:08X}",
                 "tail": b.tail, "urg": b.urg} for b in ch]} for ch in self.beats],
        }


class SourceModel:
    """Reactive per-channel source matching tb_vector.v."""

    def __init__(self, sc: Scenario):
        self.sc = sc
        self.idx = [0, 0, 0, 0]
        self.pres_valid = [0, 0, 0, 0]
        self.pres_data = [0, 0, 0, 0]
        self.pres_tail = [0, 0, 0, 0]
        self.pres_urg = [0, 0, 0, 0]

    def interface(self) -> Tuple[int, int, int, int]:
        flat = 0
        v = t = u = 0
        for c in range(4):
            if self.pres_valid[c]:
                v |= 1 << c
                t |= self.pres_tail[c] << c
                u |= self.pres_urg[c] << c
                flat |= (self.pres_data[c] & 0xFFFFFFFF) << (c * DW)
        return v, flat, t, u

    def edge_driver(self, cyc: int, pre_ready: int, rst: int):
        if rst:
            self.idx = [0, 0, 0, 0]
            self.pres_valid = [0, 0, 0, 0]
            return
        for c in range(4):
            if ((pre_ready >> c) & 1) and self.pres_valid[c]:
                self.idx[c] += 1
            n = len(self.sc.beats[c])
            if self.idx[c] < n:
                b = self.sc.beats[c][self.idx[c]]
                if b.cycle <= cyc:
                    self.pres_valid[c] = 1
                    self.pres_data[c] = b.data
                    self.pres_tail[c] = b.tail
                    self.pres_urg[c] = b.urg
                    continue
            self.pres_valid[c] = 0


def reconstruct_packets(out_events: List[dict]) -> List[dict]:
    pkts: List[dict] = []
    cur = None
    for ev in out_events:
        if cur is None:
            cur = {"ch": ev["ch"], "urg": ev["urg"], "beats": [],
                   "start_cycle": ev["cycle"], "end_cycle": ev["cycle"]}
        cur["beats"].append({"data": ev["data"], "tail": ev["tail"], "urg": ev["urg"]})
        cur["end_cycle"] = ev["cycle"]
        if ev["tail"]:
            pkts.append(cur)
            cur = None
    if cur is not None:
        pkts.append(cur)
    for i, p in enumerate(pkts):
        p["order"] = i
        p["len"] = len(p["beats"])
        p["complete"] = bool(p["beats"][-1]["tail"])
    return pkts


def simulate(sc: Scenario, max_cycles: Optional[int] = None) -> Dict[str, Any]:
    """Full system cycle simulation matching tb_vector.v scheduling."""
    rtl = ArbiterRTL()
    src = SourceModel(sc)
    N = max_cycles or sc.cycles
    in_events: List[dict] = []
    out_events: List[dict] = []
    trace_rows: List[dict] = []

    for e in range(N):
        cyc = e + 1
        if e == 0:
            rst = 1
            m_ready = 1
        else:
            r_i = e - 1
            rst = sc.rst[r_i] if r_i < len(sc.rst) else 0
            m_ready = sc.ready[r_i] if r_i < len(sc.ready) else 1

        s_valid, s_data, s_tail, s_urg = src.interface()
        ev = rtl.edge(rst, m_ready, s_valid, s_data, s_tail, s_urg)

        for h in ev["in_hs"]:
            in_events.append({"cycle": cyc, **h})
        if ev["out_hs"]:
            out_events.append({"cycle": cyc, **ev["out_hs"]})
        trace_rows.append({"cycle": cyc, **rtl.snapshot()})

        pre_ready = rtl.s_ready  # NOTE: rtl.edge already updated; the value used
        # by the edge is captured inside; for source accounting we need the
        # pre-edge ready. Re-derive from events is not enough, so ArbiterRTL
        # exposes last_pre_ready.
        src.edge_driver(cyc, getattr(rtl, "last_pre_ready", 0), rst)

    packets = reconstruct_packets(out_events)
    return {"in_events": in_events, "out_events": out_events,
            "trace": trace_rows, "packets": packets}
