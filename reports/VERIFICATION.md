# Arbiter verification summary

## Synthesis (Yosys 0.23, generic flow)

- Flip-flop bits: **90** (limit 240)
- Latches: **0**
- FF cells: $_SDFFE_PP0P_=82, $_SDFF_PP0_=8
- Standard `synth -top arbiter` (with ABC) gives the same **90 FF / 0 latch** result.

## Directed testbench (`tb/tb_arbiter.v`, Icarus 11)

- `TB_PASS: all directed checks passed` (see `tb_arbiter.log`)
- T2 four x 4-beat normal simultaneous: order 0->1->2->3, measured span 22 cycles by the TB tags (API true-handshake metric span 21 from arrival tag 8 to last tail at cycle 29; intrinsic first-valid->last-completion = 20), limit 24.
- T3 all-urgent four x4: same order/span (cap does not block when no normal waits).
- T4 mixed lengths 1/4/2/3 under periodic backpressure: order and per-packet payload integrity preserved.
- T5 urgent priority + two-urgent cap + per-class RR continuity: 10/10 packets in the exact expected order `U0 U1 N2 N3 | U3 N0 N1 | U0 U1 N2`.

## API/random differential (`sim/run_api.py`)

Every random scenario is simulated by the real RTL and compared cycle-by-cycle (all output registers + registered ready and every handshake event) against the independent Python cycle model, and checked for beat provenance, completeness, ordering and framing.

- `reports/random1`: 200/200 scenarios pass; 1193 packets / 2933 output beats; differential differences = 0.
- `reports/random2`: 400/400 scenarios pass; 2415 packets / 6033 output beats; differential differences = 0.
- Combined random stress: **600 scenarios, 3608 packets, 8966 beats, 0 mismatches**.

## Canonical API scenarios

- `deadline_normal`: pass=True, packets=4, trace in `deadline_normal_trace.txt`.
- `deadline_urgent`: pass=True, packets=4, trace in `deadline_urgent_trace.txt`.
- `policy_handcraft`: pass=True, packets=10, trace in `policy_handcraft_trace.txt`.
