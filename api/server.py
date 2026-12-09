#!/usr/bin/env python3 -I
"""
arbiter simulation/synthesis HTTP service.

Endpoints
---------
GET  /health            : service + tool availability
POST /simulate          : body = scenario JSON (<=512 cycles, see
                          sim/golden_rtl.py Scenario). Runs Icarus simulation
                          of rtl/arbiter.v with sim/tb_vector.v, differential
                          checks against the cycle-accurate Python model,
                          spec invariant checks, and (optionally) Yosys
                          synthesis metrics when "synthesize": true.
GET  /canonical         : run the built-in canonical scenarios + synthesis and
                          return the consolidated report.

The service uses only the Python standard library; iverilog/vvp/yosys are
provided by the Docker image (or a user-space toolchain discovered by
sim/run_api.py).
"""
import json
import os
import sys
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "sim"))

import run_api  # noqa: E402


class Handler(BaseHTTPRequestHandler):
    server_version = "ArbiterSimAPI/1.0"

    def _send(self, code: int, obj: dict):
        body = json.dumps(obj, indent=1, default=str).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):
        sys.stderr.write("[api] %s - %s\n" % (self.address_string(), fmt % args))

    def do_GET(self):
        if self.path.split("?")[0] == "/health":
            self._send(200, {
                "status": "ok",
                "rtl": run_api.RTL,
                "iverilog": run_api.tool_bin("iverilog", "IVERILOG_BIN"),
                "vvp": run_api.tool_bin("vvp", "VVP_BIN"),
                "yosys": run_api.tool_bin("yosys", "YOSYS_BIN"),
                "compiled_tb": str(run_api.VVP_EXE),
            })
        elif self.path.split("?")[0] == "/canonical":
            try:
                run_api.compile_vector_tb()
                synth = run_api.synthesize()
                out = {"synthesis": synth, "scenarios": {}}
                for key, sc in [("deadline_normal", run_api.deadline_scenario(False)),
                                ("deadline_urgent", run_api.deadline_scenario(True)),
                                ("policy_handcraft", run_api.policy_handcraft_scenario())]:
                    res = run_api.run_simulation(sc)
                    out["scenarios"][key] = {
                        "pass": res["pass"],
                        "packet_order": res["packet_order"],
                        "checks": res["checks"],
                        "differential": res["differential"],
                        "rtl_output_events": res["rtl_output_events"],
                    }
                self._send(200, out)
            except Exception as e:  # noqa: BLE001
                self._send(500, {"error": str(e), "trace": traceback.format_exc()})
        else:
            self._send(404, {"error": "not found", "endpoints":
                             ["GET /health", "POST /simulate", "GET /canonical"]})

    def do_POST(self):
        if self.path.split("?")[0] != "/simulate":
            self._send(404, {"error": "not found"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0 or length > 4 * 1024 * 1024:
                self._send(400, {"error": "invalid or empty body (max 4 MiB)"})
                return
            raw = self.rfile.read(length)
            scenario = json.loads(raw.decode("utf-8"))
            if int(scenario.get("cycles", 512)) > 512:
                self._send(400, {"error": "cycles must be <= 512"})
                return
            run_api.compile_vector_tb()
            result = run_api.run_simulation(scenario)
            if scenario.get("synthesize"):
                result["synthesis"] = run_api.synthesize()
            self._send(200, result)
        except json.JSONDecodeError as e:
            self._send(400, {"error": f"bad JSON: {e}"})
        except Exception as e:  # noqa: BLE001
            self._send(500, {"error": str(e), "trace": traceback.format_exc()})


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=os.environ.get("API_HOST", "0.0.0.0"))
    ap.add_argument("--port", type=int, default=int(os.environ.get("API_PORT", "8080")))
    args = ap.parse_args()
    run_api.compile_vector_tb()
    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"arbiter sim API listening on http://{args.host}:{args.port}", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


if __name__ == "__main__":
    main()
