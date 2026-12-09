# Arbiter deliverable entry points.
#   make tb        - directed self-checking testbench (tb/tb_arbiter.v)
#   make synth     - Yosys synthesis, latch/FF counts -> reports/synth_arbiter.log
#   make canonical - canonical API scenarios + synthesis -> reports/canonical_report.json
#   make random    - 200 randomized differential scenarios (seed 1..200)
#   make api       - start the HTTP simulation service on :8080
#   make compose   - build/start the Docker Compose simulation service
#   make clean      - remove local build artifacts
SHELL := /bin/bash
PYTHON ?= python3
export GSB_BUILD ?= /tmp/gsb/build_api

.PHONY: tb synth canonical random random2 api compose compose-down clean

tb:
	bash sim/run_directed.sh

synth:
	bash sim/synth.sh

canonical:
	$(PYTHON) -I sim/run_api.py canonical

random:
	$(PYTHON) -I sim/run_api.py random --seed 1 --n 200 --outdir reports/random1

random2:
	$(PYTHON) -I sim/run_api.py random --seed 1001 --n 400 --outdir reports/random2

api:
	$(PYTHON) -I api/server.py --host 0.0.0.0 --port 8080

compose:
	docker compose up --build

compose-down:
	docker compose down

clean:
	rm -rf /tmp/gsb/build /tmp/gsb/build_api reports/random*
