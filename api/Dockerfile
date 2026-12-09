# Simulation + synthesis service for the 4-channel packet merge arbiter.
# Provides Icarus Verilog (simulation) and Yosys (synthesis metrics) plus a
# Python-stdlib HTTP API that drives the same pipeline as sim/run_api.py.
FROM debian:bookworm-slim

ENV DEBIAN_FRONTEND=noninteractive \
    ARBITER_RTL=/app/rtl/arbiter.v \
    GSB_BUILD=/tmp/gsb/build_api \
    API_HOST=0.0.0.0 \
    API_PORT=8080

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        iverilog \
        yosys \
        python3 \
        ca-certificates \
        curl \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app

COPY rtl ./rtl
COPY tb  ./tb
COPY sim ./sim
COPY api ./api

EXPOSE 8080

# The API compiles sim/tb_vector.v once on first request (into GSB_BUILD).
CMD ["python3", "-I", "/app/api/server.py", "--host", "0.0.0.0", "--port", "8080"]
