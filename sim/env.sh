# Source this to expose iverilog/vvp/yosys.
# Uses the user-space Debian extraction under /home/node/eda when present
# (this sandbox has no root/apt); otherwise relies on tools already in PATH
# (e.g. the Docker image installs iverilog/yosys system-wide).
if [ -d /home/node/eda/root/usr/bin ]; then
  export PATH="/home/node/eda/root/usr/bin:$PATH"
  export LD_LIBRARY_PATH="/home/node/eda/root/usr/lib/x86_64-linux-gnu:/home/node/eda/root/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  export IVERILOG_PREFIX="/home/node/eda/root/usr"
fi
