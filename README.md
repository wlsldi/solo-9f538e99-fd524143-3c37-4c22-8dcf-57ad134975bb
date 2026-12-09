# 四路 32 位短包合并仲裁器（GSB arbiter）

采集板把 **0～3 四路** 32 位短包并入单条上行线的可综合 Verilog 仲裁模块、
定向自检 testbench，以及与题目描述一致的 **仿真/综合 API 服务**
（Icarus Verilog 仿真 + Yosys 综合，可由 Docker Compose 启动）。

- 单时钟 `clk`、同步高有效复位 `rst`；
- 包长 1～4 拍，每拍带 32 位数据、包尾 `s_tail`、包内恒定急包位 `s_urg`；
- 上行输出带通道号 `m_ch[1:0]`，全部走 `valid/ready`；
- 各源“有拍即呈、保持到握手”（`s_valid` 保持，`s_ready` 握手后推进）；
- **所有模块输出均由触发器直驱**；Yosys 综合 **锁存器 0、触发器 90 位（≤240）**；
- 反压下包内保序，不丢、不重、不串路；持续 ready 时包内每拍连出 1 拍；
- 四路同时到 4 拍包：真实尾握手周期 14/19/24/29（相对到达标签跨度 21 拍，
  相对首次采样有效跨度 20 拍），**≤24 拍**；
- 急包包界优先；两类各自从 0 按 0→1→2→3 轮询；连发两急包后若有普通包等待，
  先发一个普通包（急包连击计数饱和于 2，普通包发送后清零）。

## 目录

```
rtl/arbiter.v            # 唯一的可综合 RTL 模块 arbiter（单模块）
tb/tb_arbiter.v          # 短而完整的定向自检 testbench（T1~T5，TB_PASS）
sim/tb_vector.v          # API 通用向量 TB（$readmemh 读 scenario.mem）
sim/golden_rtl.py        # RTL 的周期精确 Python 参考模型 + 场景模型
sim/run_api.py           # 场景编码/编译/仿真/差分/不变量检查/Yosys 综合
sim/make_reports.py      # 生成 reports/ 下逐拍 trace 与验证总结
sim/env.sh, run_directed.sh, synth.sh
api/server.py            # 零第三方依赖的 HTTP API（stdlib）
api/Dockerfile           # iverilog + yosys + python3 镜像
docker-compose.yml       # 一键启动仿真服务（宿主 8080）
Makefile                 # make tb / synth / canonical / random / api / compose
reports/                 # 验证证据（日志、逐拍 trace、600 随机场景结果）
```

## 接口（`rtl/arbiter.v`）

| 方向 | 端口 | 位宽 | 说明 |
|---|---|---|---|
| in | `clk` | 1 | 单时钟 |
| in | `rst` | 1 | 同步复位，高有效；清所有状态与缓冲，复位后首拍 `m_valid=0` |
| in | `s_data` | 128 | 四路打包：通道 i 的数据在 `s_data[i*32 +: 32]` |
| in | `s_valid` | 4 | 各路当前拍有效；源保持到 `s_ready & s_valid` 握手 |
| **out (FF)** | `s_ready` | 4 | 各路收拍就绪，**寄存器直驱**；仅当前授权通道可能为 1 |
| in | `s_tail` | 4 | 各路当前拍是否为包尾（每包最后一拍为 1） |
| in | `s_urg` | 4 | 各路当前包的急包位（包内恒定，首拍即采样） |
| **out (FF)** | `m_valid` | 1 | 上行有效 |
| **out (FF)** | `m_data` | 32 | 上行拍数据 |
| **out (FF)** | `m_tail` | 1 | 包尾标记 |
| **out (FF)** | `m_urg` | 1 | 急包标记 |
| **out (FF)** | `m_ch` | 2 | 通道号 0～3 |
| in | `m_ready` | 1 | 下游反压（任意时刻可拉低） |

所有输出端口都是 `output reg`，只在 `posedge clk` 的时序块中赋值；
组合逻辑仅产生仲裁选择与占用度，无组合反馈、无锁存器。

## 仲裁与数据通路

1. **包界授权 FSM**：`active/g_ch/tail_ing` 跟踪当前包；仅在空闲或当前包尾拍
   完成下行握手（`m_valid & m_ready & m_tail`）的周期做下一次选择，
   因此急包只在包界插队，绝不打断包内。
2. **两类独立 RR**：`u_ptr/n_ptr` 复位均为 0，选中通道后 `ptr <= sel+1`（模 4）；
   `rr_pick` 从指针起按 0→1→2→3 环绕取第一个请求通道。
3. **急包优先 + 两连急公平上限**：选择时若 `u_streak>=2` 且有普通包等待，
   强制走普通类 RR；否则有急包先选急包；急包授权使 `u_streak` 加一并饱和到 2，
   普通包授权清零。
4. **2 词 skid 缓冲**：头部即寄存器输出 `m_*`，另有一个备份字 `b_*` 与
   `cnt[1:0]`；显式处理 pop/push 的全部组合，保证严格 FIFO。
5. **寄存器型 `s_ready` 的安全时序**：就绪次态由“本沿后占用度 ≤1”保守生成，
   配合 2 词 skid，即使下游整周期反压也不会溢出或丢拍；源端“保持到握手”
   与该协议天然兼容。

资源（Yosys 0.23，`read_verilog + synth` 或通用 `techmap` 流程一致）：

```
FF bits = 90  ($_SDFFE_* 82 + $_SDFF_* 8；标准 synth+ABC 后 5+79+6)
Latches = 0
（上限 240，余量 150 位）
```

## 本地验证

工具链：本机无 root，已把 Debian bookworm 的 `iverilog`/`yosys` deb 解包到
`/home/node/eda/root`（`sim/env.sh` 自动使用）；在装有 iverilog/yosys 的
环境（含 Docker 镜像）中直接用 PATH 即可。

```bash
# 1) 定向自检 TB（T1 复位 / T2 四路4拍24拍截止 / T3 全急 / T4 反压保序 /
#    T5 急包优先+两连急封顶+双类RR），末尾打印 TB_PASS
make tb                       # 或 bash sim/run_directed.sh

# 2) 综合，输出锁存器/触发器统计到 reports/synth_arbiter.log
make synth                     # 或 bash sim/synth.sh

# 3) 规范场景 + 逐拍 trace + 报告（reports/canonical_report.json, *_trace.txt）
make canonical                 # 或 python3 -I sim/make_reports.py

# 4) 600 个随机场景的 RTL↔Python 周期差分与不变量检查
make random                    # 200 个（seed 1..200）
make random2                   # 400 个（seed 1001..1400）
```

已完成的验证结果（详见 `reports/VERIFICATION.md`）：

- 定向 TB：`TB_PASS: all directed checks passed`；
- 规范截止场景（真实尾握手周期 14/19/24/29，跨度 21 ≤ 24）：通过；
- 策略手工场景 10 包顺序与预期完全一致：
  `ch0U ch1U ch2N ch3N | ch3U(len2) ch0N ch1N | ch0U ch1U ch2N`；
- 600 个随机场景（随机 ready 波形/反压突发、随机到达拍与包长/急包）：
  **3608 包 / 8966 输出拍，RTL 与周期参考模型逐周期零差异，
  来源/完整性/顺序/成帧检查全部通过**。

## 仿真/综合 API

### Docker Compose（题目指定方式）

```bash
docker compose up --build      # 服务监听 http://0.0.0.0:8080
curl -s http://localhost:8080/health
```

镜像内安装 `iverilog` 与 `yosys`；`docker-compose.yml` 把 `rtl/tb/sim/api`
只读挂载进容器，改 RTL 后重新请求即可（向量 TB 首次请求时编译一次）。

### 直接运行（无 Docker）

```bash
python3 -I api/server.py --host 0.0.0.0 --port 8080
```

### `POST /simulate`

请求体为一个场景（`cycles ≤ 512`）：

```json
{
  "name": "deadline_normal",
  "cycles": 40,
  "rst":   [1, 1, 1, 0, 0],
  "ready": [1, 1, 1, 1, 1],
  "channels": [
    {"beats": [
      {"cycle": 8, "data": "0xA5001000", "tail": 0, "urg": 0},
      {"cycle": 8, "data": "0xA5001001", "tail": 0, "urg": 0},
      {"cycle": 8, "data": "0xA5001002", "tail": 0, "urg": 0},
      {"cycle": 8, "data": "0xA5001003", "tail": 1, "urg": 0}
    ]},
    {"beats": []}, {"beats": []}, {"beats": []}
  ],
  "synthesize": true
}
```

- `rst[t]` / `ready[t]`：第 t 个场景拍的复位与下游 ready（长度 ≤512）；
- `channels[ch].beats[]`：该通道按包内顺序排列的拍，`cycle` 为到达拍标签
  （1 基时钟沿域），`data` 支持十六进制字符串或整数，`tail/urg` 为 0/1；
  同一包的 `urg` 必须恒定、尾拍 `tail=1` 且位于包末。

响应包含：

- `rtl_output_events` / `rtl_ingress_events`：**逐拍握手**
  `{cycle,ch,data,tail,urg}`（真实 `valid&ready` 时钟沿）；
- `trace`：逐周期输出寄存器快照（`m_valid/m_data/m_tail/m_urg/m_ch/s_ready/s_valid`）；
- `packet_order`：**出包序与每包完成拍**（`order/ch/urg/len/start_cycle/end_cycle`）；
- `checks`：来源一致、1:1 无丢重串、成帧、24 拍截止、复位无有效等判定；
- `differential`：与 Python 周期模型的事件/逐周期差异（当前为 0）；
- `synthesis`（`"synthesize": true` 或 `GET /canonical`）：
  `ff_bits=90, latches=0` 与单元统计；
- `pass`：上述全部通过才为 `true`。

命令行也可直接跑单个场景：

```bash
python3 -I sim/run_api.py run --scenario api/example_request.json --out /tmp/out.json --synth
python3 -I sim/run_api.py canonical
```

## 备注

- `reports/random1|random2/` 保存了 600 个随机场景的完整 JSON 结果与
  `summary.json`；`reports/*_trace.txt` 是规范场景的逐拍输出；
  `reports/tb_arbiter.log`、`reports/synth_arbiter.log` 是原始工具日志。
- 本环境容器内没有 docker CLI（任务说明中的 Compose 服务由评测/宿主侧启动），
  但 API 流水线已用同一套 iverilog/yosys 在本机完整跑通并经 HTTP 验证。
