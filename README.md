# 正交编码器位置采集与跨时钟域上报 (Quadrature Position CDC)

从空目录交付的可综合 Verilog RTL、自检测 testbench，以及 Windows/Linux 下的
仿真与综合命令。两个时钟域：

- **采样时钟域 `s_clk`**：接收 A/B 正交信号与独立 Z 零位信号，做边沿解码、
  回零、非法跳变检测，并合并位置变化。
- **报告时钟域 `r_clk`**：面向面板，经双时钟 FIFO 取出位置/事件报告。

## 目录结构

```
rtl/
  sync_reg.v       两级触发器亚稳态同步器
  qdec_sample.v    采样域：A/B 解码 + Z 回零 + 非法双位跳变检测
  async_fifo.v     Gray 指针双时钟 FIFO（深度 8，full/empty 为寄存器输出）
  pos_cdc_top.v    顶层：复位同步、解码、合并(coalesce)、FIFO、面板接口
tb/
  tb_pos_cdc.v     自检测 testbench（内含行为参考模型与期望事件队列）
syn/
  synth.ys         Yosys 综合脚本（含无锁存器断言）
win/
  run_sim.bat      Windows 仿真命令（Icarus Verilog）
  run_synth.bat    Windows 综合命令（Yosys）
scripts/
  run_sim.sh       等价 Linux 仿真脚本
  run_synth.sh     等价 Linux 综合脚本
```

## 需求与实现对应

| 需求 | 实现 |
|------|------|
| A/B 高速转向不丢最后一个有效边沿 | 逐边沿状态机，每个合法单位跳变都产生一次 ±1，转向即时生效，无分频/门控 |
| Z 是独立真实零位，回零与有效边沿同拍采到时“从零开始” | Z 独立 2FF 同步并做上升沿检测；同拍时回零优先于步进，位置强制为 0 并产出 home 事件 |
| 非法双位跳变须报错 | 两位同时翻转的 4 种转移解码为 `ev_err`，**不移动位置**，作为不可合并事件上报 |
| 位置经另一时钟域交给面板 | 标准 Gray 码指针双时钟 FIFO，跨域指针各经 2FF 同步 |
| 面板可连续停收 6 个报告时钟，硬件仍采样 | 合并寄存器吸收纯位置变化；FIFO 暂存不可合并事件，采样不停止 |
| 报告允许合并位置变化 | 连续纯位置事件只保留最新位置（1 级 coalescing 寄存器） |
| 回零/非法跳变不可静默合并 | flag 事件强制 flush 边界，独立条目携带 `home`/`err` |
| 溢出应明确标出 | FIFO 满导致写丢失或合并寄存器被覆盖时，置粘性 `overflow` 位，随下一条成功条目上报，绝不静默丢数 |
| 恢复后 8 个报告时钟内可得到当前绝对位置 | 低水位 `LO_WM=3` 的排空策略 + 合并，使恢复后排出的位置条目快速追上当前值；testbench 实测 1~2 拍 |
| 待报总容量不超过 8 项 | 报告队列为深度 8 的 FIFO；合并寄存器是单级合并缓冲，不是排队项。testbench 对水位 `<=8` 做运行时断言 |

### 方向约定

testbench 直接驱动题目给定的序列，并以其命名为准：

- 正向（计数 **+1**）：`00 → 01 → 11 → 10 → 00`
- 反向（计数 **-1**）：`00 → 10 → 11 → 01 → 00`

参考模型与 RTL 使用同一张转换表，保证绝对位置一致。

## 面板接口（报告域）

| 信号 | 含义 |
|------|------|
| `panel_rdy` | 面板本拍可接收一条报告（相当于读使能） |
| `r_valid` | FIFO 非空，输出有效（first-word-fall-through） |
| `r_position` | 有符号绝对位置 |
| `r_home` | 本条为回零事件（位置为零） |
| `r_err` | 本条为非法双位跳变事件 |
| `r_overflow` | 本条携带明确的数据丢失标记 |

## 运行

### Windows（Icarus Verilog + Yosys，均提供原生 Windows 版，无需 Docker/WSL）

```bat
win\run_sim.bat
win\run_synth.bat
```

### Linux

```bash
scripts/run_sim.sh
scripts/run_synth.sh
```

### 手工命令

```bash
# 仿真
iverilog -g2001 -Wall -o sim/sim.out rtl/*.v tb/tb_pos_cdc.v
vvp -l sim/run.log sim/sim.out

# 综合（无锁存器/无环审计）
yosys -s syn/synth.ys
```

## testbench 覆盖点

- 正转、反转、停顿、绝对位置核对（参考模型独立维护位置）。
- **Z 连续两次触发**：每次都重新回零，产出两个独立 home 事件。
- Z 与有效 A/B 边沿在同一采样拍：验证“从零开始”，home 优先。
- 一次非法双位跳变：位置不变、错误事件上报。
- 面板停收 **6 个报告拍**期间持续采样，恢复后测量拿到当前绝对位置的拍数（要求 ≤ 8）。
- 三种时钟比 `s:r = 4:1 / 2:1 / 1:2`。
- 定向溢出：面板停收下持续非法 flag 风暴填满 8 深 FIFO，验证 `overflow` 明确置位；
  同时验证纯位置运动在停收期间被合并且不产生溢出。
- 报告队列水位运行时断言 `<= 8`。

## 综合结果（本机 Yosys 0.23）

- `check -assert`：0 problems。
- 锁存器审计 `select -assert-count 0 t:$dlatch` / `$adlatch`：通过，
  所有存储元素综合为时钟触发的 `$adff/$adffe/$dffe`，**无锁存器**。
- FIFO 的 `full`/`empty` 采用寄存器输出，打破了“next 指针 ↔ 满空比较”的
  组合环（早期组合写法在仿真中产生零延迟振荡，已消除）。

## 工具与未验证项

本机已安装并实际运行验证：**Icarus Verilog 11.0、Yosys 0.23（Linux）**。

以下厂商工具本机**未安装，未验证**，不临时安装、不使用 Docker/WSL：

- **Vivado / Quartus** 厂商布局布线：未验证。当前 Yosys 为目标无关的通用综合，
  已证明可综合性、无锁存器、无组合环；上 FPGA 时需另加对应器件的时序约束
  （两个时钟域之间已用 Gray FIFO + 2FF 同步做安全 CDC，不应在跨域路径上加
  普通时序约束，而应设 `set_clock_groups -asynchronous` 或等价约束）。
- Windows 版 `.bat` 脚本语法按标准 cmd 编写，但未在 Windows 主机实跑；
  其调用的 `iverilog/vvp/yosys` 命令与已验证的 Linux 脚本完全一致。
