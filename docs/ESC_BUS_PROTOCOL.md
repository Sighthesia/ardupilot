# ESC 串口总线协议（ESC Bus v1）

本文件是两个工程之间的**唯一协议契约**：

- 飞控侧：`ArduPilot`（CYT4BB7 / `UluluDriveDayun`，SCB3 → P13.1/P13.0）
- 电调侧：`AI8051U_AM32_ESC`（AI8051U-34K64，UART1 → P3.1/P3.0）

两边各存一份，**内容必须逐字节一致**；改协议要两个仓库同一个提交序列完成。

> 协议尚未在真实硬件上联调。§12.1 的结论已逐条对照 `Ai8051U.pdf`
> 手册核实（附页码），可以当作定论引用；§12.2 列的是手册也无法回答、
> **必须上机实测**的事项，不能当成已验证。

---

## 1. 为什么不用现有的 KISS 广播

当前 `AP_AM32Kiss` 是**单向**的：11 字节广播，6 个油门槽位 + counter + CRC8，
不回传、不寻址、不配置。它满足不了本协议要支撑的三件事：

| 需求 | KISS 广播 | 本协议 |
|---|---|---|
| 1 kHz 控制环 | ✅ 满足 | ✅ 满足 |
| 回传故障 / 转速 / 电流 | ❌ 无回程 | ✅ TEL 帧 |
| 配置电调参数 | ❌ 只能烧写 | ✅ PARAM_REQ/RSP |

因此本协议是**新的**、独立的协议，不复用 KISS 帧格式。KISS 广播保留，
作为 `SerialProtocol_AM32Kiss` 的既有行为，不做兼容层。

---

## 2. 物理层与链路层参数

| 项目 | 取值 | 依据 |
|---|---|---|
| 波特率 | **500000** | 两侧分频都整除，误差 0%（见 §2.1） |
| 帧格式 | **8-O-1**（当前固件）或 **8N1**（建议改） | 见 §2.1.1，手册已核实 |
| 流控 | 无 | 半双工单主机，无 RTS/CTS |
| 电平 | 3.3 V TTL | 网表 `A`/`B` 网络直连，U16（SIT3088）不装配 |
| 拓扑 | 单主机 / 最多 6 节点 | 节点地址 1..6，0 = 飞控，15 = 广播 |
| 介质 | **两根独立信号线**：`A` = 飞控 TX → 所有电调 RX；`B` = 电调 TX（6 路并联）→ 飞控 RX | 网表 `A=U1.75=P13.1`、`B=U1.74=P13.0` |
| 双工 | 全双工物理层，**半双工使用**（靠轮询保证同一时刻只有一路在 `B` 上发言） | §4 |

### 2.1 为什么必须是 500000

两侧的波特率都是整数分频，选错值就会超出 ±2% 容差：

```
飞控 (Infineon CYT4BB7)  SCB 时钟 = PERIPHERAL_CLOCK / 8 / DIVIDER
    160 MHz / 8 / 40 = 500000     误差 0.00%

电调 (AI8051U)           手册 17.3.6：定时器 2 1T 模式
    波特率 = SYSclk / (4 x (65536 - reload))
    40 MHz / (4 x 20) = 500000    误差 0.00%   reload = 0xFFEC
```

`AI8051U` 侧 `firmware/Inc/targets.h` 的 `BAUD_RATE` **已经是 500000**，
`BAUD_RATE_RELOAD = 0x10000 - 10000000/500000 = 0xFFEC`，与手册公式一致。
飞控侧 `DEFAULT_SERIAL3_BAUD` 需要从 115200 改成 500。

**只有这三个值是精确的**（其余整数分频落在容差外，不能“试试”）：

| 请求 | reload | 实际 | 误差 | 可用 |
|---|---|---|---|---|
| 230400 | `0xFFD5` | 232558 | +0.94% | 勉强 |
| 460800 | `0xFFEB` | 476190 | **+3.34%** | ❌ 超限 |
| 500000 | `0xFFEC` | 500000 | +0.00% | ✅ |
| 921600 | `0xFFF6` | 1000000 | **+8.51%** | ❌ 超限 |
| 1000000 | `0xFFF6` | 1000000 | +0.00% | ✅ |
| 1500000 | `0xFFFA` | 1666667 | **+11.11%** | ❌ 超限 |
| 2000000 | `0xFFFB` | 2000000 | +0.00% | ✅ |

不选更高是因为 AI8051U 主环是 20 kHz（50 µs）。

### 2.1.1 帧格式是 8-O-1，不是 8N1（手册已核实）

`firmware/Mcu/8051u/Src/uart.c` 的两行决定了实际帧格式：

```c
SCON = 0xD0;      // SM0=1, SM1=1  -> 模式 3，9 位数据异步 UART
USARTCR2 = 0x06;  // PCEN=1, PS=1  -> 硬件自动产生奇校验位
```

手册 17.3.8（p.508）：模式 3 一帧是 **11 位** = 1 起始 + 8 数据 + 1 可编程位 + 1 停止。
手册 17.3.12（p.511）的 `USARTCR2` 位定义：

| 位 | 名称 | 手册原文含义 | `0x06` 取值 |
|---|---|---|---|
| B7 | `IREN` | IrDA 使能 | 0 |
| B6 | `IRLP` | IrDA 低电模式 | 0 |
| B5 | `SCEN` | SmartCard 使能 | 0 |
| B4 | `NACK` | SmartCard NACK | 0 |
| B3 | `HDSEL` | 单线半双工 | 0 |
| B2 | `PCEN` | **硬件自动产生校验位** | **1 = 使能** |
| B1 | `PS` | 校验位模式 | **1 = 奇校验** |
| B0 | `PE` | 校验错误标志（只读，软件清零） | 0 |

**所以当前固件实际发送的是 8 位数据 + 奇校验 + 1 停止位，即 8-O-1。**
源码里 `//启动校验位，奇校验` 的注释是**对的**，反倒是本文件早期版本
把它当成 8N1 是错的。

这带来的后果：

1. **字节时间是 22 µs，不是 20 µs。** 超帧占用从 760 µs 变成 **836 µs（83.6%）**。
2. **飞控侧必须配奇校验**，否则每一帧的校验位都对不上。飞控侧
   `Infineon::UARTDriver::configure_parity(1)` 映射到 `CY_SCB_UART_PARITY_ODD`，
   可用，但必须在 `begin()` 之后调用（它会 Disable/Enable SCB）。
3. 电调侧接收校验错误**不丢数据**，只置 `PE` 标志（手册 p.511：
   “串口接收 DMA 过程中如果发生接收数据校验位错误，DMA 不会停止”）。
   因此 `PE` 只能作为统计量，不能作为丢帧依据；真正的完整性由帧内 CRC-16 保证。

**推荐改回 8N1**：把 `SCON = 0x50`（模式 1）、`USARTCR2 = 0x00`。
这样字节时间回到 20 µs、超帧占用降到 76%，且与飞控侧默认配置一致，
不需要 `configure_parity()`。CRC-16 已经覆盖了完整性需求，奇校验是多余的。

> 本文件其余章节的时序按 **8N1（20 µs/字节）** 书写，并在关键处
> 标注 8-O-1 下的数值。切换帧格式时 `tools/escbus/gen_vectors.py`
> 的 `BITS_PER_BYTE` 要同步改，§10 的线上时间表会跟着变。

### 2.2 两根线不是一根线

网表（飞控侧）把方向分得很清楚：

```
A ; D10.2 ESC1.2 ESC2.2 ESC3.2 R2.2 R24.2 R30.1 U1.75    <- 飞控 TX，只被飞控驱动
B ; D10.1 ESC1.1 ESC2.1 ESC3.1 R30.2 R42.2 U1.74         <- 电调 TX，6 路并联，只被电调驱动
```

所以 `A` 上不存在冲突；冲突只可能发生在 `B` 上（6 路电调 TX 并联）。
这就是 §4 轮询窗口存在的唯一理由：**同一时刻只允许一路电调在 `B` 上发言。**

上电时电调 TX 必须是高阻，直到收到第一个 `poll` 指向自己的 CTRL 帧。

### 2.3 R30 造成的本地回环（关键）

`R30` 是 **120 Ω**，直接跨接在 `A` 与 `B` 之间 —— 它是 U16（SIT3088，RS485
收发器）的差分终端电阻。**U16 不装配，但 R30 仍然装着。** 后果有两个：

**（1）`B` 不是悬空的。** 它的上拉路径是 `B → R30(120Ω) → A → R2(4.7kΩ) → 3.3V`。
空闲时 `A` 为高，`B` 通过 R30 跟着为高。所以不需要额外加上拉电阻。

**（2）每一端都能听到自己发的东西。** 120 Ω 把 `A` 和 `B` 直接耦合起来：

```
飞控发 CTRL  ->  A 被拉低/拉高  ->  B 跟着变  ->  飞控自己的 RX 收到 CTRL
电调发 TEL   ->  B 被拉低/拉高  ->  A 跟着变  ->  该电调自己的 RX 收到 TEL
```

因此协议里**必须**有一条硬规则：

> **任何节点都必须丢弃 `src` 等于自己地址的帧。**

没有这条规则，飞控会把自己广播的 CTRL 当成一次「收到广播」处理，电调会把自己
发的 TEL 当成一次「收到遥测」。这条规则不是可选的优化，是这块板子上的必需项。

另外，`B` 被驱动时会通过 R30 反向拉扯 `A`。若 `A` 正在被飞控驱动到高、`B` 被
某路电调驱动到低，R30 上会流过 3.3 V / 120 Ω ≈ **27 mA**。

手册 12.2（p.344）的额定值：推挽输出拉/灌电流均为 **20 mA**，且
“整个芯片工作电流推荐不超过 90 mA”。所以 27 mA 已经是**单脚额定值的 135%**，
并且占整芯片预算的 30%。两个推论：

- **`A` 与 `B` 绝不能同时被驱动。** §4 的超帧把 CTRL 和 TEL 安排成前后两段
  而不是重叠，正是为了这一点。
- `A` 的高电平可能被拉塌到识别阈值附近，**必须实测**（§12.2 第 2 条）。

> **建议**：若可改硬件，**不装 R30**。它只为 U16 服务，U16 不装时它只剩
> 回环、拉塌 `A` 和 27 mA 短路电流三个副作用。不改硬件也能工作，
> 但回环规则必须实现，且必须实测电平。

---

## 3. 帧格式

所有帧定长头 + 变长载荷 + CRC-16，**小端**多字节字段。

```
偏移  长度  字段
  0     2   SYNC   = 0xB5 0xEB
  2     1   TYPE   = (version << 6) | type      version = 1
  3     1   NODE   = (src << 4) | dst
  4     1   SEQ    发送方自增序号，回绕 0xFF → 0x00
  5     1   LEN    载荷长度，0..32
  6   LEN    PAYLOAD
6+LEN   2   CRC16  CRC-16/CCITT-FALSE 覆盖 TYPE..PAYLOAD
```

- 帧总长 = `6 + LEN + 2`，最短 8 字节，最长 40 字节。
- **CRC 覆盖范围从 TYPE 开始，不含 SYNC**。SYNC 只用于重同步。
- `SYNC = 0xB5 0xEB`：两个字节都不能是可见 ASCII，避免与文本日志混淆。
  （已有的 `0xA5 0xC3` 诊断帧、`0x3C 0xC5` / `0x5C 0xC5` 命令帧都不冲突。）

### 3.1 CRC-16/CCITT-FALSE

多项式 `0x1021`，初值 `0xFFFF`，不反射，无 xorout。自检向量：

| 输入 | CRC |
|---|---|
| ASCII `123456789` | `29B1` |
| `00 01 02 03 04 05 06 07` | `178D` |

飞控侧直接复用 `libraries/AP_Math/crc.cpp` 的 `crc16_ccitt(buf, len, 0xFFFF)`
（查表实现，首 8 项 `0000 1021 2042 3063 4084 50A5 60C6 70E7`，与本多项式一致）。
电调侧必须用查表或逐位实现，**不要用 8 位 CRC**。

### 3.2 消息类型

| TYPE | 名称 | 方向 | 载荷长度 |
|---|---|---|---|
| `0x01` | CTRL | 飞控 → 广播 | 8 |
| `0x02` | TEL | 电调 → 飞控 | 14 |
| `0x03` | PARAM_REQ | 飞控 → 单节点 | 5 |
| `0x04` | PARAM_RSP | 电调 → 飞控 | 6 |
| `0x05` | NODE_CMD | 飞控 → 广播/单节点 | 4 |
| `0x06` | NODE_INFO | 电调 → 飞控 | 12 |
| `0x07` | NODE_ACK | 电调 → 飞控 | 4 |
| `0x08` | MAINT_LOCK | 飞控 → 单节点 | 1 |
| `0x09` | MAINT_HELLO | 飞控 → 单节点 | 8 |
| `0x0A` | MAINT_ENTER | 飞控 → 单节点 | 10 |
| `0x0B` | MAINT_ERASE | 飞控 → 单节点 | 14 |
| `0x0C` | MAINT_DATA | 飞控 → 单节点 | 8+n, n=1..22 |
| `0x0D` | MAINT_VERIFY | 飞控 → 单节点 | 2 |
| `0x0E` | MAINT_RUN | 飞控 → 单节点 | 2 |
| `0x0F` | MAINT_ABORT | 飞控 → 单节点 | 0 |
| `0x10` | MAINT_EXIT | 飞控 → 单节点 | 0 |
| `0x11` | MAINT_ACK | 电调 → 飞控 | 14 |
| `0x12` | PROV_DISCOVER | 飞控 → 广播 | 4 |
| `0x13` | PROV_ANNOUNCE | 电调 → 飞控 | 10 |
| `0x14` | PROV_IDENTIFY | 飞控 → 广播 | 9 |
| `0x15` | PROV_ASSIGN | 飞控 → 广播 | 9 |
| `0x16` | PROV_ACK | 电调 → 飞控 | 11 |

未定义类型：**静默丢弃**，不回错误帧。

`0x08..0x11` 是维护/更新通道，契约见 §6.4：它与 CTRL/TEL/PARAM/NODE_* 共用
帧头与 CRC-16，**按 TYPE 分派**。对使用 legacy 解析器接收的节点，维护帧不会
进入 CTRL 解码路径，CTRL 帧也不会进入维护解码路径。

这条分派保证**不覆盖**紧凑 CTRL：紧凑格式没有 TYPE/dst/LEN，§4.2.1 的
嵌套用例仍然成立。维护帧与紧凑帧在同一条字节流上如何分派属于运行期集成
问题，是 §6.4.7 列出的阻塞项，本节不声称已证明。

`0x12..0x16` 是节点配发通道（§6.5）。它不携带油门，也不是维护应答：
`DISCOVER` 到不了 CTRL 解码器，`ANNOUNCE`/`ACK` 也不会被当成 `MAINT_ACK`。

### 3.3 地址

| 值 | 含义 |
|---|---|
| `0x0` | 飞控 |
| `0x1..0x6` | 电调节点 |
| `0xE` | 未配发节点的源地址（不是可寻址节点，见 §6.5.1）|
| `0xF` | 广播（仅 CTRL / NODE_CMD / PROV 请求允许）|

接收规则（两侧通用，顺序不可换）：

1. `src == 本机地址` → **丢弃**（本地回环，见 §2.3）
2. `dst == 0x0F` → 处理（但 TEL 永不广播，收到即丢弃）
3. `dst == 本机地址` → 处理
4. 其它 → 丢弃，**且不得驱动 TX 线**

未配发节点（`local_node == 0`）的第 1/3 条按 §6.5.1 改写：只接受 `src=0x0`
的广播，丢弃一切单播，并把 `src=0x0E` 当作自身回环。

---

## 4. 1 kHz 控制环：超帧结构

飞控以 **1000 Hz** 发出超帧，每个超帧由一帧 CTRL + 一帧 TEL 组成：

```
 8N1  (20 us/byte)                              1000 us
 0        320                 760             1000
 |--CTRL--|------ wait --------|--TEL 440us--|--idle--|

 8-O-1 (22 us/byte, 当前固件)                     1000 us
 0          352                   836          1000
 |--CTRL----|------- wait -------|--TEL 484us-|idle|
 ^                                ^             ^
 超帧起点         所有电调此刻已拿到油门       下一超帧
```

| 项目 | 8N1 | 8-O-1（当前） | 说明 |
|---|---|---|---|
| 超帧周期 | 1000 µs | 1000 µs | 1 kHz |
| CTRL | 16 B = 320 µs | 16 B = 352 µs | 固定 |
| TEL | 22 B = 440 µs | 22 B = 484 µs | 固定 |
| 总线占用 | 760 µs = **76%** | 836 µs = **83.6%** | 余量 240 / 164 µs |
| 轮询速率 | 每超帧 1 路 | 同 | 6 路全扫 = 6 ms，每路 166 Hz |
| 最坏故障上报延迟 | 6 ms | 同 | 该节点上次被轮询后 5 个超帧 + 本超帧 |

**为什么每超帧只轮询 1 路**：500 kbps 下 76% 已接近安全上限（8-O-1 下更是 83.6%）。
若每超帧轮询 2 路，8N1 需 1140 µs、8-O-1 需 1254 µs，都超过 1 ms，
必须升到 1 Mbps（8N1 下 2 路只需 600 µs）。当前选择是**控制环优先**：
油门每 1 ms 一定到达所有电调，遥测以 6 ms 为周期轮转。

**为什么遥测可以慢**：故障检测与关断在电调本地完成（`direct_app.c` 的
`directAppFaultPinAsserted()`、`main.c` 的堵转/失速/低压判断），不依赖飞控
回传。TEL 只用于**观测和记录**，6 ms 延迟不影响安全性。

### 4.1 超帧时序（飞控侧）

```
t=0     写 CTRL 帧（广播，dst=0x0F），payload.poll = 本轮要轮询的节点
t=320   等 TEL，超时 600 µs
t=920   若收到 TEL：解析并缓存；若超时：该节点记一次 lost
t=1000  下一超帧，poll 轮转 +1
```

- **CTRL 必须在超帧起点发送**，不能等到收到 TEL 之后再发，否则一次丢帧
  会把油门延迟到下一个超帧。
- TEL 超时不阻塞：超帧时钟由绝对时间戳驱动，不靠累计延迟。
- 轮询顺序固定为 `1,2,3,4,5,6`（不是随机），便于示波器抓波形。

### 4.2 CTRL 帧（`TYPE=0x01`）

```
偏移  长度  字段
  0     6   thr[0..5]   节点 1..6 的油门，0..255
  6     1   flags
  7     1   poll        本轮要回 TEL 的节点地址，0 = 不轮询
```

`flags`：

| 位 | 名称 | 含义 |
|---|---|---|
| 0 | `ARM` | 1 = 允许电调解锁并驱动电机 |
| 1 | `BRAKE` | 1 = 刹车（`input=0`，不换相） |
| 2 | `DIR_REV` | 1 = 反转 |
| 3-7 | 保留 | 必须为 0 |

**油门量化**：`thr` 是 0..255 的线性映射，与 `AP_AM32Kiss::throttle_to_byte()`
逐位一致：

```
飞控：  byte = (clamp(pwm,1000,2000) - 1000) * 255 / 1000     （四舍五入）
电调：  pwm  = 1000 + byte * 1000 / 255                        （整数除法）
```

| PWM (µs) | byte | 还原 (µs) | 误差 |
|---|---|---|---|
| 1000 | 0 | 1000 | +0 |
| 1100 | 26 | 1101 | +1 |
| 1250 | 64 | 1250 | +0 |
| 1500 | 128 | 1501 | +1 |
| 1750 | 191 | 1749 | -1 |
| 2000 | 255 | 2000 | +0 |
| 2100 | 255 | 2000 | +0 |

误差 ≤ 1 µs，相当于 PWM 分辨率 0.4%。电调侧把还原出的 `pwm` 直接写入
`newinput`（`main.c` 的 `setInput()` 输入源），复用既有的死区、双向、
斜坡逻辑，不另写一套。

> **为什么不用 16 位油门**：6 路 × 2 字节会让 CTRL 变成 22 字节（440 µs），
> 超帧占用升到 880 µs。1 µs 的量化误差远小于电机本身的死区。

### 4.2.1 紧凑 CTRL（可选格式，12 字节）

16 字节的 CTRL 在 8-O-1 下占 352 µs，是 1 ms 超帧里最大的一笔固定开销。
一个只接收、不回传的节点根本用不到 `poll`，也用不到 `node` 与 `len` 字段：
它的地址是编译期常量，载荷长度是固定的。紧凑格式就是把这些字段去掉之后
剩下的最小集合。

```
偏移  长度  字段
  0     2   SYNC   = 0xB5 0xEC
  2     1   SEQ    发送方自增序号，回绕 0xFF -> 0x00
  3     1   FLAGS  与 §4.2 的 flags 同一位定义
  4     6   THR[0..5]   节点 1..6 的油门，0..255
 10     2   CRC16  CRC-16/CCITT-FALSE 覆盖 SEQ..THR[5]（8 字节）
```

固定 12 字节，8-O-1 下 **264 µs**（8N1 下 240 µs），比 16 字节少 88 µs。

设计约束，逐条都是刻意的：

| 约束 | 原因 |
|---|---|
| `SYNC = 0xB5 0xEC`，与 legacy 的 `0xB5 0xEB` 不同 | 两个格式的帧长、字段位置全都不同，必须能在第一个字节之后立刻区分 |
| 没有 `node` 字节 | 紧凑格式**只有广播**，源恒为飞控、目的恒为全部节点 |
| 没有 `len` 字节 | 长度固定 12，没有第二种可能 |
| 没有 `poll` 字段 | 紧凑格式**不允许轮询**。接收方不回传，因此不存在 `B` 线冲突 |
| CRC 覆盖 `SEQ..THR[5]` | 每一个语义字节都在 CRC 内；`SYNC` 不覆盖，只用于重同步 |
| `FLAGS` 保留位必须为 0 | 收到保留位非 0 的帧整帧丢弃，不按未来语义猜测执行 |

**`0xB5 0xEC` 不是“绝不会误认”的保证。** 载荷里可以出现任意字节，包括
`0xB5 0xEC` 本身，所以字节流里可能出现看起来像帧头的东西。安全性来自
**帧长固定 + CRC + 状态机边界**这三件事的组合：

- 状态机只在一帧结束（CRC 判定完成）之后回到找 `SYNC` 的状态，
  不会在帧中间接受第二个 `SYNC`。
- CRC 覆盖 8 个语义字节，误判概率是 1/65536 量级，而不是靠 SYNC 的
  16 位“唯一性”。
- 校验失败时**只丢 1 字节**再重新扫描（§7.1），所以一个假帧头不会吞掉
  后面的真帧。

真实帧的载荷里出现 `B5 EC` 只会让解析器多尝试一个候选起点，最终由 CRC
否定它。这一点有专门的乱流测试覆盖（`test_escbus.c` 的 `test_compact_noise`）。

**SEQ 语义与 legacy 相同：接收方不按 SEQ 过滤。** 重复帧、跳跃帧、回绕帧
都会被当作一份完整的状态快照接受。理由：紧凑帧没有增量语义，重放同一帧
是幂等的；而丢一帧不应该让节点多等一个超时周期。这与 legacy 的行为一致，
不是新的宽松点。飞控侧仍可用 SEQ 做链路质量统计（§7.3）。

**两种格式不能混用。** 一个节点的电机控制只认一种格式：

- 用 legacy CTRL 的节点只解析 `B5 EB` 帧。
- 用紧凑 CTRL 的节点只解析 `B5 EC` 帧。

没有“自动识别两种格式”的模式。自动双格式会让一个噪声字节有机会把节点
切到另一种解释上，而两种解释对同一段字节给出完全不同的油门——这正是
`direct_app.c` 的安全闸门要避免的那类含糊。格式由编译期/重启期配置决定，
运行期不切换。

这条约束是**单解析器**约束，不是帧来源认证：

- “不混解码”意味着一个节点里只编译一个解析器，不会按字节猜格式；它
  **不**意味着另一种格式的字节流一定被拒绝。紧凑帧没有 TYPE、目的地址
  和 LEN，解析器只看到一段连续字节，所以只要**任意**载荷里有一组
  12 字节满足 `0xB5 0xEC` + 保留位为 0 + CRC 正确，它就会被当成一帧
  CTRL。CRC 只证明这 12 字节彼此自洽，**不提供来源、类型或容器归属
  的认证**。
- 因此“旧 legacy 帧绝不能被紧凑节点接收”“管理帧绝不可能解锁紧凑节点”
  这类绝对断言**只对用 legacy 解析器接收的节点成立**：那里有 TYPE、
  dst、LEN 三重字段可以拒绝。紧凑节点没有这些字段可用。
- 已确认的最小例子：生产编码器构造的合法 legacy `PARAM_RSP`（`LEN=32`，
  帧长 40 字节）若其载荷开头内嵌一帧全零油门的 compact CTRL，紧凑解析器
  会接受它。两侧宿主测试都断言了这个行为
  （FC `test_protocol.cpp`、ESC `test_escbus.c` 的
  `test_compact_inside_legacy_mgmt`），并注明这是已知解析器行为，不是
  安全接受检查。
- 混合 legacy 任意载荷不受支持。本节不声称已枚举所有 `B5 EC` 可行位置：
  一个 16 字节的合法 legacy CTRL 内部是否存在能满足 CRC 的起点属于构造
  问题，尚未证实；能确定的是“单解析器”本身不构成对 legacy 字节流的拒绝
  保证。
- 结论：**把管理帧发给只认紧凑 CTRL 的节点属于不受支持的配置。**
  成对升级的前提是两端同为 legacy，或两端同为紧凑（紧凑节点不参与管理
  事务），不存在混合格式的可用组合。

**管理通道仍然只用 legacy 格式。** PARAM_REQ/RSP、NODE_CMD/INFO/ACK、TEL
都带地址与长度，紧凑格式表达不了，也不需要：它们不是 1 kHz 热路径。
一个用紧凑 CTRL 的节点如果要参与管理事务，管理帧仍按 §3 的 legacy 格式
收发。对用 legacy 解析器接收的节点，管理帧**不能**产生解锁效果——只有
CTRL（任一格式）能表达 `ARM`，解码器按 TYPE 分派。

**解锁本身仍需零油门握手。** 即使某一帧被当作 CTRL 接受，`ARM` 位也只是
“允许解锁”，`direct_app.c` 的零输入计数与 `directAppMotorEnablePermitted()`
仍要满足才进入 `ARMED`（§4.4）。所以任何外来帧都不能单凭自己让电机转起来；
但“只影响油门、不影响解锁”这句话也不能引申成“外来帧完全无害”——把一个
已被接受的帧当作状态快照应用，本身就不是认证过的来源。

### 4.3 TEL 帧（`TYPE=0x02`）

```
偏移  长度  字段
  0     2   status      故障位图，见下
  2     1   state       状态机快照，见下
  3     2   erpm        电转速 / 100，小端
  5     2   current     电流 / 10 mA，小端
  7     2   voltage     电压 / 10 mV，小端
  9     1   temp        温度 °C，有符号
 10     1   duty        输出占空比 0..255
 11     2   consumed    累计电量 mAh，小端
 13     1   last_seq    本节点收到的最后一个 CTRL 帧的 SEQ
```

**`last_seq` 是链路健康的唯一判据。** 飞控用 `(自己的 SEQ) - last_seq` 判断
该节点落后了几个超帧；超过 3 就说明链路丢帧，超过 100 说明该节点在跑旧油门。
这个字段比任何超时计时器都可靠，因为它跨过了电调侧可能存在的时钟偏差。

`status` 位图：

| 位 | 名称 | 置位条件 |
|---|---|---|
| 0 | `OVER_TEMP` | `degrees_celsius > limits.temperature` |
| 1 | `LOW_VOLTAGE` | 低压保护已触发（`LOW_VOLTAGE_CUTOFF`） |
| 2 | `STALL` | `bemf_timeout_happened > bemf_timeout`（堵转） |
| 3 | `DESYNC` | `desync_check` 已置位 |
| 4 | `OVERCURRENT` | 电流限幅正在生效 |
| 5 | `DRIVER_FAULT` | `direct_app_nfault_asserted`（DRV8320H 拉低 nFAULT） |
| 6 | `COMM_TIMEOUT` | 本节点超过 100 ms 没收到合法 CTRL |
| 7 | `BAD_CRC` | 最近 1 s 内出现过 CRC 错误 |
| 8 | `PARAM_DIRTY` | 参数已改但未 save |
| 9-15 | 保留 | 必须为 0 |

`state` 字节：

| 值 | 名称 | 含义 |
|---|---|---|
| 0 | `IDLE` | 未解锁，电机不转 |
| 1 | `ARMED` | 已解锁，待转 |
| 2 | `RUNNING` | 换相在跑 |
| 3 | `BRAKING` | 刹车中 |
| 4 | `FAULT` | 保护已停，需要重新解锁 |
| 5 | `SINE_START` | 正弦启动阶段 |

`erpm` 单位是「电转速 / 100」，与 AM32 既有 `e_rpm` 变量一致
（`e_rpm = running * (600000 / e_com_time)`）。机械转速 = `erpm * 100 / (极对数)`。

> **注意**：AM32 既有代码在正弦启动分支里写的是
> `e_rpm = 600 / step_delay`（注释称「hundreds」），与上面的公式单位不同。
> 电调侧发送前必须统一到「电转速 / 100」，两个分支各自乘对应系数。

### 4.4 状态机（电调侧）

```
        CTRL.ARM=0                    CTRL.ARM=1 且 油门>死区
 IDLE ─────────────► IDLE     IDLE ───────────────────────► SINE_START
   ▲                   │                                        │
   │                   │ CTRL.ARM=1 但油门=0                     │ 起转成功
   │                   ▼                                        ▼
   │                 ARMED ─────────────────────────────────► RUNNING
   │                   │                                        │
   │  CTRL.ARM=0       │ 故障 / COMM_TIMEOUT                     │ 油门=0
   └───────────────────┴────────────────────────────────────────┤
                                                                ▼
                                                            BRAKING → IDLE
```

**解锁安全规则**（必须与 `direct_app.c` 一致）：

- `ARM=1` 且 `directAppMotorEnablePermitted()` 返回 false → 保持 `IDLE`，
  `state` 报 `FAULT`，`status` 报具体原因。
- 收到 `ARM=0` → 立即 `IDLE`，不管当前是什么状态。
- `COMM_TIMEOUT`（100 ms 无合法 CTRL）→ `allOff()` + `maskPhaseInterrupts()`
  + `running = 0`，进入 `FAULT`。**不复位**，等飞控重新 `ARM`。

> **不要复用 `NVIC_SystemReset()`**（AI8051U 上它是 `while(1)`），
> 也不要在超时里直接重启，否则飞控看到的 TEL 会中断。

---

## 5. 参数访问

参数编号直接复用 AM32 `EEprom_t` 的字节偏移（`firmware/Mcu/8051u/Inc/eeprom.h`），
不另建参数表。好处是两侧不需要维护第二份映射，坏处是**改 EEPROM 布局就是改协议**。

### 5.1 PARAM_REQ（`TYPE=0x03`，5 字节）

```
偏移  长度  字段
  0     1   op      0=READ, 1=WRITE, 2=SAVE, 3=RELOAD
  1     1   param   EEPROM 字节偏移（0..191）
  2     1   status  请求方填 0
  3     2   value   写入值（READ 时填 0）
```

### 5.2 PARAM_RSP（`TYPE=0x04`，6 字节）

```
偏移  长度  字段
  0     1   op      回显
  1     1   param   回显
  2     1   status  0=OK，见下表
  3     2   value   当前值（写入失败时回旧值）
  5     1   rsv     0
```

`status`：

| 值 | 含义 |
|---|---|
| 0 | OK |
| 1 | 参数编号越界（>191） |
| 2 | 该参数只读 |
| 3 | 已解锁，拒绝写入 |
| 4 | 值超出该参数范围 |
| 5 | SAVE 失败（IAP 写保护或校验失败） |
| 6 | op 未知 |

### 5.3 只读参数

| 偏移 | 字段 | 说明 |
|---|---|---|
| 1 | `eeprom_version` | 布局版本，当前 4 |
| 3-4 | `version.major/minor` | 固件版本 |

其余字节可写，但 `tune[128]`（48..175）当前没有消费方，写入会被保存但不生效。

### 5.4 约束

**`SAVE` 会停住 CPU，不是“慢一点”。** 手册 20.3.4（p.592）原文：

> 写完触发命令后，CPU 会处于 IDLE 等待状态，直到相应的 IAP 操作执行完成后
> CPU 才会从 IDLE 状态返回正常状态继续执行 CPU 指令。

实测参数（手册 20.1，p.590）：

| 操作 | 耗时 | 对 20 kHz 主环（50 µs）的影响 |
|---|---|---|
| 读 1 字节 | 4 个系统时钟（0.1 µs） | 无 |
| 写 1 字节 | **30~40 µs** | 丢掉 1 个主环周期 |
| 擦除 1 扇区（512 B） | **4~6 ms** | **丢掉 80~120 个主环周期** |

所以：

- **`SAVE` 只在 `state == IDLE` 且 `running == 0` 时允许**，否则返回 status 3。
  擦除 4~6 ms 期间换相中断不执行，电机在转时必然失步。
- **`SAVE` 会让该节点错过 4~6 个超帧**（8-O-1 下 6 ms 内只能发完约 4.5 个超帧）。
  飞控侧必须把这段时间内的 TEL 超时计入允许值，否则会误判该节点失联。
- **只写单字节（`WRITE`）不需要停转**：30~40 µs 只丢 1 个周期，换相能容忍。
  但为了行为可预测，仍建议在 `IDLE` 下改参数。
- `SAVE` 之后必须回读校验：`read_flash_bin()` 比对 `eepromBuffer.buffer`，
  不一致返回 status 5。
- **中断不需要额外关闭**：手册 20.2（p.590）只说“主循环和中断代码中**都有**
  使用 IAP 时才必须关中断”。本协议只在主环调用 IAP，所以不用动 `EA`。
- **一次只能有一个节点在配置**：飞控侧必须串行化，等 PARAM_RSP 或超时
  （20 ms）再发下一个。配置期间 CTRL 照常发送（不影响 1 kHz 环）。
- 配置不是原子的：一次 `WRITE` 只改 1 字节。改 `motor_kv` 这种会影响
  `low_rpm_level` 的参数后，电调侧在收到 `RELOAD` 或下一次 `SAVE` 时重算派生量。

> **`IAP_TPS` 必须正确**，否则上述时间是错的。手册 20.1：
> `IAP_TPS = 系统工作频率 / 1 MHz`。本机 40 MHz，
> `firmware/Mcu/8051u/Src/peripherals.c:66` 已经是
> `IAP_TPS = CPU_FREQUENCY_MHZ`（= 40），正确。

---

## 6. 节点管理

### 6.1 NODE_CMD（`TYPE=0x05`，4 字节）

```
偏移  长度  字段
  0     1   cmd
  1     1   arg0
  2     1   arg1
  3     1   rsv
```

| cmd | 名称 | arg0 | arg1 | 目标 |
|---|---|---|---|---|
| 1 | `SET_ADDRESS` | 新地址 1..6 | 0 | 广播；只有 `dst` 匹配旧地址的节点执行 |
| 2 | `IDENTIFY` | 0 | 0 | 单节点；LED 闪 3 次，便于对号 |
| 3 | `REBOOT` | 0 | 0 | 单节点；仅在 `IDLE` 下允许 |
| 4 | `CLEAR_FAULT` | 0 | 0 | 单节点；清 `status` 锁存位 |

`SET_ADDRESS` 是**唯一需要先知道旧地址**的操作：新板出厂地址统一为 1，
飞控按 `1..6` 逐个 `IDENTIFY` + 目视确认后 `SET_ADDRESS`。

### 6.2 NODE_INFO（`TYPE=0x06`，12 字节）

```
偏移  长度  字段
  0     1   proto_major   本协议版本，当前 1
  1     1   proto_minor   当前 0
  2     1   fw_major
  3     1   fw_minor
  4     1   hw_group      targets.h 的 HARDWARE_GROUP_*
  5     1   poles         motor_poles
  6     1   kv_raw        motor_kv 原始值（kv = raw*40+20，raw>=20 时再除）
  7     1   address       当前节点地址
  8     2   caps          能力位图，小端
 10     2   rsv           0
```

`caps`：

| 位 | 名称 |
|---|---|
| 0 | 支持 PARAM |
| 1 | 支持 SAVE |
| 2 | 支持反转 |
| 3 | 支持刹车 |
| 4 | 有电流采样 |
| 5 | 有电压采样 |
| 6 | 有温度采样 |
| 7 | 有 nFAULT 引脚 |

`caps` 让飞控不必按板型硬编码：没有电流采样的板子，飞控就不该把
`current` 字段当真。

### 6.3 NODE_ACK（`TYPE=0x07`，4 字节）

```
偏移  长度  字段
  0     1   cmd      回显
  1     1   status   0=OK，1=参数错，2=当前状态不允许
  2     1   value    结果（SET_ADDRESS 回新地址）
  3     1   rsv      0
```

---

## 6.4 维护 / 更新通道（MAINT）

这一节定义**线格式**。它不包含 IAP 操作、UART 细节或飞控运行期状态：
载荷的语义判定（nonce、token、块顺序、镜像范围、提交）属于
`escupdate_session_accept()` 与会话状态机，运行期接线属于后续任务。

**本节只是软件契约。** 它不表示总线电气可用、不表示已刷写、不表示可以上机。
§2.2/§2.3 的电气结论（尤其是 `B` 线回传）仍然只能由另行授权的测量确认。

### 6.4.1 隔离与寻址

| 规则 | 内容 |
|---|---|
| TYPE 隔离 | 维护帧的 TYPE 只有 `0x08..0x11`。legacy 解码器按 TYPE 分派，TYPE=`0x01` 才进 CTRL 解码器，所以维护载荷不可能被当成油门；反向也不成立。**此条对紧凑格式无效**，见 §6.4.7 |
| 紧凑格式 | 紧凑 CTRL（`B5 EC`）没有 TYPE/dst/LEN，进不了 legacy 解析器，因此**也到不了维护层**。反过来，按 §4.2.1，紧凑解析器对 12 字节窗口的接受是已知行为，本节不声称它能拒绝维护帧 |
| 单播 | 维护帧**没有广播**：请求 `src=0x0`、`dst=1..6`；ACK `src=1..6`、`dst=0x0`。收到 `dst=0x0F` 的维护帧必须丢弃 |
| 来源 | 只有飞控发请求；节点之间、节点到飞控都不发请求 |
| 回环 | §2.3 的 `src == 本机` 丢弃规则对维护帧同样适用 |
| 应答 | **只有被寻址的节点回 `MAINT_ACK`**；没有独立的 ERR 帧，失败也是 ACK |
| 全体锁 | 没有“广播 LOCK”。先把六个节点都锁死是**调用方（飞控）策略**：逐个单播 `MAINT_LOCK` 并收齐六个 ACK 之后才允许复位目标节点。线格式不能把这件事表达成一条广播 |

### 6.4.2 请求载荷

多字节字段**小端**，与其余帧一致。`LEN` 必须等于下表的值，否则整帧丢弃。

**MAINT_LOCK（`0x08`，1 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 1 | `node` | 目标节点 1..6，必须等于帧头 `dst` |

**MAINT_HELLO（`0x09`，8 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 1 | `node` | 目标节点 1..6，必须等于帧头 `dst` |
| 1 | 7 | `uid[7]` | 目标 `CHIPID0..6`，全 0 非法 |

**MAINT_ENTER（`0x0A`，10 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 1 | `node` | 目标节点 1..6，必须等于帧头 `dst` |
| 1 | 7 | `uid[7]` | 目标 `CHIPID0..6`，全 0 非法 |
| 8 | 2 | `nonce` | 本次握手随机数；0 由会话层拒绝（`ERR_NONCE`） |

**MAINT_ERASE（`0x0B`，14 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 2 | `token` | 会话 token |
| 2 | 2 | `image_length` | 期望镜像字节数，与 CRC 是**两个独立字段** |
| 4 | 4 | `image_crc32` | 期望镜像 CRC32/ISO-HDLC |
| 8 | 4 | `target_origin` | 声明的目标绝对地址，必须等于 `0xFF5000` |
| 12 | 2 | `image_abi` | 声明的镜像 ABI，必须等于 `1` |

`image_crc32` 在线格式上就叫 CRC，**永远不写成地址**。语义层把 CRC 放在
32 位 `offset` 字段里传递（§6.4.6），那是进程内结构体的复用，不是线格式。

`LEN` 必须**正好**是 14。旧的 8 字节载荷和任何其它长度都在载荷解码阶段
整帧丢弃：新电调解 8 字节帧失败，旧电调解 14 字节帧失败，两个方向都不能
把一种布局读成另一种。载荷长度在帧头里是显式的，所以不存在“前缀解析”
或补零的可能。被丢弃的维护请求不产生 ACK；飞控侧的有界等待把它变成失败，
**不能**变成成功，也**不能**自动重试或降级。

### 6.4.2.1 更新声明、镜像 ABI 与 manifest v2

ERASE 里的 `target_origin` / `image_abi` 不是提示字段，而是更新契约的一部分。
当前批准的布局是：应用起点 `APP_ORIGIN = 0xFF5000`，镜像上限
`APP_LIMIT = 0xFFF600`，最大镜像 `APP_LIMIT - APP_ORIGIN = 0xA600`，
镜像 ABI `1`。这些值同时约束飞控、电调和上传器；任何一方都不得用本地默认
值替换对方声明的值。

**BootApp identity record（16 字节，位于 `APP_ORIGIN + 0x200`）**

| 偏移 | 长度 | 字段 | 规则 |
|---|---|---|---|
| 0 | 4 | `magic` | `0x52494241`，线上字节 `41 42 49 52` |
| 4 | 1 | `record_format` | `1`；其它值拒绝，不重新解释 |
| 5 | 1 | `reserved` | `0`；非 0 拒绝 |
| 6 | 2 | `image_abi` | `1` |
| 8 | 4 | `link_origin` | 绝对地址，必须等于 `0xFF5000` |
| 12 | 4 | `record_crc32` | CRC32/ISO-HDLC，只覆盖字节 `0..11` |

`IDENTITY_OFFSET = 0x200` 使记录避开 C251 的中断向量窗口，并让记录结束于
`origin + 0x210`；因此 `0x210` 是任何合法镜像的最小长度。记录只作为普通
镜像 DATA 写入，由整幅镜像 CRC 覆盖；loader 不得单独生成、修补或改写它。

**manifest record v2（24 字节，位于 `APP_LIMIT`）**

| 偏移 | 长度 | 字段 | 规则 |
|---|---|---|---|
| 0 | 4 | `magic` | `0x314D4241`（v1 起未变） |
| 4 | 2 | `manifest_format` | `2`；`1` 和其它值拒绝 |
| 6 | 2 | `image_length` | `0x210 .. 0xA600` |
| 8 | 4 | `image_crc32` | 覆盖 `[origin, origin + image_length)` |
| 12 | 2 | `generation` | 生成器提供，含义不变 |
| 14 | 4 | `target_origin` | 绝对地址，必须等于 identity record 与 loader 的 `0xFF5000` |
| 18 | 2 | `image_abi` | 必须等于 identity record 与 loader 的 `1` |
| 20 | 2 | `reserved` | `0`；非 0 拒绝 |
| 22 | 2 | `commit` | 已提交 `0xA55A`（线上 `5A A5`）；未提交 `0xFFFF` |

v1 的 16 字节 manifest、以及 24 字节但 `manifest_format = 1` 的记录都必须
拒绝；不能因为长度够了就把 v1 当 v2 读。提交字段只有**一个**位置 `22`，
commit 时只改写 `[22, 24)`，其余 22 字节不再编程。manifest 地址、设置区与
保护尾部不变。

**门限顺序**

1. **擦除前**：在 `escupdate_session_accept()` 之前、任何持久回调之前检查
   `0x210 <= image_length <= 0xA600`、`target_origin == 0xFF5000` 和
   `image_abi == 1`。长度不合法回 `ERR_LENGTH`，origin/ABI 不匹配回
   `ERR_DECLARATION`。拒绝不改变会话状态、manifest 或应用字节。
2. **提交时**：在 VERIFY 内、编程 commit 字段之前，重新检查长度下限；从
   flash 的 `origin + 0x200` 读取 identity record（**不是**从发送方缓冲区），
   校验 magic/format/reserved/image ABI/origin/record CRC；要求 manifest 的
   origin 与 image ABI 等于该记录；再校验复位 `LJMP` 和整幅镜像 CRC；最后
   只编程 `[22, 24)` 并回读整个 24 字节 manifest。
3. **每次启动**：校验 manifest 的格式/长度/origin/image ABI、identity
   record 的 magic/format/ABI/origin/CRC、整幅镜像 CRC，以及 `origin` 处的
   复位目标。复位目标检查是控制流合理性检查，不是身份检查。

提交字段编程之前的失败保持已确认的 pending manifest 为 pending，不产生
`VERIFIED`。**编程尝试本身或回读失败属于持久状态未知**：不得回成功 ACK、
不得放行 `RUN`、不得重发、不得自动做“修复擦除”；只能由之后一次独立启动
按完整校验决定。ACK 也不回显 origin/ABI，所以成功只证明“那一个未完成
请求里的声明被接受”，不能证明电调接受过另一份声明。

**MAINT_DATA（`0x0C`，8+n 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 2 | `token` | 会话 token |
| 2 | 2 | `sequence` | 块序号，从 1 开始，逐块 +1 |
| 4 | 3 | `offset` | 应用区偏移（24 位）；`0` 对应 `0xFF5000`，不是绝对地址 |
| 7 | 1 | `chunk_len` | `n`，1..22 |
| 8 | n | `chunk[n]` | 块数据 |

`n` 上限是 22（`ESCUPDATE_MAX_CHUNK_BYTES`）：8 字节头 + 22 字节数据 = 30，
在 `ESCBUS_MAX_PAYLOAD = 32` 以内。`LEN` 与 `chunk_len` 必须一致
（`LEN == 8 + chunk_len`），否则整帧丢弃。

**MAINT_VERIFY（`0x0D`）/ MAINT_RUN（`0x0E`，各 2 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 2 | `token` | 会话 token |

**MAINT_ABORT（`0x0F`）/ MAINT_EXIT（`0x10`，各 0 字节）**

没有载荷，也不携带 token：任何能寻址到本节点的故障恢复命令都应该能生效。

- `ABORT` 放弃会话并保持零输出。它**不**恢复普通控制，也不是 `EXIT` 的替代。
- `EXIT` 是线格式上唯一能让节点重新解释 CTRL 的命令，但前提是会话已经
  停止、输出为零，并且重新握手成功。它不是 `ABORT` 的捷径：出错时必须
  先 `ABORT`，不能直接发 `EXIT`。
- **当前飞控的 v2 GCS 接口拒绝 `EXIT`。** `ABORT` 清理结束后会话保持
  `ABORTED`，普通控制仍被阻断。全节点安全恢复流程仍待验证。
- **`ABORT`、超时、链路丢失、复位本身都不会解锁。** 这些事件之后节点仍然
  不得解释 CTRL；无法证明已安全退出时必须保持 fail-closed（见 §6.4.7）。
- “复位后仍锁”是**目标语义**。当前没有持久化标记，运行期必须在无法证明
  已 `EXIT` 时保持 fail-closed。

### 6.4.3 状态码

`ACK.status` 只有下表的值。**未知状态码整帧拒绝**，不允许按“小于 0x10 即成功”
去猜一个将来新增的值。

| 值 | 名称 | 含义 |
|---|---|---|
| `0x00` | `ACCEPTED` | 请求已受理；**不证明**擦除/写入/提交已完成 |
| `0x01` | `CRC_MATCHED` | 仅 VERIFY：整幅镜像 CRC 相符，但 manifest 提交未确认 |
| `0x02` | `VERIFIED` | 仅 VERIFY：CRC 相符**且**已提交的 24 字节 v2 manifest 回读一致 |
| `0x03` | `COMMITTED` | 仅 RUN：提交已确认，允许启动应用 |
| `0x10` | `ERR_KIND` | 未知请求 TYPE |
| `0x11` | `ERR_NODE` | 帧头 dst / 载荷 node 与本机不符 |
| `0x12` | `ERR_UID` | UID 不匹配 |
| `0x13` | `ERR_STATE` | 当前状态不允许该命令 |
| `0x14` | `ERR_NONCE` | nonce 为 0 或与上一次相同 |
| `0x15` | `ERR_TOKEN` | 会话 token 缺失或不符 |
| `0x16` | `ERR_SEQUENCE` | 块序号重复或跳号 |
| `0x17` | `ERR_OFFSET` | offset 不是下一个连续偏移 |
| `0x18` | `ERR_LENGTH` | 载荷长度或 `chunk_len` 非法 |
| `0x19` | `ERR_RANGE` | offset/chunk 超出应用区 |
| `0x1A` | `ERR_CRC` | VERIFY 时镜像 CRC 不符 |
| `0x1B` | `ERR_MANIFEST` | manifest 非法或回读不符 |
| `0x1C` | `ERR_DECLARATION` | ERASE 声明的 origin 或 image ABI 与本地不符 |
| `0x1D` | `ERR_IO` | 持久化回调缺失或返回失败（擦除/写入/回读未到达持久边界）；**不是**状态问题 |

**成功阶梯是单调的**：`ACCEPTED < CRC_MATCHED < VERIFIED < COMMITTED`。
`status >= 0x10` 一律是失败。

**每个请求只有一个成功状态**，收到别的档位都算“还没有成功”，必须继续等待
或中止：

| 请求 | 唯一算成功的 status | 其它档位的含义 |
|---|---|---|
| `MAINT_LOCK` / `MAINT_HELLO` / `MAINT_ENTER` / `MAINT_ERASE` / `MAINT_DATA` / `MAINT_ABORT` / `MAINT_EXIT` | `ACCEPTED`（`0x00`） | `CRC_MATCHED`/`VERIFIED`/`COMMITTED` 不是本操作的语义，按异常处理 |
| `MAINT_VERIFY` | `VERIFIED`（`0x02`） | `ACCEPTED`/`CRC_MATCHED` 只表示已受理或 CRC 相符，**不是成功** |
| `MAINT_RUN` | `COMMITTED`（`0x03`） | `ACCEPTED`/`CRC_MATCHED`/`VERIFIED` 都**不是**“可以启动” |

**CRC 相符不等于已刷写。** `0x00`/`0x01` 都不允许被读成“镜像已提交”。
只有 `VERIFIED`（`0x02`）与 `COMMITTED`（`0x03`）是在 loader 写入并回读
确认了完整 24 字节 v2 manifest 之后才允许出现的状态；`RUN` 的成功应答是
`COMMITTED`，在此之前必须拒绝。

**`ACCEPTED` 只能在操作已经持久完成之后发出。** 对 `MAINT_ERASE` 与
`MAINT_DATA`，节点不得在“已受理 / 已排队”时提前回 `ACCEPTED`：只有擦除或
写入真正完成、并且可以回读确认，才允许回 `ACCEPTED`。否则飞控会把 ACK 当成
落盘保证，而实际数据可能还在缓冲区里。`VERIFY` 的 `ACCEPTED` 只表示请求已被
受理，不是 CRC 结论。

### 6.4.4 ACK 载荷（`0x11`，14 字节）

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 1 | `request` | 被应答的请求 TYPE（`0x08..0x10`） |
| 1 | 1 | `status` | §6.4.3 |
| 2 | 1 | `node` | 应答节点地址 1..6，等于帧头 `src` |
| 3 | 1 | `request_seq` | 被应答请求帧的 `SEQ`，原样回显 |
| 4 | 1 | `series` | DATA：被处理块的 `sequence` 低字节；其余为 0 |
| 5 | 2 | `token` | ENTER 成功时为节点**新签发**的非零会话 token（发送请求时未知）；ERASE/DATA/VERIFY/RUN 的有效应答回显现有 token；LOCK/HELLO/ABORT/EXIT 为 0；`ERR_TOKEN` 为 0 |
| 7 | 7 | `uid[7]` | 仅 HELLO/ENTER 成功时为节点 UID；其余全 0 |

固定 14 字节，长度不符整帧丢弃。未知 `request`（不在 `0x08..0x10` 内）或未知
`status` 整帧丢弃。

**应答必须逐项对上请求**，缺一项都不能算作这次请求的回复：

| 检查 | 规则 |
|---|---|
| 类型 | `ack.request` 等于刚发出的请求 TYPE |
| 节点 | 帧头 `src` == `ack.node` == 该请求的帧头 `dst`（1..6） |
| 目的 | 帧头 `dst` == `0x0`（飞控） |
| 序号 | `ack.request_seq` == 该请求帧的 `SEQ`；陈旧/重复应答在这里被拒 |
| UID | HELLO/ENTER 成功应答的 `uid[7]` 必须等于请求携带的目标 UID；HELLO/ENTER 的失败应答不得携带 UID；其它请求的 `uid` 必须全 0 |
| token（ENTER） | ENTER 成功应答必须携带**新的非零** token，它就是后续会话 token；发送 ENTER 时无法预先知道它，只能从这条应答里取 |
| token（ERASE/DATA/VERIFY/RUN） | 有效（非 `ERR_TOKEN`）应答必须回显现有会话 token；`ERR_TOKEN` 应答的 token 为 0，**永远不算成功** |
| 块序号 | DATA 应答的 `series` 必须等于该块的 `sequence` 低字节；其它请求的 `series` 必须为 0 |
| 状态 | 只有 §6.4.3 表中该请求对应的成功状态才算完成；VERIFY 的 `CRC_MATCHED` 是进度，不是完成 |
| 失配（类型/节点/序号） | 帧根本不是本请求的应答（陈旧、重复、别人的）：丢弃并继续等，不能计为成功 |
| 失配（UID/token/series/状态） | 已经对上类型/节点/序号的应答却与请求上下文矛盾：一律 fail-closed 中止，不能当成进度或成功 |

`request_seq` 只有 8 位，长期运行会回绕；比较时必须和发送窗口一起判断——
只接受最近一个已发送且未确认的 `SEQ`，不能把任意 8 位相等当成匹配。

**进度与终态是两件事。** VERIFY 收到 `ACCEPTED`/`CRC_MATCHED` 时，飞控必须
保持该请求未完成，继续等同一个 `request_seq` 的终态应答（`VERIFIED` 或错误）；
在这之前不得发 `RUN`。若超时仍无终态应答，按失败处理（fail-closed），而不是
把最后一次进度当成结论。

**ACK 不回显 ERASE 声明。** ACK 没有 origin/image ABI 字段，所以 `ACCEPTED`
只证明“那一个未完成 ERASE 请求里的声明被接受”，不能证明电调接受过任何其它
声明。要证明具体声明，只能依赖“每个请求只有一个在途、ACK 精确对上请求”
这条规则；不能从 ACK 内容反推另一份声明。

### 6.4.5 会话流程（飞控侧策略）

线格式只定义消息；下面这条顺序是**飞控侧策略**，两侧必须一致才有安全意义：

1. 飞控确认 Disarmed 且安全开关允许，六个输出槽位写 0。
2. 对每个节点单播 `MAINT_LOCK(node)`，收齐六个 `ACCEPTED`。任一超时或失败
   则整次更新放弃，输出保持 0。**这就是全体锁屏障，它不是一条广播帧。**
3. 对目标节点发 `MAINT_HELLO(node, uid)`；UID 不符则停止。
4. `MAINT_ENTER(node, uid, nonce)`；ACK 必须回显请求 `SEQ` 与目标 UID，并携带
   ESC 新生成的**非零**会话 token。该 token 在发送 ENTER 之前无法知道，只能
   从这条应答里取；取不到（为 0）就按失败处理。
5. `MAINT_ERASE(token, image_length, image_crc32, target_origin, image_abi)`；
   飞控要求 `0x210 <= image_length <= 0xA600`、`target_origin == 0xFF5000`、
   `image_abi == 1`，并把声明原样转发，不用本地值替换。ACK 为 `ACCEPTED`
   才进入数据阶段；`ERR_LENGTH` / `ERR_DECLARATION` 都是失败。
6. `MAINT_DATA(token, sequence, offset, chunk)`，从 `sequence = 1`、
   `offset = 0` 开始逐块连续。每块的 ACK 必须 `ACCEPTED`、`series` 与
   发送的 `sequence` 低字节一致、`request_seq` 与本帧 SEQ 一致、`token`
   与会话 token 一致，否则 **fail-closed 中止，不得重发**：DATA 可能已经
   写入 flash，静默重放会重复写。
7. `MAINT_VERIFY(token)`。`VERIFIED` 才算完成；`CRC_MATCHED` 只是进度：保持
   同一请求等待终态应答，不得据此发 `RUN`；没有终态应答就按失败处理。
8. `MAINT_RUN(token)`；只有 `COMMITTED` 表示可以启动应用。`VERIFIED`
   不是 RUN 的成功状态。
9. 任何异常 → `MAINT_ABORT`，**不要用 `EXIT` 代替 `ABORT`**，输出保持 0。
   `ABORT` 结束传输并保持输出锁定。v2 GCS 接口拒绝 `EXIT`，而新的
   `BEGIN` 只在 `IDLE` 可受理。

维护模式下一次只有一个请求在途；ACK 丢失的 ERASE/DATA/VERIFY/RUN 一律按
失败处理并且**永不自动重发**，因为请求可能已经改变 flash。若提交字段编程
或其后回读失败，持久状态未知：不发成功 ACK、不放行 `RUN`、不重发、不做
自动修复擦除。只能由之后一次独立启动按完整校验决定。

维护模式下该节点不得解释任何 CTRL（含 `ARM` 位），也不得回 TEL。线格式把
**重新握手 + 显式 `MAINT_EXIT`** 定义为正常控制的唯一出口，但当前运行期没有
可用的全节点恢复流程。飞控在 `ABORT` 清理结束后保持 `ABORTED` 和零输出，
v2 GCS 接口拒绝 `EXIT`。持久化和启动恢复仍待验证。

### 6.4.6 与会话语义（Task 2）的映射

| 线格式 | `escupdate_message_t` |
|---|---|
| `MAINT_LOCK` | `ESCUPDATE_KIND_LOCK`，`node = dst` |
| `MAINT_HELLO` | 无对应语义（身份探测，不进会话状态机） |
| `MAINT_ENTER` | `ESCUPDATE_KIND_ENTER`，`node`/`uid`/`nonce`；会话 token 来自 ACK |
| `MAINT_ERASE` | `ESCUPDATE_KIND_ERASE_APP`，`length = image_length`，`offset = image_crc32`（CRC 载体，**不是地址**），`target_origin = target_origin`，`image_abi = image_abi` |
| `MAINT_DATA` | `ESCUPDATE_KIND_DATA`，`token`/`sequence`/`offset`/`length = chunk_len` |
| `MAINT_VERIFY` | `ESCUPDATE_KIND_VERIFY` |
| `MAINT_RUN` | `ESCUPDATE_KIND_RUN` |
| `MAINT_ABORT` | `ESCUPDATE_KIND_ABORT` |
| `MAINT_EXIT` | 无对应语义（退出维护模式） |

`DATA` 的 `offset` 是应用区内偏移：`应用绝对地址 = 0xFF5000 + offset`，
有效范围 `0 <= offset < 0xA600`（`ESCUPDATE_MAX_IMAGE_BYTES`）。

### 6.4.7 本节**不**证明的事（运行期阻塞项）

- **混合流分派未验证。** §4.2.1 已确认紧凑解析器没有 TYPE/dst/LEN：任意
  12 字节窗口满足 `B5 EC` + 保留位 0 + CRC 就会被当成一帧 CTRL。因此
  “维护帧不会变成油门”只对 legacy 解析器成立。把 legacy 维护通道与紧凑
  CTRL 放在同一个节点上如何分派、能否分派，必须在合并后的实际字节流上
  测试，这之前属于运行期阻塞项。
- **本节的向量只是逐帧语料。** 语料全部通过只说明每一帧编解码自洽，不说明
  多条流混在一起时解析器仍然正确。
- **没有电气结论。** `B` 线回传、`A`/`B` 同时驱动、27 mA 环路电流等仍按
  §12.2 处理，软件测试不能替代测量。
- **没有上机结论。** 维护模式接管 CTRL、强制零输出、屏蔽 TEL、超时
  fail-closed 目前只有宿主测试；线格式正确不等于硬件行为已验证。
- **锁的持久化没有实现。** 没有 EEPROM/回归标记，所以“复位后仍然锁住”目前
  只是目标语义。软件测试覆盖的是 `ABORT` 清理结束后飞控在 `ABORTED`
  保持输出阻断。启动恢复需要独立验证。
- **`ACCEPTED` 的持久性没有上机证明。** 本文要求 ERASE/DATA 的 `ACCEPTED`
  只在落盘并可回读之后发出；宿主测试能证明状态机顺序，不能证明 flash 时序、
  掉电或回读结果。
- **v2 manifest 提交只有编码/校验夹具。** 24 字节布局、commit 字段位置和
  “编程后回读失败即状态未知”已由宿主测试固定，但 C251 目标上的实际 flash
  行为仍属于后续验证。

---

## 6.5 节点配发通道（PROV）

这一节定义**单镜像**之后节点地址怎么来。以前节点地址是编译期常量
（`ESC_BUS_NODE_ADDRESS`），每个地址一份镜像；现在 Bootloader 与 BootApp
各只有**一份**镜像，地址存在电调的 flash 记录里：

```
0x00FFFA00..0x00FFFC00   512 字节页，只放一条 16 字节记录
```

记录格式（小端，CRC32/ISO-HDLC 覆盖 `[0..11]`）：

| 偏移 | 长度 | 字段 | 值 |
|---|---|---|---|
| 0 | 4 | `magic` | `0x4E435345`，线上字节 `45 53 43 4E`（`"ESCN"`）|
| 4 | 2 | `version` | `1`，线上字节 `01 00` |
| 6 | 1 | `node_id` | `1..6` |
| 7 | 1 | `flags` | `0` |
| 8 | 4 | `reserved` | `0` |
| 12 | 4 | `crc32` | `[0..11]` 的 CRC32/ISO-HDLC |

空页（全 `0xFF`）、CRC 不符、magic/version/reserved 不符、`node_id` 不在
`1..6`，**一律解成 `local_node = 0`**（未配发）。`0` 是一个状态而不是错误。

### 6.5.1 未配发节点的行为（fail-closed）

| 规则 | 内容 |
|---|---|
| 地址 | 发帧时用 `0x0E` 作为 `src`；它不是一个可寻址的节点，飞控永不向它单播 |
| 收帧 | 只接受飞控发的**广播**（`src=0x00`、`dst=0x0F`）；丢弃一切单播；丢弃 `src=0x0E` 的自身回环。接收端用 `ESCBUS_SELF_UNASSIGNED`（`0xFF`）而不是 `0` 表达“我没有地址”，因为 `0` 是飞控自己的地址，飞控侧接收必须继续收 `dst=0` 的帧 |
| 维护通道 | 单播 `MAINT_*` 一律不应答：没有地址就没有“发给本机”的单播帧 |
| Bootloader | **永不启动应用**，无论 manifest 是否已提交；一直停在 Bootloader 等配发 |
| BootApp | **永不接受 CTRL**、永不解锁/起转、永不回 TEL；每个 tick 强制 `allOff()` + `DRV_ENABLE=0` |

### 6.5.2 帧（`0x12..0x16`）

三条请求都是飞控→广播；`ANNOUNCE` 与 `ACK` 是节点→飞控。所有多字节字段小端，
`LEN` 必须等于下表的值，否则整帧丢弃。

| TYPE | 名称 | 方向 | 载荷长度 |
|---|---|---|---|
| `0x12` | PROV_DISCOVER | 飞控 → 广播 | 4 |
| `0x13` | PROV_ANNOUNCE | 节点 → 飞控 | 10 |
| `0x14` | PROV_IDENTIFY | 飞控 → 广播 | 9 |
| `0x15` | PROV_ASSIGN | 飞控 → 广播 | 9 |
| `0x16` | PROV_ACK | 节点 → 飞控 | 11 |

**PROV_DISCOVER（`0x12`，4 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 2 | `seed` | 槽位哈希的种子，飞控每次发现换一个 |
| 2 | 1 | `slot_count` | `1..32` |
| 3 | 1 | `slot_ms` | `1..20`，每槽毫秒数 |

**PROV_ANNOUNCE（`0x13`，10 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 7 | `uid[7]` | `CHIPID0..6`，全 0 非法 |
| 7 | 1 | `current_node` | `0`（未配发）或 `1..6` |
| 8 | 1 | `mode` | `1`=Bootloader，`2`=BootApp；其他值非法 |
| 9 | 1 | `rsv` | `0` |

**PROV_IDENTIFY（`0x14`，9 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 7 | `uid[7]` | 目标 `CHIPID0..6`，全 0 非法 |
| 7 | 1 | `duration_100ms` | `1..50`（100 ms .. 5 s）|
| 8 | 1 | `rsv` | `0` |

**PROV_ASSIGN（`0x15`，9 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 7 | `uid[7]` | 目标 `CHIPID0..6`，全 0 非法 |
| 7 | 1 | `new_node` | `1..6` |
| 8 | 1 | `rsv` | `0` |

**PROV_ACK（`0x16`，11 字节）**

| 偏移 | 长度 | 字段 | 含义 |
|---|---|---|---|
| 0 | 1 | `request` | 被应答的请求 TYPE：`0x14` 或 `0x15`（`DISCOVER` 的答案是 `ANNOUNCE`）|
| 1 | 1 | `status` | 见下表 |
| 2 | 1 | `request_seq` | 被应答请求帧的 `SEQ`，原样回显 |
| 3 | 7 | `uid[7]` | 应答节点的 UID，全 0 非法 |
| 10 | 1 | `assigned_node` | `0`（未改变）或 `1..6`（`ASSIGN` 成功后的新地址）|

`status`：

| 值 | 名称 | 含义 |
|---|---|---|
| 0 | `PROV_OK` | 已执行 |
| 1 | `PROV_ERR_ARG` | 参数非法 |
| 2 | `PROV_ERR_STATE` | 当前状态不允许（例如已解锁/运行中）|
| 3 | `PROV_ERR_FLASH` | 写 `0xFFFA00` 或回读失败 |

### 6.5.3 槽位（同时回答的节点如何错开）

一次 `DISCOVER` 会让同一根总线上的所有节点同时回答。错开规则只依赖节点自己
的数据，所以重发同一条 `DISCOVER` 得到同一顺序：

```
buf[0..6] = uid[0..6]
buf[7]    = seed & 0xFF
buf[8]    = seed >> 8
slot      = crc16_ccitt_false(buf, 9) % slot_count
delay_us  = slot * slot_ms * 1000 + 1000
```

`slot_count` 为 `0` 时 `slot` 定义为 `0`，但解码器已经拒掉了这种请求。最大延迟
`32 * 20 * 1000 + 1000 = 641000 us`，在 `uint32` 内。

### 6.5.4 节点侧处理规则

| 请求 | Bootloader（`mode=1`）| BootApp（`mode=2`）|
|---|---|---|
| `PROV_DISCOVER` | 算槽位，`delay_us` 之后发 `PROV_ANNOUNCE`（`mode=1`）| 同左，`mode=2` |
| `PROV_IDENTIFY` | UID 匹配则回 `PROV_ACK(OK)` 并让 P4.1 以 10 Hz 快闪 `duration_100ms * 100 ms`；UID 不匹配则静默 | 已 disarm 且未运行时同左；已解锁/运行中回 `PROV_ACK(ERR_STATE)` |
| `PROV_ASSIGN` | UID 匹配则先强制输出安全，再写 `0xFFFA00` 并回读，成功后更新本机地址、重新初始化维护适配器，再回 `PROV_ACK(OK, assigned_node=new_node)`；写失败回 `PROV_ERR_FLASH` | 已 disarm 且 `running == 0` 时同左；已解锁/运行中回 `PROV_ACK(ERR_STATE)` |

`ASSIGN` 的 `PROV_ACK` 在更新本机地址**之后**才编码，所以 `src` 已经是新地址，
`assigned_node` 也是新地址：飞控从这一帧就能知道该往哪里发下一条单播。

`IDENTIFY` 与 `ASSIGN` 都要求 `uid` 与 `CHIPID0..6` 逐字节相同。全 0 UID
（读不到 CHIPID 的芯片）拒绝一切配发。

### 6.5.5 本节**不**证明的事

- **写 `0xFFFA00` 的物理行为没有上机证明。** 页擦除、编程、回读在宿主测试里
  只有编解码/范围策略，C251 侧的 IAP 序列需要台架验证（掉电、耐久、保持）。
- **10 Hz 闪灯未标定。** 时长按主环微秒时钟累计；`duration_100ms * 100 ms`
  是软件上界，不是测量值。
- **多节点同时 `DISCOVER` 未实测。** 槽位算法只保证“同一 seed 下顺序稳定”，
  不保证总线仲裁行为，也不保证 `slot_count` 小于节点数时不冲突（冲突意味着
  两帧重叠，由 CRC 拒掉，代价是重试）。
- **BootApp 侧闪灯是尽力而为。** P4.1 同时被应用自己的心跳占用，`IDENTIFY`
  期间只能每个 tick 重新写一次，不能独占该引脚。

## 7. 错误处理

### 7.1 接收方（两侧通用）

| 情况 | 动作 |
|---|---|
| SYNC 不匹配 | 丢弃 1 字节，重新扫描 |
| version ≠ 1 | 丢弃整帧 |
| LEN > 32 | 丢弃整帧（**不要**按 LEN 跳过，防止被噪声卡死） |
| CRC 错 | 丢弃整帧，`status.BAD_CRC` 置位 |
| TYPE 未知 | 丢弃整帧 |
| `src == 本机` | 丢弃整帧，**不计入任何统计**（本地回环） |
| dst 不匹配 | 丢弃整帧，**不驱动 TX** |
| 帧不完整（超时） | 丢弃，重新同步 |

**重同步必须是「丢 1 字节再扫」，不能是「丢整帧」。** 噪声可能制造一个假
SYNC，此时按 LEN 跳会跳过真正的帧头。

### 7.2 电调侧接收状态机

电调运行在 20 kHz 主环里，**不能在 ISR 里做帧解析**。建议：

- RX 用 DMA 或环形缓冲，主环每 50 µs 调一次 `escbus_poll()`。
- `escbus_poll()` 每次最多消费 8 字节，处理完立即返回。
- 状态机只有 4 个状态：`SYNC0 / SYNC1 / HEADER / PAYLOAD`，加上 CRC 校验。
- 一帧 CTRL 是 16 字节 = 320 µs = 6.4 个主环周期。按每周期 8 字节的预算，
  3 个周期内收完，不会跨超帧。

> **不要开 UART 中断来解析帧**。20 kHz 主环 + 500 kbps 下每 20 µs 一次
> RX 中断，每次中断进出开销就吃掉可观的 CPU。用轮询 + DMA 环形缓冲。

### 7.3 丢帧判定

飞控侧维护每节点的 `last_seq` 与 `lost_count`：

```
落后 = (uint8_t)(my_seq - node_last_seq)
落后 <= 3   正常
落后 <= 100 记一次 lost，继续
落后 >  100 该节点在跑旧油门，置 ESC_TELEM 失效
```

**必须用 `uint8_t` 做差**，让回绕自动正确。

---

## 8. 飞控侧集成

### 8.1 串口与协议号

| 项目 | 值 |
|---|---|
| `SerialProtocol` | 新增 `SerialProtocol_ESCBase = 52`（在 `AM32Kiss = 51` 之后） |
| 默认端口 | `SERIAL3`（SCB3，P13.1/P13.0） |
| 默认波特率 | `500`（即 500000） |
| `SERIAL3_PROTOCOL` | `52` |
| RX/TX buffer | RX 128 / TX 64（RX 要能放下一个超帧的所有 TEL） |

### 8.1.1 控制帧格式选择

参数 `SERVO_ESCB_FMT`（`AP_ESCBase` 的 `FMT`）：

| 值 | 含义 |
|---|---|
| 0 | legacy 16 字节 CTRL（默认） |
| 1 | compact 12 字节 CTRL |

约束：

- **重启生效。** 工作线程在第一次 `update()` 时把参数值锁存到自己的
  格式字段，之后不再读参数。运行期改参数不会切换格式——否则一次
  意外的参数写入就能在飞行中改变线格式。
- **compact 强制 poll=0。** 紧凑帧没有 `poll` 字段，所以 `FMT=1` 时
  `POLL` 参数被忽略；工作线程不发送 legacy CTRL，也就不存在
  “用紧凑格式但要求回传”这种自相矛盾的组合。
- **不混解码。** 工作线程只实例化一个解析器，只接受与自己发送格式
  匹配的帧类型：compact 模式下不解析任何接收帧（节点不回传），
  legacy 模式下只接受 §3 的 legacy 帧。上电或参数变更后 UART 里
  可能残留上一个格式的字节，因此工作线程在 `begin()` 之后重置解析器
  并丢弃一次接收缓冲，不把残留字节当作新格式的第一帧。这是“单解析器”
  约束，不是帧来源认证：紧凑格式本身没有 TYPE/dst/LEN 可查，详见
  §4.2.1。
- **成对配置是前提。** 飞控的 `SERVO_ESCB_FMT` 与电调编译变体必须一致；
  混协议发送不受支持，两端格式不同的组合不在验证范围内。
- **紧凑模式下不排空 RX 是已知未测负载。** `FMT=1` 时工作线程不读接收
  队列，而 R30 又把 A 与 B 桥接（§2.3），所以自己发出的帧会不断写入
  DMA 环形缓冲，溢出后只计在 UART 驱动的丢字节统计里（不打印、不影响
  发送）。这条路径的 CPU/内存压力**未测**，只作为已知负载记录，不是
  已量化的开销。

### 8.2 发送时机

`AP_AM32Kiss` 现在挂在 `SRV_Channels::push()` 里，那是在**主环速率**
（`SCHEDULER_DEFAULT_LOOP_RATE = 400 Hz`）调用的。1 kHz 要求下这不够。

新增 `AP_ESCBase` 库，发送点二选一：

| 方案 | 速率 | 代价 |
|---|---|---|
| 挂在 `SRV_Channels::push()` | 400 Hz | 达不到 1 kHz |
| 挂在 `motors_output()` 的 `hal.rcout->push()` 之后 | 跟 rate thread 一致（可达 1–8 kHz） | 需要判断是否达到 1 kHz，否则超发 |

**推荐**：在 `AP_ESCBase::update()` 里用 `AP_HAL::micros()` 做门限，
保证两次发送间隔 ≥ 1000 µs。这样无论调用点多快，总线速率恒为 1 kHz，
且不需要改 `rate_thread.cpp`。

```cpp
uint32_t now = AP_HAL::micros();
if (now - _last_send_us < 1000) {
    return;                      // 本周期不发
}
_last_send_us += 1000;           // 用累加，不是 = now，避免漂移
if (now - _last_send_us > 5000) {
    _last_send_us = now;         // 落后超过 5 个超帧就重新对齐
}
```

### 8.3 遥测接入

TEL 解析后调用 `AP_ESC_Telem` 的两个回调：

```cpp
update_rpm(esc_index, erpm * 100.0f / (poles / 2));   // 机械 RPM
update_telem_data(esc_index, data, mask);
```

`mask` 按 `caps` 位图裁剪：`caps` 没报的字段不要填，否则 `AP_ESC_Telem`
会把未采样的字段当成有效值（例如 `current = 0 A` 被当真）。

`TelemetryData` 字段映射：

| TEL 字段 | `TelemetryData` | 换算 |
|---|---|---|
| `temp` | `temperature_cdeg` | `× 100` |
| `voltage` | `voltage` | `× 0.01` V |
| `current` | `current` | `× 0.01` A |
| `consumed` | `consumption_mah` | 直接 |
| `duty` | `output_duty` | 直接（需 `AP_EXTENDED_ESC_TELEM_ENABLED`） |
| `status` | `flags` | 直接（需 `AP_EXTENDED_ESC_TELEM_ENABLED`） |

> `HAL_WITH_ESC_TELEM` 默认是
> `(NUM_SERVO_CHANNELS > 0) && (HAL_SUPPORT_RCOUT_SERIAL || HAL_MAX_CAN_PROTOCOL_DRIVERS)`。
> Infineon 板两者都可能是 0，**需要在 hwdef 里显式打开**，否则
> `AP_ESC_Telem` 整个编译不进来。

### 8.4 与现有 KISS 广播共存

两个协议可以同时在同一个串口上？**不行。** 一个串口只能配一个 `SerialProtocol`。
切换方式：`SERIAL3_PROTOCOL = 51` 用 KISS 广播，`= 52` 用本协议。
两者不兼容，同一时刻只能用一个。

---

## 9. 电调侧集成

### 9.1 编译开关

`ESC_BUS_ENABLED`（`firmware/Inc/targets.h`），**默认 0**。

#### 如何启用（两个条件都要满足）

1. **编译期**：在 Keil 的 Define 里加 `ESC_BUS_ENABLED=1`（或改
   `targets.h` 的默认值）。本项目两个 target 的 Define 都在
   `firmware/DirectApp/AI8051U_DirectApp.uvproj` 里，**默认 target 的
   Define 必须保持为空**（见 AGENTS.md 的安全闸门），所以只能改
   `targets.h`，或在 BenchRun target 的 Define 末尾追加。

2. **运行期**：EEPROM 的 `input_type` 必须是 `SERIAL_IN`（3）。
   当前没有实现参数写入通道（§5 的 PARAM_REQ），所以只能用
   `firmware/Src/bench_run.c` 的设置页或 STC-ISP 以外的工具写 EEPROM。
   详见 `docs/FLASHING.md` §5（EEPROM 区必须为 0）。

#### 为 1 时改变的行为

- `newinput` 由 ESC Bus CTRL 帧驱动，不走 PWM 捕获。
- `signaltimeout` 由 `escbusAppTick()` 维护的 `escbusIdleTicks` 驱动，
  不再由 PWM 捕获驱动（超时值 `ESC_BUS_TIMEOUT_TICKS`，默认 100 ms）。
- `kiss_telemetry.c` 的 TX DMA 路径仍然**不启用**（DMA 地址超出 16 位
   ​限制，见 `firmware/DirectApp/README.md` §4.1.1）。TEL 走
  `escbus_tx.c` 的分段发送（§9.2），不用 DMA。

#### 实测体积（干净构建）

| 配置 | code | edata |
|---|---|---|
| 关闭（默认）| 14402 | 1041 |
| 打开（收发齐）| 18040 | 1156 |

关闭时 `escbus.c` / `escbus_tx.c` 整体不编译进来，所以 code 与改动前
完全相同。

### 9.2 发送预算与分段发送

TEL 是 22 字节 = 440 µs（8N1）或 484 µs（8-O-1）。**阻塞发送会吃掉
8.8 个主环周期（50 µs 每个）**，不能接受。

**手册已确认串口 1 没有 TX/RX FIFO**：

- 手册 17.2（p.499）与 11.4（p.327）的 XFR 列表里，串口 1 只有
  `USARTCR1..5`、`USARTGTR`、`USARTBRH/BRL`，**没有任何 FIFO 寄存器**。
- `USARTCR4` 只有 `SCCKS[1:0]`（SmartCard 时钟）与 `SPICKS[1:0]`（SPI 时钟）。
- 数据寄存器只有 `SBUF`（99H）一个字节（手册 17.3.2）。

#### 选定的方案：主环 tick 推进、每 tick 一个字节

**不依赖 TX 中断推进**，而是每个主环 tick 写一个字节：

```
escbusAppTick()       每 50 µs 一次
  └─ escbus_tx_tick()
       ├─ TI == 0 ?  -> 本 tick 不写，直接返回（上一个字节还在移位）
       ├─ TI != 0 ?  -> TI = 0（确认发完），写 SBUF，pos++
       └─ pos == len -> 收尾：active=0, seq++, 计入统计
```

关键数值：

| 项 | 值 |
|---|---|
| 字节时间 | 22 µs（8-O-1）/ 20 µs（8N1） |
| 主环周期 | 50 µs |
| 每 tick 写几个字节 | 1（22 < 50，正常情况每 tick 都能写） |
| 一帧 22 字节耗时 | 22 个 tick = **1.1 ms** |
| 每 tick 发送开销 | 1 次 `TI` 测试 + 1 次 `SBUF` 写 ≈ 20 条指令 ≈ **0.5 µs** |
| 一帧的总 CPU 占用 | 22 × 0.5 µs = 11 µs，占 1.1 ms 的 **1%** |

**为什么不用 TX 中断推进**：

中断每 22 µs 进一次，40 MHz 下每次进出约 0.5 µs，本身占 2.3% CPU，
并不贵。但它会**随机插在换相比较器中断之间**，给换相时刻引入抖动。
主环推进没有这个问题：发送点固定在每个 tick 的同一个位置。

**为什么不担心“22 字节 = 1.1 ms 超过一个超帧”**：

回传延迟不重要。飞控 1 kHz 发 CTRL、每 6 ms 轮询一次；一个节点发一帧
TEL 只需 1.1 ms（**22 个 tick**），远短于 6 ms 的轮询周期，所以
下一个超帧到来时发射器早就空了。最坏情况（发射器还在忙下一轮就被
poll）的处理是：**跳过一次轮询**，下一个超帧再发。

#### 为什么需要 can_write

`TI == 0` 表示上一个字节仍在移位寄存器里。此时写 `SBUF` 会**丢字节**，
不是覆盖——整帧会错位一字节，接收端 CRC 全错。所以
`escbus_tx_next()` 必须等 `can_write`：

```c
if (tx->pos > 0u && can_write == 0u) {
    return 0u;              /* 本 tick 不写 */
}
```

首个字节例外（`pos == 0`），因为此时还没有正在传输的字节。

> 若将来把波特率降到 115200（1 字节 87 µs > 50 µs），这套代码自动退化为
> “每两个 tick 写一个字节”，一帧跨 44 个 tick = 2.2 ms。仍然正确，只是更慢。
> 这个退化路径有单元测试（`test_tx_slow_uart`）。

#### 手册依据

手册 18.5（p.571）：9 位模式（模式 3）下 `TI` 在**第 9 位发完**后置位，
8 位模式（模式 1）下在**整个停止位发完**后置位。两种都能用作“可以写下一个字节”的
时机，模式 3 早一个位时间（22 µs 中早 2 µs），不需要特别处理。

### 9.3 关键约束

- **TEL 只能在被 `poll` 选中时发送**，否则会和别的节点撞线。
- **`poll` 匹配但状态没变也要发**：飞控靠 `last_seq` 判活，不发会被当成失联。
- **CTRL 帧的 `SEQ` 必须原样回填到 TEL 的 `last_seq`**，这是唯一的链路判据。

---

## 10. 权威测试向量

两侧的单元测试**必须**逐字节断言这些帧。生成器：`tools/escbus/gen_vectors.py`。

### 10.1 CRC 自检

| 输入 | CRC |
|---|---|
| ASCII `123456789` | `29B1` |
| `00 01 02 03 04 05 06 07` | `178D` |

### 10.2 帧语料

线上时间按 **8-O-1（当前固件，22.0 µs/字节）** 计。改回 8N1 后除以 1.1：
CTRL 320 µs、TEL 440 µs、总占用 760 µs。

| 帧 | 字节 | 长度 | 线上时间 |
|---|---|---|---|
| CTRL 50% node3, ARM, poll=3 | `B5 EB 41 0F 10 08 00 00 80 00 00 00 01 03 BB E4` | 16 | 352 µs |
| CTRL disarmed | `B5 EB 41 0F 11 08 00 00 00 00 00 00 00 00 03 D3` | 16 | 352 µs |
| TEL nominal node3 | `B5 EB 42 30 20 0E 00 00 10 39 30 7E 04 90 06 2A 78 00 00 10 99 3A` | 22 | 484 µs |
| TEL faulted node3 | `B5 EB 42 30 21 0E 26 00 04 00 00 00 00 DC 05 5F 00 07 00 11 4F 59` | 22 | 484 µs |
| PARAM_REQ read motor_kv | `B5 EB 43 03 30 05 00 02 00 00 00 55 7E` | 13 | 286 µs |
| PARAM_RSP read ok | `B5 EB 44 30 31 06 00 02 00 00 2A 00 C7 90` | 14 | 308 µs |
| PARAM_REQ write motor_kv=43 | `B5 EB 43 03 32 05 01 02 00 2B 00 45 D0` | 13 | 286 µs |
| PARAM_RSP refused (armed) | `B5 EB 44 30 33 06 01 02 03 00 2A 00 96 4A` | 14 | 308 µs |
| PARAM_REQ save | `B5 EB 43 03 34 05 02 00 00 00 00 3D 53` | 13 | 286 µs |
| NODE_CMD set address 4 | `B5 EB 45 0F 40 04 01 04 00 00 4C DB` | 12 | 264 µs |
| NODE_ACK set address 4 | `B5 EB 47 40 41 04 01 00 04 00 C1 DC` | 12 | 264 µs |
| NODE_INFO node4 | `B5 EB 46 40 42 0C 01 00 02 15 04 0E 2A 04 07 00 00 00 70 13` | 20 | 440 µs |

### 10.3 解码校验

每个语料帧都要能往返解码回原始字段（`parse_frame()` 已断言）。

### 10.4 紧凑帧语料（12 字节）

同样是 8-O-1、22.0 µs/字节。生成器与文档一致性由 `check_sync.py` 断言。

| 帧 | 字节 | 长度 | 线上时间 |
|---|---|---|---|
| compact CTRL 50% node3, ARM | `B5 EC 10 01 00 00 80 00 00 00 69 D3` | 12 | 264 µs |
| compact CTRL disarmed | `B5 EC 11 00 00 00 00 00 00 00 4B 59` | 12 | 264 µs |
| compact CTRL all slots, ARM+BRAKE+DIR_REV | `B5 EC 12 07 FF FF FF FF FF FF 0D B7` | 12 | 264 µs |
| compact CTRL slot edges, ARM, seq 0xFF | `B5 EC FF 01 01 02 03 04 05 06 C4 1C` | 12 | 264 µs |

### 10.5 紧凑帧解码校验

| 帧 | seq | flags | thr |
|---|---|---|---|
| compact CTRL 50% node3, ARM | `0x10` | `0x01` | `00 00 80 00 00 00` |
| compact CTRL disarmed | `0x11` | `0x00` | `00 00 00 00 00 00` |
| compact CTRL all slots, ARM+BRAKE+DIR_REV | `0x12` | `0x07` | `FF FF FF FF FF FF` |
| compact CTRL slot edges, ARM, seq 0xFF | `0xFF` | `0x01` | `01 02 03 04 05 06` |

### 10.6 跨实现测试的做法

两侧的宿主机测试**不各自维护一份算法副本**。两边都用
`tools/escbus/gen_vectors.py --emit-c` 生成同一个 C 头文件：

```
飞控：tools/escbus/test_fc.py     -> 编译 production ESCBase_Protocol.h + 生成的头
电调：tools/escbus/run_host_tests.py -> 编译 production escbus.c + 生成的头
```

飞控侧的编码器把字段编成字节，断言等于生成器的字节；电调侧的解析器
把同一批字节解回字段，断言等于生成器记下的字段。两边都通过，才说明
“飞控真的能编出电调真的能解的东西”，而不是两边各自自洽。

### 10.7 维护 / 更新帧语料

同样是 8-O-1、22.0 µs/字节，生成器与文档一致性由 `check_sync.py` 断言。

| frame | bytes | len | wire time |
|---|---|---|---|
| MAINT_LOCK node3 | `B5 EB 48 03 50 01 03 C4 09` | 9 | 198 us |
| MAINT_HELLO node3 | `B5 EB 49 03 51 08 03 11 22 33 44 55 66 77 3C 1C` | 16 | 352 us |
| MAINT_ENTER node3 | `B5 EB 4A 03 52 0A 03 11 22 33 44 55 66 77 34 12 40 E8` | 18 | 396 us |
| MAINT_ERASE node3 | `B5 EB 4B 03 53 0E 02 01 00 A6 26 39 F4 CB 00 50 FF 00 01 00 C7 DD` | 22 | 484 us |
| MAINT_DATA node3 4 bytes at 0 | `B5 EB 4C 03 54 0C 02 01 01 00 00 00 00 04 DE AD BE EF 76 FD` | 20 | 440 us |
| MAINT_DATA node3 22 bytes at 0xA5EA | `B5 EB 4C 03 55 1E 02 01 02 00 EA A5 00 16 01 02 03 04 05 06 07 08 09 0A 0B 0C 0D 0E 0F 10 11 12 13 14 15 16 C9 28` | 38 | 836 us |
| MAINT_VERIFY node3 | `B5 EB 4D 03 56 02 02 01 8E 10` | 10 | 220 us |
| MAINT_RUN node3 | `B5 EB 4E 03 57 02 02 01 36 44` | 10 | 220 us |
| MAINT_ABORT node3 | `B5 EB 4F 03 58 00 E0 F4` | 8 | 176 us |
| MAINT_EXIT node3 | `B5 EB 50 03 59 00 1C 8C` | 8 | 176 us |
| MAINT_ACK lock accepted | `B5 EB 51 30 5A 0E 08 00 03 50 00 00 00 00 00 00 00 00 00 00 6E 05` | 22 | 484 us |
| MAINT_ACK hello ok | `B5 EB 51 30 5B 0E 09 00 03 51 00 00 00 11 22 33 44 55 66 77 08 C8` | 22 | 484 us |
| MAINT_ACK enter ok | `B5 EB 51 30 5C 0E 0A 00 03 52 00 02 01 11 22 33 44 55 66 77 14 BA` | 22 | 484 us |
| MAINT_ACK verify crc matched | `B5 EB 51 30 5D 0E 0D 01 03 56 00 02 01 00 00 00 00 00 00 00 B5 7D` | 22 | 484 us |
| MAINT_ACK verify verified | `B5 EB 51 30 5E 0E 0D 02 03 56 00 02 01 00 00 00 00 00 00 00 92 95` | 22 | 484 us |
| MAINT_ACK data accepted | `B5 EB 51 30 5F 0E 0C 00 03 54 01 02 01 00 00 00 00 00 00 00 04 E0` | 22 | 484 us |
| MAINT_ACK run committed | `B5 EB 51 30 60 0E 0E 03 03 57 00 02 01 00 00 00 00 00 00 00 36 3C` | 22 | 484 us |
| MAINT_ACK data token error | `B5 EB 51 30 61 0E 0C 15 03 54 01 00 00 00 00 00 00 00 00 00 67 0E` | 22 | 484 us |

### 10.8 维护 / 更新帧字段校验

| frame | type | src | dst | seq | fields |
|---|---|---|---|---|---|
| MAINT_LOCK node3 | `0x08` | 0 | `0x3` | `0x50` | node=0x03 |
| MAINT_HELLO node3 | `0x09` | 0 | `0x3` | `0x51` | node=0x03, uid=11 22 33 44 55 66 77 |
| MAINT_ENTER node3 | `0x0A` | 0 | `0x3` | `0x52` | node=0x03, uid=11 22 33 44 55 66 77, nonce=0x1234 |
| MAINT_ERASE node3 | `0x0B` | 0 | `0x3` | `0x53` | token=0x0102, image_length=0xA600, image_crc32=0xCBF43926, image_origin=0x00FF5000, image_abi=0x0001 |
| MAINT_DATA node3 4 bytes at 0 | `0x0C` | 0 | `0x3` | `0x54` | token=0x0102, sequence=0x0001, offset=0x000000, chunk_len=0x04, chunk=DE AD BE EF |
| MAINT_DATA node3 22 bytes at 0xA5EA | `0x0C` | 0 | `0x3` | `0x55` | token=0x0102, sequence=0x0002, offset=0x00A5EA, chunk_len=0x16, chunk=01 02 03 04 05 06 07 08 09 0A 0B 0C 0D 0E 0F 10 11 12 13 14 15 16 |
| MAINT_VERIFY node3 | `0x0D` | 0 | `0x3` | `0x56` | token=0x0102 |
| MAINT_RUN node3 | `0x0E` | 0 | `0x3` | `0x57` | token=0x0102 |
| MAINT_ABORT node3 | `0x0F` | 0 | `0x3` | `0x58` |  |
| MAINT_EXIT node3 | `0x10` | 0 | `0x3` | `0x59` |  |
| MAINT_ACK lock accepted | `0x11` | 3 | `0x0` | `0x5A` | node=0x03, uid=00 00 00 00 00 00 00, token=0x0000, request=0x08, status=0x00, request_seq=0x50, series=0x00 |
| MAINT_ACK hello ok | `0x11` | 3 | `0x0` | `0x5B` | node=0x03, uid=11 22 33 44 55 66 77, token=0x0000, request=0x09, status=0x00, request_seq=0x51, series=0x00 |
| MAINT_ACK enter ok | `0x11` | 3 | `0x0` | `0x5C` | node=0x03, uid=11 22 33 44 55 66 77, token=0x0102, request=0x0A, status=0x00, request_seq=0x52, series=0x00 |
| MAINT_ACK verify crc matched | `0x11` | 3 | `0x0` | `0x5D` | node=0x03, uid=00 00 00 00 00 00 00, token=0x0102, request=0x0D, status=0x01, request_seq=0x56, series=0x00 |
| MAINT_ACK verify verified | `0x11` | 3 | `0x0` | `0x5E` | node=0x03, uid=00 00 00 00 00 00 00, token=0x0102, request=0x0D, status=0x02, request_seq=0x56, series=0x00 |
| MAINT_ACK data accepted | `0x11` | 3 | `0x0` | `0x5F` | node=0x03, uid=00 00 00 00 00 00 00, token=0x0102, request=0x0C, status=0x00, request_seq=0x54, series=0x01 |
| MAINT_ACK run committed | `0x11` | 3 | `0x0` | `0x60` | node=0x03, uid=00 00 00 00 00 00 00, token=0x0102, request=0x0E, status=0x03, request_seq=0x57, series=0x00 |
| MAINT_ACK data token error | `0x11` | 3 | `0x0` | `0x61` | node=0x03, uid=00 00 00 00 00 00 00, token=0x0000, request=0x0C, status=0x15, request_seq=0x54, series=0x01 |

### 10.9 G6 更新记录语料（合成 origin 0xFF3800）

合成镜像使用 origin `0xFF3800`、image ABI `1`、长度 `17110`、generation `7`；
偏移 `0x200` 处放 16 字节 identity record，其余填 `0xFF`（前四字节
`02 38 03 00`），整幅 CRC32 为 `0xB41F7461`。这是独立的记录编码夹具，
不表示最终 `APP_ORIGIN`；正式 origin 仍是 `0xFF5000`。24 字节 v2 manifest
的 pending/committed 两态都在这里固定，committed 只把偏移 `22` 的两个字节
从 `FF FF` 改成 `5A A5`。

| record | bytes | len |
|---|---|---|
| identity record @ origin+0x200 | `41 42 49 52 01 00 01 00 00 38 FF 00 25 42 96 DE` | 16 |
| manifest v2 pending | `41 42 4D 31 02 00 D6 42 61 74 1F B4 07 00 00 38 FF 00 01 00 00 00 FF FF` | 24 |
| manifest v2 committed | `41 42 4D 31 02 00 D6 42 61 74 1F B4 07 00 00 38 FF 00 01 00 00 00 5A A5` | 24 |

Synthetic image: origin 0x00FF3800, length 17110, CRC32 0xB41F7461, generation 7.


---

配发通道的权威字节。同样 8-O-1、22.0 µs/字节，`check_sync.py` 断言文档与
`gen_vectors.py` 逐字节一致。夹具 UID 与维护语料相同（`11 22 33 44 55 66 77`），
seed `0x1234`，`slot_count=6`，`slot_ms=3`。

### 10.10 节点配发帧语料
| frame | bytes | len | wire time |
|---|---|---|---|
| PROV_DISCOVER seed 0x1234, 6 slots x 3 ms | `B5 EB 52 0F 70 04 34 12 06 03 62 51` | 12 | 264 us |
| PROV_ANNOUNCE unassigned, Bootloader | `B5 EB 53 E0 71 0A 11 22 33 44 55 66 77 00 01 00 41 0F` | 18 | 396 us |
| PROV_ANNOUNCE node 3, BootApp | `B5 EB 53 30 72 0A 11 22 33 44 55 66 77 03 02 00 B1 57` | 18 | 396 us |
| PROV_IDENTIFY uid, 5 x 100 ms | `B5 EB 54 0F 73 09 11 22 33 44 55 66 77 05 00 DF AE` | 17 | 374 us |
| PROV_ASSIGN uid -> node 4 | `B5 EB 55 0F 74 09 11 22 33 44 55 66 77 04 00 80 41` | 17 | 374 us |
| PROV_ACK identify ok | `B5 EB 56 E0 75 0B 14 00 73 11 22 33 44 55 66 77 00 DC 3E` | 19 | 418 us |
| PROV_ACK assign ok -> node 4 | `B5 EB 56 40 76 0B 15 00 74 11 22 33 44 55 66 77 04 F0 4C` | 19 | 418 us |
| PROV_ACK assign refused (armed) | `B5 EB 56 40 77 0B 15 02 74 11 22 33 44 55 66 77 00 2B 21` | 19 | 418 us |

### 10.11 节点配发帧字段校验

| frame | type | src | dst | seq | fields |
|---|---|---|---|---|---|
| PROV_DISCOVER seed 0x1234, 6 slots x 3 ms | `0x12` | `0x0` | `0xF` | `0x70` | seed=0x1234, slot_count=6, slot_ms=3 |
| PROV_ANNOUNCE unassigned, Bootloader | `0x13` | `0xE` | `0x0` | `0x71` | uid=11 22 33 44 55 66 77, current_node=0x00, mode=0x01 |
| PROV_ANNOUNCE node 3, BootApp | `0x13` | `0x3` | `0x0` | `0x72` | uid=11 22 33 44 55 66 77, current_node=0x03, mode=0x02 |
| PROV_IDENTIFY uid, 5 x 100 ms | `0x14` | `0x0` | `0xF` | `0x73` | uid=11 22 33 44 55 66 77, duration_100ms=5 |
| PROV_ASSIGN uid -> node 4 | `0x15` | `0x0` | `0xF` | `0x74` | uid=11 22 33 44 55 66 77, new_node=0x04 |
| PROV_ACK identify ok | `0x16` | `0xE` | `0x0` | `0x75` | uid=11 22 33 44 55 66 77, request=0x14, status=0x00, request_seq=0x73, assigned_node=0x00 |
| PROV_ACK assign ok -> node 4 | `0x16` | `0x4` | `0x0` | `0x76` | uid=11 22 33 44 55 66 77, request=0x15, status=0x00, request_seq=0x74, assigned_node=0x04 |
| PROV_ACK assign refused (armed) | `0x16` | `0x4` | `0x0` | `0x77` | uid=11 22 33 44 55 66 77, request=0x15, status=0x02, request_seq=0x74, assigned_node=0x00 |

### 10.12 槽位哈希（§6.5）

| uid | seed | slot_count | slot_ms | slot | announce delay |
|---|---|---|---|---|---|
| `11 22 33 44 55 66 77` | `0x1234` | 6 | 3 | 3 | 10000 us |
| `11 22 33 44 55 66 77` | `0x1234` | 1 | 20 | 0 | 1000 us |
| `11 22 33 44 55 66 77` | `0x1234` | 32 | 1 | 11 | 12000 us |


---

## 11. 两侧实现清单

### 11.1 飞控侧（ArduPilot）

| 项 | 文件 | 状态 |
|---|---|---|
| 帧编解码 + CRC | `libraries/AP_ESCBase/ESCBase_Protocol.h` | ✅ 已实现 |
| 超帧调度（1 kHz 门限） | `AP_ESCBase::thread()` 的 `Cadence` | ✅ 已实现 |
| 控制帧格式选择 | `AP_ESCBase` 的 `SERVO_ESCB_FMT` | ✅ 已实现（§8.1.1） |
| 参数事务串行化 | `AP_ESCBase` | ⬜ 待实现 |
| 节点发现 / 地址分配 | `AP_ESCBase` | ⬜ 待实现 |
| `SerialProtocol_ESCBase = 52` | `libraries/AP_SerialManager/AP_SerialManager.h` | ✅ 已实现 |
| 默认协议 + 500 kbaud | `hwdef/UluluDriveDayun/hwdef.dat` | ✅ 已实现 |
| `AP_ESC_Telem` 接入 | `AP_ESCBase` → `update_telem_data()` | ✅ 已实现 |
| 打开 `HAL_WITH_ESC_TELEM` | hwdef | ✅ 已实现 |
| 发送点 | `SRV_Channels::push()` 里调用 `escbase.update()` | ✅ 已实现 |
| 单元测试 | `libraries/AP_ESCBase/tests/test_protocol.cpp` | ✅ 已实现 |
| 维护/更新帧编解码 | `libraries/AP_ESCBase/ESCBase_Protocol.h`（纯协议层） | ✅ 已实现（§6.4） |
| 维护会话与全体锁屏障运行期 | `AP_ESCBase` / GCS SERIAL_CONTROL | ⬜ 待实现 |

要改的既有代码只有一处：`SRV_Channels::push()` 调用 `escbase.update()`，
与现有 `am32kiss.update()` 并列。

> **飞控侧的构建前提**：`./waf copter` 缺 `empy`/`pexpect` 会直接退出
> （`Tools/AP_Periph/wscript` 在加载时硬性 import，即使只编 copter）。
> 本机用仓库内 `.venv` 解决，入口是
> `ardupilot/build-copter.sh`。详见该仓库 `AGENTS.md` 的
> "pyocd build prerequisite" 一节。

### 11.2 电调侧（AI8051U）

| 项 | 文件 | 状态 |
|---|---|---|
| 帧编解码 + CRC16 | `firmware/Src/escbus.c` + `firmware/Inc/escbus.h` | ✅ 已实现 |
| RX 轮询状态机 | `escbus_poll()`，主环每 50 µs 调用 | ✅ 已实现 |
| TEL 帧组装 | `firmware/Src/escbus_tx.c` 的 `escbus_build_tel()` | ✅ 已实现 |
| TEL 分段发送 | `escbus_tx_next()` / `escbus_tx_tick()` | ✅ 已实现 |
| `status` 位图组装 | `escbus_app.c` 的 `escbusAppBuildTel()` | ✅ 已实现 |
| `newinput` 接管 | `firmware/Src/escbus_app.c` | ✅ 已实现 |
| `signaltimeout` 接管 | `escbus_app.c` 的 `escbusAppEnterTimeout()` | ✅ 已实现 |
| `ESC_BUS_ENABLED` 开关 | `firmware/Inc/targets.h` | ✅ 已实现（默认 0）|
| 单元测试（宿主机）| `tools/escbus/test_escbus.c` + `run_host_tests.py` | ✅ 130 checks |
| 紧凑 CTRL 解析 | `firmware/Inc/escbus.h` 的 `escbus_compact_*` | ✅ 已实现 |
| 紧凑格式路由 | `ESC_BUS_COMPACT_CTRL`，见 `docs/ESC_BUS_EXTERNAL_RX.md` | ✅ 已实现 |
| 维护/更新载荷编解码 | `firmware/Inc/escbus.h` + `firmware/Src/escbus.c`（纯协议层） | ✅ 已实现（§6.4） |
| 维护模式接管 CTRL / 零输出 | `firmware/Src/escbus_app.c` | ⬜ 待实现 |
| 静态校验 | `verify_direct_app.py` 的 `E-01..E-07` | ✅ 33 checks |
| 参数读写 | 复用 `eepromBuffer` + `saveEEpromSettings()` | ⬜ 待实现 |
| NODE_CMD / NODE_INFO | 地址分配、识别、清故障 | ⬜ 待实现 |

收发两层都已完整可用，**参数通道和节点管理还没写**。

#### 已实现部分的文件分工

```
firmware/Inc/escbus.h      协议常量、接收状态机结构、解码接口
firmware/Src/escbus.c      接收状态机 + CRC16 + CTRL 解码 + MAINT/PROV 编解码（无硬件依赖）
firmware/Inc/escbus_tx.h   TEL 结构、status/state 常量、发送接口
firmware/Src/escbus_tx.c   TEL 编码 + 分段发送时序（无硬件依赖）
firmware/Inc/escbus_app.h  硬件侧接口
firmware/Src/escbus_app.c  UART 取字节、填遥测快照、驱动 newinput/armed/超时
firmware/Inc/esc_node_config.h  节点身份页 [0xFFFA00,0xFFFC00) 的 16 字节记录
firmware/Src/esc_node_config.c  记录编解码（宿主可测）+ C251 单页 IAP
```

分成三层的理由：`escbus.c` 和 `escbus_tx.c` 都不引用 AM32 的任何全局变量，
所以能在宿主机上跑测试（`run_host_tests.py` 编译的就是这两个文件本身，
不是副本）。硬件相关的部分集中在 `escbus_app.c`。

`escbus_tx.c` 把时序逻辑（`escbus_tx_next()`，纯函数）与硬件写
（`escbus_tx_tick()`，五行：查 TI、清 TI、写 SBUF）分开，这样分段发送的
状态迁移能被测试覆盖，不需要在 gcc 里伪造 `SBUF`/`TI`。

`esc_node_config.c` 同样一分为二：记录编解码与页范围策略在宿主上编译并
测试，只有擦除/编程/回读那一半是 C251 专有。节点侧策略不在协议层：
Bootloader 在 `firmware/Bootloader/Src/bootloader_runtime.c`，BootApp 在
`firmware/BootApp/Src/bootapp_runtime_maint.c`，两者都把硬件动作作为注入
回调，所以 `PROV_*` 的判定逻辑本身也跑在宿主测试里。

#### 关闭时零占用

`ESC_BUS_ENABLED = 0`（默认）时，`escbus.c` 和 `escbus_tx.c` 整体在
`#if ESC_BUS_ENABLED || defined(ESCBUS_HOST_TEST)` 里，不进入固件。
实测干净构建：

| 配置 | code | edata |
|---|---|---|
| 关闭（默认）| **14402**（与改动前完全相同）| 1041 |
| 开关打开（仅接收）| 16923 | 1123 |
| 开关打开（收发齐）| **18040** | 1156 |

### 11.3 共同验收

两个工程各自跑 `python3 tools/escbus/gen_vectors.py`，
**输出必须逐字节相同**。这是唯一的对齐检查。

另需两侧各有一条「回环丢弃」测试：把本机地址作为 `src` 构造一帧，
断言解析器返回丢弃且统计不变。

---

## 12. 手册核实结果与仍需实测的事项

本节把“待验证”分成两类：**已经查手册定论的**（不再是风险）和
**手册也无法回答、只能上机实测的**。手册指 `Ai8051U.pdf`
（STC32G 系列技术手册，1297 页，版本 2026-08）。

### 12.1 手册已定论（不再列为未验证）

| 问题 | 结论 | 手册位置 |
|---|---|---|
| 帧格式是 8N1 还是带校验 | **当前固件是 8-O-1**（模式 3 + 奇校验）。`SCON=0xD0` → 模式 3；`USARTCR2=0x06` → `PCEN=1`、`PS=1`。建议改成 `SCON=0x50` + `USARTCR2=0x00` 恢复 8N1 | 17.3.6 p.505、17.3.8 p.508、17.3.12 p.511 |
| 串口 1 有无 TX/RX FIFO | **没有**。只有 `SBUF` 单字节，无任何 FIFO 寄存器 | 17.3.2 p.499、11.4 p.327 |
| 波特率公式与 500000 取值 | **完全精确**。定时器 2 1T：`SYSclk/(4*(65536-reload))`，`reload=0xFFEC` → 500000 | 17.3.6 p.506 |
| 哪些波特率真的可用 | 只有 500000 / 1000000 / 2000000 精确。460800→+3.34%、921600→+8.51%、1500000→+11.11% **全部超限** | 17.3.6 p.506 |
| 串口 1 默认引脚 | `P_SW1.S1_S[1:0]=00` → RxD=P3.0、TxD=P3.1。与网表 `RXD_1/TXD_1` 一致 | 17.1 p.498 |
| IAP 是否停 CPU | **停**。写触发命令后 CPU 进入 IDLE，直到 IAP 完成 | 20.3.4 p.592 |
| IAP 耗时 | 读 4 时钟；写 1 字节 **30~40 µs**；擦 1 扇区（512 B）**4~6 ms** | 20.1 p.590 |
| IAP 是否要关中断 | **不用**。只有主环和中断**都**操作 IAP 时才需关 | 20.2 p.590 |
| `IAP_TPS` 取值 | `SYSclk/1 MHz` = 40。`peripherals.c:66` 已经是 `IAP_TPS = CPU_FREQUENCY_MHZ`，正确 | 20.1 p.590 |
| 软件复位怎么触发 | 写 `IAP_CONTR.SWRST`，不是 `while(1)` | 8.1.3 p.239 |
| GPIO 驱动能力 | 推挽 20 mA（拉/灌均 20 mA），整芯片推荐 ≤ 90 mA | 12.2 p.344 |
| 校验错是否丢数据 | **不丢**，只置 `PE`（需软件清零）。完整性靠帧内 CRC-16 | 17.3.12 p.511 |
| 9 位模式下 `TI` 何时置位 | 第 9 位发完即置位（比 8 位模式早一个位时间） | 18.5 p.571 |
| TX 是否要用中断推进 | **不用**。对回传延迟不敏感，主环 tick 每 tick 写 1 字节即可，一帧跨 1.1 ms，每 tick 开销约 0.5 µs | §9.2；用户 2026-11-08 确认延迟不重要 |

### 12.2 手册无法回答、必须上机实测

按「必须先解决」排序：

1. **线序**。`A`（飞控 TX）必须接到电调 `RXD`（P3.0），`B` 接电调 `TXD`（P3.1）。
   两份网表都不含连接器之间的排线定义，**线序只能靠实测确认**。接反就是
   两个推挽输出对顶（各 20 mA，合 40 mA，超出单脚额定）。
2. **R30 回环的 27 mA**（§2.3）。`A` 高 + `B` 低时 `3.3 V / 120 Ω = 27 mA`
   落在 R30 上，**超过单脚 20 mA 额定值 135%**，且占整芯片 90 mA 预算的 30%。
   手册 p.344 明确“要加限流电阻”、“整芯片建议不超过 90 mA”。
   **必须实测 `A` 的高电平有没有被拉塌**；能改硬件就去掉 R30。
3. **83.6% 总线占用的实际表现**（8-O-1）。8N1 下是 76%。两者都需用
   示波器抓 6 路轮询时的完整超帧，确认没有累积偏移、`A`/`B` 没有
   同时被驱动的窗口。
5. **`NVIC_SystemReset()` 在 AI8051U 上是 `while(1)`**（`targets.h:264`）：
   既有代码里信号超时会调用它（`main.c:2109`/`2123`），接本协议时必须
   改成写 `IAP_CONTR.SWRST` 或状态机复位。**ESC Bus 自己的超时路径
   已经不用它**（有静态检查 `E-03` 守着），但其它既有路径仍有。
6. **电流/电压未标定**：`MILLIVOLT_PER_AMP = 50`、`CURRENT_OFFSET = 0`
   都未实测（`firmware/DirectApp/README.md` §6 B4）。TEL 里的电流值
   在标定前不能用于任何保护判断。
7. **台架镜像没有保护**：`ss15hold` 等台架变体关闭了堵转/失速/低压保护。
   接本协议做台架测试时，`status` 位图里的对应位永远是 0，不能据此
   认为「保护已验证」。
8. **`e_rpm` 单位不统一**：`main.c:2355` 是
   `running * (600000 / e_com_time)`（单位：电转速/10），
   `main.c:2463` 是 `600 / step_delay`（注释称 hundreds，实际是电转速/100 量级）。
   两处单位不同，发 TEL 前必须统一到“电转速/100”，否则飞控收到的转速
   会差一个数量级。这一条**只能靠实测对照**确认哪个分支在跑。

---

## 13. 参考

- AM32 EEPROM 布局：`firmware/Mcu/8051u/Inc/eeprom.h`
- AM32 遥测帧（既有）：`firmware/AM32Core/upstream/Src/kiss_telemetry.c`
- KISS 广播（飞控侧既有）：`libraries/AP_AM32Kiss/`
- 网表：`docs/ref/Netlist_2026-10-11.txt`（飞控）/ `ref/Netlist_五寸六旋翼_双路BLDC电调_2026-09-14.tel`（电调）
- 板级说明：`firmware/DirectApp/README.md` §6（B1-B5 阻塞项）
- 串口调试协议（不冲突）：`docs/SERIAL_DEBUG.md`
