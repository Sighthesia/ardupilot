# SWD / 寄存器调试经验（CYT4BB7 + pyocd）

从 BMI088 SPI 不通这个问题上总结的教训，都是实际踩过并浪费了时间的。

## 读寄存器前先从真实头文件算偏移

这次反复读错地址，导致多个结论完全错误：

| 我以为 | 实际含义 | 正确偏移 |
|---|---|---|
| SCB `0x100` 当 SPI_CTRL | 空 | **`0x20`** |
| SCB `0x2C` 当 RX_FIFO_STATUS | `SPI_RX_CTRL` | **`0x308`** |
| SCB `0x30` 当 TX_FIFO_STATUS | 保留区 | **`0x208`** |
| TCPWM `0x40` 当 PERIOD | `TR_CMD` | **`0x20`** |

SCB 寄存器不是 0x100 等距排列的块。用 `sed -n '/typedef struct/,/CySCB_Type/p' cyip_scb_v2.h`
把结构体注释里的偏移抓出来，不要手推。

**同理，GPIO `PRT_CFG` 是每引脚 4 位**（`CY_GPIO_DRIVE_MODE_OFFSET == 2`），
按 3 位解码会把 `HIGHZ(0x8)` 读成 `ANALOG_HIZ(0x0)`，把 `STRONG_IN_OFF(0x6)` 读成
`PULLUP(0xA)`，得出完全相反的结论。

## pyocd 每次 detach 都会恢复目标运行

`pyocd cmd` 执行完命令列表就 detach 并 resume。所以**分多次调用做"先配置、再传输"，
中间的窗口里固件会把配置改回去**，观察到的现象全是假的。

必须把整个序列放进**一次** pyocd 命令列表，靠 `-c halt` 保持核心停止：

```python
cmds = ['--connect', 'attach', '-c', 'core 1', '-c', 'halt',
        '-c', 'write32 0x40690000 0x81000007',   # 配置
        '-c', 'write32 0x40690240 0x00000080',   # 传输
        '-c', 'read32 0x40690308']               # 采样
```

核心 halt 时外设仍在跑，所以传输能完成；但每次 SWD 访问约 0.25 ms（200 kHz），
需要轮询若干次给外设留出移位时间，不能用 `sleep`。

## pyocd 连接本身会 halt 核心

`--connect attach` 也会置 `DHCSR.C_HALT`。halt 状态下读 `xTickCount`、`ISPR0`、
任何计数器都没有意义——它们只是被冻住了。

要观察运行中的固件用 UART；要采样状态就得接受核心会停。

## 断言在 NDEBUG 下是空的，失败会静默

`CY_ASSERT_L2`/`CY_ASSERT_L3` 和 `CY_ASSERT` 在定义 `NDEBUG` 后都编译成空语句。
PDL 里大量参数校验依赖它们，所以非法参数**不会报错，只会静默不生效**。

这次的 `infineon_init_clock()` 四步全部失败但返回成功，就是因为传了错的
`en_clk_dst_t`（XMC7100 的枚举值用在 TVII-BH 芯片上），而校验被编译掉了。

**排查"配置写了但没生效"时，先确认传进去的枚举值对当前芯片是对的。**

## hwdef.dat 改动需要重新 configure

`generate_hwdef()` 在 `waf configure` 阶段运行，不在 build 阶段。
删掉 `build/<board>/hwdef.h` 再 build 不会重新生成，而是直接报
`fatal error: hwdef.h: No such file or directory`。

改 `hwdef.dat` 后必须：

```sh
./waf configure --board UluluDriveDayun --disable-Werror
```

另外即使 hwdef.h 重新生成了，**消费这些宏的 .o 也不一定重编**。
之前 `HAL_BARO_ALLOW_INIT_NO_BARO` 改完毫无效果，因为 `AP_Baro.cpp.3.o`
时间戳没变。要么手动 `rm` 相关对象，要么全量重编。

## SWD 掉线是常态，断电才能救

`Unexpected ACK '5'/'6'`、`No ACK`、`Error while running debug sequence
'DebugPortSetup'` 会频繁出现。降到 24 kHz 也救不回来时，`pyocd list` 仍能看到探针，
说明是目标侧 SWD 端口不应答——**只能断电重上电**（电池和 USB 都断）。

可用的缓解：`-f 200k` 烧录；失败后等 15 s 重试，不要一路降频。

## 用 RAM 里的快照代替反复 attach

反复 attach 观察会不断扰动目标。更好的做法是在固件里埋快照：

```c
infineon_spi_snapshot_take(slot);   // 记录一组寄存器到 RAM
```

跑完之后一次性读回来，就知道配置在哪个阶段被破坏。
配合 `infineon_boot_marker` 定位固件停在哪一步，比断点可靠得多。

## 数据手册能查的东西不要靠猜

这次怀疑 IMU 子板供电没使能，在网表里找到 `EXT_PS_CTL0` / `DRV_VOUT` 接了
Q2 晶体管，一度以为是电源使能。查数据手册 144-TEQFP 引脚表才发现：

- `ball 130` = `DRV_VOUT` (P8.3) — **内核**外部稳压器控制
- `ball 131` = `P22.1` = `EXT_PS_CTL0` — 同上

和 IMU 子板的 5V（经 F1 保险丝直接取电）毫无关系。

网表的引脚映射表可能不完整（`U1.129` 直接跳到 `U1.133`），缺的编号要去数据手册
的 "Pin assignment" 和 "Package pin list" 章节补。

## 清 FIFO 是 bit16，不是写 2

`TX_FIFO_CTRL` / `RX_FIFO_CTRL` 的清空位是 **bit16**（`0x00010000`）。
写 `0x2` 只是设了 trigger level，什么都没清。

这条错误制造了一次很长的误判：RX FIFO 里始终是旧数据，读出来每个字节都是
`0x00`，看起来像 MISO 被钉在低电平。实际上根本没读到新数据。
用 `0x10000` 之后 FIFO 真的空了，空闲总线读回 `0xFF` —— 这才是片选释放时
该有的样子。

## 一个构造函数的副作用解释了"只有一半引脚被配置"

`AP_InertialSensor_BMI088::probe()` 的参数从左到右求值：

```cpp
probe(*this, hal.spi->get_device("bmi088_a"),
             hal.spi->get_device("bmi088_g"), ...)
```

GPIO 片选是由 `SPIDevice` **构造函数**拉高的。所以 accel 探测提前失败时，
`get_device("bmi088_g")` 根本不会被求值，它的构造函数不运行，P20.1 就停在
复位状态。

实测 `PRT20_CFG = 0x660`：P20.2 是 `STRONG_IN_OFF`（被配置过），P20.1 是
`HIGHZ`（没被碰过）。`HIGHZ` 引脚无法拉低片选，陀螺仪永远不应答。

**所以 `P20.1 == HIGHZ` 本身就是"accel 探测在到达 gyro 之前就失败了"的证据。**
而 `PRT20_CFG == 0`（一个都没配）说明 IMU 探测压根没跑，通常是 `hwdef.dat`
里缺少 `"IMU"` 段、后端没链进固件。

## 让另一个会话的改动骗到你

工作区里的 `hwdef.dat` 可能被并行会话改过。我恢复 IMU 段之后只 build 没
configure，`hwdef.h` 还是旧版，`arm-none-eabi-nm | grep BMI088` 返回空，
运行时 `PRT20_CFG = 0`，完全对得上"驱动没跑"。

**改完 `hwdef.dat` 一定重新 configure，然后用 nm 确认后端符号真的在二进制里**，
不要只看源码里的那行配置。

## 别急着把自己的猜想写进文档

这轮我把"时钟枚举偏移 6"当成结论写进了 AGENTS.md，还加了覆盖头文件。
后来发现它把 SERIAL0 弄哑了 —— 覆盖本身是错的，XMC7100 的表才是对的。

教训：**验证范围要覆盖"我改的东西有没有弄坏别的东西"**。
只看到 SCB9 变成 `0x81000007` 就当成功，没去测串口，于是把一个更严重的
回归藏了一整轮。

## 示波器自带的解码优先于自己写脚本反推

同一个 SPI 传输，示波器的 `:DECode:LIST1:RESult?` 给出 `MOSI=0x80 / MISO=0x1E`
（BMI088 的 CHIPID），而我手写的"按 SCLK 上升沿采样"脚本给出
`MOSI=0xA4 / MISO=0xFF`。

差别在帧边界和采样点：脚本不知道示波器用的是什么 SS 判定、什么 CPHA、从哪个
边沿开始算第 1 位，累积几个字节就完全错位。更糟的是错位后的结果**看起来仍然
有意义**，于是把排查引向"这是串扰"的错误结论，白白多花了好几轮。

**规则：只要示波器上配了解码器，先读它的结果。** 只有在解码器没配、或者要验证
解码器本身是否正确时才自己反推。

skill 里 `scripts/read_decode_list.py` 一直存在，`references/protocol-decode.md`
也明确写了 `:DECode:LIST1:RESult?` 是 "Preferred for event analysis"，
但我一次都没调用过就直接写了脚本。

## 不要用边沿采样点的瞬时值当信号电平

写脚本时报过 "SCLK 幅度只有 1.3 V" 的错误结论。原因是取了 `sclk[edge_index]`
—— 边沿那一采样点电压正处在过渡中途。全记录 min/max 才是幅度，边沿之后的中段
才是电平。

## GPIO 驱动模式解码：CAT1C 是每引脚 4 位

`GPIO_PRT_CFG` 里每个引脚占 4 位：bit `4n+0..2` 是驱动模式，bit `4n+3` 是
`IN_EN`。按 3 位步长解码会把 `CY_GPIO_DM_PULLUP`(0xA) 读成
"PULLUP_IN_OFF(0x2)"，得出"输入缓冲被关了、SPI 读不到 MISO"的错误结论。

用 `cyip_gpio_v3.h` 里的 `GPIO_PRT_CFG_DRIVE_MODE<n>_Pos`（0, 4, 8, ...）
逐位核对，不要凭 `CY_GPIO_DRIVE_MODE_OFFSET`（=2）推。

## 参数名：子组没有分隔符

`AP_SUBGROUPINFO(wifi, "WIFI", 34, ...)` + `AP_GROUPINFO("ENABLE", ...)`
= **`WIFIENABLE`**，不是 `WIFI_ENABLE`。猜错名字时 `param_request_read`
不会报错，只是永远等不到回复，很容易误判成"参数不存在/驱动没编进去"。

嵌套表的索引 0 会被重解释为 63，所以第一个条目是 1：密码组是 `PW1..PW63`，
没有 `PW0`。

带 `AP_PARAM_FLAG_ENABLE` 的组在父参数为 0 时**隐藏所有子参数**，子参数写入
会被拒绝，而且没有明显提示——必须先写父参数。

## MAVLink2 下 REQUEST_DATA_STREAM 已废弃

手写 MAVLink 帧请求数据流全部无响应。MAVLink2 里 `REQUEST_DATA_STREAM`(66)
被忽略，要用 `MAV_CMD_SET_MESSAGE_INTERVAL`(511)。用 pymavlink 而不是手写
组帧，手写很容易在 sysid/compid/CRC extra 上出错且失败无声。
