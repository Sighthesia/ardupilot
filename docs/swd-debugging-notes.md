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
