# HEXA X 固定拓扑与倾斜六自由度分配设计

- **日期**：2026-11-13
- **状态**：已批准；分配核完成，运行时接入与硬件验证未完成
- **范围**：ArduPilot HEXA X 固定拓扑、ESC Bus 电机槽重排、分配层六轴力/力矩、六个 ESC Node 身份镜像。
- **不触发**：烧录、电机动作、油门、飞行器解锁、提升既有 10% 台架限幅。

## 用户确认的物理定义

- 采用附件 **HEXA X**，俯视图页面上方为机头；对置轴距 330 mm，等半径 165 mm。
- 图示电机与旋向：A=5/CCW，B=1/CW，C=4/CCW，D=6/CW，E=2/CCW，F=3/CW。
- 电机轴向下的倾斜按从机身中心沿机臂向外观察：电机 1/3/6 相对竖直向下逆时针 30°，电机 2/4/5 顺时针 30°；定义为切向倾斜，非径向。
- 六个 ESC Node 按图示电机身份固定：Node n 驱动图示 motor n。
- 完整六自由度输入由分配层接收机体系期望力/力矩，不在本期接入 Copter 位置/速度控制器。
- 电机/桨：T-Motor V2306 1750KV、乾丰 51466 V2。用户未提供推力曲线和反扭矩系数标定数据。

## 现有软件映射

ArduPilot `AP_MotorsMatrix::setup_hexa_matrix(MOTOR_FRAME_TYPE_X)` 数组索引就是 AP 内部 motor 槽，`testing_order` 是不同排列：

| 图示 motor / ESC node | 机臂 | 图示旋向 | AP 内部 motor 槽（0起算） | 标准 motor-test 次序 |
|---:|:---:|:---:|---:|---:|
| 1 | B | CW | 0 | 2 |
| 2 | E | CCW | 1 | 5 |
| 3 | F | CW | 2 | 6 |
| 4 | C | CCW | 3 | 3 |
| 5 | A | CCW | 4 | 1 |
| 6 | D | CW | 5 | 4 |

因此 compact 广播槽 `[node1..node6]` 直接使用内部槽 `[0,1,2,3,4,5]`，**无需重排**。Motor Test 顺序到图示 motor 号另为 `[5,1,4,6,2,3]`（test order 1..6）。

对应 AP 角度约定（前为 +X、右为 +Y，源码 `MotorDef` 角度）：
`槽0/node1/B=+90° CW; 槽1/node2/E=-90° CCW; 槽2/node3/F=-30° CW; 槽3/node4/C=+150° CCW; 槽4/node5/A=+30° CCW; 槽5/node6/D=-150° CW`。

## Approaches considered

1. **改标准 `AP_MotorsMatrix` HEXA X**：不采用。会令现有标准 frame type 的行为改变，且标准四轴式控制器并没有完整 Fx/Fy 接口。
2. **新建专用倾斜 HEXA X allocator（推荐）**：新增独立框架类型/类，直接消费分配层 Fx/Fy/Fz 和 Mx/My/Mz，再通过固定表写六个 motor slot。原 HEXA X 保持不变；通过矩阵单测和 SITL 开发验证。实现与回滚边界清楚。
3. **仅改 ESC 槽映射**：不足以实现用户要求的六自由度分配，不能作为最终方案。

## 混控数学定义（待评审）

坐标系采用机体系 FRD（X 前、Y 右、Z 下）；对电机 i 的杆臂 `r_i=(x_i,y_i,0)`，轴向单位向量 `u_i=(u_x,u_y,u_z)` 指向下方，推力正方向为 `-u_i`。按机臂角度 `theta_i` 和用户给定切向侧倾 `sigma_i`：

`e_r=(cos(theta), sin(theta), 0)`，`e_t=(-sin(theta), cos(theta), 0)`；这里 `+e_t` 定义为观察者从中心沿机臂向外看时的画面右方。
`u_i = e_z*cos(30°) + e_t*sigma_i*sin(30°)`，其中 `e_z=(0,0,1)` 指向机体下方，且 `sigma=+1` 对 motor 1/3/6（用户定义的该视角 CCW 倾斜），`sigma=-1` 对 motor 2/4/5。该定义是切向倾斜，不含 `e_r` 径向分量；builder 需用独立几何测试确认实现符号不反号。

单位推力 `f_i=-T_i*u_i` 对应 wrench 列为 `[f_i; r_i × f_i + tau_drag_i]`。反扭矩方向按图示桨旋向及 ArduPilot 定义映射；无实测 drag coefficient 时不能声称偏航力矩已标定。实施首版的 actuator model 暂用同型电机/桨的统一归一化推力曲线和统一归一化反扭矩系数作为显式待标定参数，分配结果需限制到非负推力与允许上限。

Allocator 输入是归一化有界六维请求 `(Fx,Fy,Fz,Mx,My,Mz)`，输出六个非负归一化 thrust。首版采用固定迭代的有界加权最小二乘/伪逆式分配：权重只表达软的相对偏好（不是严格词典序优先），并返回不可达 wrench 的 residual、饱和和限幅状态；固定迭代预算不是对所有可达请求必收敛的证明。不把标准 4 个虚拟轴和三个倾斜补偿项简单相加。

## ESC 身份固件

- 将 `build_escbus_rx.py` 扩展为 `node1..node6` 的固定 compact-only 路由，定义必须从每个路由生成参数传递到 `ESC_BUS_NODE_ADDRESS`，不能当前脚本里一律写地址 1。
- 镜像采用唯一名称，固件默认只能接受所编译 Node；CTRL compact 没有 node 字段，因此 Node 是本机常量，接收端按固定电机槽消费自己的油门。
- 六镜像 provenance/HEX SHA 一一列入映射表；老镜像不覆盖。硬件刷写仍须逐 ESC 执行，本设计/实现工作本身不烧写。

## 目标文件/模块

- `libraries/AP_Motors/`：新型固定 HEXA-X tilted allocator、frame registration/selection、wrench matrix 与限幅测试。
- `libraries/AP_ESCBase/`：电机槽到 Node 的固定排列测试和 compact 六槽编码集成。
- `firmware/Inc/targets.h`, `firmware/DirectApp/tools/build_escbus_rx.py`, `firmware/DirectApp/tools/build_variants.py`：Node 参数构建路由/校验、六个独立 compact-only 镜像。
- 双仓库 `docs/ESC_BUS_PROTOCOL.md` / `tools/escbus/gen_vectors.py` 若线上协议不变，不改契约；运行 sync 检查。
- 项目台架/飞行操作与本代码设计拆开授权。

## 验收标准

1. 标准 HEXA X 源码映射单测确认表中六个 motor-test 次序、AP slot、机臂、旋向。
2. 专用拓扑单测：六个 motor/node 恰好一一对应，机头/侧倾向量符号通过可视化或独立数学复核，几何绕质心对称；allocation matrix 的 rank/condition number 报告。
3. 数学参考测试：等推力总水平力抵消；多组可达六轴 wrench 分配并重构；单/双电机饱和、零推力下界、反扭矩符号、病态/不可达输入处理、输出限幅和软相对轴权重。明确测试固定迭代预算和剩余 residual 标记，不声称严格词典序优先或所有可达请求必收敛。
4. SITL/离线 allocator 验证不触碰真实电调。标准 copter HEXA X 行为逐项回归不变。
5. 六个 ESC 镜像 Node 地址分别不同且与上表一致；每个只收 12-byte compact CTRL、不发 TEL；原10% bench cap与 DirectApp安全门保持不变。六个 provenance 映射到确切源码提交与HEX哈希。
6. 默认关闭/feature-off编译通过，Copter专用frame build通过，运行格式仍由 `SERVO_ESCB_FMT=1` 与所有六个ESC compact身份匹配。
7. 以上仅证明软件/仿真行为，不证明实际推力系数、偏航权限、电机方向、振动、连续运行或飞行适航。

## 未决工程边界

- “机身中心”采用图示中心作为旋转中心；如电机安装Z高度不同或质心偏移，需补坐标。
- V2306/51466 V2 的推力-油门曲线、反扭矩系数、电池/空气密度影响尚未测量。
- 用户描述“从中心向外看”的倾斜旋向必须通过CAD侧视/单电机静态推力向量确认。当前公式作为可审查假设。
- `SERVO_ESCB_FMT` 设置只切换线格式，不会自动选择新 tilted allocator；Allocator/frame 的启动选择与当前车辆参数默认值/兼容性需评审确认。
- 本设计只提供机体系 wrench→motor allocator 输入接口；完整导航层6DOF指令来源后续另立项目。
