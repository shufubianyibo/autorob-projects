# Pendularm 中文复习：找 bug、修复与回归测试

这份指南根据本仓库的 C++ 实现、已有测试和 `PROJECT2_PENDULARM.md` 整理。“可能考点”是适合代码变异练习的推测，不代表老师实际会出的题。中文注释解释当前实现与规范；注释本身不能替代规范或独立的测试答案。

## 1. 先看懂数据流

```text
TCP 客户端 → gateway（换行分帧）→ middleware/Router（消息路由）
                                          ├─ checkpoint：独立 x''=f(t) 积分任务
                                          ├─ arm_params：共享质量、长度、重力
                                          ├─ arm_sim：PID → 力矩 → 动力学 → 积分 → joint_states
                                          ├─ kinematics：FK / 闭式 IK
                                          ├─ ik_action：IK → 最后一点关节目标 → 连续停留判断
                                          └─ ik_trial：提交随机目标、接收动作结果、计数与超时
```

- `q[i]`：关节相对角，单位 rad。连杆世界角是 `phi[i]=q[0]+...+q[i]`。
- `v[i]`：关节速度 rad/s；`dt`：秒；长度：m；质量：kg；关节力矩：N·m。
- 一次物理步先计算 PID，再让积分器各子阶段使用该步保持不变的力矩。
- 物理步进、状态发布、TCP 收发的调度分别处理；收到一条状态不代表恰好推进了一步。
- 两连杆和三连杆使用同一套动力学循环；只测两连杆容易漏掉维度和索引错误。

建议阅读顺序：`integrators.cpp` → `pid.cpp` → `kinematics.cpp` → `arm_dynamics.cpp` → `arm_sim.cpp` → `expr.cpp/checkpoint.cpp` → action/trial → gateway/middleware/json。

## 2. 哪些地方最适合被随机改坏

本地项目说明给出的评分权重是：动力学与服务契约 40%、积分器 25%、PID 20%、IK 15%。用它安排复习时间即可；它不是 bug 出现概率。动作和试验也值得准备，尤其是状态与消息契约。

| 模块 / 文件 | 典型变异 | 常见表现 | 能抓住它的测试 |
| --- | --- | --- | --- |
| `integrators.cpp` | Euler 用新速度；删掉 `dt`；RK4 的 2/6 写错 | 看似在运动，误差却不对 | 一步手算，位置与速度一起断言 |
| `integrators.cpp` | 子阶段始终用 `t` 或旧 `q,v` | 常量加速度正常，时变/状态相关力失真 | `a=t`、振子 `a=-q`、阻尼 `a=-v` |
| `expr.cpp` | 幂变成左结合；操作数弹栈反向；漏尾部检查 | 数值错误或非法式被接受 | `2^3^2`、`8/4/2`、`1 2`、`t)` |
| `checkpoint.cpp` | 少初值；多/少一步；任务共用状态 | 数组长度错误、并发结果串扰 | `steps=1`，非零初值，两组不同请求 |
| `pid.cpp` | error 符号反；I 漏 `dt`；D 用错速度 | 发散、随步长改变、追踪方向错误 | 分别隔离 P/I/D，使用非零目标速度 |
| `pid.cpp` | 清积分位置错误；只钳正积分 | 重新启用冲击、调增益失忆、负向 windup | enable 状态序列，正负大误差 |
| `arm_dynamics.cpp` | 相对角当绝对角；半长变全长；惯量系数变了 | G、M 与关节耦合错误 | 不等质量/长度、非零不同关节角、闭式公式 |
| `arm_dynamics.cpp` | Christoffel 下标/符号错；丢掉非对角项 | 单关节貌似正常，多关节能量漂移 | 三连杆耦合，H 的速度缩放，能量检查 |
| `arm_dynamics.cpp` | 主元换行未换 rhs；回代索引错误 | 某些构型计算错误或抛异常 | 首主元为零但可逆的已知线性系统 |
| `arm_sim.cpp` | 暂停只停 q、积分仍更新；reset 留旧目标 | 恢复后突跳或复位后马上离开原点 | pause 前后状态/时钟不变；零重力 reset |
| `arm_sim.cpp` | 取第一个轨迹点；坏位置覆盖目标 | 多 waypoint 命令行为错误 | 首末点明显不同，合法命令后接坏命令 |
| `arm_params.cpp` / 增益服务 | 空请求恢复默认；坏字段导致全回滚 | 查询有副作用、混合请求结果不符 | 更新→空查询；好字段与坏字段同发 |
| `kinematics.cpp` | 余弦公式系数错；`atan2` 换 `atan`；腕点符号错 | 某象限或指定朝向失败 | 独立 FK 往返、四象限、三连杆 phi |
| `kinematics.cpp` | `<=` 变 `<`；删容差或 clamp；缓存长度 | 边界误拒绝、更新长度后解仍旧 | 内外边界、稍超界、改长度再解 |
| `ik_action.cpp` | 先取消旧目标再验证；hold 不连续或用墙钟 | 坏目标打断好目标，暂停期间也成功 | 有效→无效→取消原 ID；越界/重入/暂停 |
| `ik_trial.cpp` | skip 加计数；stop 留旧字段；处理旧 goal_id | 统计错误、状态陈旧 | start/skip/stop/restart，迟到结果过滤 |
| gateway / middleware / json | 当次 recv 当整帧；ID 丢精度；服务响应串包 | 分包失败、并发响应错配 | 分片/粘包、同外部 ID、巨大数字 ID |

## 3. 数值积分：知道“该得到什么”，才写得出有效测试

所有积分器处理状态 `y=(q,v)` 和导数 `y'=(v,a(t,q,v))`。

| 方法 | 一步要点 | 常规全局精度 |
| --- | --- | --- |
| Euler | `q'=q+v*dt`，`v'=v+a(t,q,v)*dt`，用旧状态 | 一阶 |
| Midpoint | 起点导数估计半步状态，在半步时间/状态重新求导后推进整步 | 二阶 |
| velocity Verlet | `q'=q+v*dt+a0*dt²/2`；预测 `v*=v+a0*dt`；`v'=v+(a0+a1)*dt/2` | 本项目预测校正形式在光滑问题上为二阶 |
| RK4 | 起点、两次半步、终点；位置和速度都按 `1:2:2:1` 混合 | 四阶 |

### 三个不同的测试层次

1. **一步精确答案**：抓公式、符号和系数错误，不靠“差不多正确”。
2. **固定终点、多步解析解**：抓长期累积错误和服务输出格式。
3. **步长减半的误差比例**：抓算法偷偷降阶；始终保持总时间相同。

给定 `x(0)=x0, v(0)=v0`，这些加速度有可手算的答案：

| 加速度 `f(t)` | `v(t)` | `x(t)` | 测试目的 |
| --- | --- | --- | --- |
| `0` | `v0` | `x0+v0*t` | 初速度和时间推进 |
| `2` | `v0+2*t` | `x0+v0*t+t²` | 常量力、Euler 的旧速度语义 |
| `t` | `v0+t²/2` | `x0+v0*t+t³/6` | 子阶段时间是否变化 |
| `sin(t)` | `v0+1-cos(t)` | `x0+v0*t+t-sin(t)` | 区分收敛阶数 |
| `t^4` | `v0+t^5/5` | `x0+v0*t+t^6/30` | RK4 非零误差下的阶数测试 |

例如 `x0=3,v0=-2,dt=0.1,a=2`，一步后：

- Euler：`x=2.8,v=-1.8`。
- Midpoint / Verlet / RK4：`x=2.81,v=-1.8`。

这能区分显式 Euler 与“先更新速度再更新位置”的变异。不要要求 Euler 对常加速度的位置精确等于解析解。

对光滑非平凡输入，令 `E(h)=|x_h(T)-x_exact(T)|`，预期 `E(h)/E(h/2)` 接近 Euler 的 2、二阶方法的 4、RK4 的 16。允许合理范围；误差已到舍入极限时不要计算比例。`a=t` 的位置可被 RK4 几乎精确积分，因此测 RK4 阶数宜用 `sin(t)` 或 `t^4`。

还要测状态相关力：

- `q''=-q,q(0)=1,v(0)=0`：`q=cos(t),v=-sin(t)`，能抓子阶段只改时间不改状态。
- `q''=-v,q(0)=0,v(0)=1`：`q=1-exp(-t),v=exp(-t)`，能抓 Verlet 的预测速度错误。
- 两维分别 `q1''=-q1,q2''=-4*q2`，初值不同：能抓循环下标重复或只更新首坐标。

checkpoint 只支持 `f(t)`，上述状态相关力要直接测试 `step()`，不能塞进 checkpoint 表达式。

## 4. PID：把各项拆开，再测状态序列

```text
ep = target_position - position
ev = target_velocity - velocity
I_new = clamp(I_old + ep*dt, -limit, +limit)
tau = kp*ep + ki*I_new + kd*ev
```

建议优先写四类小测试：

- **纯 P**：`ki=kd=0`，正负误差都测；确认输出方向。
- **纯 I**：`kp=kd=0`，连续两步检查积分累积；改 `dt` 后增量应成比例。
- **纯 D**：`kp=ki=0`，目标速度非零。例如 `kd=6,v_target=0.5,v_actual=0.1`，输出应为 `2.4`。
- **限幅**：分别施加巨大正负误差，两个方向都不能无限累积。

综合手算例：第一关节 `kp=2,ki=4,kd=6`，目标位置 `1`、实际位置 `.25`，目标速度 `.5`、实际速度 `.1`，初始积分 `0`、`dt=.2`。则 `ep=.75,ev=.4,I=.15,tau=1.5+.6+2.4=4.5`。已有 `test_pid.cpp` 包含此例。

状态语义必须通过序列验证：

| 操作 | 积分预期 |
| --- | --- |
| 默认禁用 / 禁用时 update | 输出零，不推进积分 |
| 已启用时再次 enable(true) | 保留积分 |
| disable 后重新 enable(true) | 清零 |
| 调整 kp/ki/kd | 保留积分 |
| reset(position) | 清积分，目标位置设为 position，目标速度归零 |
| 仿真 pause | PID update 不被执行，积分不推进 |

闭环测试先选稳定的小步长；`g=0` 可隔离控制律，`g>0` 可检验积分克服重力的作用。PD 有重力稳态偏差并不自动是 bug。收敛应同时看位置误差、速度和一段持续时间，避免瞬时穿过目标造成假通过。

## 5. 动力学：独立公式与物理性质结合

核心等式是 `M*qddot=tau-H-G`。不要要求某个具体 C 矩阵；代码返回的是合并后的 `H=C*v`。

对于二连杆均匀杆，可直接手算：

```text
M11 = m1*l1²/3 + m2*(l1² + l2²/3 + l1*l2*cos(q2))
M12 = M21 = m2*(l2²/3 + l1*l2*cos(q2)/2)
M22 = m2*l2²/3
h = -m2*l1*l2*sin(q2)/2
H1 = h*(2*v1*v2 + v2²)
H2 = -h*v1²
G1 = g*((m1/2+m2)*l1*cos(q1) + m2*l2*cos(q1+q2)/2)
G2 = g*m2*l2*cos(q1+q2)/2
```

默认二连杆 `m=l=1,q=v=0,tau=0` 时：

```text
M = [[8/3, 5/6], [5/6, 1/3]]
G = [2g, g/2]
qddot = [-9g/7, 12g/7]
```

第二关节的相对加速度为正不是错误；不能凭“重力向下”要求所有关节加速度为负。

测试性质及局限：

- **M 对称、正定**：检查对称性和正主子式 / Cholesky，但不能只测几个 `v^T M v>0` 就声称证明正定；错误矩阵也可能对称正定，需要独立数值答案配合。
- **G 是势能梯度**：用中心差分 `G_j≈[U(q+δe_j)-U(q-δe_j)]/(2δ)`，可抓符号和下标错；注意 G 与 U 同时共享相同错误也可能漏检，所以保留二连杆闭式答案。
- **H 依速度二次缩放**：`H(q,0)=0`，`H(q,2v)=4H(q,v)`，`H(q,-v)=H(q,v)`。这对速度次数错误敏感，但仍需非零构型的具体答案，防止 H 全零也通过。
- **力矩耦合**：非退化三连杆给单个关节力矩，其他关节一般也加速。换末杆质量后，上游响应应改变。
- **平衡条件**：`v=0,tau=G(q)` 时加速度近零；组合性质检验，不能单独代替重力方向的独立答案。
- **能量**：无外力的理想系统总能量应近似守恒；无重力时可只查动能。有数值误差，不能要求所有积分器长期严格守恒。
- **线性求解**：`A=[[0,2],[3,4]],b=[4,11]` 应得到 `[1,2]`，可抓选主元及 rhs 换行错误。

不要所有用例都选 `q=0,v=0,m=l=1`。零速度让 H 错误完全不可见，等长等质量和相同角度容易掩盖索引互换。

## 6. IK：优先测几何结果，不固定肘部支路

二连杆工作区是 `|l1-l2|≤r≤l1+l2`。三连杆指定末端朝向后，先计算腕点：

```text
wx = x - l3*cos(phi)
wy = y - l3*sin(phi)
(q1,q2) = 二连杆 IK(wx,wy)
q3 = phi - q1 - q2
```

有效测试组合：

1. 用独立 FK 计算 IK 输出对应的 `(x,y)`；三连杆加测 `remainder(sum(q)-phi,2π)`。
2. 四个象限、`x=0`、不等长度、非零朝向，抓 `atan2` 和相对角错误。
3. 恰好外边界、恰好内边界、等长折到原点，以及稍微越界。越界量取明显大于实现的浮点容差。
4. 三连杆 `lengths=[1,.8,.5],target=(2.3,0,phi=π)`：总臂展内的位置，其腕点却不可达，应拒绝。
5. 先以 `lengths=[1,1]` 解 `(0.5,0)`，更新为 `[2,1]` 后同一目标应不可达，抓缓存长度。
6. 缺 x/y、类型错的输入；坏请求后仍能完成好请求。

肘上/肘下都合法，直接比较固定 `q1,q2` 会错杀正确实现。两连杆忽略 phi；三连杆省略 phi 在本实现中取 0。角度比较注意周期，而不是将相差 `2π` 的结果判错。

## 7. 服务、动作和 TCP：考“状态没有被弄坏”

服务不仅检查 `result`，还要检查 `values`、`status`、对应的 `id` 和下一次调用的状态。

- **空查询**：先改参数，再发 `{}`，值必须保留。
- **字段独立**：如合法 gravity 与非法 masses 同发，gravity 生效、masses 保持旧值、`result=false`、status 非空。`values` 是更新后状态，不是请求的复制。
- **轨迹**：最后一个点生效；速度缺失/错长度回退零；坏位置不能覆盖之前的有效目标。
- **暂停**：位置、速度、仿真时间冻结，状态 Topic 继续发布，其他服务照常响应。
- **reset**：机械臂、时钟、控制器目标和积分一起复位；零重力且无新命令时应保持原点。
- **checkpoint 隔离**：暂停机械臂后做积分，前后关节状态和仿真时间完全不变。

动作状态序列重点：

```text
有效目标 A → 无效目标 B：A 仍有效，不发布 A 的抢占结果
有效目标 A → 有效目标 B：先发布 A 的 preempted，再发布 B 的命令
active → 错误 cancel ID：状态不变
active → 正确 cancel：只发布一次 preempted
进入 epsilon → 越界 → 重入：停留从重入重新计时
暂停且 hold>0：墙钟等待不能让动作成功
hold=0：首次进入（含边界）立即成功
```

`DwellTracker` 可直接提供确定时间点，不需 sleep。例：epsilon `.1`、hold `.25`，`(t,d)` 序列 `(1,.05)→(1.2,.11)→(2,.05)→(2.2,.05)→(2.3,.05)` 的返回应为 `false,false,false,false,true`。

Trial 要测 start 重置计数、skip 不计成功、stop/到期后字段归 `null/idle`、无运行试验时 skip/stop 拒绝、旧 goal_id 结果不污染新任务。本实现 Trial 的 duration 用单调墙钟，action 的 success_hold 用仿真时间；不要把“暂停时 Trial 总计时仍推进”直接当 bug，先看具体契约。

TCP 测试至少覆盖：一帧分两次发送、多帧一次发送、UTF-8 多字节中途拆分、非法帧后的合法帧、巨大数字/复合 JSON ID、两个客户端用相同外部 ID、伪造响应、服务提供者掉线、读慢客户端不阻塞其他客户端。`shutdown(SHUT_WR)` 是半关闭，客户端仍可接收响应，不能立即丢弃未完成调用。

## 8. 写 regression test 的实际顺序

1. **固定基线**：先跑现有测试，记录健康版本结果。此目录没有 Git 元数据，练习前请另外保存代码副本。
2. **描述现象**：哪种输入、哪个输出、应满足什么规范；不要先靠猜测大改代码。
3. **最小化**：优先把问题缩到一个函数、一步积分或一条状态序列；关闭无关重力/PID影响。
4. **先写会失败的测试**：期望值来自手算、解析解、独立公式或契约，不从坏程序的输出抄答案。
5. **只修根因**：恢复正确公式、下标或状态语义，避免通过放宽容差“修测试”。
6. **验证红→绿**：坏版本失败，修复版本通过；失败原因应是断言暴露错误，不是编译失败/端口占用/超时配置错。
7. **回归相关模块和整体**：必要时检查相邻边界、另一个连杆数、后续合法请求，再跑全套。

最小 C++ regression 示例：加入已有 `test_numerics.cpp` 的 `main()`，可复用其 `near()`。

```cpp
// 抓“Euler 位置错误使用新速度”的变异。
auto a = [](double, const auto&, const auto&) {
    return std::vector<double>{2.0};
};
auto next = step(Integrator::euler, 0.0, 0.1, {{3.0}, {-2.0}}, a);
near(next.q[0], 2.8, 1e-12, "Euler must use old velocity");
near(next.v[0], -1.8, 1e-12, "Euler velocity update");
```

最小 Python 服务 regression 示例：加入已有 `ControlTests` 类，复用 `service()` 和 `client()`。

```python
def test_invalid_gain_field_keeps_other_updates(self):
    caller = self.client()
    before = self.service(caller, "/pid_controller/set_gains", {})["values"]
    n = len(before["kp"])
    response = self.service(caller, "/pid_controller/set_gains",
                            {"kp": [2.0] * n, "ki": [-1.0] * n})
    self.assertFalse(response["result"])
    self.assertTrue(response["status"])
    self.assertEqual(response["values"]["kp"], [2.0] * n)
    self.assertEqual(response["values"]["ki"], before["ki"])
    queried = self.service(caller, "/pid_controller/set_gains", {})
    self.assertEqual(queried["values"], response["values"])
```

测试设计的几个常见陷阱：

- `assert(actual == actual)` 没有独立答案；`FK(IK())` 也应搭配独立 FK 和已知几何点，防止共享错误抵消。
- 浮点用 `finite` 检查和绝对/相对误差；物理误差容差与 JSON ID 的精确匹配是两回事。
- 用正负、非零、不对称输入“激活”被怀疑的分支；测 I 不能设 `ki=0`，测 H 不能一直 `v=0`。
- 边界两侧都测；只测 `0` 或只测普通值会漏 `<` / `<=` 的变异。
- C++ 这里的 `check/near` 会抛异常，使用它们比可能被 `NDEBUG` 关闭的 `assert` 稳妥。
- 黑盒等待使用有截止时间的轮询，报告最后样本；不要随意扩大 sleep。
- 服务响应与状态 Topic 最好用不同连接。更新前状态可能已缓冲，先排空已有旧帧或按时间/goal_id筛选。
- 逐用例明确设置 pause、PID、参数、积分器等前置条件；reset 不会自动恢复所有服务设置。
- 大步长发散是题目要展示的数值现象；不应要求任何 dt 都稳定。
- 变异测试中“测试通过的变异”需要分析：可能等价、没触发、断言太弱，不能自动认定原实现不对。

## 9. 现有测试在哪里，怎样运行

| 文件 | 主要覆盖 |
| --- | --- |
| `local_tests/test_numerics.cpp` | 表达式、四积分器、阶数、阶段时刻、状态相关力、checkpoint 生命周期 |
| `local_tests/test_pid.cpp` | 精确 PID 输出、双向限幅、启用转换、增益保留、复位 |
| `local_tests/test_dynamics.cpp` | 二连杆闭式公式、三连杆对称正定、势能梯度、耦合、能量、主元 |
| `local_tests/test_kinematics.cpp` | IK/FK 往返、工作区边界、确定时间的 DwellTracker |
| `local_tests/test_json.cpp` | JSON/Unicode/数值文本、内部 Router 行为 |
| `local_tests/test_gateway.py` | TCP 分片/粘包、ID、超时、半关闭、慢客户端、启动/退出 |
| `local_tests/test_checkpoint.py` | 积分解析解、格式、拒绝后恢复、长短请求、两种连杆配置 |
| `local_tests/test_simulation.py` | 自由运动、暂停/复位、实时积分器、参数响应、隔离 |
| `local_tests/test_control.py` | 轨迹最后一点、增益服务、积分状态、重力偏差、闭环收敛 |
| `local_tests/test_actions.py` | 实时长度 IK、抢占顺序、取消、hold/暂停、动作控制 |
| `local_tests/test_trials.py` | start/skip/stop/到期/restart、成功计数、状态清理 |
| `local_tests/test_end_to_end.py` | 两种连杆配置下的任务共存、数值异常后 reset |
| `local_tests/test_audit_phase12.py` | 额外数值与传输探针，已收录进 make test-local |
| `local_tests/test_audit_phase3.py` | 额外初始加速度、质量耦合、大步长恢复，已收录进 make test-local |
| `local_tests/test_contracts.cpp` | 手算积分器子阶段；独立能量模型验证 M/H/G；PID、IK、dwell 精确断言 |
| `local_tests/test_regressions.py` | 验证实际实时积分器、暂停期间积分冻结、目标速度 D 项、动作距离和旧目标结果过滤 |
| `local_tests/test_reporting.py` | 断言失败、初始化失败、子测试失败和进程退出码不会误报 PASS |

全套已收录测试：

```sh
make test-local
```

每条结果输出 `PASS 可读测试名` 或 `FAIL 可读测试名`；失败细节在 stderr，失败退出码非零。
`make test-mutations` 在临时目录编译 17 个错误变体，验证对应断言能抓住它们，不修改源文件。
完整考点映射见 `local_tests/README.md`。

快速定位到模块（先构建指定测试）：

```sh
make build/test_numerics
./build/test_numerics
make build/test_pid
./build/test_pid
make build/test_dynamics
./build/test_dynamics
make build/test_kinematics
./build/test_kinematics
```

单个黑盒用例（先 `make build`）：

```sh
python3 local_tests/test_control.py ./build/pendularm ControlTests.test_gain_preservation_enable_clear_and_reset
python3 local_tests/test_actions.py ./build/pendularm ActionTests.test_ik_round_trip_boundaries_and_live_lengths
```

补充探针应依次运行：

```sh
python3 local_tests/test_audit_phase12.py ./build/pendularm
python3 local_tests/test_audit_phase3.py ./build/pendularm
```

所有 Python 黑盒脚本共用 9095 端口并自行启动/停止测试进程，不能并行运行，也不要与 `make run` 共存。它们有自己的命令行二进制参数解析方式，直接用上面的入口，不要机械套用 `unittest discover`。

## 10. 时间有限时的准备清单

优先掌握：四积分器的一步公式与阶段时间 → PID 手算和积分状态转换 → 相对角/世界角、`M/H/G` 符号与耦合 → IK 腕点、边界与独立 FK → 服务独立字段更新 → pause/reset/action 的状态序列。

每次发现 bug，能回答四句话就很扎实：**什么输入触发？正确答案从哪里来？为什么旧代码错？哪条回归断言保证它不会再错？**
