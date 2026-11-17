# Mutation challenge：公式符号 ↔ 函数 ↔ 变量速记表

按本仓库当前代码核对。定位列给出文件与函数，可用函数名或代码片段搜索；不要依赖永久不变的行号。以下公式下标采用代码的 **0-based** 编号。

## 先记住最容易混淆的五件事

1. `State{q,v}` 通常表示“位置、速度”，但 `derivative()` 返回的也是 State，内容却是“速度、加速度”。因此 **`k1.q` 是速度，`k1.v` 是加速度**。
2. `phi` 是累积世界角；`q` 是相对关节角。FK 的输入 `positions` 也是相对关节角。
3. 动力学中的 `coriolis` 是向量 **H=C*v**，不是 C 矩阵，不能再乘速度。
4. `gravity_magnitude` / 参数里的 `gravity_` 是标量 g；动力学局部 `gravity` 是关节重力负载向量 G。
5. `derivative` 在积分器里是状态导数；在动力学里是 **Jacobian 对关节角的导数**。同名不代表同一个数学量。

## 1. 全局变量翻译

| 公式符号 | 代码中的名称 | 位置与含义 |
| --- | --- | --- |
| q | `state_.q`、`s.q`、`q`、FK 的 `positions` | 实测/试探相对关节角；checkpoint 中为单自由度位置 |
| v=q̇ | `state_.v`、`s.v`、`velocity` | 实测/试探速度；PID 参数名是 `velocity` |
| q̈ | `ArmDynamics::acceleration(...)` 返回值 | 没有固定名为 qddot 的持久状态成员 |
| h=Δt | `dt`、`timestep_`、`job.dt` | 一步时长；`shifted()` 内部参数叫 `h` |
| t | `t`、`simulation_time_`、`job.completed*job.dt` | 注意积分阶段时间与墙钟不同 |
| q*、v*（控制目标） | `target_position_`、`target_velocity_` | PID 的目标，不是实测状态 |
| τ | PID 的 `effort`、仿真成员 `effort_` | PID 输出经仿真传给动力学 |
| lᵢ、mᵢ | `lengths[i]`、`masses[i]` | 共享参数来自 `ArmParameters` |
| φᵢ=Σqⱼ | 动力学 `phi[i]`；FK 的累加器 `pose.phi` | 相同概念，存储形式不同 |
| M、H、G | `mass`、`coriolis`、`gravity` | `DynamicsTerms` 的三个字段 |

数据流：

```text
state_.q / state_.v
   → PIDController::update → effort_
   → step(..., state_, acceleration)
   → 各阶段调用 ArmDynamics::acceleration(q,velocity,effort_,...)
   → candidate → state_
```

## 2. 积分器：src/integrators.cpp

| 容易被改的符号 | 函数 / 分支 | 对应代码或变量 | 速记与检查点 |
| --- | --- | --- | --- |
| Y'=(v,a) | `step()` 的 `derivative` lambda | `return State{at.v,std::move(a)}` | 第一格速度、第二格加速度，不是原状态 |
| Y+hK | `shifted()` | `result.q[i]+=h*derivative.q[i]`，v 同理 | q/v 都推进，所有坐标都推进 |
| q+h*v（旧 v） | `step()` / Euler | `shifted(s,k1,dt)` | `k1.q` 是起点速度；不能用新速度 |
| 半步 h/2 | `step()` / Midpoint | `middle=shifted(s,k1,dt/2)` | 状态先半步 |
| 半步时间 t+h/2 | Midpoint | `derivative(t+dt/2,middle)` | 时间也半步，不只改状态 |
| 最后完整 h | Midpoint | `shifted(s,...,dt)` | 从原 s 出发，推进完整一步 |
| ½*a₀*h² | Verlet 位置预测 | `0.5*k1.v[i]*dt*dt` | **k1.v 是 a₀**；0.5、两次 dt 都不能丢 |
| v*=v+h*a₀ | Verlet 速度预测 | `predicted.v[i]=s.v[i]+k1.v[i]*dt` | 此处是临时预测速度 |
| a₁=a(t+h,q',v*) | Verlet | `k2=derivative(t+dt,predicted)` | `k2.v` 是 a₁；传预测 q/v |
| ½*(a₀+a₁)*h | Verlet 最终速度 | `0.5*(k1.v[i]+k2.v[i])*dt` | 平均加速度覆盖临时预测速度 |
| k₂←k₁，半步 | RK4 | `derivative(t+dt/2,shifted(s,k1,dt/2))` | 时间/状态都半步 |
| k₃←k₂，半步 | RK4 | `derivative(t+dt/2,shifted(s,k2,dt/2))` | 不能仍用 k1 |
| k₄←k₃，整步 | RK4 | `derivative(t+dt,shifted(s,k3,dt))` | 不能用半步或 k2 |
| 1:2:2:1，除以 6 | RK4 合成 | `dt*(k1.q[i]+2*k2.q[i]+2*k3.q[i]+k4.q[i])/6` | q/v 两行权重一致；k 本身未乘 dt |

最重要的类型翻译：

```text
s.q[i]       = qᵢ          s.v[i]       = vᵢ
k1.q[i]      = vᵢ          k1.v[i]      = a₀,ᵢ
predicted.q  = q_next      predicted.v  = 临时 v*，随后被最终 v_next 覆盖
```

能抓这些变异的测试：一步常加速度抓系数；`a=t` 抓阶段时间；`a=-q` 抓阶段位置；`a=-v` 抓阶段速度。测试文件：`tests/test_numerics.cpp`。

## 3. PID：src/pid.cpp

| 容易被改的符号 / 状态 | 函数 | 代码对应 | 速记与检查点 |
| --- | --- | --- | --- |
| eₚ=q*−q | `PIDController::update()` | `position_error=target_position_[i]-position[i]` | 目标减实际 |
| eᵥ=v*−v | `update()` | `velocity_error=target_velocity_[i]-velocity[i]` | 使用速度误差，不差分位置误差 |
| I←I+eₚ*h | `update()` | `integral_[i]+position_error*dt` | 积分加法，乘 dt |
| [−Imax,+Imax] | `update()` | `-integral_limit_,integral_limit_` | 负下界、正上界，两边都限幅 |
| τ=Kp*eₚ+Ki*I+Kd*eᵥ | `update()` | `kp_`、`ki_`、`kd_` 与 `effort[i]` | 三项都是加；使用更新后的积分 |
| 禁用输出零 | `update()` | `if (!enabled_) return effort` | 此前 effort 初始化为零；在积分循环之前返回 |
| false→true 清 I | `set_enabled()` | `enabled && !enabled_` | 参数 enabled 是新值；成员 enabled_ 是旧值 |
| 调增益保留 I | `set_kp/ki/kd()` | 验证后给 `kp_/ki_/kd_` 赋值 | 不应偷偷清 `integral_` |
| reset 目标与积分 | `reset(position)` | `target_position_=position`；速度目标与积分清零 | 不是只清机械臂状态 |

记忆：`position` 是实测；`target_position_` 是目标。`integral_` 是时间积分，动力学的 `inertia` 是转动惯量，二者不要混。

测试文件：`tests/test_pid.cpp`、`tests/test_control.py`。

## 4. 动力学：src/arm_dynamics.cpp

这里最容易出错的是“导数对谁求、矩阵哪两个下标”。

| 数学量 / 危险符号 | 函数 | 对应代码或变量 | 速记与检查点 |
| --- | --- | --- | --- |
| φᵢ=qᵢ+φᵢ₋₁ | `ArmDynamics::terms()` | `phi[i]=q[i]+(i?phi[i-1]:0.0)` | 世界角累加上游 |
| aᵢₖ：自身半长，上游全长 | `terms()` | `coefficient=(k==i?0.5*lengths[i]:lengths[k])` | 自己半根，前面整根 |
| Jᵢⱼ,x=Σ−aᵢₖ sinφₖ | `terms()` | `jacobian[i][j].x-=coefficient*sin(phi[k])` | x 导数为负 sin |
| Jᵢⱼ,y=Σ+aᵢₖ cosφₖ | `terms()` | `jacobian[i][j].y+=coefficient*cos(phi[k])` | y 导数为正 cos |
| ∂J/∂q 的 x：−cos | `terms()` | `derivative[i][j][c].x-=coefficient*cos(phi[k])` | 再求导，x 仍负 |
| ∂J/∂q 的 y：−sin | `terms()` | `derivative[i][j][c].y-=coefficient*sin(phi[k])` | 再求导，y 变负 |
| Iᵢ=mᵢ*lᵢ²/12 | `terms()` | `inertia=masses[i]*lengths[i]*lengths[i]/12.0` | 长度平方，除 12 |
| Mₐᵦ=Σ(mJₐ·Jᵦ+I) | `terms()` | `mass[a][b]+=masses[i]*(ja.x*jb.x+ja.y*jb.y)+inertia` | 点积两项加，自转惯量也加 |
| ∂Mₐᵦ/∂q꜀ | `terms()` | **`dmass[c][a][b]`** | **第一个下标是求导变量 c** |
| ∂Jᵢₐ/∂q꜀、∂Jᵢᵦ/∂q꜀ | `terms()` | `da=derivative[i][a][c]`，`db=derivative[i][b][c]` | derivative 的求导下标反而在最后 |
| ∂M 的乘积法则 | `terms()` | `da.x*jb.x+da.y*jb.y+ja.x*db.x+ja.y*db.y` | 两个 J 都要分别求导 |
| Γₐᵦ꜀=½(∂꜀Mₐᵦ+∂ᵦMₐ꜀−∂ₐMᵦ꜀) | `terms()` | `christoffel=0.5*(dmass[c][a][b]+dmass[b][a][c]-dmass[a][b][c])` | **c-ab，加 b-ac，减 a-bc，乘一半** |
| Hₐ=ΣΓₐᵦ꜀vᵦv꜀ | `terms()` | `coriolis[a]+=christoffel*velocity[b]*velocity[c]` | 两个速度下标为 b、c，不是 a、a |
| Gₐ=Σm*g*Jᵧ | `terms()` | `gravity[a]+=masses[i]*gravity_magnitude*jacobian[i][a].y` | G 是正的势能梯度，不在这里额外加负号 |
| rhs=τ−H−G | `ArmDynamics::acceleration()` | `rhs[i]=effort[i]-dynamics.coriolis[i]-dynamics.gravity[i]` | **力矩减 H，再减 G** |
| M*qddot=rhs | `acceleration()` | `solve(std::move(dynamics.mass),std::move(rhs))` | solve 返回加速度，不是位置或速度 |
| T=½*vᵀMv | `kinetic_energy()` | `energy+=0.5*velocity[i]*dynamics.mass[i][j]*velocity[j]` | 双重求和；两个速度下标不同 |
| U=Σm*g*yCOM | `potential_energy()` | `center_y=y+0.5*lengths[i]*sin(phi)`；`potential+=...*center_y` | y 是当前杆之前的末端高度 |

循环下标速记：

| 下标 | 意义 | 合法影响范围 |
| --- | --- | --- |
| `i` | 正在贡献质量/惯量的那根杆 | 当前物体 |
| `j` | Jacobian 的关节列 | `j<=i`，下游关节不影响上游杆 |
| `k` | 质心位置路径上的杆段 | `j<=k<=i` |
| `a,b` | 质量矩阵的行、列 | 对当前杆贡献时 `a,b<=i` |
| `c` | 对哪个关节角求导 | 在构建 J 导数时 `c<=k` |

线性求解 `ArmDynamics::solve()`：

| 危险符号 / 操作 | 对应变量和代码 | 检查点 |
| --- | --- | --- |
| 选最大绝对值主元 | `abs(matrix[row][column]) > abs(matrix[pivot][column])` | 比较的是同一 column；方向为 `>` |
| 同时交换 A 和 b | `swap(matrix[column],matrix[pivot])` 与 `swap(rhs[column],rhs[pivot])` | 少换 rhs 会算错 |
| f=Aᵣ꜀/A꜀꜀ | `factor=matrix[row][column]/matrix[column][column]` | 被消行除主元行 |
| 消元相减 | `matrix[row][k]-=factor*matrix[column][k]`，rhs 同理 | 不能改成加 |
| 回代 | `value-=matrix[row][column]*result[column]`；`result[row]=value/matrix[row][row]` | 从最后一行向上，先减再除 |

测试文件：`tests/test_dynamics.cpp`。手算二连杆答案在 `docs/BUG_HUNTING_ZH.md`，三连杆重点检查耦合、势能梯度与质量矩阵。

## 5. FK / IK：src/kinematics.cpp

| 容易被改的符号 | 函数 | 代码对应 | 速记与检查点 |
| --- | --- | --- | --- |
| φ←φ+qᵢ | `Kinematics::forward()` | `pose.phi+=positions[i]` | 先累加，再算当前杆 x/y |
| x+=l cosφ，y+=l sinφ | `forward()` | `pose.x/y`、`lengths[i]`、`pose.phi` | x cos，y sin；用累积角 |
| r=√(x²+y²) | `solve_two()` | `radius=hypot(x,y)` | 半径不是半径平方 |
| 外界 l1+l2 | `solve_two()` | `outer=l1+l2` | 外界相加 |
| 内界 abs(l1−l2) | `solve_two()` | `inner=abs(l1-l2)` | 内界绝对差 |
| r>外界 或 r<内界 | `solve_two()` | `radius>outer+tolerance || radius<inner-tolerance` | 两个条件 OR；边界容差方向相反 |
| cosq₂=(r²−l1²−l2²)/(2l1l2) | `solve_two()` | `cosine=(radius*radius-l1*l1-l2*l2)/(2*l1*l2)` | 分子减两平方，分母有 2 |
| clamp 到 [−1,1] | `solve_two()` | `cosine=clamp(cosine,-1.0,1.0)` | 在可达判断之后处理舍入误差 |
| q₂=acos(cosq₂) | `solve_two()` | `q2=acos(cosine)` | 不要变成 cos、asin |
| q₁=目标方向−三角修正角 | `solve_two()` | `atan2(y,x)-atan2(l2*sin(q2),l1+l2*cos(q2))` | atan2 参数是 y,x；中间减号 |
| wx=x−l3 cosφ | `Kinematics::solve()` | `wrist_x=target.x-lengths[2]*cos(phi)` | 腕点扣末杆；第三杆索引 2 |
| wy=y−l3 sinφ | `solve()` | `wrist_y=target.y-lengths[2]*sin(phi)` | y 使用 sin，仍为减号 |
| q₃=φ−q₁−q₂ | `solve()` | `result.push_back(phi-result[0]-result[1])` | 减两个角；不是减坐标 |
| 省略三杆朝向 φ=0 | `solve()` | `target.phi.value_or(0.0)` | 此处 phi 是目标世界朝向 |

注意：通用动力学用循环，源码里没有名为 `M11`、`G1` 的变量；IK 却确实有局部 `q1/q2`。不要因为变量名不同就认为公式没实现。

测试文件：`tests/test_kinematics.cpp`、`tests/test_actions.py`。测试末端几何结果，不固定肘部支路。

## 6. 时钟、输出和边界比较

| 规则 / 危险符号 | 文件与函数 | 代码对应 | 检查点 |
| --- | --- | --- | --- |
| 积分开始时间 t=k*h | `checkpoint.cpp` / `Checkpoint::tick()` | `step(job.method,job.completed*job.dt,...)` | 此时 completed 尚未 +1 |
| 输出时间 t=(k+1)*h | 同上 | `++job.completed` 后 `job.times.push_back(...)` | 先完成一步，再记录新时刻 |
| N 步有 N+1 点 | `Checkpoint::receive()` | 初始 times/positions/velocities 各 push 一次 | reserve 不等于真的加入样本 |
| 实时仿真 t←t+h | `arm_sim.cpp` / `ArmSimulation::tick()` | `candidate_time=simulation_time_+timestep_` | 增加数值步长，不是墙钟间隔 |
| 暂停不推进物理/PID | `ArmSimulation::tick()` | `while (!paused_ && !halted_ && ...)` | 两个状态都必须不成立才推进 |
| 最后一个轨迹点 | `receive_trajectory()` | `points->array().back()` | 不可换成 front() |
| 距离 d=√(dx²+dy²) | `ik_action.cpp` / `IKAction::distance()` | `hypot(goal.target.x-pose.x,goal.target.y-pose.y)` | pose 来自当前机械臂 FK，不是目标角 FK |
| d>epsilon 清连续计时 | `DwellTracker::update()` | `if (distance>epsilon_) inside_since_.reset()` | `d==epsilon` 在球内；不是 `>=` |
| t−t_enter>=hold | 同上 | `simulation_time-*inside_since_>=hold_` | 仿真时间减进入时间，不能反过来 |
| hold=0 立即满足 | 同上 | `hold_==0 || ...` | OR，不是 AND |

动作停留时间用仿真时钟；`IKTrial::current_elapsed()` 用单调墙钟。两者用途不同，不能因为都叫 elapsed 就互换。

## 7. 表达式解析：src/expr.cpp

| 易错内容 | 函数 | 变量或代码对应 | 速记 |
| --- | --- | --- | --- |
| a−b、a/b、a^b | `Expression::evaluate()` | 先弹 `b`，再弹 `a`；`a-b`、`a/b`、`pow(a,b)` | 栈顶是右操作数 |
| 幂右结合 | `ExpressionParser::power()` | 右侧递归 `power(d+1)` | `2^3^2=512` |
| 一元负号优先于幂 | `power()` / `unary()` | power 先调用 unary | 本题 `-2^2=4` |
| 乘除/加减左结合 | `product()` / `sum()` | 循环解析右操作数并 emit | `8/4/2=1`，`8-4-2=2` |

## 最后一分钟口令

```text
状态 q/v，导数 v/a：k.q 是速度，k.v 是加速度。
Euler 旧速度；中点两次半步；Verlet 半 a h²、平均加速度。
RK4 时间 0半半1，权重 1221 除6。
PID 目标减实际，积分乘 dt，D 看速度。
自身半长、惯量除12；J 为负sin正cos，dJ 两项负。
dmass 第一个下标是求导角；Christoffel 加加减乘半。
rhs 是力矩减 H 减 G；coriolis 已经是 H。
FK 累积角；IK 余弦分母2l1l2，atan2 相减。
三杆扣腕点，q3 减前两角。
边界可达、epsilon 等号在内；连续停留用仿真时间。
```
