# Project 3：特殊测试值与 mutation 对照表

与 [符号速记表](公式符号与代码变量速记表.md) 配合使用：前者帮你看懂变量，本表帮你选择能让错误暴露的输入。

本表来自对现有测试源码的检查，没有在本次整理中重跑 TCP 测试。**“可能检出”是根据输入与断言推理，不表示已逐个注入并验证所有 mutation。** 仓库 `mutation_check.py` 实际配置的四种注入单列在末尾。

标记：**已有**＝现有测试明确使用；**建议补充**＝当前没有发现专门针对该关系的独立用例。特殊值并不一定是非法值，也可能是完全合法但能区分算法的输入。

## 1. 极大与极小：先看这个数表示什么

| 状态 / 具体测试 | 特殊输入 | 正确结果 / 断言重点 | 可能对应的 mutation | 不能据此证明什么 |
|---|---|---|---|---|
| 已有 `Phase5Tests.test_scaled_rotation_axes` | 旋转轴 `(1e200,0,0)`，θ=π | 与单位 X 轴同角度旋转一致；结果有限、四元数单位长度 | 用 `sqrt(x*x+y*y+z*z)` 直接求模，平方溢出；删除缩放；错误把超大有限轴拒绝 | 轴只沿 X，单独不能证明一般斜轴归一化正确 |
| 同上 | 旋转轴 `(1e-200,0,0)`，θ=π | 同样应当产生绕 X 的 π 旋转，不是单位阵 | 平方下溢成 0 导致除零；用 `norm<1e-6` 错把小轴当零；删除轴归一化 | 这是极小轴，不是极小旋转角；θ 仍是 π |
| 已有 `Phase2Tests.test_real_xml_defaults_and_large_description`、C++ `test_robot.cpp` | RPY 字面量 `1e-400` | 本课程要求数值下溢按 0 解析，合法描述仍接受 | `strtod` 换成会抛范围异常的 `stod` 且未处理；所有下溢一律拒绝 | 不能用同一输入构造“合法非零运动轴”：下溢后轴可能变为零 |
| 已有 `Phase1Tests.test_parameter_values_and_independent_versions` | 参数值 `10**60`，调用 ID `10**70` | JSON 值和 ID 精确往返，不能经过 double 丢失整数精度 | 把所有 `JsonNumber` 统一转 double/int64；ID 转字符串；应答未恢复原始 ID | 这是协议数值保真，不是让 FK 用这些值当角度或距离 |
| 建议补充 | 整数 `2**53+1` | 精确得到 9007199254740993 | double 舍入成 9007199254740992 | 只测 2**53 本身可能恰能表示，会漏掉精度问题 |
| 已有 Phase 7 大消息测试 | 请求/回复接近 1 MiB，分片步长 8191 字节 | 完整往返；半条请求不生效，其他连接仍能应答 | 64 KiB 固定帧缓存；把一次 recv 当完整消息；短写截断；大上传阻塞整个循环 | 接近 1 MiB 不等于已测恰好边界的 `>`/`>=` 差异 |
| 已有 `Phase7Tests.test_large_actual_tree_and_successive_replacements` | 1000 个 fixed 关节，每边平移 .001 | 输出每个关节/每个 link；末端世界 X≈1 | 遍历预算截断、漏深层节点、只处理首层、把累计变成覆盖 | 纯平移可交换，不能有效检测 parent/local 乘法反序 |

代码位置：数值归一化看 `src/transforms.cpp::axis_rotation`；数字解析看 `src/robot.cpp::number`；JSON 保真看 `src/json.cpp`；大消息看 `src/gateway.cpp`。

**口诀：小轴测归一化，小字面量测解析，大整数测保真，大消息测缓冲。**

## 2. 正负号：哪些相反应该不同，哪些相反应该相同？

以下 Q 表示四元数，θ/d 表示关节位置，避免把代码里的 `Quaternion q` 和标量 `position` 混为一谈。

| 输入关系 | 应有关系 | 适合暴露的 mutation | 选值注意 |
|---|---|---|---|
| θ 与 −θ，同一旋转轴 | 一般是互逆旋转，通常不同 | `abs(position)`；`sin` 符号取反；转置旋转矩阵；轴方向反了 | 用 ±π/2；零和 ±π 容易掩盖方向错误 |
| a 与 −a，同一 θ | 一般是互逆旋转 | 对轴逐分量取 abs；丢掉负分量 | 用 `(0,0,1)` 与 `(0,0,-1)`，θ=π/2 |
| (a,θ) 与 (−a,−θ) | 完全相同旋转 | 只对角或只对轴取绝对值 | **若错误恰好同时把轴和角都反号，也会相互抵消**；需要固定其中一个再独立比较 |
| Q 与 −Q，四个分量一起反号 | 完全相同姿态，旋转矩阵相同 | 测试代码错误地逐分量要求符号一致 | 这是合法等价表示，不是实现 bug |
| `(qx,qy,qz,qw)` 与 `(-qx,-qy,-qz,qw)` | 对单位 Q 是共轭，一般表示逆旋转 | 向量部分误反号、矩阵转换交叉项符号错 | 与“全部四分量反号”不同；若 qw=0，恰在半周旋转处仍可能等价 |
| prismatic 的 d 与 −d | 相对 origin 的运动增量相反 | `abs(position)`、误加负号、漏 axis 负号 | 不要直接要求最终位置 p 与 −p 相等；应比较 `p(d)-p₀` 与 `p(-d)-p₀` |

### 已有的正负与角度边界测试

| 测试 | 已有特殊值 | 可能检出的错误 | 容易遗漏 |
|---|---|---|---|
| `Phase5Tests.test_mixed_motion_nonunit_axes_rotated_origins_no_clamp` | continuous 角度 `±1.75π`、π；轴含 `(1,2,-3)`、`(2,-1,.5)` | `abs(angle/axis)`、错误压到 ±π 的 clamp、符号/半角错误、origin/motion 反序 | “按 2π 等价归约”不是 bug；不同角度可表示相同旋转 |
| `ContractTests.test_each_rpy_axis_and_pi_rotations_remain_finite` | 各 X/Y/Z 轴上的 π、−π、π−1e-8；xyz=`(.13,-.27,.39)` | 半角误用、π 附近出现除零/NaN、轴映射错误、变换布局错误 | π 和 −π 的物理旋转相同，不能靠这对值稳定抓住 θ→−θ |
| `Phase3Tests.test_rotations_branching_and_generic_names` | rpy=`(.3,-.7,1.2)`、`(.8,π/2,-.4)` | RPY 顺序反了、漏一个角、误把角当度数、分量错位 | 单轴 RPY 不能区分三轴组合顺序 |
| `ContractTests.test_two_link_planar_arm_matches_hand_calculated_tip` | 父绕 Z 转 π/2，子沿 X 平移 2 | 世界乘法反序、旋转方向错；正确末端 `(0,2,0)` | 建议再补 −π/2，预期 `(0,-2,0)`，形成方向配对 |
| `Phase6Tests.test_00_pose_before_first_robot_and_latest_pose` | 全局 Q=`(.5,-.5,.5,.5)`；后换为 `(1/√2,0,0,1/√2)` | 忽略某些四元数分量、只支持 yaw、全局 pose 只改根 | 混合正负分量不等于已经专门测了 Q/−Q 等价性 |
| `Phase5Tests.test_cleaner_side_arms_lift_and_slide` | 右臂轴 −Y，lift 轴 −Z，slide 轴 +X | 轴取 abs、写死 +X、左右符号混淆 | 两侧全部同时动时某些对称错误可能难定位；应加单侧运动 |

**π 适合测边界，π/2 适合测方向，多轴非零角适合测顺序。**

## 3. 非单位轴、不同分量与恰好抵消

| 状态 / 测试 | 特殊输入 | 正确判断 | 对应 mutation / 盲点 |
|---|---|---|---|
| 已有 Phase 5 mixed | 转轴 `(1,2,-3)`；平移轴 `(2,-1,.5)` | 旋转先归一化；平移保留三个分量和长度 | 轴只取一项、单位化策略写反、axis[r]/axis[c] 混淆；斜轴补足只测 X 轴的不足 |
| 已有手算两连杆 | 旋转轴 `(0,0,2)`，θ=π/2 | 与 `(0,0,1)` 一样；末端 `(0,2,0)` | 把轴长度乘进角度，或不归一化导致姿态非单位 |
| 建议补充独立反例 | prismatic `(2,0,0)`、d=.3，origin=I | X=.6，不是 .3 | 错误归一化平移轴；单位轴测不出来 |
| 已有 Phase 5 mixed | origin 旋转非零，轴与角非零，含链和分支 | 输出 `T_origin*T_motion`，不是反序 | origin 和 motion 都绕同一轴且无相关平移时，两个旋转可交换，可能漏反序 |
| 建议补充易手算组合 | p₀=(1,2,3)，origin 绕 Z π/2，平移轴 `(2,0,0)`，d=.3 | 最终 `(1,2.6,3)` | 漏旋转为 `(1.6,2,3)`；误单位化为 `(1,2.3,3)`；多个错误也可能叠加 |
| 建议补充抵消场景 | 同上，把 p₀ 改为 `(1,-.6,3)` | 最终 `(1,0,3)`；允许零附近浮点误差 | 把最终 xyz 取 abs、漏初始 p₀、把 `+=` 改为 `=`；不要只检查结果是否非零 |
| 已有矩阵/几何测试 | xyz 有不同正负分量，如 `(.13,-.27,.39)`、`(3,-2,1)` | 分别保留各轴数值与符号 | x/y/z 调换、列/行优先混淆；`(1,1,1)` 对分量交换不敏感 |

两个符号错误可能互相抵消，一个大而复杂的 mixed 用例未必能解释所有失败。应将“轴长度”“方向符号”“坐标组合”分别用小反例隔离，再用 mixed 做集成覆盖。

## 4. 零、空与缺省：同样是高价值特殊值

| 测试 | 特殊输入 | 正确行为 | 可能 mutation |
|---|---|---|---|
| `ContractTests.test_missing_axis_means_positive_x_not_z` | axis 缺省，三种可动类型，position=.7 | 默认沿 +X；不能只测 position=0 | 缺省轴从 X 改成 Z，或默认全零 |
| `ContractTests.test_optional_velocity_effort_and_empty_axis_do_not_block_joint_updates` | `<axis/>`，position=.4；无 velocity/effort | 缺 xyz 仍默认 +X；可选字段省略不影响位置更新 | 误把空 axis 元素当错误；强制读取 velocity/effort |
| `ContractTests.test_fixed_zero_axis_and_malformed_ignored_limits_are_accepted` | fixed axis=`(0,0,0)`；limit=`bad` | 接受；fixed 不运动，但 origin 仍有效 | 对所有类型无条件归一化轴；无条件解析 limit |
| `test_robot.cpp` 默认值案例 | `<limit/>`；origin 缺省；root 排在第二个 link | lower/upper=0，origin 为零，正确找 root | 把缺 limit 元素与缺 limit 属性混为一谈；硬编码 root=0 |
| `Phase5Tests.test_replacement_ignored_names_empty_and_repeated_messages` | 第一条多关节非零，第二条只含 slide＋unknown/fixed；最后空数组 | 第二条遗漏关节归零；空数组全归零；unknown/fixed 忽略 | positions 复用旧 map；忽略空消息；按输入数目产生额外 TF |
| 同上 | 相同 replacement 连发两次 | 结果不变，不应累加位移 | 把“绝对位置”误当“增量位移” |
| `Phase3Tests.test_rejection_and_reload` | 只有一个 root link、无关节 | 接受；`/tf.transforms=[]` | 把零关节模型误拒绝；强行输出 root 作为局部 TF |
| `Phase4Tests.test_00_no_output_then_external_tf_stamp_and_replacement`，仅本地生命周期用例 | 收到空 TF | 当前实现输出空 world | 旧边未清空；但课程对无关节模型的 world 输出未作统一规定，不能据此拒绝其他合法实现 |
| 初次启动测试 | 从未设置 robot_description | 不发布虚构机器人 TF | 默认加载 demo、空状态输出伪造边 |

**零运动仍保留 origin；空消息不等于无操作；缺属性不等于显式空字符串。**

## 5. 时间、版本和重载：异常值常常是一段序列

| 测试 | 特殊序列 / 值 | 要断言什么 | 可能 mutation |
|---|---|---|---|
| Phase 5 replacement | 时间戳从 sec=200 退到 199，nanosec=987654321 | 新状态仍生效，完整复制 stamp | 丢弃“旧时间”消息、nanosec 清零、生成系统时间 |
| Phase 5 / Phase 7 rejection | 有效模型＋非零状态 → 无效 XML / 非字符串 / 缺 limit | rejected，loaded_version 不变；旧非零 TF 与 stamp 不变 | 验证前清空状态，先更新 loaded，再解析；只保住名字却丢姿态 |
| Phase 6 reload | MIXED → cleaner → pan_tilt，且 global_pose 非单位 | TF/world 名称集合全部替换；global_pose 保留 | 累积旧边、重载清空 global_pose、根变更未同步 |
| Phase 7 large tree | 1000-joint 大树 → Fetch → MIXED | 无旧节点残留，持续响应 | 容器只增长不清空、固定数组尺寸沿用旧值 |
| `external.Parameters.test_values_roundtrip_and_versions_are_per_parameter` | 参数 A 连续 set，参数 B 首次 set | A 独立递增，B 的首版本为 1 | 用全局版本号替代每个参数版本 |
| `Phase1Tests.test_external_service_correlation_and_disconnect` | 两个客户端同一个对象 ID；provider 逆序回复 | 各得各自结果，原始 ID 不变 | 用外部 ID 作全局唯一 key；按到达顺序匹配应答 |

重载后的关节状态是否归零属于本实现选择；无效描述不破坏旧模型则是关键契约。写外部评分测试时不要把前者误当普适要求。

## 6. 解析异常：长度和形状也是边界

| 测试 | 值 / 结构 | 正确结果 | 对应 mutation |
|---|---|---|---|
| Contract wrong vectors / Phase 2 invalid | `"1 2"`、`"1 2 3 4"`、`""`、`"0,0,1"` | 显式向量不恰好含三个数字应拒绝 | 不检查读取成功；读三个后忽略多余 token；用逗号宽松切分 |
| 同上 | `"1_000"`、`"nope"`、`"two"` | 拒绝整个描述并保留旧模型 | 只读合法数字前缀；失败值当 0 |
| Phase 2 real XML / `test_robot.cpp` | `+1`、`.25`、`3.`、`-2E+0`、`1.5e-1` | 接受并正确解析 | 只允许整数或固定小数格式；错误正则遗漏正号/指数 |
| Contract Unicode / Phase 2 real XML | 名称含 `&quot;`、`&amp;`、`雪`；XML 注释含伪 joint | 解码后按真实名字匹配，注释和嵌套标签不成为节点 | 用正则提 XML；漏实体/JSON 转义；按编码前字符串比较 |
| Phase 2 invalid | 根外垃圾、两个 robot 根、无 link、无根/多根 | 拒绝 | 只取第一个 XML root、不做文档/树结构验证 |
| Phase 2 invalid | 独立根＋隔离环 | 当前实现拒绝，必须不崩溃/不挂起 | 只数根不遍历；无限递归；注意这种环的接受/拒绝规范为 UNSPECIFIED |
| Contract shapes | 不存在的 `package://` mesh 文件名 | 语法合法即可，不要求加载 mesh | FK 解析阶段错误依赖本地 mesh 文件 |

NaN、Inf、`1e999`、可动关节零轴等属于规范中未定义或不保证送入的输入。可做本实现鲁棒性练习，但不要擅自要求所有合法实现以相同方式 rejected。JSON 线上还应区分标准 JSON 数字与某些库默认放行的非标准 NaN/Infinity。

## 7. demo / 练习目录中的额外特殊值

| 位置 | 特殊值 | 对应意图 |
|---|---|---|
| `DemoTests.test_controls_servo_and_reload` | 左目标 .3、右目标 −.2，实际 limits 为 [0,.1] | demo 舵机应截断到 .1 和 0；这与 FK 不截断职责不同 |
| 同上 | trajectory 两个 points，第一个全零，最后一个非零 | 检出取第一个点而非最后一个点 |
| 同上 | 对尚未加载的 future 关节预设 .4，之后换机器人 | 检出丢弃未知但将来可能有效的目标；别套用为核心 FK 的必需携带策略 |
| 同上 | `/fsm/set_running` 的 `data=1`，不是 true | 检出把任意 truthy 值当布尔；目标规范是 demo 服务约定 |
| `test_cleaner.py` | 左右 ±Y、角落恰需落在半径 .15 内、底面非负 | 检出模型几何方向/尺寸被改；零配置运行不能证明动态运动正确 |
| Bug Hunt 第 1/2/5 题 | π/2、非单位轴 2、不同分量 xyz | 检出反序/错误归一化；具体可运行断言在 `practice/project3_bug_hunt/solutions/reference_tests.cpp` |
| Bug Hunt 第 4/6 题 | 旧非零状态、空输入、倒退时间、有效7→无效8→有效9 | 检出状态合并、丢纳秒、失败时更新 loaded 或清空 positions |

## 8. 当前最值得补的配对与边界

这些是建议，不表示已经加入或运行：

1. **方向配对：** θ=±π/2；轴分别 ±Z。每次只改一个因素，验证 X 转向 ±Y。
2. **四元数等价：** global_pose 分别输入 Q 与 −Q，所有 world 矩阵应相同；TF 不变。
3. **斜轴缩放：** a=(1,2,−3)、1e200·a、1e−200·a，同一 θ=.7，旋转都相同。补足已有极端轴只沿 X 的局限。
4. **真实半角反例：** θ=π/2，对比轴角预期；θ=0 时漏 `/2` 完全看不出。
5. **角度微小但可分辨：** 若在课程 1e−4 弧度误差标准下测试 θ=.01，与错误的零旋转能区分；θ=1e−8 在该标准下无法据此判错。
6. **±π 附近但超过容差：** 例如 π−.01 可帮助区分反向；π−1e−8 对符号取反的差异约 2e−8 弧度，低于课程容差。已有本地严断言可能更敏感，不能混作评分要求。
7. **clamp 边界：** demo 测 lower、upper 及各自外侧；FK 保持给定合法位置。已有 FK 越界输入是本地额外回归，评分输入承诺不越界。
8. **缓存精确边界：** 核算完整 UTF-8 JSON 帧的字节数，设计恰到协议边界与邻近值。不能用 Python 字符数代替线上字节数，也不能因未承诺的超限输入被拒绝而判算法错。

### 为什么“越极端越好”不成立？

- θ=0、±π、2π 各有用途，但可能让本来不同的旋转碰巧相同。
- 两个纯平移，或者同轴纯旋转可交换，测不出乘法反序。
- xyz 三项相同，交换分量也可能看不出。
- 轴和角同时反号会抵消；只查最终结果容易误判两个错为正确。
- 极小误差若低于断言容差，即使数学上不同，也不能证明实现违反准确度要求。

## 9. 与真实 mutation 注入脚本对应

`test_support/mutation_check.py` 目前仅明确配置四种：

| 注入的修改 | 指定检查 |
|---|---|
| 缺省 axis：+X → +Z | Contract missing axis 测试 |
| `rotation_product(origin,motion)` → `(motion,origin)` | Phase 5 mixed 测试 |
| 平移轴额外除以模长 | Phase 5 mixed 测试 |
| `multiply(world,local)` → `(local,world)` | Phase 5 mixed 测试 |

前面表格中的其他 mutation 是测试设计推理，尚未由这个脚本逐项注入认证。编译失败、连接超时和端口占用不算有效的数值断言检出。

## 10. 快速定位原测试

- [Phase 1：协议、大整数、参数与并发](../test_support/test_phase1.py)
- [Phase 2：XML 与数值格式](../test_support/test_phase2.py)
- [Phase 3：零配置、RPY 与分支](../test_support/test_phase3.py)
- [Phase 4：世界矩阵与完整快照](../test_support/test_phase4.py)
- [Phase 5：动态关节与极端轴](../test_support/test_phase5.py)
- [Phase 6：全局位姿与发布周期](../test_support/test_phase6.py)
- [Phase 7：大消息、长链与失败重载](../test_support/test_phase7.py)
- [Contract：手算、默认值与解析边界](../test_support/test_contract.py)
- [C++：模型结构与特殊数字字面量](../test_support/test_robot.cpp)
- [参数提交测试适配器](../test_support/external.py)
- [Demo：舵机与 FSM](../test_support/test_phase8.py)
- [实际四种 mutation 配置](../test_support/mutation_check.py)

考试选值口诀：**极端测稳定，正负测方向，非单位测归一，非交换测顺序，空值测缺省，多次测历史。**
