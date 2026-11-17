# Project 3 最终速记表：transforms.cpp 为绝对重点

按你提供的三道已公布练习组织：① origin 平移被错误旋转；② prismatic 分支被删除或混入旋转；③ rotation 输出分量映射被打乱。它们是排查优先级依据，不代表后续题目只会出现这三种。

**总口诀：先查输入初值，再查关节分支，最后查输出映射；局部没错，再追世界累计。**

正式文件：[transforms.cpp](../src/transforms.cpp)。以下代码以当前正确实现为参考，不向正式代码注入故障。

## 考前先看这张表

| 优先级 / 位置 | 正确行为或关键代码 | 典型 mutation 与症状 | 最小有效测试 |
|---|---|---|---|
| 首查：origin 初值 | `xyz=joint.origin.xyz`；`q=quaternion_from_rpy(...)` | 多插入 `R₀*Trans(p₀)`，让固定安装平移也被旋转；零关节位移时平移就错 | fixed，p₀=(1,2,3)，yaw=π/2；平移仍应 `(1,2,3)` |
| 首查：类型分流 | revolute/continuous 走旋转；prismatic 独立走平移；fixed 均不进入 | prismatic 被删、漏类型、误进旋转分支；移动关节不移动或反而旋转 | prismatic，origin=I，axis=+X，position=.3；平移 `(.3,0,0)`，旋转 I |
| 首查：输出旋转 | `x:q[0], y:q[1], z:q[2], w:q[3]` | 数组分量与字段错配；内部数学正确但 `/tf` 姿态错误 | 四元数四分量均非零且互不相同；比较旋转矩阵 |
| 再查：运动平移 | `xyz[r]+=rotation[4*c+r]*joint.axis[c]*position` | `+=`→`=`、漏 rotation、axis[c]→axis[r]、移动方向不对 | p₀=(1,2,3)，yaw=π/2，axis=(2,0,0)，d=.3；预期 `(1,2.6,3)` |
| 再查：旋转组合 | `rotation_product(q,axis_rotation(axis,position))` | 左右交换，安装旋转与运动旋转组合错误 | origin 绕 Z π/2，再绕关节 X π/2；不要用同轴旋转 |
| 再查：输出平移 | `x:xyz[0], y:xyz[1], z:xyz[2]` | 字段与分量错配、符号反了 | xyz=(1,-2,3)，三项不同且有负号 |
| 公式：轴角 | 单位旋转轴乘 `sin(angle/2)`；w=`cos(angle/2)` | 漏半角、轴不归一、sin/cos 换位 | Z 轴 θ=π/3；Q≈(0,0,.5,.8660254) |
| 公式：矩阵乘法 | `parent[4*k+r]*local[4*c+k]`，对 k 累加 | parent/local 交换、下标交换、漏累加 | 父绕 Z π/2，子平移 X=2；世界位移 `(0,2,0)` |
| 公式：RPY | `Rz(yaw)*Ry(pitch)*Rx(roll)`；输入仍按 roll,pitch,yaw | 角顺序、符号或半角被改 | rpy=(.3,-.4,.7)，用独立 Rz·Ry·Rx 比较 |
| 公式：Q→矩阵 | 输入 x,y,z,w；输出列优先 | 解构次序改成 w,x,y,z、交叉项符号错 | 单轴方向测试＋四分量不同的 Q，检查矩阵和基向量 |

## 1. 三道已知风格：逐行盯哪里

### A. origin 被额外旋转

应当直接保留：

```cpp
auto xyz=joint.origin.xyz;                 // p₀，已在父坐标系中表达
auto q=quaternion_from_rpy(joint.origin.rpy); // Q₀，安装旋转
```

如果随后又把 xyz 改成 `R₀*xyz`，就是将正确的 `Trans(p₀)*Rot(R₀)` 改成了 `Rot(R₀)*Trans(p₀)` 的平移效果。

用 fixed 隔离：p₀=(1,2,3)、yaw=π/2。正确平移 `(1,2,3)`；错误旋转后为 `(-2,1,3)`。**fixed 不运动，但 origin 的姿态可以非零。** 不需要给任何非零关节位置就能暴露此错误。

判据：`position=0` 时输出的局部平移就错，先看 origin 的初始化与新增赋值，不要先怀疑动态关节轴。

### B. 平移和旋转混为一谈

正确结构必须保持三类行为：

```cpp
if (joint.type=="revolute" || joint.type=="continuous") {
    q=rotation_product(q,axis_rotation(joint.axis,position));
} else if (joint.type=="prismatic") {
    const auto rotation=pose_matrix({0,0,0},q);
    for (std::size_t r=0;r<3;++r)
        for (std::size_t c=0;c<3;++c)
            xyz[r]+=rotation[4*c+r]*joint.axis[c]*position;
}
// fixed：保留初始化的 xyz 和 q；依然输出这一条 TF。
```

| 类型 | 应变的量 | 不应因关节运动而变的量 | 轴处理 |
|---|---|---|---|
| revolute / continuous | q：`Q₀⊗Q_motion` | xyz：仍为 p₀ | 归一化 |
| prismatic | xyz：`p₀+R₀(axis*d)` | q：仍为 Q₀ | 不归一化 |
| fixed | 无运动增量 | xyz=p₀，q=Q₀ | 不做运动轴计算 |

注意这是 **local TF** 的规律：转动关节自己的局部平移不因 θ 改变，但下游末端的世界位置会随它转动。

若 prismatic 分支被删除但类型判断没扩大，它可能完全不运动；若 prismatic 被并入旋转条件，则可能出现 q 改变而 xyz 不变。检查时同时断言 translation 和 rotation，避免只发现其中一半症状。

### C. 四元数输出错配

正确映射：

```cpp
{"x",Json::number(q[0])},
{"y",Json::number(q[1])},
{"z",Json::number(q[2])},
{"w",Json::number(q[3])}
```

**字段在 JSON 中的排列顺序不是考点，字段与数组下标的对应才是。** 将完整的 `{"x",q[0]}` 和 `{"w",q[3]}` 两项交换书写位置仍然正确；把 x 的值改为 q[3] 才改变语义。

同样要检查 `pose_matrix` 和 `rotation_product` 的解构顺序。内部都是 `(x,y,z,w)`，不是 `(w,x,y,z)`。

## 2. 四元数错配：为什么普通单轴测试可能漏掉？

| 测试选值 | 能检查什么 | 可能漏掉什么 |
|---|---|---|
| Q=(0,0,0,1) | 单位姿态、部分 w 错位 | x/y/z 之间任意交换仍都是 0 |
| 绕 Z π/2，Q=(0,0,√.5,√.5) | 旋转方向、部分轴错配 | **z 与 w 相等，交换 z/w 仍不变**；x/y 交换也不可见 |
| 绕 Z π/3，Q=(0,0,.5,√3/2) | z/w 错配、半角错误 | x/y 仍都为 0，不能穷尽所有错配 |
| Q=(1,-2,3,4)/√30 | 所有分量非零且互不相同，适合识别分量排列 | 仍须允许整体 Q→−Q 的等价表示 |

**专查输出映射的有效关节输入：** origin=I，continuous，axis=(1,-2,3)，θ=`2*atan2(sqrt(14),4)`。根据轴角公式，其预期四元数恰为 `(1,-2,3,4)/√30`，无需依赖被测函数生成 expected。

它对应的旋转矩阵可手算为：

```text
R = [  2/15   -14/15   -1/3 ]
    [  2/3      1/3    -2/3 ]
    [ 11/15   -2/15     2/3 ]
```

对 `/tf` 的输出 Q 独立转换成矩阵，再与此 R 比较；同时检查单位长度。只查 `qx²+qy²+qz²+qw²=1` 无法检出分量排列，因为排列通常不改变模长。

**单独调用 pose_matrix 检查 Q→矩阵，不能验证 joint_configuration_tf 的 JSON 输出映射。要测错配，必须读取最终 rotation 字段。**

## 3. 最终“症状 → 检查点”表

| 看到的现象 | 优先检查 |
|---|---|
| fixed 或零位移时 translation 就错，像被旋转过 | xyz 初始化后是否多了 `R₀*p₀`、origin 的 Trans/Rot 反序 |
| 只有 prismatic 不移动 | 独立 else-if 是否被删除；type 拼写或条件是否被改 |
| prismatic 改变姿态而不移动 | 是否错误进入 axis_rotation 分支 |
| 平移长度对但方向错 | 是否漏 origin 旋转，或 axis 分量/矩阵索引错 |
| 平移少了固定偏移 | `xyz` 是否清零，`+=` 是否改成 `=` |
| 平移成了原来的 1/2、1/√n 等 | 平移轴是否误归一化 |
| 纯转动时 xyz 随 θ 变化 | origin 与 motion 是否反序、是否误把原点绕运动轴旋转 |
| 多种类型的 rotation 都错，但 translation 大致对 | JSON q[0..3] 映射、Q 的分量解构、RPY 转换 |
| 只有安装旋转与关节旋转同时非零才错 | rotation_product 实参次序；必须用不同轴隔离 |
| 角度像变成双倍 | sin/cos 是否漏 `/2` |
| 角度方向反了 | sin 正负、axis 正负、矩阵是否转置；用 ±π/2，不只测 ±π |
| 极大/极小轴产生 NaN 或错误单位阵 | axis_rotation 的 scale、norm、除法与零轴判断 |
| 局部 TF 数值已对，world 才错 | 再看 RWSP 的 `multiply(world,edge.local)`，不要仅凭题目趋势认定一定是本文件 |

报错只有 `-0.2878 != 0.2878` 时，先定位字段和 joint 名称：translation 的符号错与四元数分量的符号错含义不同；Q 整体反号本身不代表姿态错。

## 4. 最少准备六个小测试

| 编号 | 固定输入 | 必查结果 | 主要目标 |
|---|---|---|---|
| T1 | fixed，xyz=(1,2,3)，yaw=π/2 | 平移仍 `(1,2,3)`，旋转为 Rz(π/2) | origin 平移被旋转 |
| T2 | prismatic，origin=I，axis=+X，d=.3 | 平移 `(.3,0,0)`，旋转 I | 移动分支删除或混成转动 |
| T3 | prismatic，xyz=(1,2,3)，yaw=π/2，axis=(2,0,0)，d=.3 | 平移 `(1,2.6,3)`，旋转仍 Rz(π/2) | 轴长度、运动坐标系、累加 |
| T4 | continuous，origin=I，axis=(1,-2,3)，θ=2 atan2(√14,4) | 输出旋转等于上一节给定 R | 四分量 JSON 错配 |
| T5 | continuous，origin 绕 Z π/2，axis=+X，θ=π/2 | `R=Rz(π/2)*Rx(π/2)`；不是反序 | quaternion_product 次序 |
| T6 | 同一旋转角 .7，axis 分别 `(1,0,0)`、`(1e200,0,0)`、`(1e-200,0,0)` | 姿态相同且结果有限 | 轴归一化和数值稳定性 |

做题时间有限时先 T1、T2、T4，直接对应你描述的三类修改；T3、T5、T6 补邻近变体。

对 T4，不要求输出 Q 的符号与 expected 一样，比较旋转语义。对其他题，也不要把更改 JSON 对象字段顺序或合法的整体四元数反号当作 bug。

## 5. 其余函数只记这些

| 函数 | 正确式子 / 容易被改的符号 |
|---|---|
| identity_matrix | 主对角线 0/5/10/15 为 1，其余 0 |
| pose_matrix | q 顺序 x,y,z,w；矩阵列优先；平移放 12/13/14；底行 3/7/11/15 为 0/0/0/1 |
| multiply | `C[r,c]=ΣA[r,k]B[k,c]`，索引“列乘四＋行”，`+=` 对 k 求和 |
| quaternion_from_rpy | 输入 rpy=XYZ，组合 ZYX；sr/cr 等全部用半角 |
| rotation_product | 左 Q₀，右 Q_motion；内部 b 的 `u,v,t,s` 中 t 不是时间，s 不是 sine |
| axis_rotation | 转轴先稳定缩放再归一，向量部分 sin(θ/2)，标量部分 cos(θ/2) |
| zero_configuration_tf | position 归零、stamp 归零；origin 仍保留，fixed 仍输出 |

一条运动更新应只跨一条 parent→child 边；`joint_configuration_tf` 不在此处累计整棵树。positions 按 joint.name 查，遗漏位置默认为 0，FK 不按 lower/upper 截断。

**最后核对：origin 不乱转；转动改 q，平移改 xyz；旋转单位轴，平移原始轴；输出 XYZW 对 0123。**
