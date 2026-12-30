# joint_sdk

`joint_sdk` 是基于 EncosMotorDriver 的关节控制 SDK，header-only C++17 模板库。
提供 **RJoint**（带位置限位的直连旋转关节）、**ContinuousJoint**（可无限旋转的
直连关节）、**SteeringJoint**（单圈角度接口的舵关节）和 **DoubleCoupleJoint**（双电机关节），统一封装关节控制与状态反馈。

## 目录

- [安装依赖](#安装依赖)
- [构建](#构建)
- [安装](#安装)
- [测试](#测试)
- [软同步发送](#软同步发送)
- [Motor 文件日志](#motor-文件日志)
- [关节保护与告警](#关节保护与告警)
- [关节机械抱闸](#关节机械抱闸)
- [ContinuousJoint 连续关节](#continuousjoint-连续关节)
- [SteeringJoint 舵关节](#steeringjoint-舵关节)
- [JSON 配置创建](#json-配置创建)
- [WASM 绑定](#wasm-绑定)
  - [构建 WASM](#构建-wasm)
  - [运行 WASM 测试](#运行-wasm-测试)
  - [JavaScript API 示例](#javascript-api-示例)
- [依赖](#依赖)
- [目录结构](#目录结构)

## 安装依赖

以下命令以 Ubuntu 24.04 为例。基础构建依赖由 apt 安装；Boost.Preprocessor 和
`couple_joint_solver` 随 Git 子模块获取：

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git ninja-build pkg-config \
  libeigen3-dev \
  libcap-dev libcap2-bin libzstd-dev libspdlog-dev libfmt-dev libsystemd-dev

git clone --recurse-submodules \
  https://git.in.encos.cn/EncosRobotics-Stack/joint_sdk.git
cd joint_sdk
git submodule update --init --recursive
```

原生 joint_sdk 通过 CMake 查找已安装的 `encos_driver >= 4.0.0`。CI 使用驱动 4.5.2。
如果机器上尚未安装，可将同一版本从源码安装到与 joint_sdk 相同的前缀：

```bash
git clone \
  https://git.in.encos.cn/bismarckkk/motor_driver.git "$HOME/src/motor_driver"
git -C "$HOME/src/motor_driver" checkout c266b15aff9e0e818dd236e92779eaf0ce64bd5e
git -C "$HOME/src/motor_driver" submodule update --init --recursive
cmake -S "$HOME/src/motor_driver" -B "$HOME/src/motor_driver/build-install" \
  -DENCOS_ENABLE_INSTALL=ON \
  -DCMAKE_INSTALL_PREFIX="$HOME/.local"
cmake --build "$HOME/src/motor_driver/build-install" -j
cmake --install "$HOME/src/motor_driver/build-install"
```

如需构建 C++ 测试和执行代码检查，再安装：

```bash
sudo apt install -y libgtest-dev clang-format clang-tidy
```

## 构建

```bash
git submodule update --init --recursive
cmake -B build \
  -DJOINT_SDK_BUILD_TESTS=ON \
  -DCMAKE_PREFIX_PATH="$HOME/.local"
cmake --build build
```

## 安装

基础关节接口作为公共头文件安装：

```bash
cmake -B build-install \
  -DCMAKE_INSTALL_PREFIX="$HOME/.local" \
  -DCMAKE_PREFIX_PATH="$HOME/.local"
cmake --build build-install -j
cmake --install build-install
```

安装后的 CMake 包提供基础关节接口：

```cmake
find_package(joint_sdk CONFIG REQUIRED)
target_link_libraries(my_target PRIVATE joint_sdk::joint_sdk)
```

## 测试

```bash
./build/joint_sdk_tests
# 或
cd build && ctest
```

## 查询已登记的适配器（C++）

`GetAdapter()` 沿用 `motorParams.adapterId` 的规则。字符串按名称查询，整数按首次登记
顺序查询，从 0 开始。例如 `GetAdapter("0")` 查找名为 `"0"` 的适配器，`GetAdapter(0)`
查找第一个适配器。未登记或越界时返回 `nullptr`，不会调用 `MakeAdapter()` 或更新配置。

```cpp
encos::DefaultJointManager manager;
manager.CreateAdapter("Ethercat", "eth0");
if (auto* adapter = manager.GetAdapter("eth0")) {
    auto* bus = adapter->GetBus(0, 0);
    // 可通过该 bus 访问 IMU 等设备。
}
const auto adapters = manager.GetAdapterList();
```

`GetAdapterList()` 返回按首次登记顺序排列的 `std::vector<encos::BaseAdapterPtr>` 快照，
包括尚未绑定关节的适配器。同名重复创建不会新增条目。两个接口都只查询当前管理器，
返回的指针由 driver 持有，不能用来延长设备生命周期。请在适配器销毁前停止使用这些指针。

## 软同步发送

`JointManager::SetAdaptersSyncMode(true)` 只对已创建关节实际使用的 bus 启用软同步，
控制消息由 `Commit()` 按 bus 批量提交；传入 `false` 恢复这些 bus 的直接发送。
后续成功创建关节时，新登记的 bus 继承当前设置。同一 adapter 上未使用的 bus，
以及尚未被关节使用的 adapter，均不受影响。接口名称保留以兼容已有调用方。

## Motor 文件日志

原生 C++ 的 `JointManager` 可以统一开启底层 Motor 的状态和控制命令日志：

```cpp
encos::DefaultJointManager manager;
// 创建 Adapter 和关节后：
manager.EnableLog("/tmp/joint-logs");
// ...执行控制与状态读取...
manager.DisableLog();  // 刷新并关闭全部日志
```

单 Adapter Manager 使用 `s<slaveId>b<busId>m<motorId>` 作为文件基础名；多 Adapter
Manager 增加适配器身份前缀：索引引用为 `index:<id>`，名称引用为
`name:<名称字节数>:<名称>`，随后接 `_`。前缀中的非安全字符按 `%HH` 转义，
例如索引 `0` 使用 `index%3A0_`，名称 `"0"` 使用 `name%3A1%3A0_`，避免日志重名。
driver 会为每台 Motor 生成对应的
`_status.csv.zstd` 与 `_command.csv.zstd` 文件。日志启用期间新增的关节电机也会自动记录，
可通过 `manager.IsLogged()` 查询整体状态。Adapter 名中的路径分隔符等非文件名安全字符会
使用 `%HH` 转义。目录还会按关节生成 `<jointName>_command.csv.zstd` 和
`<jointName>_status.csv.zstd`，文件名中的非安全字符按 `%HH` 转义；所有关节的
`WarnProtection`/保护进入事件统一写入 `joint_protection.csv.zstd`。该文件日志能力不适用于 WASM。

## 关节保护与告警

控制期间必须连续调用控制命令，建议控制频率 **≥500 Hz**（周期 ≤2 ms）。
耦合关节的**所有控制模式**（`PVTControl`、`PosControl`、`SpdControl`、`TorControl`、
`CurControl`）都按合帧下发：每个周期应完成主、从两轴各一次调用，第一条调用只缓存该轴
目标，第二条调用把两轴目标一起求解、检查并下发两台电机。同一轴连续调用两次也会完成
批次。合法的首条命令不产生电机命令，也不修改已提交的位置目标或增益；非法输入立即
拒绝并进入保护。反馈刷新与限位、奇异方向保护依赖连续调用，单次调用不能持续执行这些判断。
结束控制时显式调用 `Stop`；停止会取消半帧并清空记住的轴控制量，后续控制从新批次开始。
未完成或被拒绝的候选目标不会留给后续批次。动态模式仍允许实际反馈刷新基准位姿，
该刷新不提交半帧中的任何控制目标。

耦合关节入口要求所有数值有限、增益非负、速度/电流上限非负，`feedback` 为 0–3。
速度目标须满足 `maxSpd`，扭矩目标须满足 `maxTor`；位置模式的关节目标须在两侧内缩
2° 的限位范围内。输入越界抛出 `std::invalid_argument`，不再静默截断；位置模式
`speed=0` 使用该轴最大速度，位置/速度模式 `current=0` 保留底层默认含义。
显式电流上限还须满足各电机对应的 `maxTor / kt` 和电机电流范围。

`JointManager` 创建的所有关节（`RJoint`、`ContinuousJoint`、`SteeringJoint`、耦合主从轴）共用
`manager.GetLogger()` 记录保护日志，包含关节名称、控制模式和原因；数值限幅还记录
请求值和实际值。可用 `manager.SetLogger(logger)` 替换已有及后续关节的保护日志器，
用 `manager.SetLogLevel(encos::LogLevel::Warn)` 设置输出级别。默认日志器在 SDK 内共享。
这类日志与 `EnableLog()` 的电机 CSV 文件日志独立。

保护日志按**进入/退出边沿**输出：限位保持、命令限幅、反馈与求解回退这类条件会在控制
循环中持续成立，因此每个关节的每个错误点各持有一个标志位——条件成立时输出一条
`state=enter` 的 warning，条件解除时输出一条 `state=exit` 的 info，持续期间不再复述，
高频控制循环下也不会淹没其它日志。耦合关节的两条轴、两台电机各自持有独立的标志位，
日志中用 `scope` 字段区分。会抛出异常的一次性故障（非法输入、不支持的操作、逆解失败等）
仍逐次输出 warning，因为异常已经终止了该条控制流。

`RJoint` 的保持指令与正常位控共用限位和跨圈修正。耦合关节由一个保护入口直接计算并下发
保持命令，避免重新进入双轴合帧与死点检测。电机保持目标限制在软件限位
两侧各内缩 2° 的区间；若区间为空或无法保持，则回退 `FullBrake` 并告警。
耦合电机保持目标限幅后会重新验证闭链位姿及两个虚拟关节限位，验证失败时也回退
`FullBrake`。旋转关节控制时缺少反馈的处理见下文。
耦合解算的相对零位电机角度在减去初始角后归一化到 `[-π, π]`，防止跨圈目标。
原始电机反馈用于保持时只限幅、不取模，避免超出 π 后反向跳圈。
连续旋转关节的累计反馈位置不做此归一化。

耦合 `PVTControl` 的第六个参数为枚举类 `encos::PVTControlMode`；省略时使用模式 0。

| 值 | 枚举成员 | 控制方式 |
| --- | --- | --- |
| 0 | `MotorPVT` | 将关节目标及增益映射到双电机，直接下发电机 PVT |
| 1 | `HostTorque` | 上位机计算 `Kp * 位置误差 + Kd * 速度误差 + 前馈扭矩`，验证关节 `maxTor` 后映射并下发电机 `TorControl` |
| 2 | `HostKpMotorKd` | 上位机计算 `Kp * 位置误差 + 前馈扭矩`；电机 `Kp=0`，按完整关节 Kd 阻尼力矩反算目标速度，补偿交叉耦合项后下发电机 PVT |

模式 1、2 通过同一份实际反馈快照计算并映射力矩，计算出的关节总力矩超过 `maxTor`
时拒绝整帧并保护，抛出 `JointException`。映射函数只做数学转换，不再同比缩放双电机输出。
模式 0、2 的电机增益、速度和力矩协议限幅交给底层 `Motor::PVTControl`；饱和时两台
电机独立限幅，不保证保持原来的耦合速度/力矩比例。模式 1 的 `TorControl` 没有相同的
驱动限幅，故在任一电机发送前检查两台电机的输出范围和协议可编码性，越界拒绝整帧。
关节/电机软件限位按实际位置和运动方向保护，实际位姿安全时允许目标超出软件位置限位。
模式 2 的电机 `Kd` 使用 `diag(Jᵀ Kd J)`，并根据实际速度反馈调整目标速度，使电机阻尼
力矩匹配完整关节阻尼力矩，包含交叉耦合项。补偿后的目标速度超出电机协议范围时，
拒绝整帧并保护，抛出 `JointException`。
这里 `J` 满足 `关节速度 = J * 电机速度`。
模式 0、2 将正的映射 `Kd` 下限设为 0.1，再受电机协议范围限制；显式零阻尼仍为零。
同一合帧批次的两轴必须选择相同的上位机模式才生效；模式不一致时回退普通电机 PVT。
`SpdControl`/`TorControl`/`CurControl` 三种动态模式也按批次下发，同一批次的两条调用必须
使用同一种模式；模式不一致或中途切换到 `PVTControl`/`PosControl` 时，挂起的半帧被丢弃，
本次调用作为新批次的第一条处理。
模式 1、2 均需要有效位置和速度反馈；反馈不可用时沿用普通 PVT 回退。

```cpp
roll->PVTControl(kp_roll, kd_roll, pos_roll, spd_roll, tor_roll,
                 encos::PVTControlMode::HostTorque);
pitch->PVTControl(kp_pitch, kd_pitch, pos_pitch, spd_pitch, tor_pitch,
                  encos::PVTControlMode::HostTorque);
```

TypeScript 从包入口导入 `PVTControlMode`，通过 `pvtControl` 第六个参数传入；
导出的 `PVTControlCommand.torqueMode` 类型也同步为该枚举。
这是接口变更：旧 `false` 迁移为 `MotorPVT`（0），旧 `true` 迁移为 `HostKpMotorKd`（2），
不能把旧 `true` 转成数值 1；WASM C ABI 的整型参数也按新的 0/1/2 语义解释。
本次调整将原模式 3 的完整耦合阻尼实现迁移至 `HostKpMotorKd`（2），删除原模式 2 的
对角近似控制路径以及模式 4、5。原先使用模式 2 的调用自动采用新行为；原模式 3 调用需
改为 `HostKpMotorKd` / 2。数值 3、4、5 和其他非法枚举值均被拒绝，不提供旧名称别名。
`RJoint` 和 `SteeringJoint` 的三种合法模式均沿用电机 PVT；`ContinuousJoint` 仍不支持 PVT。

耦合 `PosControl` 合帧保存两轴的位置、速度及电流约束：按整批位移和两轴速度上限计算共同
运动时间，再映射电机速度；两个电机分别采用两次调用中较小的电流上限。
由于电机接收的是独立速度上限，SDK 还按目标位姿的速度映射限制两轴最坏组合速度，
实际下发速度可能比共同运动时间计算值更低。

C++ 从轴控制统一通过从轴的 `BaseJoint`/`SlaveJoint` 接口调用；原先供代理使用的
`MasterJoint::*ForSlave` 转发接口已移除。

耦合 `SpdControl`/`TorControl` 合帧后在最后有效位姿一次性执行双轴逆速度和逆力矩映射，
两轴动态量同时保留（不会出现后一次调用覆盖前一次轴分量的情况）；`CurControl` 按当前传动
关系把两轴电流换算为被控轴扭矩，验证各轴 `maxTor` 后按力矩比对双电机做电流分配。
这些模式不再同比缩放电机输出：下发前验证完整输出的有限值、电机范围与协议可编码性，
超出范围抛出 `JointException` 并进入保护。两次调用的电机电流上限取较小值，`feedback` 取第二条调用。
未在本批次命令过的轴沿用该轴上次命令值（从未命令过则为 0），`Stop` 以及保护拦截
（位姿不可执行或朝奇异区运动）会清空这些动态缓存。关节级越限将该轴命令置零，另一轴
仍参与映射；朝奇异区运动则整帧进入位置保持，电机级越限将两台电机命令一起置零。

关节层不提供电机零点重置接口，控制与反馈均使用电机已有坐标系。

## 关节机械抱闸

普通旋转关节、连续关节、舵关节及双电机主从关节提供以下接口。

| C++ | JavaScript | 含义 |
| --- | --- | --- |
| `HasBrake()` | `hasBrake(): boolean` | 查询是否带机械抱闸；双电机必须两台都支持 |
| `Brake(bool enabled)` | `brake(enabled: boolean): Promise<boolean>` | 控制整个关节抱闸：`true` 抱紧，`false` 释放 |
| `GetBrakeStatus()` | `getBrakeStatus(): Promise<boolean>` | 查询当前是否抱紧，并补齐双电机不一致的抱闸状态 |

启动、释放和状态查询内部都会先调用 `HasBrake()`，调用方不必手动预检。不支持时输出包含关节名称的
“The current joint does not use brake-equipped motors”告警，返回 `false`，不发送抱闸或状态查询命令。

普通关节启动与释放直接使用驱动 `Motor::Brake()` 的结果。耦合关节抱闸按两次调用合帧：
首条调用只缓存并返回 `true`（表示已接受，尚未执行），第二条调用按最后一次的 `enabled` 值分别操作两台电机；
主、从各调用一次或同一轴连续调用两次均可完成一批。抱闸与运动控制独立合帧，互不打断，
支持“轴1位置、轴1抱闸、轴2位置、轴2抱闸”的交错调用。抱闸半帧挂起后，
其他控制调用超过两帧（每帧两次调用，即第五次调用）时取消抱闸半帧；跨控制模式累计计数。
显式 `Stop` 也会取消抱闸半帧。完成合帧时，
只有两台都返回成功才返回 `true`，第一台返回失败也会继续调用第二台，不执行回滚或额外状态复核。
这是一次关节调用内的双电机操作，不保证两台电机在同一物理时刻动作。

状态查询将驱动协议值 `0` 转为抱紧、`1` 转为释放。两台都释放时返回 `false`，任一台抱紧时返回 `true`；
如果仅一台抱紧，会对另一台调用 `Brake(true)`。补抱闸返回失败时告警，但查询仍返回 `true`。
查询可能阻塞并发送补抱闸命令。通信异常沿用驱动行为，通过 C++ 异常或 JS Promise rejection 传递。

抱闸能力以驱动 `Motor::HasBrake()` 为准；当前驱动型号表的 `brake` 均为 `false`，实际型号启用需由驱动补齐标记。
硬件带抱闸也不代表固件支持控制：驱动对于不支持抱闸命令的固件会直接返回失败。
机械抱闸与 `Stop(MotorStopMode::FullBrake)` 的电气制动是不同操作。

普通关节调用示例：

```cpp
auto joint = manager.GetJoint("joint1");
const bool supported = joint->HasBrake();
const bool engaged = joint->Brake(true);
const bool brake_status = joint->GetBrakeStatus();
const bool released = joint->Brake(false);
```

```typescript
const supported = joint.hasBrake()
const engaged = await joint.brake(true)
const brakeStatus = await joint.getBrakeStatus()
const released = await joint.brake(false)
```

耦合关节需完成两次调用，例如：

```cpp
master->Brake(true);  // 首条仅缓存
const bool engaged = slave->Brake(true);  // 合帧后控制两台电机
```

## RJoint 上电跨圈恢复

当 `limit.max - limit.min < 2π` 时，`RJoint` 用首个有效电机位置确定整圈偏移。
例如关节限位为 [0°, 270°]，上电反馈 −120° 时，关节状态为 240°。
此时调用 `PosControl` 指定 250°，电机收到的目标为 −110°。SDK 接口使用弧度。

`GetStatus`、状态回调、关节日志和限位保护使用恢复后的位置。
`GetMotorPosition` 仍返回电机原始位置。位置与 PVT 控制在下发前会扣除同一偏移。
显式调用 `GetMotorPosition`、`GetReversedPosition` 或 `PosAsOffset` 仍可能同步读电机参数。

偏移在本次关节实例的生命周期内固定，运行中跨过 ±π 或调用 `SetLimit` 都不会重新选圈。
电机单独重新上电后需重建关节实例。详见[配置说明](doc/control-config.md#rjoint)。

### RJoint 位置反馈丢失保护

每次 PVT、位置、速度、电流或扭矩控制只读取一次驱动状态缓存（`GetStatus(0)`），
不扣减生命周期，也不发起同步参数查询。要检测断流，需让驱动缓存能过期，例如配置电机
状态超时，或设置有限生命周期并在状态采集时扣减。仍有效的旧缓存不会触发此保护。

- 缓存为空或位置非有限时，丢弃本次目标，用最后有效实测位置发送限位内的保持指令。
  从未取得有效位置时发送 `FullBrake`。两种保护均请求类型 1 反馈，不等待回包。
- 每个关节独立计数，五种控制共用计数。首次缺失开始保护，随后 10 次控制仍缺失时
  （连续第 11 次），先下发保护指令，再抛出 `JointException`，错误码为
  `JointError::kPositionFeedbackTimeout`。同步总线上的保持指令仍需 `Commit()` 才会发送。
- 持续缺失时每次控制仍会保护并抛异常。首次读到有效反馈的控制调用清零计数，直接执行
  当次目标。保持、制动和超时均通过关节保护日志记录进入与退出。

## ContinuousJoint 连续关节

`ContinuousJoint` 直接继承 `BaseJoint`，配置中不包含 `limit`，不会执行任何位置限位保护。
它支持速度、电流、扭矩和停止控制，并保留最大速度、最大电流与最大扭矩的幅值限制；
`PosControl`、`PVTControl`、`SetLimit` 以及限位/校准相关接口会抛出
`kContinuousJointUnsupportedOperation`。

连续关节会使用 `Motor::GetProperties().position` 的跨度展开反馈位置。当编码器反馈从上限
跳到下限或反向跳变时，`GetStatus()` 与状态回调返回的 `pos` 会保持连续，位置累计从首个有效反馈开始。

```cpp
encos::ContinuousJoint::Config config{};
config.motorParams = motor_params;
config.maxSpd = 2.0f;
config.maxTor = 3.0f;
config.reverse = false;
auto joint = manager.AddJoint<encos::ContinuousJoint>("wheel", config);
```

也可以通过默认 Manager 的 JSON `AddJoint` 创建，`type` 使用 `"ContinuousJoint"`，
`config` 字段与上例一致且无需 `limit`。

> `RJoint`、`ContinuousJoint`、双电机关节以及 Manager 的 `GetStatus(autoSend=true)`
> 都可能在缓存缺失时发送零目标 PVT 反馈命令。关节运动过程中不得启用 `autoSend`，
> 否则可能改变当前运动状态。

## SteeringJoint 舵关节

`SteeringJoint` 用单圈角度控制可连续旋转的电机。位置目标接受 [−π, π] rad，
`GetStatus().pos` 和回调输出 [−π, π) rad。SDK 从最新的电机实测位置选取最近的等效目标，
保留原始圈数。例如从 π − 0.0001 到 −π，连续目标为 π，正向位移 0.0001 rad。
两个端点表示同一方向，恰差半圈时取关节负方向。超范围的有限目标抛出 `std::invalid_argument`。

| 调用 | 实际指令与回报 |
|---|---|
| `PVTControl` 模式 0、1、2 | 统一下发电机 MIT，固定类型 1，保留实测速度和双路温度 |
| `PosControl` | 下发最近的连续位置目标，固定类型 2 |
| `SpdControl`、`CurControl`、`TorControl`、`Stop` | 下发对应指令，固定类型 2 |

电机的类型 2 位置回报须保留多圈坐标。SDK 覆盖调用方指定的反馈编号。类型 2 提供位置、
电流、单路温度和错误码，扭矩由电流和 kt 换算。速度和独立 MOS 温度均为 `NaN`。
上层若要求每个字段都是有限值，需考虑这一限制。

仅 MIT 路径使用 `Motor::GetProperties().position` 做软件限位。目标按电机量程限幅，
实际位置进入边界 2° 内时，向外的位置、速度或前馈力矩会触发原圈位置保持。
已在量程外时也使用普通位置控制保持原位，可用 `PosControl` 逐步回到量程内。
保持指令使用类型 2。同步模式下位置保持随 `Commit()` 发送，制动指令由驱动立即发送。
MIT 编码精度取决于量程，实际位移可能受量化影响。

调用位置或 MIT 控制前先取得有效位置。缺少位置时这两种控制会请求全制动。
仅在允许发送零电流指令的初始化阶段使用 `GetStatus(true)`，缓存缺失时它会请求类型 2 回报，
本次仍返回空。舵关节支持机械抱闸，`SetLimit` 和 `PosAsOffset` 抛出
`kSteeringJointUnsupportedOperation`。

## JSON 配置创建

从 1.6.4 起，子电机可在 `motorParams` 中分开填写物理 `motorId` 与 `subId`（1–7），
例如 `"motorId": 101, "subId": 7`。子电机需要 Encos Driver 4.3.0 及以上。
省略 `subId` 或设为 0 时，普通电机和已有打包地址仍按原配置解析。

完整字段说明与离线校验方法见 [control.json 配置文档](doc/control-config.md)。

`JointManager<JointTypes...>` 提供一个接收 JSON 的构造函数：先按 `adapters` 数组创建
适配器，再按 `joints` 数组创建关节，两个数组都按给定顺序处理。默认构造保持不变。

```cpp
const nlohmann::json config = {
    {"adapters", {{{"type", "EthercatIGH"}, {"name", "0"}}}},
    {"joints",
     {{{"name", "left_shoulder_pitch_joint"},
       {"type", "RJoint"},
       {"config",
        {{"reverse", true},
         {"motorParams",
          // 整数按建立顺序索引引用适配器；字符串则按适配器名称引用
          {{"adapterId", 0},
           {"busId", 65536},
           {"motorId", 1},
           {"initParam", {{"model", "EC_A4310_P2"}}}}},
         {"limit", {{"min", -1.57}, {"max", 2.57}}},
         {"maxSpd", 9.33},
         {"maxTor", 36}}}}}},
};

encos::DefaultJointManager manager(config);  // 适配器与关节一次性建立
```

- `adapters` 与 `joints` 均可缺省；出现但类型不是数组时抛 `std::invalid_argument`。
- `motorParams.adapterId` 的**取值类型决定引用方式**：整数按适配器建立顺序索引解析，
  字符串按适配器 `name` 解析，不做跨索引回退。索引从 `0` 开始，只统计实际创建的适配器
  （同名重复创建不新增索引）。所以上例的 `0` 与 `"0"`（假如同名适配器存在）会指向不同
  的适配器；同一台物理电机的多处配置应使用同一种引用形式。
- 单个适配器/关节的失败语义与 `CreateAdapter()`、`AddJoint(json)` 一致，异常直接向上传播。

## WASM 绑定

`joint_sdk` 提供 Emscripten WASM 构建，并附带 TypeScript 包 `@encos/joint-sdk`，
可在 Node.js 和浏览器中使用。

### 构建 WASM

脚本会自动 `source "$HOME/emsdk/emsdk_env.sh"`，并通过 CMake 获取驱动 4.5.2：

```bash
./scripts/build-wasm.sh
```

产物位于 `build-wasm/`：

- `JointSDKWasm.js`
- `JointSDKWasm.wasm`

### 运行 WASM 测试

```bash
./scripts/test-wasm.sh
```

该脚本会依次完成 WASM 构建、TypeScript 包构建、Node（Vitest）测试和浏览器（Playwright）测试。

也可以手动运行：

```bash
cd npm
pnpm install
pnpm run build
pnpm run test:unit
pnpm run test:browser   # 需要先启动 dev server
```

### JavaScript API 示例

```typescript
import { createJointRuntime, MotorStopMode } from '@encos/joint-sdk'

const runtime = await createJointRuntime()
console.log(runtime.version())

const manager = runtime.createJointManager({
  adapterType: 'Fake',
  adapterName: 'fake_adapter',
})

// 也可以先建空 manager，再按 JSON 配置创建适配器
// const manager = runtime.createJointManager({})
// await manager.createAdapter({ type: 'Fake', name: 'fake_adapter' })

const joint = await manager.addJoint({
  type: 'RJoint',
  name: 'joint_0',
  config: {
    motorParams: {
      adapterId: 'fake_adapter',
      // slaveId 与 busId 合成底层总线索引 slaveId << 16 | busId，slaveId 缺省为 0
      slaveId: 0,
      busId: 0,
      motorId: 1,
      // 逐电机启用 CAN FD；缺省 false，全局开关被显式调用后以全局开关为准
      canfd: false,
      initParam: { model: 'EC_A4310_P2' },
    },
    limit: { min: -1, max: 1 },
    maxSpd: 2,
    maxTor: 3,
    reverse: false,
  },
})

// Fake 适配器在初始化时自动应答。真机需在运动前确认已收到有效反馈。
joint.getStatus({ autoSend: true, lifeCycleDeduction: 0 })
await joint.posControl(0.25, 1, 2, 1)
const status = joint.getStatus()
console.log(status)

const command = manager.fake?.getLastCommand()
console.log(command)

await joint.stop(MotorStopMode.FullBrake)
manager.dispose()
runtime.dispose()
```

### Fake 调试工具

在 `adapterType: 'Fake'` 下，可通过 `manager.fake` 注入反馈、读取电机快照与解码命令记录：

```typescript
import { createJointRuntime, FakeCommandKind } from '@encos/joint-sdk'

const runtime = await createJointRuntime()
const manager = runtime.createJointManager({ adapterType: 'Fake', adapterName: 'fake' })

// 注入电机反馈
manager.fake!.injectFeedback(1, 1, {
  position: 0.5,
  speed: 0.1,
  current: 0.2,
  motorTemperature: 30,
  mosTemperature: 40,
})

// 读取最近的命令
const command = manager.fake!.getLastCommand()
console.log(command?.kind === FakeCommandKind.PosControl)

manager.dispose()
runtime.dispose()
```

## 依赖

- C++17
- encos_driver >= 4.0.0（原生构建必须预先安装；4.0.0 起电机头文件位于 `device/motor/`）
- nlohmann/json（使用 motor_driver 随包提供的 `external/json.hpp`，避免与系统版本混用导致 ABI 不一致）
- Boost.Preprocessor（`external/boost_preprocessor/` 子模块）
- couple_joint_solver（`external/couple_joint_solver/` 子模块）
- GoogleTest、clang-format、clang-tidy（仅测试和代码检查需要）

WASM 构建额外依赖：

- Emscripten SDK
- Node.js 20+
- pnpm

## 目录结构

```
include/          # C++ 头文件
src/wasm/         # Emscripten WASM 运行时与 C API
npm/              # TypeScript 包 @encos/joint-sdk
scripts/          # 构建/测试脚本
tests/            # 测试代码
  wasm-node/      # Node.js WASM 测试
  wasm-browser/   # 浏览器 WASM 测试
.gitea/workflows/ # Gitea CI 工作流
```

## 许可证与发布

项目自有源码采用 [MIT License](LICENSE)，第三方子模块和依赖保留原许可证。
DEB 包包含完整 LICENSE 和 Debian copyright；npm 包声明 `license: MIT` 并包含完整 LICENSE。
GitHub 发布入口为 `scripts/publish-github-release.sh`，配置模板为 `scripts/.env.example`。

### Linux 跨发行版软件包

原生 CI 沿用 motor_driver 的 glibc 2.28 基线：分别为 amd64、arm64 构建一次，
生成 `jointsdk_<版本>_linux-glibc2.28_<架构>.deb/.rpm/.tar.gz`。同一候选包通过
SHA-256 校验后，在 Ubuntu 22.04/24.04、AlmaLinux 8/9 上进行安装、CMake
消费方编译、Fake 适配器运行和卸载检查；TGZ 还会在临时路径验证重定位。
stable 分支版本变更且整个矩阵通过后，CI 将 SDK 原件和分架构校验清单保存到 Gitea
通用包 `jointsdk-linux/<版本>`，并将 DEB/RPM 上传到软件包仓库。功能分支只生成 CI artifacts。
GitHub 发布从通用仓库下载对应版本，校验两种架构的包后上传六个 Linux 软件包和一份
`SHA256SUMS`。早于通用包上传的版本可用 `--main-sha1 <提交> --native-run-id <运行 ID>`
从仍保留产物的 stable 原生 CI 运行中发布。工作流手动触发对应的输入为 `main_sha1` 和
`native_run_id`。运行必须与所选源码提交一致，并已通过原生测试和发布 job。

二进制兼容要求是 glibc >= 2.28、libstdc++ >= GCC 8，支持 x86_64/aarch64；
不承诺 musl（如原生 Alpine）、glibc < 2.28 或未测试架构。其他满足基线的发行版
可使用通用 TGZ，或在目标系统从源码构建。构建消费方还需要 CMake >= 3.20、
C++17 编译器、Eigen >= 3.3.4（Debian 的 `libeigen3-dev` / RPM 的 `eigen3-devel`）。
包依赖独立的 `libencosdriver >= 4.0.0`；CI artifact 同时提供本次构建使用的驱动包，
安装 DEB/RPM 时应将两个包一起安装。TGZ 应将两个归档中的 `usr` 内容解压到同一前缀，
并通过 `CMAKE_PREFIX_PATH`、`LD_LIBRARY_PATH=<前缀>/lib` 和
`ENCOS_PLUGIN_PATH=<前缀>/lib/encosPlugins` 指定位置。使用驱动 4.5.2 的 TGZ 时，
在目标系统安装 systemd 和 polkit 运行依赖（Ubuntu 的 `libsystemd0` / `polkitd`，
AlmaLinux 的 `systemd-libs` / `polkit`）。

本地发行版打包（自动检测可用的 dpkg-deb / rpmbuild，始终支持 TGZ）：

```bash
cmake -S . -B build-package -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr
cmake --build build-package -j2
(cd build-package && cpack)  # 也可显式 cpack -G DEB 或 cpack -G RPM
```

跨发行版发布构建必须使用 CI 中固定的 `jointsdk-ci-portable-glibc2.28` 镜像。进入镜像后，
如果 `pkg-config --exists libsystemd` 未通过，先执行 `dnf install -y systemd-devel`。
初始化两个仓库的子模块后执行 `bash scripts/portable/build.sh "$PWD/build-portable" /path/to/motor_driver`。
脚本会检查 glibc 版本、审计 ELF 的 GLIBC/GLIBCXX/CXXABI 符号要求，并保存审计报告与校验和。

CI 镜像使用 `jointsdk-ci-<variant>-20261104-v1-<arch>`，基础镜像摘要记录在
`scripts/ci/images/bases.json`，已发布镜像摘要记录在 `scripts/ci/images/release-20261104-v1.json`，
workflow 同时固定镜像版本和 digest。Eigen 和 Node 依赖预装在镜像中。原生 CI 按需补装驱动的
systemd 开发依赖，包测试按需补装 systemd 和 polkit 运行依赖，再安装本轮生成的 SDK 和驱动候选包。
Ubuntu 24.04 amd64 镜像同时预装 WASM 的锁定 Node 依赖及 Chromium；锁文件变化时，
CI 会要求先构建新版本镜像，而不是临时联网安装。

```bash
# 在本机构建并推送镜像；省略 --push 则加载到本机 Docker。
# VARIANT: portable-glibc2.28、22.04、24.04、almalinux-8、almalinux-9
# ARCH: amd64、arm64；BUILDER 可选择支持该架构的本地 BuildKit builder。
BUILDER=persistent bash scripts/ci/images/build.sh portable-glibc2.28 amd64 --push
```

更新依赖时更改 `RELEASE` 镜像版本，构建所需架构镜像，并同步 workflow 中的镜像版本及 digest。

安装的 SDK 头文件统一位于 `<prefix>/include/jointsdk/`，其中包含
`boost/preprocessor/` 和 `couple_joint/`，不会写入系统的 `include/boost/`。
使用 `joint_sdk::joint_sdk` 的 CMake 消费者无需修改现有 `#include "JointManager.h"`；
手工设置编译参数时，需将 include 路径调整为 `include/jointsdk`，求解器头文件路径为
`include/jointsdk/couple_joint`。这隔离了安装文件，不隔离同一编译单元中的 Boost 宏。
通过 DEB/RPM 升级时由包管理器清理旧包路径；以前通过 `cmake --install` 手工安装的版本，
应依据旧的 `install_manifest.txt` 核对文件归属后清理，不能直接删除系统 Boost 目录。
