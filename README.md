# DualBoard

模块实现、控制帧、裁判分片编解码和哨兵决策协议均位于 `DualBoard.hpp`。其他模块通过 `#include "DualBoard.hpp"` 使用共享类型；主机协议测试位于 `tests/`。

`DualBoard` 是面向 RoboMaster 双主控的定频 CAN 业务帧模块。它保留 LibXR Topic 作为模块边界：上层模块通过 `control_state` 接入云台控制结果，底盘侧发布 `chassis_cmd`，并使用 `yawmotor_angle`、`pitchmotor_angle`、`launcher_ref` 和 `dualboard_chassis_mode`，但板间物理传输不再转发完整 Topic packet，而是使用固定 8 字节 Classic CAN 帧。

## 遥控在线状态与命令时效

云台端仅从 `control_state` 的 `rc_online` 接收 CMD 仲裁后的遥控在线结论，不订阅 CMD 上下线事件。收到离线快照时立即清零本地命令、复位折展联锁并发布 RELAX；恢复后的首份在线快照直接参与选择。构造参数中的 `CMD*` 保留以维持现有装配接口，模块不保存或订阅该指针。

本地快照超过 `offline_timeout_ms` 未更新时输出 RELAX。该时间戳由每次 CMD 快照更新，包括 AI 提交，表示 CMD 发布是否停止，不表示接收机帧年龄。前馈仍在超过 30 ms 未更新时撤销。遥控输入源、视觉和导航各自负责已有的输入超时；对端链路及反馈时效保持独立。

## 角色

- `DualBoard<DualBoardRole::GIMBAL, Omni>`：云台板，发送运动控制帧，接收底盘板裁判帧，完整重组后发布本地 `sentry_ref`。
- `DualBoard<DualBoardRole::CHASSIS, Omni>`：底盘板，接收运动控制帧；监听底盘本地 `sentry_ref`，通过固定 CAN2 业务帧发送给云台板。

角色专用 Topic、缓存和协议状态由编译期选择的 `GimbalState` / `ChassisState` 保存。五个决策发送队列和裁判重组缓冲仅在云台角色构造。链路超时和总线故障检查由 2 ms 协议线程统一执行。

默认 CAN ID 沿用参考工程方向习惯：

- 云台板：`tx_id = 0x312`，`rx_id = 0x311`
- 底盘板：`tx_id = 0x311`，`rx_id = 0x312`

云台到 底盘 的 ID 分配：

| CAN ID | 周期 | DLC | 内容 |
|---|---:|---:|---|
| `tx_id + 0x00` | 10 ms | 8 | `CMD::ChassisCMD` 的 `vx/vy/wz/self_define` 和底盘模式 |
| `tx_id + 0x10` | 10 ms | 8 | 云台 yaw/pitch 机械角，`int16` 定点编码 |
| `tx_id + 0x1f` | 按需 | 8 | Sentry decision；云台板每条 pending decision 至少成功发送 5 次 |

运动控制帧前三个 int16 为 `vx/vy/wz`，第 6 字节为自定义模式，第 7 字节低四位为底盘模式，高四位保留且必须为零。NAVIGATION（4）和 NAVIGATION_ROTOR（6）使用 ×1000 编码（m/s、m/s、rad/s），范围 ±32.767；其他模式使用归一化 ×32767 编码，范围 ±1。NAVIGATION_ROTOR 的偏航由底盘自旋逻辑生成。复合 `ChassisCMD` 的动力学前馈通过独立力 CAN 帧传输；接收端合并回 `chassis_cmd`，运动和力分别按 100ms、30ms 保鲜。运动帧不会刷新力的到达时间，单独力帧也不会恢复失联运动状态。此版本更改控制帧语义，两块板须配套更新。

底盘到云台的 ID 分配：

| CAN ID | 周期 | DLC | 内容 |
|---|---:|---:|---|
| `tx_id + 0x00` | 20 ms | 8 | 发射模块使用的热量上限、冷却、当前热量、弹速和机器人等级 |
| `tx_id + 0x10` | 10 ms | 8 | `chassis_gyro.z()`，按 900 LSB/(rad/s) 定点编码，含有效标志 |
| `tx_id + 0x1a` | 4 ms | 8 | `ChassisVelocityFrame`：Omni 轮速正解算的车体系 `vx/vy/wz`（×1000），8 位序号，标志位（有效、四轮在线、模式） |

`0x32B`（`0x311 + 0x1a`）位于裁判位置分片 `0x325-0x32A` 与电容 `0x32F` 之间。
云台侧解码后补上扩展序号、收帧 µs 时间戳和最近一次底盘陀螺 z，以
`Pldx::DualBoardControl::ChassisFeedback`（26 B）发布到 `chassis_feedback` topic，
由 `navigation_tx` 经导航 CDC 送往主机（ros2_libxr 镜像结构为 `wire::ChassisFeedback`）。
超过 100 ms 未收到该帧时发布一次无效反馈。底盘采样超过 10 ms 未更新时帧内有效位清零。
测试：`tests/chassis_velocity_frame_test.cpp`（编解码、序号扩展、主机镜像布局）。

云台侧 decision 帧使用 `tx_id + 0x1f`（默认落在 `0x331`），避开底盘已有的
`0x327` 裁判帧。帧为 `SentryDecisionFrame`：版本、序列号、
有效位、状态、购弹增量、远程购弹次数和复活标志均固定在一个 Classic CAN 帧内。

裁判系统使用 2027 布局 v2，底盘发送基址为 `0x311`：

| CAN ID | 内容 |
|---|---|
| `0x313` | 比赛状态 |
| `0x318-0x31A` | 机器人性能体系，17 字节 |
| `0x31B-0x31C` | 功率和热量，14 字节 |
| `0x31D` | Buff，7 字节；没有旧版能量比例位 |
| `0x31F-0x320` | 允许发弹量，8 字节 |
| `0x314` | RFID，6 字节，第二状态字为 16 位 |
| `0x324` | 命中，7 字节，含序号和有符号坐标 |
| `0x325-0x32A` | 地面机器人位置，40 字节 |
| `0x32B` | 底盘速度反馈 |
| `0x32E` | 裁判链路、来源有效位和布局版本 |
| `0x32F` | 超级电容状态 |
| `0x330` | 底盘 AHRS yaw |
| `0x332-0x333` | 哨兵自主决策反馈，14 字节 |
| `0x334-0x335` | 两个场地事件状态字，8 字节 |
| `0x336-0x339` | 血量和双方累计控制度，24 字节；前哨按 R/B 固定颜色 |

多帧业务每帧携带 1 字节序号和 7 字节数据，片数由负载类型推导。
只有完整匹配组才更新 Topic；混合序号会重置，内容冲突的重复片会使组失效，
超过 20 ms 的未完成组会过期，时间差支持 32 位时钟回绕。
发送失败保留重发意图，每次协议维护最多发送一组裁判负载，并轮转来源，
让控制和运动周期帧先运行。

链路状态帧 byte 6 为布局版本 `2`，byte 7 保留。云台收到匹配版本前不发布
有效裁判来源；旧版本或版本不匹配会清除有效性，并通过日志和
`IsRefereeLayoutCompatible()` 报告。离线会清除组装状态，恢复后只恢复新收到的来源。
旧场地事件地址现用于 RFID，旧血量地址不再接收；布局版本阻止旧帧被当作新数据。原 RFID `0x323` 与云台既有电容使用指令冲突，因此本次一并迁到 `0x314`，保留所有控制 ID。`HasUniqueCanIds()` 对两向实际仲裁 ID（含 `0x32B` 速度、`0x32C` 前馈）检查不重叠，构造器也检查实际配置基址。两个 MC02 必须配套升级；回退时两板及导航上位机一同回退。

## 构造参数

```yaml
- id: dual_board
  name: DualBoard
  template_args:
    ROLE: DualBoardRole::GIMBAL
    ChassisType: Omni
  constructor_args:
    can_bus_name: can2
    tx_id: 0x312
    rx_id: 0x311
    rx_buffer_size: 256
    offline_timeout_ms: 100
    chassis: '@nullptr'
    mode_topic_name: dualboard_chassis_mode
    cmd: '@&cmd'
    sentry_buy_bullet_num_topic_name: sentry_buy_bullet_num
    sentry_remote_buy_bullet_times_topic_name: sentry_remote_buy_bullet_times
    sentry_remote_buy_hp_times_topic_name: sentry_remote_buy_hp_times
    sentry_buy_resurrection_topic_name: sentry_buy_resurrection
    sentry_state_topic_name: sentry_state
```

底盘板需要把 `ROLE` 改为 `DualBoardRole::CHASSIS`，CAN ID 对调，并传入 `chassis: '@&chassis'`。

## Topic 边界

Gimbal -> Chassis：

- `control_state`，类型 `CMD::ChassisControl`（云台侧输入；底盘侧输出仍为 `chassis_cmd`）
- `yawmotor_angle`，类型 `float`
- `pitchmotor_angle`，类型 `float`
- `dualboard_chassis_mode`，类型 `uint32_t`
- `sentry_buy_bullet_num`，类型 `uint16_t`
- `sentry_remote_buy_bullet_times`，类型 `uint8_t`
- `sentry_remote_buy_hp_times`，类型 `uint8_t`
- `sentry_buy_resurrection`，类型 `bool`
- `sentry_state`，类型 `uint8_t`

Chassis -> Gimbal：

- `launcher_ref`，类型 `Referee::LauncherPack`，仅回填发射模块实际消费的摘要字段
- `chassis_gyro`，类型 `Eigen::Matrix<float, 3, 1>`，底盘侧 BMI088 输入
- `chassis_gyro_z`，类型 `float`，云台侧单发布者 Topic；无效帧或完整链路失联时发布零
- `sentry_ref`，类型 `Referee::RobotGameRefereePack`，底盘侧为 CAN2 输入，云台侧为完整重组后的本地输出

云台五个 decision source Topic 各挂一个 `LibXR::Topic::QueuedSubscriber` 和深度 32
的 `SPSCQueue`。协议线程 round-robin 聚合 pending frame（购弹增量饱和到 `2047`，远程
次数饱和到 `15`，状态和复活值 latest-wins）。active frame 在 retry 期间不可被新回调
覆盖。`QueuedSubscriber` 入队前若对应 SPSC 队列已满，原子 drop counter 加一，并由协议
线程限频告警。每轮 2 ms owner iteration 最多处理 32 个 update，避免并发持续补充队列时
阻塞 retry、运动帧、失联检查和告警服务。五个 decision Topic 均保持 single-publisher
属性，兼容 `SentryProtocol` 与 `DualBoard` 的任一构造顺序，也保证 ISR Topic publish
不进入 mutex。

底盘端先验证版本、有效位和字段范围，再用序列号去重。新序列只发布一次购弹增量，
并按远程请求次数发布 `uint8_t{1}`；复活和状态各发布一次 level 值。重复帧只刷新
decision freshness，100 ms 没有有效 decision 后允许发送端重启并复用序列号。该链路
是 at-least-once（发送成功五次），接收端去重不提供持久化 exactly-once 语义。
decision freshness 与运动链路的 `last_rx_time_ms_`、`online_` 和安全状态完全分离，
缺失 decision 不会放宽运动失联保护。

云台侧不接 `EventBinder`，也不订阅导航模式 Topic。收到 `control_state` 时，根据 CMD 已仲裁的 `source` 选择 `remote_motion` 或 `navigation_motion`，校验该来源允许的请求后映射为线上帧模式，并与本次命令一起锁存；遥控离线或遥控请求 RELAX 时优先卸力；`source` 为遥控时由折展联锁决定实际模式与折叠动作。协议线程只读取锁存结果，不查询 CMD。遥控失联或控制结果超过 `offline_timeout_ms` 未刷新时输出 `RELAX`、零运动和无效前馈；失联事件会立即锁存失能状态。底盘侧仅在模式变化或链路恢复时调用 `chassis->GetEvent().Active(mode)`，避免 10 ms 周期帧反复重置底盘 PID。

## 失联保护

底盘侧超过 `offline_timeout_ms` 未收到控制帧时，会发布零 `chassis_cmd`、零云台角，并强制底盘进入 `RELAX`；离线期间收到的 angle 帧会被丢弃，直到新的 control frame 恢复链路。云台侧由底盘 MotionFrame 或 launcher feedback 刷新同一条链路状态；超过 `offline_timeout_ms` 未收到任一帧时，会发布零 `launcher_ref` 和零 `chassis_gyro_z`，避免继续使用旧裁判摘要或旧底盘角速度。`DualBoard` 同时订阅 `LibXR::CAN::Type::ERROR` 并轮询 `GetErrorState()`：bus-off 或 error-passive 立即按失联处理，不等待业务帧超时。该检查由 `DualBoard` 自身 2 ms 周期线程执行，不依赖全局 `monitor_sleep_ms`。

## 限制

- 当前版本只支持 Classic CAN 8 字节帧。
- `rx_buffer_size` 是 CAN RX `SPSCQueue` 容量。CAN 发送队列深度由 `User/libxr_config.yaml` 的 `CAN.CAN2.queue_size` 配置。
- 板内 Topic 默认按单发布者创建；只有 `chassis_motion_state` 使用其契约里的 multi-publisher 属性。
- 裁判数据只走上述固定 CAN2 业务帧；`SharedTopicClient` 不传输 `sentry_ref`。

## LibXR 2.0 静态装配

使用 xrobot 1.0.1 的 `module` / 有序 `args`；构造函数显式注入外设与服务，实例按依赖顺序创建。参数名和顺序以头文件中的构造函数为准，固件示例见 `User/RobotConfig/`。

保留 PLDX 控制、协议、超时与离线保护。 `OnMonitor()` 由生成的监控循环直接调用。

统一 FeedAI 下，SD 只选择底盘遥控／AUTONAV。AUTONAV 中导航失效即回退遥控速度和 SB 运动模式，并按 SA 请求运行现有手动构型联锁；导航恢复时立即回到导航运动和折展路径。CMD 在实际底盘来源变化时更新既有 control_revision，供构型状态复位和折展命令交接。SB 的 RELAX 和遥控失控处理保留原优先级。
