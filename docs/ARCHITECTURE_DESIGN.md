# MOSAS Guidance 架构设计

> 状态：本文保留早期架构设计和渐进验收路线，第 2 节是历史基线评估，不代表当前源码状态。第 4、5、7 节中的制导请求、输出映射和诊断职责已按当前源码同步；具体类型及运行契约见 [`INTERFACE_CONTRACTS.md`](INTERFACE_CONTRACTS.md)。
>
> 历史基线：`93db8b4`。早期设计编写时的未提交修改不纳入该基线；此基线不代表当前接口或当前版本的完整行为。

## 1. 目标与约束

### 1.1 目标

- 保留已验证制导行为，以渐进重构降低模块间耦合。
- 让视觉、姿态/起飞状态、滤波、制导律、传感器适配和输出模块可独立替换、单元测试。
- 将线程、队列、数据所有权、时钟和错误语义变成明确契约。
- 让日志、录制、无线显示等观测功能不能阻塞实时控制链。
- 正式采集只支持硬触发；31 字节 IMU 上行帧提供四字节 IMU、两字节 trigger 序列并保留独立 `trigger_flag`，不兼容旧帧。

### 1.2 固定系统约束

| 项目 | 约束 |
|---|---|
| 目标平台 | A133P，Ubuntu 22.04 |
| 主程序 | C++17 为主，协议/低层代码可用 C；工具脚本可用其他语言 |
| 相机 | Nori SDK，800×600，120 FPS UVC 档位，默认 100 Hz 硬触发 |
| IMU | 31 字节上行帧含 uint32 `imu_index`、uint16 `last_trig_seq` 和 uint8 `trigger_flag`，硬同步按 1000 Hz 设备序号计时，不含 MCU 绝对采样时间 |
| 控制 | 过载由上位机制导，下位机闭环驱动舵机 |
| 进程模型 | 单进程、多线程；模块在启动时组装，不做运行中热切换 |
| 坐标 | 计算阶段为弹道系过载请求，输出映射后为镖体系执行命令；局部导航系原点为发射点，+X 沿初始发射方向的水平投影，+Y 向上，+Z 向右 |
| 图像时间 | 设备相对时间：触发对应的 IMU 序号时间 + 半曝光 + `dt_cal_ms`；SDK 时间仅作可选诊断 |
| 日志时间 | 面向人的日志显示 `CLOCK_REALTIME`；内部耗时和排序仍用单调时钟 |

实时计算目标为每个有效相机帧产生一次制导更新，120 FPS 对应约 8.33 ms 周期。串口发送与计算解耦，默认按 100 Hz（10 ms）采样最新命令；不排队或插值，未发射时发送零过载；最新请求不按主机时间过期，配置和状态位契约见 `INTERFACE_CONTRACTS.md`。目标板需分别测量“采集到命令提交”和“采集到串口写完”的延迟；两者不可混为一个指标。上述频率均为调度目标，不应在没有 A133P 实测前宣称为硬实时保证。

### 1.3 行为保持原则

第一阶段只调整模块边界、依赖方向和测试接缝，不改视觉判定、姿态估计、起飞检测、滤波、PNG 参数、坐标换算或串口字节协议。任何行为变化单独提出、单独测试和验收。

早期架构重构以 `93db8b4` 为行为基线，当时工作树的未提交修改不纳入基线；该约束不用于否定后续独立验收的行为变化，也不能据此推断当前接口。下位机在没有新命令时保持旧指令还是进入其他状态，也必须先做协议/硬件确认，不能推断为安全。

## 2. 历史基线架构评估

以下评估保留为早期重构的背景，不描述当前实现或完成状态；当前命令类型和输出流程以接口契约第 4、7 节为准。

基线项目已经有实用的模块基础，不需要推倒重写：

- CMake 已将 `serial_package`、`mosas_vision`、`mosas_guidance`、`mosas_runtime`、`mosas_output`、`mosas_app` 和可选 `mosas_wireless` 分成静态库。
- 已有 `ImuSource`、`CameraSource`、`CommandSink`、`FrameSink` 等边界；串口控制输出使用异步提交，日志也有异步队列。
- Nori SDK、串口协议解码、视觉识别、PNG、姿态估计、录像/CSV、RTSP 已有独立实现文件。

主要耦合点：

1. `GuidanceRuntime` 同时编排传感器读取、姿态/起飞估计、时间历史、视觉、LOS、滤波、PNG、命令提交、记录和生命周期。
2. runtime 数据类型和接口穿透 `cv::Mat`、`VisionResult` 等视觉实现类型；指导算法目标也直接依赖视觉库类型。
3. 旧实现同时维护姿态和实际起飞状态，却另设结果类型和适配层，造成数据契约重复；现统一为直接实现 `IFlightStateEstimator` 的 `FlightStateEstimator`。
4. `FrameSink` / `OutputController` 汇集可视化、RTSP、视频、CSV 和 IMU 记录；单一 sink 的错误语义容易让可选输出影响运行时。
5. 基线 CMake 没有注册 CTest 测试目标。构建目录中的旧测试产物不作为可重复验收证据。
6. SDK 头文件将 `Frame_Time` 标为采集时间戳，但未声明其时钟域。当前配置中的时钟域、相机偏置和 IMU 延迟都要实机标定。

## 3. 目标架构

```text
                         ┌──────────────────────────┐
                         │ App / Composition Root   │
                         │ 配置校验、Factory、组装    │
                         └────────────┬─────────────┘
                                      │ 注入接口
       ┌──────────────────────────────┼──────────────────────────┐
       ▼                              ▼                          ▼
┌───────────────┐             ┌────────────────┐          ┌────────────────┐
│ Device Ports  │             │ Algorithm Ports│          │ Output Ports   │
│ Camera / IMU  │             │ Vision / State │          │ Command / Log  │
│ Clock / Sync  │             │ Filter / PNG   │          │ Video / Telemetry│
└───────┬───────┘             └───────┬────────┘          └───────┬────────┘
        │                             │                           │
        ▼                             ▼                           ▼
┌──────────────────────────────────────────────────────────────────────────┐
│ Application Runtime                                                     │
│ RuntimeSupervisor + ImuPipeline + FramePipeline + OutputDispatcher       │
│ 有界队列、时间匹配、状态快照、故障监督；不依赖 Nori/FFmpeg/串口细节       │
└──────────────────────────────────────────────────────────────────────────┘
        ▲                             ▲                           ▲
        │                             │                           │
┌───────┴────────┐           ┌────────┴─────────┐        ┌────────┴─────────┐
│ Nori/Serial    │           │ Existing/Next    │        │ RTSP/Recorder/   │
│ Hardware Adapters│         │ Algorithm Impl.  │        │ Async Logger     │
└────────────────┘           └──────────────────┘        └──────────────────┘
```

依赖方向保持单向：

```text
Domain Types ← Ports ← Runtime/Application
       ↑          ↑             ↑
 Algorithms   Adapters      Composition Root
```

Domain/Ports 不依赖 Nori SDK、串口类、FFmpeg、OpenCV UI 类型或具体算法。实现初期可保留现有 CMake target；先建立源码和依赖边界，只有在测试/构建确实获益时再拆分 target。

## 4. 模块职责

通用基础设施按目录与命名空间区分，不依赖业务模块：

- `include/mosas/common/containers/`（`mosas::common::containers`）：`Queue`、`Mailbox`、`SpscRing` 等并发容器。
- `include/mosas/common/math/`（`mosas::common::math`）：`Vector3`、`RotationMatrix3`、`Quaternion` 等数学类型及其运算，不拆分类型与运算方法。

| 模块 | 唯一职责 | 替换/测试边界 |
|---|---|---|
| `CameraSource` | 获取拥有生命周期的图像帧及 SDK 时间戳、接收时间 | Nori 实现 / Fake / 回放 |
| `ImuSource` | 解码物理量、设备序号和接收时间，不估算采样时间 | 串口实现 / Fake |
| `IHardSyncEngine` | 设备序号计时、触发映射和曝光中点匹配，调用已注入估计器 | 设备和仿真均由 App 显式组装 |
| `VisionDetector` | 单帧目标识别，输出像素目标观测；不访问串口、日志或界面 | 当前识别器 / 替代识别器 |
| `FlightStateEstimator` | 设备和仿真共用的姿态、速度与起飞估计 | 直接实现 `IFlightStateEstimator`，输入领域 IMU 样本、输出领域飞行快照；两类同步实现各自独占调用，不另设适配层或拆分估计器 |
| `LosEstimator` | 像素观测、相机内参和固定外参转换为镖体系 LOS | 纯逻辑单测 |
| `LosRateFilter` | 使用带时间戳 LOS 与同步角速度估计 LOS 角速度 | 当前 Kalman / 其他滤波器 |
| `GuidanceLaw` | 使用曝光同步速度及导航系 LOS 状态，计算未选轴、未限幅的弹道系请求与计算诊断 | 当前 PNG / 替代制导律 |
| `ICommandOutputMapper` | 在输出边界使用最新状态，将弹道系请求映射为镖体系命令，执行选轴、限幅及按需量化并产生映射诊断 | 纯逻辑单测 / 各输出端复用 |
| `CommandSink` | 接收 `GuidanceCommand` 请求，协调输出映射及 I/O 处置；串口写只在自己的发送线程执行 | 串口 / 日志 / Fake |
| `RecordingSink` | 录制视频、IMU 和逐帧制导遥测 | 本地文件 / Fake |
| `VisualizationSink` | RTSP 或其他可视化；不能反压控制链 | RTSP / Fake / 禁用 |
| `AsyncLogger` | 收集结构化日志并异步格式化/写出 | 控制台 / 文件 / Fake |
| `RuntimeSupervisor` | 启停、线程生命周期、故障汇总和 HealthSnapshot | Fake components 集成测试 |

所有实现由 App 在启动时通过 Factory/依赖注入选择。无需动态库插件，也不在飞行/控制运行中替换有状态算法。

## 5. 线程、队列与实时边界

```text
Nori callback
  └─ 记录接收时间和 SDK 单调曝光开始事件、复制拥有型 buffer、入有界队列
       ↓
Camera capture/prepare worker
  └─ 解码和预处理；队列满时按“保留最新帧”丢旧帧并计数
       ↓
FramePipeline（单线程，维持跟踪器/滤波器调用顺序）
  ├─ 按采集时间查找 IMU/姿态快照
  ├─ Vision → LOS → LOS rate/filter → GuidanceLaw
  ├─ 非阻塞提交 GuidanceCommand（弹道系请求）
  └─ 非阻塞提交不可变观测事件

UART receive thread
  └─ 只读取字节、记录首字节接收单调时间、放入 SPSC 原始块队列
       ↓
IMU decode/state worker（正式硬件 1000 Hz）
  ├─ 解码/CRC，原样传递 IMU 与 trigger 计数
  ├─ 同步引擎推进序号时钟并调用唯一状态估计器；拒绝的输入不发布
  └─ 从首个有效 IMU 样本起记录并发布设备相对时间；姿态有效性独立标记

Command mailbox (capacity 1, latest wins; GuidanceCommand 弹道系请求)
  └─ Command worker
       ├─ 取得输出时刻与最新 IMU 状态
       ├─ 输出映射：roll 转换 → body 选轴 → 两级限幅 → 协议量化
       └─ MappedGuidanceCommand（镖体系命令）→ 协议编码 → UART write

Observation queues (bounded, independent)
  ├─ Video/RTSP worker
  ├─ Local recording + CSV workers
  └─ Structured logging worker
```

线程契约：

- SDK 回调和实时处理路径不做磁盘/网络 I/O，不做同步日志写出。
- `process/update/try_submit/try_record` 必须有界且不可等待慢消费者；组件构造、配置、`start/stop` 只由 supervisor 调用，允许阻塞。
- 状态型视觉跟踪器、滤波器和制导实现由单一 FramePipeline 线程调用；IMU 姿态估计由唯一 IMU worker 调用。
- IMU 历史由 IMU worker 写、FramePipeline 读；使用已有单写多读快照/历史实现或明确的无锁/锁策略，不跨模块共享可变内部对象。
- 相机帧和处理结果用有界队列；串口待发送的弹道系请求用 latest-value mailbox，不积压历史控制量，也不按主机时间使最近请求过期。周期发送及重发均使用最新状态重新映射请求，不缓存旧 body 指令作为重发值。
- 视频/无线/普通遥测是 best-effort 独立 sink；满队列时丢弃并累计诊断，不阻塞控制。录像失败是否影响制导的目标策略按可选观测输出处理，但第一阶段先通过回归测试保留 HEAD 行为，再单独切换故障策略。

## 6. 硬触发唯一时间轴与仿真隔离

正式设备的控制时间轴为 `device_sequence`：首个有效 IMU 包为零时刻，随后按展开的设备序号差以 1 ms 周期推进，不平移到主机 `CLOCK_MONOTONIC`。主机单调时钟仅用于 I/O/线程等待、断流诊断及发送时刻记录；`CLOCK_REALTIME` 只用于日志显示和会话命名。自由采集、接收估时基线、软件预热/稳定屏障和整套标定采集入口已删除；旧配置键拒绝加载。

### 硬触发统一时间轴

正式运行时使用 `IHardSyncEngine`，不在相机或串口侧建立另一套采样时钟。已确认下位机在 `imu_seq % trig_div == 0` 触发，Nori callback 在入队前保存真正首帧的原始帧号，随每帧传递；图像被队列淘汰也不丢失配对基准。针对 V4L2 MJPEG `STREAMON` 后 DECXIN ISP / `uvcvideo` 吞掉首批触发脉冲的行为，引擎支持通过 `initial_trig_skip`（SVGA 默认配置为 `2`）跳过开流吞掉的脉冲数，再按相对首帧的帧号差与 `last_trig_seq` 配对，由触发沿对应的设备序号时间加半曝光和 `dt_cal_ms`（SVGA 实测标定为 `4.5 ms`）得到曝光中点；SDK 时间和主机接收时间都不参与。IMU 每个有效样本从初始化期开始即可记录，尚未完成静止确认时仅姿态无效，采样时间仍有效。发射确认时刻也在同一设备轴上，`launch_delay` 直接使用最新 IMU 时间减发射时刻，即使始终没有相机帧也能计时与输出；正常制导仍须有效的发射后图像。IMU worker 在每轮运行及代际切换时独立报告一次初始化等待、一次初始化完成和一次发射确认，不依赖相机出帧，也不随串口重发重复打印。相机提前配置为硬触发就绪，不能等发射后才配置而漏掉首脉冲。下位机收到发射位 1 后，在下一个全局 `imu_seq % 10 == 0` 时刻开始触发，默认 100 Hz，不重置分频相位。姿态、发射时刻、识别、LOS 滤波 dt、制导请求、遥测和录像均使用设备相对时间。

Nori 输入传递原始 32 位 `buffer.sequence`、SDK 读回的固定曝光、原始接收时间及可选 `buffer.timestamp`。只有带 `MONOTONIC + SOE` 标志且可转换的 SDK 时间才作为诊断值传递，否则为 -1；即使首帧没有时间标志也不丢弃图像，不用 `Frame_Time` 或接收时间替代。`timestamp_unavailable` 统计元数据缺失，不再有时间戳丢帧计数；每次采集首帧的缺失只提交一次非阻塞诊断。硬触发仍要求固定曝光：视频模式初始化后，在开流前完成手动曝光、固定快门和可选增益设置及读回，再注册回调、明确设置硬触发并读回校验，最后启动视频；重配时不跳过硬触发写入。配置失败不启动采集，启动日志区分所选 FourCC/标称视频档位与曝光/增益读回值，不将标称 FPS 当作实测接收帧率。缺失或非法接收时间只跳过延迟统计，不拒绝设备数据或硬件配对；`t_net_ms`、`enable_first_frame_check` 和 `max_first_frame_missed` 等接收延迟猜测参数保持删除。时间质量仍为 `estimated`，实际触发偏移与固定周期精度须实机验证。触发计数为 0 不自动清除配对；显式重置采集和静止标定时清除设备序号分段，下一有效样本重建零原点。match 独立维护线程按最新 IMU 时间减发射确认时刻计时，达到 `match_window_duration_ms` 即令下行发射位、识别位及过载归零，不等待视频或 CSV 保存，也不依赖窗口结束后的相机帧；轮询周期为 10 ms，实际写出仍受调度和发送周期影响。随后暂停相机两个 worker，并关闭各帧输出队列，让视频与遥测 worker 各自排空已接收帧、保存窗口；共享会话在两者均成功后发布一次当前代际完成通知，空窗口同样可以完成。只有共同保存成功且观察到新全零命令成功写出，才重新配置相机、排空旧采集缓冲、重建首帧基准，再通过发送屏障推进代际、重开帧输出 worker 并恢复相机 worker。IMU worker 在新代首个样本重置估计器与硬同步，重新连续静止校准并等待下一次发射；消费者不再读取旧代快照，视觉与 LOS 历史也随相机处理线程重新初始化。IMU 接收、全量记录和断流看门狗持续运行，相机断流监测在复位期间解除布防。归零写入失败保持零输出并等待恢复，重配失败报故障；停止时保存部分窗口、保存失败、连续录像及 RTSP 均不自动切代。硬件契约为下位机收到发射位 0 后停止触发，收到下一次 1 后恢复，本地串口写入成功并非对端确认。

上行帧长为 31 字节：字节 20..23 为 IMU 序列，24..25 为 trigger 序列，26 为独立 `trigger_flag`，27..28 为覆盖 2..26 的 CRC，29..30 为帧尾。trigger 每次触发加 1，65535 后回绕到 0，按模 65536 差值展开并补号；首包只建立基线，0 不单独代表待机或复位，设备重启须显式复位同步引擎。首个真实触发跳变按跳变首脉冲建立锚点，回填不足时明确报错。计数为必需值，触发标志仅记录，不参与同步映射。重复/倒退 IMU 序号、异常回退/同周期连跳 trigger 计数及相机重复/回退帧号均被拒绝且不污染同步状态，不把旧位姿配上新原始数据发布。

设备序号重建时间轴保留，SDK 强制时间平移及首帧时间门槛已删除。设备时间不可与主机发送/接收时间直接相减；可选 SDK 原始时间只供诊断，本次不新增偏移估计或主机曝光到发送延迟计算。I/O、同步等待和输出观测回执的有界等待仍用主机单调时钟，不使控制请求过期。

运行时另有独立断流看门狗线程，仅监测有效输入计数是否推进：IMU 从运行开始检测，默认 500 ms 无有效样本报警；设备相机仅在当前代际已发射且观察到该代际发射位成功写入串口后检测，默认 1000 ms 无有效帧报警，包含始终没有首帧的情况；未观察到成功写出时，同一阈值仅用于发射位输出等待报警，恢复后重新开始相机计时。成功写入不等于下位机已接收；相机报警附带 `last_trig_seq`；非零表明下位机已报告触发却无图像，0 可能是初始值或回绕值，不能单独判断是否已触发。布防后不因后续单次发送失败解除监测；仿真没有此硬触发握手，仍从本代际发射后开始检测。阈值分别由 `[guidance] imu_stream_timeout_ms` 和 `camera_stream_timeout_ms` 配置，必须大于 0。检测使用主机 `steady_clock`，不读取传感器时间戳；采集线程阻塞也不妨碍检测。每段断流报错一次，供数恢复记录恢复消息并重新布防。仅写异步日志和 `last_error()`，不置 `faulted`、不取消运行、不清零命令，不能代替执行端安全 watchdog。轮询周期至多 50 ms，较小阈值取四分之一且不少于 1 ms，不承诺硬实时报警；停止时唤醒并回收线程，重启清空监测状态，相机在代际切换或未发射时解除布防。

### 共用状态估计，隔离同步时间

设备 App 使用 `[guidance]` 的原姿态、发射判据、初速和重力配置创建 `FlightStateEstimator`，通过既有 `IFlightStateEstimator` 注入硬同步工厂。仿真也复用同一算法。监督器只接管已组装引擎，缺少依赖时拒绝启动，不再隐式创建默认引擎。

硬同步不再实现自己的静止标定、两帧高加速度运动判定或历史回溯积分；对应 `[hard_sync]` 专用算法配置一并删除，不替换成隐藏常量。设备同样遵循连续静止确认、所选发射判据及确认帧不积分的原语义。`imu_period_s` 已删除，硬件序号周期固定为协议规定的 1 ms；积分 dt 由原估计器读取设备相对时间，内外使用同一序号时间，不再有 SDK 平移。序号间隙和陀螺饱和门限仅作诊断。

### 仿真独立适配

`src/simulation/` 的 `SimulationSyncEngine` 通过现有依赖注入点接入；监督器不再自动包装软件估计器。IMU 与图像的本地序号到原始会话时间的有界关联、软件估计和历史插值全部由仿真层持有，不把仿真时间塞进 SDK 曝光或主机接收字段，也不按硬件 1 ms 强制量化。输出明确标记为仿真来源，注入的 `SimulationClock` 用于发送时刻记录，不作帧龄门控；`launch_delay` 与 `target_detected` 均从最新 IMU 会话时间计算。

## 7. 坐标与物理量规范

- `DartFrame D`：`+X` 向前、`+Y` 向上、`+Z` 向右。
- `NavigationFrame N`：原点为发射点；`+X` 是初始发射架方向的水平投影（不将发射倾角写入导航系）；`+Y` 向上；`+Z` 向右。发射倾角体现为镖体系相对导航系的姿态。
- `BallisticFrame B`：`+X` 沿速度方向；小攻角模型下与镖体系仅相差绕纵轴的 roll。
- roll 正方向按绕 `+X` 的右手规则；坐标变换用带方向的 `R_target_from_source`，满足 `v_target = R_target_from_source * v_source`。
- `CameraFrame C` 到 `D` 保留静态旋转外参；场上倒装配置为绕光轴 X 旋转 180°，即 `diag(1,-1,-1)`，在单点去畸变后应用；`D_from_C` 是唯一外参方向命名。检测使用未翻转图像和对应的标定参数，整帧翻转只发生在内录分支。
- LOS 角/角速度统一用 rad、rad/s；加速度用 m/s²；过载用以 `g` 为单位的无量纲数值。结构字段名中携带单位和坐标系。
- `GuidanceCommand::overload_g` 是 `BallisticOverloadG` 弹道系原始请求，尚未 body 选轴、限幅或量化；`MappedGuidanceCommand::overload_g` 才是 `DartOverloadG` 镖体系执行命令，只有后者可进入串口协议适配器。两者单位相同，但坐标和处理阶段不同，不能互换。
- `GuidanceDiagnostics` 仅保存计算阶段的原始请求和可选补偿速率；发送时刻姿态、body 指令及限幅结果属于 `CommandMappingTrace`。`CommandEmissionSnapshot` 记录该次映射和本地输出处置，不代表执行端已物理执行；录像、CSV 和显示关联同源请求的首次实际输出快照。
- 当前下行控制帧布局与 `main` 对齐：原双字节 roll 槽拆为 byte 2 的发射标志和 byte 3 的识别位（正常制导取有效期内最近发射后视觉命令的识别结果，独立于制导有效性；固定模式按触发契约）。发射标志按 `launch_detection_mode` 所选判据置 1：默认 `acceleration` 持续加速确认即触发，可选 `two_stage` 还须低比力离架确认；复位后为 0。所有制导模式的周期发射位均跟随当前代际最新 IMU，正常 PNG 不再等待视觉命令提交才置位；正常模式的识别位和非零过载仍由发射后视觉请求驱动。body-z 映射 yaw、body-y 映射 pitch，过载按 0.01 g 量化。14-byte 帧长和 CRC 覆盖范围不变，具体判据及布局见 `INTERFACE_CONTRACTS.md`；下位机须同步采用此布局。

## 8. 故障与兼容边界

- 每条输入携带状态/有效性；状态至少能区分 `valid`、`stale`、`invalid`、`missing` 和 `source_fault`。
- 无有效观测不等同于合法零过载。接口分别表达 `invalid/no command` 与 `valid zero command`。
- 第一阶段逐字节/逐行为兼容 HEAD。任何无效输入下的清零、保持、停发或 fault 策略变化，要作为独立决策并和下位机看门狗/保持行为一起验收。
- 可选观测 sink 的故障有独立 health 状态；控制串口发送失败属于控制链故障，须留出清晰 fault code 与诊断快照。
- 队列丢弃、CRC 错误、设备序号/算法时间异常、命令替代和录制丢帧都必须可观测；主机时间偏移、曝光/姿态年龄和提交间隔不再作为控制门控。

## 9. 渐进实施与验收路线（历史设计）

以下阶段及验收门保留原设计语境，不作为当前版本的待办清单或完成证明。


### 阶段 1 — 测试基础与领域契约

- 在 CMake/CTest 中建立不依赖 Nori arm64 `.so` 的 host 单测目标。
- 增加强坐标/单位、时间戳来源/质量、Observation/State/Command 的领域类型。
- 给坐标变换、相机时钟映射、IMU 延迟模型、协议解码写纯逻辑测试。
- 先适配旧结构，不同时重写算法。

**验收门**：x86_64 host 可构建核心逻辑和 Fake；坐标/单位/时钟用例全通过；目标机输出无变化。

### 阶段 2 — 算法接口注入

- 为 Vision、Attitude、LaunchDetector、LOS filter 和 GuidanceLaw 定义窄接口。
- 用现有实现作默认实现，通过 Composition Root 注入；禁止在算法里直接触碰硬件、日志或录像。
- 增加确定性 fake clock、fake IMU/camera 和各接口 contract tests。

**验收门**：同一输入 replay 的视觉结果、姿态/起飞状态、LOS、滤波结果和控制命令与阶段 0 基准一致。

### 阶段 3 — 拆分 Runtime 编排

- `GuidanceRuntime` 逐步拆成 `RuntimeSupervisor`、`ImuPipeline`、`FramePipeline`、`OutputDispatcher`。
- 保留单进程和线程职责，不并行调用有状态算法。
- 数据流改成不可变快照；配置验证和组件 Factory 由 App composition root 负责。

**验收门**：Fake 源完成完整流水线测试；start/stop/cancel/fault/restart 无死锁、越界或跨代命令。

### 阶段 4 — 观测输出隔离

- 将当前综合 FrameSink 拆为互相独立的录像、遥测、无线显示、IMU 记录和日志 sink。
- 每个 sink 单独有界队列、丢弃计数、错误状态；慢 sink 不反压控制。
- 先保持 HEAD 错误行为，之后再单独启用“可选输出失败不停止制导”的策略并验收。

**验收门**：禁用/阻塞/故障任意一个可选 sink，不增加控制处理延迟，不污染其他 sink；丢弃和错误可观测。

### 阶段 5 — A133P 时序与同步验收

- 确认 SDK `buffer.timestamp` 的单调曝光开始语义及物理误差。
- 用逻辑分析仪或同步 GPIO 测量触发到曝光延迟，以及 IMU 到 UART 首字节/主机接收的诊断延迟和抖动。
- 在 800×600、120 FPS UVC 档位（默认 100 Hz 硬触发）、IMU 1000 Hz、日志/录像/无线满负载下记录处理阶段 P50/P95/P99/max、队列峰值/丢弃、CPU/内存。
- 检验 capture→command-submit 首轮目标约 8.33 ms；同时报告 UART write completion 延迟，不把提交时间当作物理到达时间。
- 31 字节上行协议及统一硬触发时间轴已接入；下位机仍须联调，再标定 `dt_cal_ms` 并验证序号周期及物理触发到曝光的误差，SDK 时间只作独立诊断。

**验收门**：时间质量、对齐误差和延迟指标有实测报告；触发失败、时钟异常、串口积压、丢帧恢复和输出满载均按状态契约处理。

## 10. 本设计中的待实机确认项

1. SDK `buffer.timestamp` 的单调曝光开始语义及实际物理误差。
2. 触发沿到曝光开始的零延迟假设及残余 `dt_cal_ms`。
3. IMU 测量到接收的延迟/抖动，仅用于诊断，不建立采样时间基线。
4. IMU/相机同步允许误差门限；首轮先采集数据，再由实测确定门限。
5. 下位机在无新过载命令、主机退出或串口断线时的实际行为。
6. 下位机同步采用 31 字节布局和独立 trigger 计数后的实机联调与同步精度。
