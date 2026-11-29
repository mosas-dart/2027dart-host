# MOSAS Guidance 接口契约

> 对应架构：[`ARCHITECTURE_DESIGN.md`](ARCHITECTURE_DESIGN.md)。
>
> 本文保留早期接口草图，并记录当前实现的运行契约；未明确标为“当前”的代码块是设计示意，不可替代源码头文件。第 4.1、4.2 节的制导请求、输出映射及诊断类型已按当前源码同步，第 7 节说明实际输出流程。所有接口由 App 在启动时创建并注入，不引入运行期热插拔。
>
> `93db8b4` 仅为早期架构重构的历史行为基线，不代表当前接口或行为；历史设计和验收路线见架构文档。

## 1. 公共约定

### 1.1 实时调用规则

| 调用类型 | 是否可阻塞 | 说明 |
|---|---:|---|
| SDK callback、`try_pop`、算法 `process/update`、`try_submit`、`try_record` | 否 | 有界工作量，不做串口/磁盘/网络 I/O，不格式化文本日志 |
| `start/configure/stop/join` | 可以 | 仅由 `RuntimeSupervisor` 在非制导线程调用 |
| 诊断格式化、Wall-clock 字符串、CSV/视频编码、RTSP | 可以 | 专属后台 worker 执行 |

高频接口返回 enum/status 和固定大小诊断值；错误字符串、异常上下文由非实时监督层生成。状态型算法有明确唯一调用线程，除非接口明确声明线程安全。

### 1.2 通用结果

```cpp
enum class Status {
    ok,
    no_data,
    timeout,
    invalid_data,
    stale_data,
    queue_full,
    cancelled,
    fault,
};

struct ResultCode {
    Status status;
    std::uint32_t detail_code; // 稳定机器码；文本说明在慢路径格式化
};

enum class WaitResult { ready, timeout, cancelled, fault };

struct SourceDiagnostics {
    std::uint64_t received, delivered, dropped;
    std::uint64_t parse_errors, crc_errors, timestamp_errors;
    std::size_t queue_depth, queue_capacity;
};
struct CameraDiagnostics {
    std::uint64_t frames_received, frames_dropped, invalid_timestamps;
    std::size_t queue_depth, queue_capacity;
    double measured_fps;
};
struct CommandDiagnostics {
    std::uint64_t submitted, replaced, expired, sent, send_failures;
};
struct SinkDiagnostics {
    std::uint64_t accepted, dropped, failures;
    std::size_t queue_depth, queue_capacity;
    bool healthy;
};
```

`no_data/invalid/stale` 不等于 `fault`；队列满必须可计数。实时函数不通过动态字符串传错。

## 2. 时间戳契约

```cpp
enum class ClockDomain { unknown, monotonic, simulation, device_sequence };
enum class TimestampSource {
    unknown,
    hardware_sync,
    simulation,
};
enum class TimestampQuality { unknown, estimated, hardware_synchronized, simulation };

struct SensorTime {
    std::int64_t monotonic_ns;   // 所属设备/仿真轴的单调纳秒值，非主机 deadline；无效为 -1
    std::int64_t source_time_ns; // 来源轴原值；设备序号轴以 ns 表示；无值时为 -1
    std::int64_t uncertainty_ns; // 未知时为 -1，不以 0 伪装精确
    ClockDomain source_domain;
    TimestampSource source;
    TimestampQuality quality;
};

```

规则：

1. 采样历史查询、滤波 `dt` 和事件顺序比较仅在同一设备或仿真时间轴上使用 `monotonic_ns`。I/O/线程 deadline 用主机 `steady_clock`；禁止把设备时间与主机接收/发送时间直接相减。
2. `CLOCK_REALTIME` 仅作为日志/会话时间；格式化事件可带 `wall_time_ns`，不得用于控制耗时。
3. 正式采集只有硬触发。`trigger_event.exposure_start_ns` 仅传递可选的 SDK `buffer.timestamp` 诊断值，具备 `MONOTONIC + SOE` 标志且可转换时记录，否则为 -1；包括首帧在内都不因缺少时间标志而丢帧。对齐前 `CameraFrame::time` 无效，不回退到 `Frame_Time` 或接收时间。
4. 第一个有效 IMU 包定义设备相对轴零时刻，`AcquisitionSequence` 从该包起展开 `imu_index`，由 `T(u) = u × 1 ms` 生成采样时间；重复/倒退拒绝、回绕与丢包槽位保留。callback 在入队前保存真正首帧的 SDK 帧号，按首个真实触发脉冲（含跨首段丢失回填时的 `unwrapped - advance + 1`）加 `initial_trig_skip` 与首帧建立偏移，再按合法递增的帧号差和 `last_trig_seq` 配对；重复、回退及超出半空间回绕拒绝且不污染同步状态，回填信息不足时明确超时报错，不用主机时间猜测。曝光中点在触发沿的设备时间上加半曝光和 `dt_cal_ms`，不加 SDK 或主机偏移。
5. 每个接受的 IMU 包立即产生有效采样时间，即使尚未静止初始化、未发射或没有任何相机帧也可记录原始样本。姿态有效性独立标记，不以时间有效代替姿态有效。相机对齐后的时间只保存于 `CameraFrame::time`，下游观测、状态、命令和记录共用；发射时刻也使用设备轴，不在流水线补主机标签。
6. 软件采样时钟、预热/稳定屏障、固定相机偏置和 UART 测量延迟估算均已删除，旧配置拒绝加载。停止 trigger 只清触发表和帧号锁定；显式重置清除序号分段，下一有效包重新从零计时。跨分段关联须结合原始 `imu_index`、记录顺序和运行代际，不宣称跨 reset 连续。
7. 仿真时间关联、估计和插值仅在仿真层完成，输出保留仿真来源，不填充硬件时间字段。主机或注入时钟不做帧龄门控；原始接收时刻仅用于延迟诊断，不冒充采样时间。

## 3. 坐标、向量与单位

```cpp
struct NavigationFrameTag {};
struct BallisticFrameTag {};
struct DartFrameTag {};
struct CameraFrameTag {};

template<class Frame>
struct Vec3 {
    double x;
    double y;
    double z;
};

template<class ToFrame, class FromFrame>
struct Rotation3 {
    double m[3][3]; // R_To_from_From，列向量：v_To = R * v_From
};

using AccelerationDartMps2 = Vec3<DartFrameTag>;
using OverloadDartG = Vec3<DartFrameTag>; // 每分量以 g 为单位的无量纲量
```

已确认坐标约定：

- Dart `D`：`+X` 前、`+Y` 上、`+Z` 右。
- Navigation `N`：原点发射点，`+X` 沿初始发射架方向的水平投影，`+Y` 上、`+Z` 右；初始发射倾角体现在 `R_N_from_D`，不倾斜导航系。
- Ballistic `B`：`+X` 沿速度；小攻角模型令 `D` 与 `B` 只差绕纵轴的 roll。
- Camera `C`：接口保留 `R_D_from_C`；场上配置使用 `diag(1,-1,-1)` 补偿绕光轴 X 倒装，外参只在单点去畸变后应用。主链路保留原始图像，整帧旋转仅发生在内录私有副本上，检测标记同步旋转、文字随后绘制。
- roll 单位 rad，正方向绕 `+X` 右手规则。
- LOS q 单位 rad，LOS rate 单位 rad/s，加速度/比力 m/s²，过载 g。
- `DartLineOfSight::direction` 使用无量纲的镖体系单位向量 `DirectionDartUnit`，不经过镖体系视线角。滤波器使用曝光姿态直接旋转到导航系，输出 `DirectionNavigationUnit` 和 `DirectionRateNavigationPerSec`；导数单位为 1/s，不是相机测得的相对导数。
- 指令过载表示横向比力/g，不是净运动学加速度/g。当前默认 PNG 在 LOS 速率域扣除自然抛物线基准，不在输出端另加重力。计算阶段产生 `BallisticOverloadG` 弹道系请求，输出阶段才映射为 `DartOverloadG` 镖体系执行命令；两者不能因单位相同而互换。

任何 `Vec3` 跨模块传递必须通过坐标标签/字段名表达坐标系。禁止把“navigation_acceleration”“body_overload”等不同含义复用同一个无标签数组。

## 4. 领域数据

以下传感器与观测结构保留为早期设计示意；当前制导计算及输出映射类型单列于第 4.1、4.2 节。

```cpp
enum class PixelFormat { bgr8, rgb8, yuyv, mjpeg };
struct PixelPoint { double u; double v; };
struct PixelRect { int x; int y; int width; int height; };
struct CameraConfig {
    std::uint32_t device_id;
    int width, height, fps;
    PixelFormat pixel_format;
};
enum class ObservationReason { found, not_found, invalid_frame, stale_frame };
enum class LaunchReason { threshold_confirmed, not_started, invalid_imu, stale_imu };
enum class GuidanceInvalidReason; // 稳定数值与完整原因码见第 8 节及 domain/contracts.hpp。

struct ImageView {
    const std::uint8_t* data;
    int width;
    int height;
    std::size_t stride_bytes;
    PixelFormat format;
};

struct PixelStorage; // opaque, pool-backed immutable storage
struct ImageBuffer {
    std::shared_ptr<const PixelStorage> owner;
    ImageView pixels; // view 必须在 owner 生命周期内有效
};

struct CameraFrame {
    std::uint64_t source_frame_id;
    ImageFrame image;
    CameraTriggerEvent trigger_event; // 原始 SDK 事件，必需
    SensorTime time;                 // 对齐后唯一帧时间
};

// 原始采集输入不含 SensorTime；完整字段以 runtime/imu_angular_velocity.hpp 为准。
struct ImuSample {
    std::int64_t received_timestamp_ns;
    Vec3<DartFrameTag> acceleration_mps2;
    Vec3<DartFrameTag> angular_velocity_rad_s;
    std::uint32_t imu_index;
    std::uint16_t last_trig_seq;
    std::uint8_t trigger_flag; // 原始标志，仅记录
};

struct TargetObservation {
    std::uint64_t host_frame_id;
    SensorTime capture_time;
    bool valid;
    PixelPoint center; // 图像坐标：u 向右、v 向下
    PixelRect bounds;
    bool confidence_valid;
    double confidence;
    ObservationReason reason;
};

struct AttitudeState {
    SensorTime time;
    Rotation3<NavigationFrameTag, DartFrameTag> navigation_from_dart;
    double pitch_rad;
    double roll_rad;
    bool valid;
};

struct DartLineOfSight {
    bool valid;
    DirectionDartUnit direction; // 相机光心指向目标，有限且单位化
};

struct LineOfSightAngularVelocity {
    bool valid;
    Quantity<RadiansPerSecond> q_y;
    Quantity<RadiansPerSecond> q_z; // 横向有效角速率 cos(q_y) * dq_z/dt
};

enum class LaunchPhase { unknown, pre_launch, launched };
struct LaunchState {
    LaunchPhase phase;
    SensorTime transition_time;
    std::uint64_t generation;
    LaunchReason reason;
};

struct FlightStateSnapshot {
    AttitudeState attitude;
    LaunchState launch;
    Quantity<MetersPerSecond> speed_mps; // 与姿态同一时刻的纵向速度估计
};

struct ImuSampleAtFrame {
    SensorTime time;
    Vec3<DartFrameTag> angular_velocity_rad_s;
    bool valid;
};

struct VectorLosEstimate {
    bool valid;
    DirectionNavigationUnit direction;
    DirectionRateNavigationPerSec inertial_direction_rate;
};

struct LosRateFilterInput {
    DartLineOfSight line_of_sight;
    AttitudeState attitude;
    double dt_seconds;
    std::uint64_t generation;
    Quantity<MetersPerSecond> speed_mps; // 曝光同步纵向速度；启用杆臂补偿时须有限且非负
};

struct LosRateEstimate {
    bool valid; // 惯性角度及角速率状态有效；角度滤波在方位极点拒绝输出
    LineOfSightAngularVelocity angular_velocity;
    VectorLosEstimate vector;
    GuidanceInvalidReason invalid_reason; // 首帧为 los_initializing，有效结果为 none
};

struct LineOfSightRateSample {
    DartLineOfSight line_of_sight;
    LineOfSightAngularVelocity raw_angular_velocity;
    LineOfSightAngularVelocity filtered_angular_velocity;
    bool lever_arm_distance_valid; // 与角速率有效位独立；首帧距离可有效
    double lever_arm_distance_m;   // 本帧实际用于杆臂补偿的距离，m
};

```

### 4.1 当前制导计算类型

以下声明省略默认初始化，字段与当前源码一致：`GuidanceCommand` 定义于 [`include/mosas/domain/contracts.hpp`](../include/mosas/domain/contracts.hpp)，其余计算类型定义于 [`include/mosas/domain/algorithm_results.hpp`](../include/mosas/domain/algorithm_results.hpp)。坐标和单位别名以 [`include/mosas/domain/geometry.hpp`](../include/mosas/domain/geometry.hpp) 为准。

```cpp
struct GuidanceInput {
    std::uint64_t source_frame_id;
    SensorTime time;
    Quantity<MetersPerSecond> speed_mps; // 曝光时刻的动态纵向速度
    VectorLosEstimate vector_los;       // 导航系单位 LOS 及惯性导数
};

struct GuidanceDiagnostics {
    BallisticOverloadG requested_overload; // 未选轴、未限幅的弹道系请求
    std::optional<Quantity<RadiansPerSecond>> compensated_pitch_rate;
};

struct GuidanceCommand {
    std::uint64_t generation;
    std::uint64_t source_frame_id;
    SensorTime source_time;
    bool valid;
    GuidanceInvalidReason invalid_reason;
    BallisticOverloadG overload_g; // 未选轴、未限幅；不能直接交给设备编码器
    bool launched; // 当前周期是否已按所选发射判据触发，独立于制导有效性
    bool target_found; // 当前帧视觉识别结果，独立于制导有效性
};

struct GuidanceOutput {
    bool valid;
    GuidanceInvalidReason invalid_reason;
    GuidanceCommand command;
    GuidanceDiagnostics diagnostics;
};
```

`GuidanceOutput::valid` 和 `GuidanceCommand::valid` 表示计算请求有效，不代表已完成输出映射或设备发送。`FramePipeline` 在提交前补齐代际、来源帧、曝光时间及发射/识别标志。`GuidanceDiagnostics` 只保存计算阶段的原始请求和可选补偿后俯仰速率，后者未计算时为空；最终 body 指令、输出姿态和限幅结果不属于该结构。

### 4.2 当前输出映射类型

以下声明省略默认初始化，字段与 [`include/mosas/domain/command_output.hpp`](../include/mosas/domain/command_output.hpp) 一致。

```cpp
struct MappedGuidanceCommand {
    std::uint64_t source_frame_id;
    std::uint64_t generation;
    SensorTime source_time;
    bool valid;
    bool launched;
    bool target_found;
    GuidanceInvalidReason invalid_reason;
    DartOverloadG overload_g; // 已映射、选轴、限幅，并按输出端要求量化
};

struct CommandMappingTrace {
    bool valid;
    bool overload_limited;
    bool acceleration_limited;
    AttitudeState attitude;
    std::int64_t emit_time_ns;
    BallisticOverloadG raw_navigation_overload; // 历史字段名，实际为弹道系原始请求
    BallisticOverloadG after_overload_limit;   // 选轴和过载限幅后的弹道系表达
    std::optional<DartOverloadG> unlimited_body_overload;
    AccelerationBallisticMps2 ballistic_acceleration;
    DartOverloadG body_overload;
    AccelerationDartMps2 body_acceleration;
    Quantity<GravityG> command_overload;
    Quantity<Radian> command_phase;
};

struct CommandMappingResult {
    MappedGuidanceCommand command;
    CommandMappingTrace trace;
};

struct CommandEmissionSnapshot {
    std::uint64_t attempt_id;
    CommandMappingResult mapping;
    CommandEmissionDisposition disposition;
};
```

`ICommandOutputMapper::map()` 接收弹道系请求及 `CommandOutputContext`，返回同一次映射的镖体系命令和诊断。正常 PNG 使用输出时刻最新有效姿态，而不是曝光姿态完成 roll 转换；固定过载模式直接从配置生成镖体系请求，再共用选轴、限幅及量化处理。

只有 `MappedGuidanceCommand` 可以进入串口协议适配器。其 `valid` 表示映射有效，不代表 I/O 成功；`CommandEmissionSnapshot::disposition` 记录映射拒绝、串口写入、传输接受或 I/O 拒绝等本地处置，不代表下位机或仿真对端已物理执行。处置码保留历史遥测数值，数值 2 已停用。观测输出使用同一来源请求的首次实际输出快照，不从计算阶段诊断推算最终 body 指令。

这些类型不依赖 UI、SDK 或日志格式；图像像素缓冲采用拥有型句柄，`ImageView` 只在 owner 生命周期内借用。

## 5. 输入和同步接口

```cpp
class IImuSource {
public:
    virtual ResultCode start() noexcept = 0;
    virtual bool try_pop(ImuSample* out) noexcept = 0;
    virtual WaitResult wait_for_data_for(std::chrono::nanoseconds timeout) noexcept = 0;
    virtual SourceDiagnostics diagnostics() const noexcept = 0;
    virtual void request_stop() noexcept = 0;
    virtual void stop() noexcept = 0;
    virtual ~IImuSource() = default;
};

class ICameraSource {
public:
    virtual SourceResult configure() = 0;
    virtual ResultCode start() noexcept = 0;
    virtual bool try_pop(CameraFrame* out) noexcept = 0;
    virtual WaitResult wait_for_frame_for(std::chrono::nanoseconds timeout) noexcept = 0;
    virtual CameraDiagnostics diagnostics() const noexcept = 0;
    virtual void request_stop() noexcept = 0;
    virtual void stop() noexcept = 0;
    virtual ~ICameraSource() = default;
};

// 当前同步入口，完整声明见 hard_sync_interface.hpp。
class IHardSyncEngine {
public:
    virtual bool on_imu_packet(const ImuSyncPacket&) noexcept = 0;
    virtual SyncAlignedPose align_camera_frame(const CameraTriggerEvent&) noexcept = 0;
};
```

契约：

- Nori SDK 正式采集配置顺序为：停止旧流并等待在途回调 → 排空旧 SDK 队列并释放视频资源 → `DeviceVideoInit` → 手动曝光、固定快门及可选增益设置/读回 → 明确写入硬触发并读回校验 → 排空可取得的 SDK 帧 → `VideoCallBack` → 开放正式回调准入 → `VideoStart`。SDK 开流期间同步调用回调也必须保留真正首帧。每轮都重新设置硬触发；曝光、触发、归还缓冲或上一轮停止失败时不启动新流，不回退自由采集。SDK 队列以 `GetFrameBuff(false,0)` / `FreeFrameBuff` 非阻塞排空，连续取得 1024 帧仍未排空视为异常并拒绝启动，不通过等待或丢前 N 帧掩盖问题。SDK 的空指针无法区分空队列和获取失败，不能据此证明传感器内部物理缓存已空。初始化全程下位机必须停止触发，就绪后才允许本轮首脉冲。
- 生产 MJPEG 链路仅在初始化非触发态经 SDK 主动取帧取得参考 JPEG 头，随后停流、排空并切回硬触发；参考帧不进入正式队列、不建立首帧基准。释放 Nori 视频及会话后，V4L2 在新句柄上申请 MMAP 缓冲；停止时取消轮询并 join，再 `STREAMOFF`、`munmap`、`REQBUFS(0)` 和关闭句柄，不复用旧完成队列。V4L2 格式/帧率读回不一致、缓冲无效、帧头修复失败或系统调用错误均明确报告，不静默回退。修复帧头后仍由已有 JPEG 解码器严格校验尺寸及数据。
- 启动日志打印配置绝对路径、SDK 所选 FourCC、尺寸、标称档位、曝光/增益读回值及 SDK 已归还旧缓冲数；退出统计包含 `sdk_buffers_drained`。标称 FPS 不是实测回调帧率，缓冲归还计数也不是传感器硬件清空证明。采集中不修改曝光/增益，不屏蔽 SDK 警告或放宽图像有效性检查。
- 回调入口尽早采样主机单调接收时间；只复制/取得拥有型帧缓冲并入有界队列，不做解码、识别、日志或串口操作。
- SDK 曝光开始与主机回调接收是不同诊断字段，均不参与设备采样时间重建。无单调曝光标志或转换失败时 SDK 时间置为 -1，`timestamp_unavailable` 增加，不丢弃图像；首帧缺失只通过异步日志报告一次设备、帧号、标志和原始时间，说明仅影响主机时间对照。真正首帧号照常保存，因此不会因时间标志缺失跳过首帧造成配对错位。
- 串口源仅接受下述固定 31 字节上行帧，parser 不拥有 UART fd，不探测或兼容旧帧。
- `imu_index` 是必需的 uint32 设备采样计数，正常自然回绕；硬同步展开序号后按 1 ms 推进。接收块序号只识别字节缺口，不补造设备序号。
- CRC 错误帧不交付；重复、倒退或半序号空间以上跳变由硬同步拒绝并计入间隙警告。`on_imu_packet()` 返回是否接受，拒绝时流水线不发布旧位姿配新数据。设备计数重启须重启采集。
- `last_trig_seq` 为必需的两字节计数：每次触发加 1，按 uint16 在 65535 后回绕到 0。首包只建立基线，后续以模 65536 差值展开并补号；0 既可能是初始值也可能是回绕值，不单独代表待机或复位。重复值表示无新触发；回退、半空间以上跳变及同分频周期连跳均在更新任何状态前拒绝，不污染序列与位姿。首个真实触发跳变时，首触发锚点取该跳变的首个脉冲（`unwrapped - advance + 1`）；若丢失脉冲数超出 `max_trig_backfill`，缺失脉冲明确返回超时错误，不改绑后续脉冲也不用主机时间猜测。设备重启须显式复位同步引擎，不根据计数 0 自动清除锁相。独立一字节 `trigger_flag` 原样传至运行时、领域样本及 CSV，仅记录，不参与同步映射或补号。

### IMU 上行协议

多字节整数均为小端，CRC 使用 CRC-16/CCITT-FALSE（初值 0xFFFF，多项式 0x1021）。

| 偏移 | 字节数 | 字段 | 编码 |
|---|---|---|---|
| 0 | 2 | 帧头 | `55 AA` |
| 2 / 4 / 6 | 各 2 | AccX / AccY / AccZ | int16，0.01 m/s²/LSB |
| 8 / 10 / 12 | 各 2 | GyroX / GyroY / GyroZ | int16，0.1 deg/s/LSB，解码后转为 rad/s |
| 14 / 15 | 各 1 | P / Y instruction | uint8，0..255 映射到 [-1, 1] |
| 16 | 2 | 外环 Y 输出 | int16，0.001 rad/s/LSB |
| 18 | 2 | 外环 P 输出 | int16，0.001 rad/s/LSB |
| 20 | 4 | `imu_index` | uint32，每个 IMU 上行帧递增 |
| 24 | 1 | `trigger_flag` | uint8，原始触发标志，仅记录 |
| 25 | 2 | `last_trig_seq` | uint16，0..65535 循环；0 不代表复位 |
| 27 | 2 | CRC-16 | 覆盖字节 2..26（共 25 字节） |
| 29 | 2 | 帧尾 | `0D 0A` |

外环两个字段均为实际角速度乘以 1000 后的整数，范围 -32.768..32.767 rad/s；不采用加速度或 deg/s 标度。

### 硬同步内部接口

- `ImuSyncPacket` 只携带必需的 uint32 IMU 序列、uint16 trigger 序列、物理量和原始 `host_rx_ms`；没有输入采样时间、触发标志或原始领域样本指针。
- `CameraFrame::trigger_event` 携带原始相机帧号、计数位宽、固定曝光微秒值、SDK 单调曝光开始时间及原始主机接收时间；`first_hw_frame_cnt` 保存 callback 在入队前捕获的真正首帧号，随每帧传递，不随图像队列淘汰，不保存强制 SDK 时间锚点。首帧号无需为 0，按合法递增的帧号差与 `first_active_trig + initial_trig_skip` 配对，不使用接收延迟猜测漏触发；重复帧、回退帧、跨半空间异常跳变及位宽切换均返回 `AlignStatus::invalid_input` 且不改变锁相或丢帧统计。对于 V4L2 MJPEG `STREAMON` 后 ISP/驱动稳定吞掉前 N 个脉冲的设备，由 `initial_trig_skip`（当前 SVGA 默认配置为 `2`）显式跳过首批被吞脉冲；初始化参考帧已在正式准入前隔离并清理。Nori 的 `buffer.sequence` 为 32 位，允许首帧为 0；不能用本地主机帧号或展开后的采集槽位冒充。
- 已确认触发沿位于 `imu_seq % trig_div == 0`，且 SDK 帧号与曝光一一对应。引擎在 IMU 的 1000 Hz 时间轴上推算触发沿，曝光中点为 `T(edge) + exposure_us * 500 ns + dt_cal_ms * 1e6 ns`。
- `SyncAlignedPose::time` 是下游唯一采集时间；图像、曝光姿态、识别结果、滤波 dt、制导请求、CSV 和录像共用。IMU 状态及发射确认时刻也在同一设备相对轴上，`source_domain=device_sequence`。接收时刻、主机发送时刻和处理耗时仅作独立诊断或 I/O deadline，不冒充采集时间，不与该设备轴直接相减。
- `latest_imu_pose()` 在首个接受样本后即有有效设备时间，初始化期间返回 `attitude_not_initialized`；`ImuPipeline::latest_state()` 对所有消费者提供同一状态，姿态有效性独立标记。原始 IMU 样本从第一个有效包起完整提交给 CSV recorder，不等相机或姿态初始化。发送端独立读取发射状态；`launch_delay` 在无相机时也可按设备时间计时，正常 PNG 仍需有效发射后图像。设备默认 `trig_div=10`，全局分频不因允许触发而重新起算。
- 设备和仿真均通过既有 `RuntimeSupervisorDependencies::hard_sync_engine` 显式注入引擎；缺少依赖时拒绝启动，监督器不再隐式构造。设备工厂 `create_hard_sync_engine(config, estimator, logger)` 必须接管一个已有 `IFlightStateEstimator`，不保留旧工厂重载。设备应用将硬同步日志接入同一运行时已有的异步端口，不回退到同步 I/O。
- 硬同步以固定 1 ms 序号时间调用原估计器，采样、曝光、发射及记录共用设备轴，不再有内外时间平移。删除内置估计器、预运动缓存和历史回溯；跨发射确认边界的插值返回不可用状态，不借用未来状态。
- SDK 未提供逐帧曝光时长，因此 Nori 硬触发要求固定曝光，使用 SDK 读回值而非流水线常量。显式 `reset_to_static_calib()` 清除姿态、设备序号分段及触发映射，下一有效 IMU 包即可建立新轴，不等待相机首帧。设备周期及触发到物理曝光的误差仍待实机验证，时间质量为 `estimated`；可选 `buffer.timestamp` 只用于独立诊断，本次不新增主机偏移估计。

## 6. 算法接口

```cpp
class IVisionDetector {
public:
    virtual ResultCode process(const CameraFrame&, TargetObservation*) noexcept = 0;
    virtual void reset(std::uint64_t generation) noexcept = 0;
    virtual ~IVisionDetector() = default;
};

class ILaunchDetector {
public:
    virtual ResultCode update(const ImuSample&, LaunchState*) noexcept = 0;
    virtual void reset(std::uint64_t generation) noexcept = 0;
    virtual ~ILaunchDetector() = default;
};

class IFlightStateEstimator {
public:
    virtual domain::FlightStateSnapshot update(const domain::ImuKinematicSample&) = 0;
    virtual void reset() noexcept = 0;
    virtual ~IFlightStateEstimator() = default;
};

class ILosEstimator {
public:
    virtual domain::DartLineOfSight estimate(
        const domain::VisionDetection& observation,
        const domain::CameraIntrinsics& intrinsics,
        const domain::Rotation3<domain::DartFrameTag,
                                domain::CameraFrameTag>& dart_from_camera) = 0;
    virtual ~ILosEstimator() = default;
};

class ILosRateFilter {
public:
    virtual domain::LosRateEstimate update(const domain::LosRateFilterInput&) = 0;
    virtual domain::LineOfSightRateSample sample() const = 0;
    virtual void reset() noexcept = 0;
    virtual ~ILosRateFilter() = default;
};

class IGuidanceLaw {
public:
    virtual domain::GuidanceOutput calculate(const domain::GuidanceInput&) = 0;
    virtual ~IGuidanceLaw() = default;
};
```

契约：

- 识别只输出 observation，不更新全局状态、不提交命令。
- Attitude 与 Launch 为同一飞行快照中的不同下游状态。设备硬同步与仿真同步均通过既有 `IFlightStateEstimator` 使用 `FlightStateEstimator`，直接消费领域样本并返回领域快照，不经过旧结果类型或适配器；每个接受的 IMU 样本只更新一次。应用负责组装，不恢复监督器的软件时间兼容入口。
- LOS/filter/guidance 的有状态实例固定由 FramePipeline 单线程调用；新会话显式 reset 清除全部状态，新起飞 generation 由 update 重新初始化。丢目标、长丢帧或时间异常只中断 LOS 角状态，不清除独立的距离积分状态。所选发射判据触发前可识别目标和计算 LOS，但不更新飞行 LOS 速率滤波器、不计算制导或下发制导指令；触发后的首个有效图像仅建立新的速率基准。
- `IGuidanceLaw::calculate()` 返回含弹道系请求的 `GuidanceOutput`；`GuidanceCommand::overload_g` 固定为 `BallisticOverloadG`，不在计算阶段做 body 选轴、限幅或协议量化。`ICommandOutputMapper::map()` 在输出边界生成含 `DartOverloadG` 的 `MappedGuidanceCommand`，设备编码器只消费映射后的命令。
- 对无效状态返回原因，不用“零向量”代表 invalid。由 Runtime 的基线兼容策略决定是否提交/不提交；不得由单个算法隐式发安全命令。

### 6.1 设备与仿真共用的状态估计

设备和仿真均使用 `FlightStateEstimator` 实现以下估计语义，参数统一来自 `[guidance]`。硬同步的独立静止阈值/窗口、运动判据、预运动回溯、初速和重力配置已删除，旧键明确拒绝；`imu_period_s` 也不再作为配置保留。`max_seq_gap` 和陀螺饱和门限只统计诊断，不替代原估计器的积分连续性判断。

`[guidance] launch_speed_mps` 的配置键保持不变，内部由 `FlightStateEstimatorConfig::launch_speed_mps` 持有，要求有限且大于零，表示发射触发确认帧采用的标定初速。触发前、确认帧和 reset 后保持该初值；确认帧不积分姿态或速度，下一连续有效 IMU 样本起，先传播姿态，再执行：

```
V_k = V_(k-1) + (ax_imu_k - gravity_mps2 * sin(pitch_k)) * dt
```

`ax_imu_k` 为输入的镖体 X 轴比力（m/s²），`pitch_k` 为当前帧俯仰角（rad），`dt` 使用实际相邻 IMU 时间戳差（s）。不回补所选判据的确认窗口，不额外扣除启动加速度基线。`acceleration` 从加速确认后的下一帧开始积分，仍可能包含剩余架上加速；`two_stage` 从离架确认后的下一帧开始积分。无效样本和非递增时间戳不更新输出状态；非递增样本忽略，无效样本中断积分连续性。超过 `attitude_maximum_gap_ms`（默认 20 ms）的断流区间不积分，恢复后从新的连续样本继续。

速度作为 `FlightStateSnapshot::speed_mps` 发布，随完整姿态写入同一历史槽并线性插值到相机曝光时刻；不外推、不跨起飞状态、起飞时刻或 generation 插值。PNG 和矢量 PN 均使用该曝光时刻速度，而非初值或最新 IMU 速度。积分结果不人为钳位为正数；速度非正时沿用两种制导律的无效输入处理，不回退为固定初速。

#### 6.1.1 可选发射触发判据和姿态积分边界

`[guidance] launch_detection_mode=acceleration|two_stage` 在启动时选择；未配置该键时仍为 `acceleration`，仓库示例配置显式选择 `two_stage`，未知值拒绝加载。估计器构造后模式固定，切换配置须重启；reset 保留模式，只清除标定、候选和触发锁存。此参数不改变重力补偿、LOS 算法或串口字节布局。

| 模式 | 触发时刻 | `launched` 的含义 |
| --- | --- | --- |
| `acceleration`（默认） | X 轴相对静止基线增量达到阈值，并连续满足确认时长 | 原单阶段加速判据确认，不保证实际离架 |
| `two_stage` | 加速确认后，再连续满足低比力离架判据 | 两阶段判据均确认 |

两种模式共用当前的静止标定、触发前非静止姿态冻结、异常保护及触发后积分。开关仅切换触发判据/时刻，不回滚旧版本的整套姿态传播或滤波实现。`LaunchPhase::launched`、串口发射标志和 match 录像窗口均跟随所选判据；`transition_time` 是该判据的确认帧时间，`LaunchReason::threshold_confirmed` 表示所选判据已满足。发射确认时锁定完整 `SensorTime`，后续样本不得改写其来源时间、时钟域或质量。估计器拒绝旧样本或无效输入时，姿态保留最近接受估计的完整时间元数据；外层状态及原始 IMU 输入仍携带本次输入时间，不将旧姿态时间值与新样本元数据拼接。

1. 待加速阶段要求比力模长接近重力、原始角速度模长不超过 `attitude_gyro_stationary_threshold_rad_s`（默认 0.05 rad/s），并连续满足 `attitude_stationary_confirm_ms`（默认且至少 200 ms）。确认前首次姿态无效；确认后用该连续段的重力矢量 EMA（`attitude_accel_filter_alpha`，默认 0.02，范围 (0, 1]）求解姿态并更新 X 轴基线。初始陀螺零偏独立取连续静止 1 s 内原始角速度的算术均值，完成前禁止启动发射检测；完成后冻结，后续静止、扰动、无效样本、断流和离架超时均不重估，仅完整 reset 后重新标定。扰动立即清除静止计时、EMA 和未完成的零偏候选；重新满足完整窗口之前保持已锁姿态，不进行陀螺传播。无效样本、断流和离架超时同样清除静止候选，并要求重新确认基线，但不覆写已锁姿态；完整 reset 清除全部标定。
2. 两种模式共用 `launch_ax_threshold_mps2`（默认 14.709975 m/s²）和 `launch_confirm_ms`（默认 20 ms）。加速确认后，`acceleration` 立即触发并锁存；`two_stage` 仅进入待离架状态，冻结校准结果但不启用制导。
3. 仅 `two_stage` 在待离架阶段使用 `launch_release_acceleration_max_mps2`（默认 3 m/s²）及 `launch_release_confirm_ms`（默认 10 ms），低比力连续确认后才触发。比力阈值必须严格低于静止校准区间，单独失重或短冲击不能绕过加速确认。
4. 仅 `two_stage` 使用 `launch_release_timeout_ms`（默认 500 ms）：加速确认后超时未确认离架，取消候选并要求重新静止校准；超时必须大于低比力确认时长，允许恰在边界完成确认。两种模式均在触发前遇到新的无效样本或超过 `attitude_maximum_gap_ms` 的断流时取消候选并要求重校准，不把不连续时长算作有效证据。重复和回退的非负时间戳优先忽略，即使载荷无效也不能清除当前检测证据或打断后续积分。

IMU worker 在新运行或代际切换时报告一次“等待 IMU 静止初始化”，在该代际首次姿态有效时报告一次“IMU 静止初始化完成”，首次判定已发射时输出一条“发射确认”日志，包含代际、设备轴上的确认时间和当前 IMU 序号；后续 IMU 采样和串口重发不重复打印。日志不依赖图像、触发序号或视觉命令；发射确认日志仅描述本地判定，不冒充发射位发送或下位机接收确认。相机提前配置为硬触发并就绪，未发射时下位机不触发、相机无图像是正常等待，不能延后配置相机而漏掉首触发。相机链路不再输出初始化等待或完成日志；首次姿态有效前仍输出无效帧供录像／显示使用，不将尚未建立的姿态历史计为时间匹配错误，也不生成非零制导请求。最新姿态已有效时，曝光时刻缺少姿态插值区间仍按原规则报警，保留设备时间轴上的历史覆盖要求，不再与主机当前时间比较年龄。

所有模式都校验完整配置，包括当前模式未使用的三项离架参数，避免切换后出现潜伏的无效配置。

这些默认值依据 2026-10-17 的单次 IMU 记录设定，必须通过更多实测确认；IMU 低比力是离架证据，不是独立硬件离架传感器。记录中的架上加速出现约 58.85 m/s² 的平台，可能存在量程饱和，因此不从该段积分反推离架速度。

### 6.2 默认 PNG 的抛物线 LOS 角速度补偿

`BallisticPngGuidance` 在角速度域扣除自然抛物线基准，不改变角度滤波器的状态。它直接使用滤波器输出的导航系单位方向 `l_N` 及切向导数 `u_N`：

```text
rho = hypot(l_N.x, l_N.z)
q_y_inertial = atan2(l_N.y, rho)
q_dot_y_measured = u_N.y / rho
q_dot_z_effective = (l_N.x*u_N.z - l_N.z*u_N.x) / rho
q_dot_y_parabola = -g0 * rho / (2 * V_actual)
s_y = q_dot_y_measured - q_dot_y_parabola
n_y = N_y * V_actual * s_y / g0
n_z = N_z * V_actual * q_dot_z_effective / g0
```

`V_actual` 使用曝光时刻同步的动态速度。姿态转换和杆臂补偿已在滤波之前完成，不再重复施加机体转动补偿。若测量速率恰好等于自然抛物线速率且横向速率为零，原始弹道请求为零，输出端不叠加保持高度的比力。

`PngCalculationTrace` 记录惯性仰角、测量速率、抛物线基准和补偿后速率。CSV 的 `los_inertial_rate_*` 与 overlay 不扣除该基准；逐帧 CSV 追加 `png_compensated_pitch_rate_rad_s`，直接记录同帧有效计算结果中的补偿后俯仰速率（rad/s），不重新计算。未计算、计算无效或算法未提供该诊断时留空；有效零速率记录为 0。此计算诊断独立于 `output_present`，没有输出快照不抹去有效的计算结果。发送端使用最新姿态将原始弹道请求映射到镖体系，再按 `control_channel` 选轴及限幅。速度、视线或最新姿态无效时拒绝输出，不用旧公式回退。

### 6.3 补偿后的惯性系双通道视线角滤波

默认工厂只装配 `PinholeLosEstimator`、`InertialAngleLosFilter` 和 `BallisticPngGuidance`。观测端保留向量接口，先完成安装旋转、曝光姿态转换和可选绝对杆臂补偿，再按原始 `atan2` 公式计算仰角、方位角：

```text
(x_u, y_u) = undistort_Brown_Conrady((u-cx)/fx, (v-cy)/fy, [k1,k2,p1,p2,k3])
v_C = [1, -y_u, x_u]
l_D = normalize(R_D_from_C * v_C)
l_N_cam = R_N_from_D(t_exposure) * l_D
r_cam_N = R_N_from_D(t_exposure) * [L_x, 0, 0]
R_hat(first) = max(los_estimated_target_distance, 1.0)
dt_exposure = t_exposure(k) - t_exposure(k-1)  // 距离有效输入的实际曝光间隔，跨越 LOS 连续段
R_hat(k) = max(1.0, R_hat(k-1) - (V_exposure(k-1)/2 + V_exposure(k)/2) * dt_exposure)
z_N = normalize(l_N_cam + r_cam_N / R_hat(k))  // 杆臂补偿开启
z_N = l_N_cam                                // 杆臂补偿关闭
q_y = atan2(z_N.y, hypot(z_N.x, z_N.z))
q_z = atan2(z_N.z, z_N.x)
```

`PinholeLosEstimator` 使用原始图像对应的内参及 `[camera] distortion_k1/k2/p1/p2/k3`，先对单点反解 Brown–Conrady 径向/切向畸变，再应用 SO(3) 安装旋转。系数默认全零，不代表实际标定结果；内参及系数必须对应处理分辨率与未翻转图像。迭代最多 50 次，归一化坐标重投影残差不大于 1e-12 才接受；非有限系数、无效径向因子或不收敛返回无效视线，不回退到未去畸变结果。估计器检查目标、有限内参、正焦距和 SO(3) 安装旋转。`InertialAngleLosFilter` 防御性单位化输入方向，拒绝非有限、模长小于 1e-12 或溢出的方向。`los_enable_lever_arm_compensation=true` 默认启用绝对杆臂补偿，使用相机相对质心的位置修正视线起点。当前识别结果不含测距，新会话或新发射代际首个有效识别帧使用 `los_estimated_target_distance` 初始化距离；后续按有效输入的实际曝光间隔与动态纵向速度梯形积分递减，跨越丢帧和丢目标区间，距离始终不小于 1 m。启用时拒绝负数、非有限速度、负曝光时间、同代际曝光时间不递增及积分溢出，不推进被拒绝输入的距离基准；关闭时不使用速度和距离，仅跳过杆臂修正，曝光姿态转换及角度滤波保持不变。

俯仰、方位各使用一个独立的二状态 Kalman：`x=[q,dq/dt]`，`F=[1,dt;0,1]`，`H=[1,0]`，`Q=sigma_a_channel²*[dt⁴/4,dt³/2;dt³/2,dt²]`，`R=sigma_q²`。首帧以当前角度、零速率、`P=diag(R,initial_covariance)` 初始化；后续帧直接更新角度观测，不再使用机体角速度前馈。协方差以与原二状态更新等价的 Joseph 形式计算；方位差分、创新和状态正确处理 ±π 跨界。

恢复的 `[guidance]` 参数为 `los_kalman_sigma_a=8`、`los_kalman_sigma_a_pitch=10`、`los_kalman_sigma_a_yaw=3.5`、`los_kalman_sigma_q=0.0035`、`los_initial_covariance=1`、`los_enable_filter=true`。噪声为标准差；通道噪声设为 0 时使用公共值，初始速率方差可为 0。关闭滤波时仍先执行姿态转换和由独立开关控制的杆臂补偿，再计算角度及帧间差分。

下游 `VectorLosEstimate` 不再是六维滤波状态，而是由滤波角度解析生成：`l_N=[cos(q_y)cos(q_z),sin(q_y),cos(q_y)sin(q_z)]`，`u_N` 为该式对时间的导数，天然满足单位长度和切向约束。公共角速率诊断保持 `dq_y/dt`、`cos(q_y)*dq_z/dt` 的定义，不能将未经投影的方位角导数送给 PNG。

新会话或新发射代际首帧只建立角度、距离和速度基准，不传播或积分占位间隔。丢目标、姿态匹配失败、时间异常或超过 `los_maximum_gap_ms` 仅清除 LOS 角度及速率连续段；恢复首帧重建零速率基准，距离仍从最近一次有效曝光的时间和速度继续梯形积分，计入缺失区间的估计路程，不将 LOS 的占位 dt 用于距离计算。仅新会话的显式 `reset()` 或发射 generation 切换恢复配置初始距离；没有当前有效观测时不使用旧 LOS 计算制导，命令按最近请求持续重发，不按主机时间自动过期。`los_camera_lever_arm_x` 仍定义相机相对质心的镖体系 X 轴杆臂；`los_estimated_target_distance` 为会话/代际首帧距离初值，不再固定用于后续帧。方位极点（单位方向水平投影小于 1e-6）无法支持角度状态，清除角状态并返回无效结果，但不重置距离。显示与 CSV 从同一滤波状态生成惯性角度和速率；首帧及滤波不可用时仅显示曝光姿态旋转后的当前观测。六维矢量滤波器、球面投影、各向同性协方差及 `inertial_los_*` 配置均已删除，不保留兼容入口。

### 6.4 镖体系控制通道选择

`[guidance] control_channel=both|pitch|yaw` 在启动时配置发送端通道选择；省略时为 `both`，未知值拒绝加载，不接受带 `_only` 的别名。修改后须重启，不在运行中切换算法状态。

| 值 | 启用输出 | 关闭输出 |
| --- | --- | --- |
| `both` | body-Y/pitch 和 body-Z/yaw | 无，保留既有合成限幅 |
| `pitch` | body-Y/pitch | body-Z/yaw 固定为 0 |
| `yaw` | body-Z/yaw | body-Y/pitch 固定为 0 |

处理顺序为：原制导律及抛物线补偿 → 镖体系指令 → 清零关闭通道 → 过载/加速度限幅。PNG 必须在 roll 转换之后选择镖体系通道，不能直接清零弹道系分量。单通道模式只限制启用轴的绝对指令，关闭轴不消耗额度；上限数值仍沿用所选制导律的现有配置，不增加增益或提高上限。通道选择不是从串口发送前简单裁剪已经合成限幅的双通道结果。

姿态、LOS/滤波和输入有效性检查仍共用完整三维状态；单通道不意味着改成二维几何，也不忽略关闭方向上的非法输入。映射后的命令、body 诊断、叠加显示和遥测反映选择后的实际指令；弹道系诊断是同一指令的坐标转换，可能仍有两个非零分量。`PngCalculationTrace::requested_overload` 和 `GuidanceDiagnostics::requested_overload` 只保存计算阶段的原始弹道系请求，不含发送时刻的选轴或限幅结果。输出阶段由 `CommandMappingTrace::raw_navigation_overload` 保存原始弹道系请求（字段名中的 navigation 是历史命名，不表示导航系），`after_overload_limit` 保存选择和过载限幅后、加速度限幅前的弹道系表达；最终 `body_overload`、`body_acceleration` 和 `ballistic_acceleration` 对应同一映射命令。

`CommandMappingTrace::unlimited_body_overload` 保存同次发送映射完成机体系转换和 `control_channel` 选择后、两级物理限幅及协议量化前的 P/Y 请求，正常 PNG 与固定指令模式均提供。它只用于诊断，不参与编码；无有效映射时为空，有效零请求与缺失记录明确区分。逐帧 CSV 追加 `body_overload_y_unlimited_g,body_overload_z_unlimited_g` 两列，直接采用该快照，保留 double 往返精度；无快照或诊断未提供时两列同时留空。它们与已有的最终 `body_overload_y_g,body_overload_z_g` 共用 `output_mapping_timestamp_ns`，读取方不得混入弹道系量或从限幅后值反推。

串口字节布局、发射/识别标志和失效清零策略不变；仿真复用同一原配置和算法工厂。

## 7. 控制和观测输出接口

`FramePipeline` 通过独立的 `CommandSink::try_submit()` 提交 `GuidanceCommand` 弹道系请求，不提交预先映射好的 body 指令。当前正常 PNG 输出流程为：

```text
GuidanceLaw::calculate() → GuidanceOutput / GuidanceCommand（曝光时刻的弹道系请求）
  → CommandSink::try_submit()（串口端仅发布最新请求到 mailbox）
  → CommandOutputProcessor::prepare()（取得输出时刻、最新 IMU 状态及有效性上下文）
  → ICommandOutputMapper::map()（roll 转换 → body 选轴 → 两级限幅 → 按需量化）
  → CommandMappingResult（MappedGuidanceCommand + CommandMappingTrace）
  → 输出适配器执行编码/写入或提交
  → CommandOutputProcessor::complete()（发布 CommandEmissionSnapshot 并完成同帧凭据）
```

串口端每次周期发送及重发都重新映射最新请求，不重发缓存的旧 body 指令；仿真端在收到新请求时执行映射。输出映射不得执行 I/O，协议适配器不得重新执行制导律、坐标转换或物理限幅。

所有模式（包括 `launch_delay`）的 `MappedGuidanceCommand::source_frame_id/source_time` 均原样保留请求来源，完整时间元数据不因调试计时、最新 IMU 或实际映射时刻而改变。空视觉邮箱的来源时间保持无效，不伪造为 IMU 时间。`launch_delay` 仍只用最新 IMU 时间减锁定的发射时刻计时；映射姿态时间和发送端时钟分别位于 `CommandMappingTrace::attitude.time/emit_time_ns`。三类时间用途独立，改写来源时间会破坏同帧回执匹配，并使观测 worker 等待超时、淘汰队列中的中间帧。

观测输出使用 `RuntimeOutputPorts` 中的窄接口，帧输出消费不可变的 `ProcessedFrame`（包含共享图像所有权、时间戳和 `source_frame_id`）：

- `IVideoRecorder`：`start/reset/record/cancel/stop/last_error`。
- `ITelemetryRecorder`：与视频 recorder 相同的生命周期和逐帧记录接口。
- `IVisualizationSink`：`start/reset/publish/cancel/stop/last_error`。
- `IImuRecorder`：接收 `domain::ImuKinematicSample`，以非阻塞 `try_record` 提交，并提供 `SinkDiagnostics`。
- `IAsyncLogger`：接收固定大小的 `RuntimeLogEvent`，提供诊断并在停止时 flush。`AsyncInfoLogger` 只尝试取得生产者锁；锁竞争或队列满时立即拒绝该事件并增加 dropped_count，不等待其他生产者，也不回退到同步 I/O。未注入 logger 或 logger 未运行时不输出日志。启动错误和运行期故障由 `last_error()` 保留，App 决定如何展示。

`SinkDiagnostics` 记录 enabled/healthy、accepted/dropped/failure 计数、队列深度/容量和 sink 自身的 `last_error`。`RuntimeOutputDiagnostics` 分别命名 video、telemetry、visualization、IMU recording 和 logging；未启用 sink 的快照为 disabled、healthy、计数为零。

每个启用的帧 sink 由独立的有界 latest-frame 队列和 worker 服务。队列满时只丢弃该 sink 最旧的待处理帧；`FramePipeline` 仅执行有界队列 fan-out，不在制导/命令路径执行编码、文件或网络 I/O。图像像素通过共享所有权传递，不深拷贝。IMU recorder 和 logger 分别使用独立队列/worker；IMU 队列满仍按既有策略触发运行时故障，日志丢弃、写入或 flush 故障只更新日志诊断，不升级为制导故障。

视频、遥测或可视化 worker 失败仍报告既有 frame-output 故障并取消 runtime；IMU 记录提交失败仍报告运行时故障。该阶段不启用可选输出失败后继续制导的策略。命令 writer 与观测输出队列绝不共用。

串口协议编码适配器将已映射的 `MappedGuidanceCommand` 编码为与 `main` 一致的 14-byte 下行帧，不执行 PNG 或坐标变换。body-y/body-z 分别映射 pitch/yaw，以 0.01 g 编码为小端 int16；制导输出无效时 pitch/yaw 编码为零；正常制导的识别位独立取最近提交命令的视觉结果，不按主机时间过期。

串口发送端通过输出上下文传入协议量化步长，正常 PNG 和固定过载均在 body 选轴、两级连续限幅后完成量化。优先最近舍入；若舍入后合成过载或合成比力超限，每轴最多向零减一个 LSB，选取满足两个上限且最接近连续指令的候选，不将圆形合成限幅退化为逐轴限幅。协议编码与映射共用编码倍率，编码不再改变最终命令的物理值。命令、body 过载／比力、最终弹道诊断、合成值及相位均基于量化后的值，回执、CSV 和显示使用同一快照；`raw_navigation_overload` 和 `after_overload_limit` 保留原连续阶段含义。量化触发的限幅计入对应限幅标志。仿真输出不设置量化步长，保留连续精度。

`SerialCommandSink` 从发送线程启动起按 `[command].send_rate_hz` 周期发送，默认 100 Hz（10 ms），允许 1～1000 Hz；图像采集目标仍为 120 FPS，实际制导计算频率由图像处理决定。

- 生产者使用现有 latest-value mailbox 发布最新结果，发送线程仅采样最新值，不积压 FIFO、不插值。
- 结果更新较慢时持续重发最近请求，来源图像时间和 frame ID 不变；不根据主机提交时间、曝光年龄或姿态年龄使请求过期。健康未检出不刷新邮箱，因此也不会自动撤销最近非零请求；必须由新请求、复位、停止或故障覆盖／终止输出。
- 采集与输出不再用主机当前时间校验曝光是否超前、帧龄、姿态年龄或时间元数据所属时钟域。相关年龄和提交超时配置已删除，旧键拒绝加载。硬同步配对、设备序号连续性、算法 dt、代际、姿态与物理量有效性检查仍保留。
- 发射标志始终来自当前代际最新 IMU，未发射为 `0`、已发射为 `1`，不依赖视觉邮箱。新代际及重启清除视觉缓存，正常制导收到新命令前发送零过载和零识别位，发射位仍跟随 IMU。
- 取消或停止会唤醒发送线程并停止周期发送；串口写失败计数保留，调度或写入延迟只跳过错过的周期，不突发补发。

100 Hz 是调度目标而非硬实时保证，断线、进程退出后的执行端行为仍须由下位机 watchdog 保证。仿真命令 sink 按新结果处理，不做周期重发。

运行时独立线程提供**仅报错、继续运行**的断流看门狗，不恢复帧龄或命令过期控制门控：

- `[guidance].imu_stream_timeout_ms` 默认 500 ms，`camera_stream_timeout_ms` 默认 1000 ms，均须为正整数；公共 `RuntimeSupervisor::start()` 也校验这两个阈值。
- IMU 按本次运行中同步引擎接受的有效样本数检测，从监测线程启动开始计时，包含一直没有首个样本的情况；不要求姿态已初始化或已有相机帧。
- 设备相机按成功捕获且图像有效的帧数检测：当前代际 IMU 判定已发射后，须观察到输出快照中的同代际发射位为 1 且处置为 `serial_written` 才布防，从观察到成功写出的时刻等待首帧；不要求视觉命令有效或已有识别。尚未观察到成功写出时，使用 `camera_stream_timeout_ms` 对输出等待独立计时，超时仅报告一次“发射位输出超时”，不误报相机断流；后续观察到成功写出时报告恢复并重新计时。写入成功仅表示本地串口交付，不代表下位机接收确认。布防后不会因后续单次发送失败解除相机监测；未发射或切代时解除布防。仿真不使用下位机硬触发握手，仍在本代际已发射时直接布防。接收到目标未检出的图像仍算供数正常，不把目标丢失当断流。
- 设备相机断流日志附带当前上行 `last_trig_seq`：0 可能是初始值或回绕值，不能单独判断是否已触发；非零表示下位机已报告触发但相机无有效帧。该字段不是相机物理输入脉冲的确认。
- 使用主机 `std::chrono::steady_clock` 记录观察到的输入进度，不比较 SDK、IMU 或注入时钟的时间值。线程每隔较小阈值的四分之一检查一次，间隔限制为 1～50 ms；正常调度下观察进度和报告都存在轮询延迟，不作为硬实时保证。
- 同一段断流只提交一次错误日志，恢复供数后提交一次恢复日志并允许下次断流再次报错。错误同时保存于 `last_error()`，恢复不清空历史错误，下次 `start()` 清空；没有 logger 时仍可查询错误。断流不置 `faulted()`，不取消源或输出，不提交归零命令，也不改变最近请求的持续重发行为。已锁存的真实故障错误不被看门狗覆盖。
- 线程与采集/IMU worker 独立，源无限等待时仍可报错。停止/取消唤醒监测线程，停止在关闭 logger 前 join；重启清空计数与报警状态。明确的源错误仍遵循原有致命故障路径，并非被降级为断流告警。

输出映射器的会话状态必须显式重置：`ICommandOutputMapper::reset()` 清除调试目标锁存、首次触发时间和缓存代际，保留配置及物理限制；首次触发时间的零值合法。`CommandOutputProcessor::reset()` 同时清空映射器状态、输出快照和尝试编号，允许新会话重用相同 generation；`invalidate()` 清空映射器状态和快照，但保持尝试编号递增。串口和仿真输出的启动均走该重置路径，换代在各输出端的发送屏障内清理；重置不得与在途 `prepare()/complete()` 并发。不能仅依赖 generation 数字变化隔离两次运行。

固定过载模式 `launch_delay` 和 `target_detected` 的发射位均来自当前代际的最新 IMU 状态，不依赖视觉邮箱存在命令。触发前输出发射位随 IMU、识别位 `0` 和零过载，保留下位机原上升流程；`launch_delay` 用最新 IMU 的设备/仿真时间减发射确认时刻，延迟和持续时间都在该轴上计时，程序启动后的等待不消耗延迟，提前识别不置识别位也不改变计时。`target_detected` 仅由自身标记为发射后的识别结果首次触发，不要求该帧 LOS 速率或制导请求有效；其触发起点和持续时间均按最新 IMU 的设备/仿真时间计时。触发后识别位为 `1` 并发送限幅后的固定过载；识别模式的目标丢失不撤销已触发锁存。两种固定模式均不依赖 SDK 首帧，主机发送时钟跳变或等待不能推进它们的计时；IMU 不推进时计时不推进。持续时间结束后过载归零，识别模式保留识别锁存位，延迟模式识别位归零；会话重置清除识别锁存。两种模式仍受代际、IMU 发射状态和停止／故障门控约束，门控拒绝时不输出非零过载或调试识别位。

| 字节位置（从 0 开始） | 含义 |
| --- | --- |
| 0..1 | 帧头 `AA 55` |
| 2 | 发射标志：所选发射判据未确认为 `0`，确认后为 `1`（原 Roll 字节） |
| 3 | 正常制导识别位：最近发射后命令识别到目标为 `1`，未识别或未提交为 `0`；固定模式按上述触发契约 |
| 4..5 | Yaw 过载 |
| 6..7 | Pitch 过载 |
| 8..9 | 保留，固定 `0` |
| 10..11 | CRC-16/CCITT-FALSE，小端，覆盖 bytes 2..9（含发射标志和识别位） |
| 12..13 | 帧尾 `0D 0A` |

正常制导（`debug_mode=disabled`）的发射位始终来自当前代际最新同步状态：正式设备与仿真均以第 6.1 节所选原估计器判据为准；未确认、无当前代际状态或复位后为 `0`。即使尚无视觉命令，发射确认后也周期发送发射位 `1`、识别位 `0` 和零过载。目标丢失或制导失效均不清除 IMU 已确认的发射状态。

正常制导的识别位来自自身标记为发射后的最近视觉命令，不与 PNG 有效性绑定。触发后的首个有效识别图像仅建立速率基准，发送 `(发射位=1, 识别位=1, 零过载)`；后续制导有效时才发送非零指令。健康未检出不刷新邮箱，持续沿用最近请求，不按主机时间自动清零过载及识别位；图像或观测异常则及时提交零指令覆盖旧值，不新增识别锁存。触发前不提交制导命令；曝光时刻早于确认的历史图像，包括插值区间跨触发边界的图像，不得借用最新 IMU 的已触发状态更新识别位或过载，周期发射位仍独立跟随 IMU。运行时故障清零时识别位为 `0`。下位机须按此布局解析，不再将 bytes 2..3 解释为双字节 Roll 过载。IMU 上行帧采用第 5 节定义的 31-byte 布局，下行控制帧不受此次上行扩展影响。

## 8. 运行时组装和输出模式

App 是唯一 Composition Root。`make_runtime_output_ports` 按既有 `output.mode` 装配：

| `output.mode` | 帧输出 | 其他输出 |
|---|---|---|
| `debug` | 连续本地视频 + 逐帧遥测 CSV | IMU CSV + 异步日志 |
| `match` | 起飞窗口本地视频 + 逐帧遥测 CSV | IMU CSV + 异步日志 |
| `rtsp` | RTSP 可视化 | IMU CSV + 异步日志 |

`RuntimeSupervisor` 持有输出端口并统一管理 start/cancel/close/join/stop 生命周期。`FramePipeline` 向每个帧输出 worker 独立提交同一 processed-frame snapshot；`ImuPipeline` 将 IMU 样本提交给独立 recorder。match 模式的视频与遥测 sink 共享路径及 generation/window 协调元数据，但保留独立队列、writer、错误状态；两者均成功完成窗口后释放共享路径并产生一次携带 generation 的完成通知；本轮后续帧不重复录制。独立轮次维护线程按当前代际最新 IMU 时间减发射确认时刻计算窗口时长，达到 `match_window_duration_ms` 即屏蔽已发射状态对发送端的可见性，使发射位、识别位和过载均归零，不等待视频编码或 CSV 落盘，也不依赖下一张相机帧；维护线程每 10 ms 检查一次，实际归零还受线程调度和周期发送影响。随后暂停并回收相机采集/处理 worker，关闭各帧输出队列；各 sink 独立排空已接收帧并保存完整窗口，空窗口也可完成。只有消费到双 sink 保存成功通知且观察到本轮新的全零命令成功 `serial_written` 后，才重新配置相机、排空旧采集缓冲并重建 callback 首帧基准，随后通过发送代际屏障切入下一轮，重开帧输出队列及其 worker，再重启相机 worker。旧代命令及输出帧作废，IMU 唯一消费线程在新代首个样本重置硬同步、姿态、零偏与发射判据，重新连续静止校准后允许再次发射；新代首个状态发布前不向消费者暴露旧代快照。IMU 接收、全量记录与独立断流监测不中断，各轮设备相对时间重新起算；相机断流监测在复位期间解除布防。归零写入失败时保持零输出并等待恢复，不能开启下一轮；相机重配失败明确报故障。下位机须在收到发射位 0 后停止触发、再次收到 1 才恢复；本地写入成功仍不代表下位机接收确认。仿真以 `transport_accepted` 确认本地归零交付，相机取消不终止共享 IMU 会话。保存失败、停止时保存未满窗口、连续录像和 RTSP 均不触发自动复位。各文件可能因独立队列丢帧而包含不同帧子集，使用遥测 CSV 的 `source_frame_id` 关联原始帧，不依赖行号或视频帧序号一致。

录像、逐帧 CSV 和 RTSP 的输出过载、输出姿态只使用同一来源请求的首次实际输出尝试，不在图像处理结束时立即读取 `latest_emission()`。`FramePipeline` 在同一代际屏障内先登记 `CommandEmissionReceipt` 再提交请求；发送端 `complete()` 按来源帧、代际和来源时间填入一次性结果，后续重发不改写该结果。各观测 worker 独立有界等待：串口上限从登记时刻计算，为一个发送周期加两次串口写超时（可能存在的在途写入及本次写入），同步仿真输出不额外等待；等待只影响观测快照是否缺失，不改变命令输出，不阻塞制导或串口线程。等待期间的取消、停止和换代会结束等待；`reset()/invalidate()` 将未完成凭据置为空。被 mailbox 覆盖、从未提交或等待到期仍无结果的帧保留缺失值（CSV `output_present=0`、过载和输出时间列留空、`output_status_code` 写明原因，画面 `N/A`），不借用其他帧或重新计算预览。处理器只保留凭据弱引用，丢弃的观测帧不会积压发送历史。

逐帧 CSV 与录像／RTSP 的 LOS 展示共用导航惯性系快照：`los_inertial_q_y_rad` 为仰角，`los_inertial_q_z_rad` 为方位角；有效滤波帧从同一份滤波方向与导数产生角度、角速度，包含杆臂修正，但不扣除制导律局部使用的抛物线基准。`los_inertial_rate_q_y_rad_s` 为仰角导数，`los_inertial_rate_q_z_rad_s` 保持横向有效角速率 `cos(q_y) * dq_z/dt` 的定义，不是直接的方位角导数。触发前、建基准帧及滤波速率不可用时，角度仅为用曝光姿态旋转到导航系的当前观测，内部速率有效位为 false，CSV 的 `los_inertial_rate_status_code` 为非零原因码；没有观测或处于仰角极点时不得将占位零值解释为有效角度。画面标注 `Inertial LOS` 和 `Inertial LOS rate`，单位分别为 ° 和 °/s。

逐帧 CSV 用 `imu_roll_rad,imu_pitch_rad,imu_yaw_rad` 替换原三轴 IMU 角速度列，同时移除重复的旧 pitch/roll 列。三轴角与画面的 `Exposure attitude` 都从插值到 `frame_timestamp_ns` 的同一完整姿态矩阵提取，不使用发送时刻的最新姿态，也不直接积分日志中的角速度。欧拉角约定为 `R_N_from_D = R_Y(-yaw) R_Z(pitch) R_X(roll)`；俯仰极点选取 yaw=0 的等价姿态。CSV 单位 rad，画面单位 °；姿态无效时 CSV 三列留空且 `imu_attitude_status_code` 记录非零原因码，画面显示 N/A。yaw 是局部导航系相对航向，不是绝对航向。逐帧 CSV 共 39 列（最后四列为 `png_compensated_pitch_rate_rad_s,body_overload_y_unlimited_g,body_overload_z_unlimited_g,generation`），删除与全流程 IMU CSV 重复的 `imu_acceleration_x_mps2,imu_acceleration_y_mps2,imu_acceleration_z_mps2,servo_control_p_normalized,servo_control_y_normalized`，同时删除与曝光帧时间恒等的 `imu_timestamp_ns`，统一通过 `frame_timestamp_ns` 关联 IMU 时间轴。保留曝光姿态三轴角、姿态有效位和发射状态，这些是处理状态而非原始 IMU 记录。本次 CSV 字段结构不保留旧别名，读取方须按表头取列。

**CSV 有效性原因码**：与主分支统一，五个旧布尔列依次替换为 `imu_attitude_status_code,los_inertial_status_code,los_inertial_rate_status_code,guidance_status_code,output_status_code`，位置不变，除末尾新增的 `generation` 外字段结构不变，总列数为 39，不保留旧列名。使用 `GuidanceInvalidReason` 的显式稳定数值；`0` 才表示有效，非零包括失败、等待和未执行。`vision_found,imu_launched,output_present` 仍使用 0/1。

| 码 | 名称 | 含义 |
| --- | --- | --- |
| 0 | none | 本阶段有效，包括有效零过载 |
| 1 | launch_not_confirmed | 所需的发射状态尚未确认 |
| 2 | stale_input | 观测被上游判定为陈旧 |
| 3 | no_target | 本帧正常未检测到目标 |
| 4 | invalid_los | LOS 方向无效、非有限或退化 |
| 5 | invalid_rate | LOS 角速率或导数无效 |
| 6 | invalid_attitude | 姿态无效或旋转矩阵不可用 |
| 7 | algorithm_rejected | 制导计算、数值结果或输出量化被拒绝 |
| 8 | not_evaluated | 本阶段未执行，查看上游阶段或 guidance 原因 |
| 9 | imu_initializing | 尚无 IMU 状态或静止初始化未完成 |
| 10 | imu_history_unavailable | 曝光时刻缺少可用 IMU 插值区间 |
| 11 | imu_history_too_old | IMU 插值区间年龄超限（当前硬触发流程不产生） |
| 12 | attitude_history_unavailable | 曝光时刻缺少可用姿态历史 |
| 13 | non_increasing_timestamp | 相机曝光或距离积分时间不递增 |
| 14 | los_initializing | 首次观测、重捕获或新代际只建立 LOS 基准 |
| 15 | los_gap | LOS 间隔超过上限，本帧重建基准 |
| 16 | invalid_timestep | LOS 更新间隔非法，或连续段内间隔非正 |
| 17 | output_not_submitted | 本帧没有提交输出请求 |
| 18 | output_replaced | 较新请求已完成输出尝试，本帧请求被邮箱跳过 |
| 19 | output_wait_timeout | 观测等待截止时尚无同帧发送回执，不断言永远未发送 |
| 20 | output_invalidated | 会话重置或代际切换使未完成回执失效 |
| 21 | output_cancelled | 等待回执时取消或停止 |
| 22 | generation_mismatch | 请求、最新状态或观测不属于当前代际 |
| 23 | output_receipt_mismatch | 回执与本帧的来源、代际或曝光时间不一致 |
| 24 | io_rejected | 实际输出 I/O 失败，优先于映射结果记录 |
| 25 | debug_inactive | 固定过载模式等待触发或输出窗口已结束 |
| 26 | output_disabled | 当前输出门控未启用 |
| 27 | command_expired | 请求自提交时刻起已超时（当前硬触发流程不产生） |
| 28 | invalid_source_time | 来源时间无效或时间轴不符（当前硬触发流程不产生） |
| 29 | future_source_time | 来源时间晚于发送时间（当前硬触发流程不产生） |
| 30 | source_too_old | 曝光到发送年龄超限（当前硬触发流程不产生） |
| 31 | invalid_attitude_time | 杆臂补偿姿态时间无效 |
| 32 | attitude_too_old | 姿态到发送年龄超限（当前硬触发流程不产生） |
| 33 | invalid_configuration | 输出映射配置非法或映射依赖未绑定 |
| 34 | state_source_failed | 获取输出状态、发送时钟或门控时发生异常 |
| 35 | los_pole | LOS 仰角极点不能支持方位角/角速率状态 |
| 36 | invalid_speed | 杆臂补偿速度非法或距离积分数值溢出 |
| 37 | filter_rejected | 角度 Kalman 更新数值或协方差被拒绝 |
| 38 | invalid_frame | 视觉检测器明确拒绝图像输入 |

原因在实际处理/拒绝位置产生，经帧快照或回执传给 CSV，不根据最终零过载反推。上游提前返回时，下游未执行阶段保留码 8，`guidance_status_code` 保留中断制导链路的实际原因。首帧 LOS 角度可有效，而速率、制导及同帧无效零输出为码 14。`output_status_code` 在没有输出快照时也始终写入，物理输出值不填零；`output_present=1` 只表示存在同帧尝试，不保证 I/O 成功。取消、换代或队列丢弃的帧可能不落盘，码 21/22 不保证各有一行。沿用主分支码值不代表恢复主机时间年龄门控；本次只同步诊断，不改变硬同步、邮箱、指令发送或窗口复位策略。

全量 IMU CSV 保留物理量和舵机 P/Y 参数，元数据列为 `outer_loop_y_rad_s,outer_loop_p_rad_s,imu_index,trigger_flag,last_trig_seq`；外环单位 rad/s，固定三位小数。IMU 序号保留 uint32，trigger 序号为 uint16，原触发标志仍为独立 uint8 数值列。仿真使用会话本地 IMU 序号、待机 trigger 和零触发标志，不保留空设备序号兼容。`sample_index` 只是文件行号，`timestamp_ns` 必须来自同步结果。末尾记录 `received_timestamp_ns,generation`，全量 IMU CSV 共 17 列；`received_timestamp_ns` 直接记录输入样本的主机单调接收纳秒时间，不进行设备固定周期重建，不是 CSV 写入时间；硬触发分支不恢复已删除的 `measurement_latency_ns` 补偿。仿真或缺少接收时间时留空，不用设备时间或 `SensorTime::source_time_ns` 代替。逐帧 CSV 的接收时间列仍从原始 trigger 事件派生，仿真未提供真实接收时间时留空，不在 `CameraFrame` 中重复存储。设备的 `timestamp_ns/frame_timestamp_ns/output_attitude_timestamp_ns` 使用设备相对轴，`received_timestamp_ns/frame_received_timestamp_ns/output_mapping_timestamp_ns` 是独立的主机接收/发送时间，不能直接相减推断延迟。

IMU 与逐帧 CSV 均以末列 `generation` 记录同一发射代际。IMU 样本在同步引擎接受时、同一代际屏障内写入该值，后台写入不得读取可能已切换的当前代际；逐帧日志使用该帧的 `flight_state.launch.generation`。全量 IMU 文件跨轮持续写入，`sample_index` 不复位；`timestamp_ns` 每轮重新起算，不能单独作为跨轮关联键。MATLAB 先按逐帧 CSV 的 `generation` 选取 IMU 原始行，再按曝光时标裁剪；多轮目录须选择具体逐帧 CSV，不按数值相近的时间范围猜配。未含代际的旧单轮日志仍按原规则读取，缺少代际且无法唯一确认轮次时明确报错。

MATLAB 保留原有 IMU 和内录两组四子图，默认 `auto`，移除仅六轴通道模式及时间回退分段入口。输出过载按同次映射采用的 `output_attitude_timestamp_ns` 在设备轴上对齐，明确标注这只是姿态时刻，不是实际串口发送时刻；`output_mapping_timestamp_ns` 保持主机映射时间的原义，只作独立诊断，缺少设备姿态时标时不借用曝光或主机时间补点。新日志导出按 `generation_N` 隔离，图表和统计只覆盖所选轮次。

录像与 RTSP 在左上角共用 `Lever-arm distance: 12.34 m` 距离展示，位于两行 LOS 数据之后，保留两位小数。距离直接来自滤波器 `sample()` 的本帧实际补偿距离，经 `GuidanceOverlay` 和显示映射传递，不在可视化端重新积分，也不依赖角速率有效位：首帧建基准后即可显示配置初值，后续显示积分后的距离，下限为 `1.00 m`；关闭杆臂补偿、尚未初始化、丢失目标或输入异常导致角状态无效时显示 `N/A`，不沿用上一帧显示值；内部距离仍保留，恢复角度基准帧即可显示跨缺失区间积分后的距离，不回到初值。读取诊断快照不推进时间、不改变补偿或滤波行为。

录像与 RTSP 使用同一绘图实现：保留搜索 ROI 的红色边框和目标蓝色边框；数据及底部目标状态文字统一为白色，不再绘制中央姿态十字、参考圆或目标中心红色标记。目标中心坐标仍用于 LOS 计算和 CSV 记录；识别面积阈值仍用于检测，但不再通过结果结构传递参考圆的绘图参数。

**QVGA / VGA / SVGA 分辨率适配：**默认 `config/mosas_guidance.conf` 的采集、全幅初始 ROI、本地录像和 RTSP 尺寸统一为 800×600；棋盘格采集和视觉回放工具的默认尺寸/ROI 同步调整。宽不超过 320 且高不超过 240 的图像，初始搜索和丢失后的重捕获直接以原像素扫描配置的 `initial_roi`，不进行全局池化；锁定后只扫描目标框外扩的局部 ROI，丢失帧先返回未检出，下一帧再执行初始搜索。640×480、800×600 等较大画幅保持半分辨率全局粗筛、原像素候选 ROI 精检和局部跟踪的既有链路。识别坐标始终属于采集图像，不随推流尺寸改变。

默认 SVGA 内参暂按原 MATLAB 640×480 标定的 `fx/fy/cx/cy` 乘 1.25 估算，归一化畸变系数不变，仅适用于同视场等比例放大且像素中心约定一致的情况，并非 800×600 实测标定；裁切、传感器读出模式或光学条件变化时必须重新标定，上场前须核对实机参数。默认保留 MJPEG / 120 fps UVC 档位和 `trig_div=10`；SDK 必须实际枚举 800×600 对应档位，否则启动报错，不回退。实际硬触发及设备录像为 100 Hz，4000 ms 的 BGR 窗口约 576 MB；启动按 120 fps 保守校验约 691.2 MB，内存上限仍为 1,105,920,000 bytes，不含其他对象和编码缓存。HSV 阈值、最小面积及跟踪余量不随尺寸调整。

QVGA 可视化顶部四行依次为 `LOS(deg)`、`dLOS(deg/s)`、`D=... m FPS=...` 和三轴 `g`；底部三行显示曝光 `Att(deg)` 的 roll/pitch、`Yaw(deg)` 与发射阶段、`Out(deg)` 的输出 roll/pitch，最下方仍为目标状态。字号默认 0.36，长数值按整行实测宽度收缩而不截断；数值精度、有效位和 `N/A` 语义不变。所有分辨率均不绘制中心姿态十字及其描边，避免遮挡小目标；VGA/SVGA 保持既有标签、字号和位置。

`config/mosas_guidance_qvga.conf` 为独立的 YUYV 320×240 / 120 fps 档位模板，随安装分发，不改变默认 SVGA 配置。通过 `scripts/run_guidance.sh --config config/mosas_guidance_qvga.conf` 选择该模板，不复制或覆盖默认文件；安装版使用所需配置的实际路径。SDK 必须实际枚举该格式/尺寸/帧率组合，否则启动报错，不静默回退。120 fps 是 UVC 档位，当前 1000 Hz IMU 配合 `trig_div=10` 的实际硬触发和录像容器帧率仍为 100 fps；整数分频不能精确产生 120 Hz，本适配不改变硬同步协议。

QVGA 模板中的内参保持原 640×480 标定的 `fx/fy/cx/cy` 乘 1/2 的初始估计，即当前默认 SVGA 估算值的 0.4 倍；畸变参数不缩放，并非 QVGA 实测标定；同视场等比例缩小才可据此验证，传感器裁切/读出方式或像素中心约定改变时必须重新标定，上场前须核对实机参数。HSV 阈值、最小面积和横纵各 40 像素的跟踪余量暂不修改，避免未经实测改变检出行为。

本地录像始终跟随 `camera.width/height`，QVGA 模板的 RTSP 尺寸同为 320×240，避免输出时放大。每帧 BGR 像素为 230400 字节，是 VGA 的 1/4；4000 ms / 100 Hz 窗口约 92.16 MB，启动按 120 fps 档位保守校验约 110.592 MB，仅指像素，不含其他对象及编码缓存。此缩减来自原生尺寸，无需更改缓存上限或丢帧策略。离线 `vision_replay.py` 的旧叠加遮罩与标记识别不属于本次适配，回放紧凑叠加录像时须另行核对其遮罩配置。

输出诊断由 `RuntimeSupervisor::output_diagnostics()` 汇总，应用周期性及退出时显示。输出故障策略、命令生成/提交顺序、坐标换算和传感器协议保持不变。

### 8.1 当前源码边界

- `include/mosas/runtime/processed_frame.hpp`、`log_event.hpp`、`output_diagnostics.hpp` 分别定义帧快照、日志事件和诊断值；`output_ports.hpp` 定义窄输出接口和注入所有权集合。日志生产者不需要包含具体 logger 的头文件。
- `include/mosas/output/` 声明具体输出适配器，`src/output/` 实现录像、CSV、RTSP 渲染与发送。`RtspVisualizationSink` 保持首帧懒启动，不在 Factory 或 supervisor 中执行网络工作。
- App 通过公共 `output/recording_paths.hpp` 分配一次运行的录制路径；会话标识生成是 `src/output/recording_session_id.hpp` 声明的私有实现，禁止跨模块相对路径包含。
- `src/app/output_factory.cpp` 只做模式选择、配置转换和组件组装；`src/runtime/` 下的 pipeline、dispatcher 及协调器头文件继续保持私有。
- 此处输出接口仍属于现有 runtime 边界，使用 runtime 的相机帧类型；不将其仅改名搬入 `ports/`，以免引入 `ports → runtime` 的反向依赖。

## 9. 相关验收测试

- **接口与队列**：`output_contracts_test` 检查窄端口与 disabled-neutral 诊断；`multi_output_dispatcher_test` 验证阻塞 sink 不影响其他帧 worker、队列丢弃和错误按 sink 隔离。
- **内录整轮复位**：`recording_round_completion_test` 验证双 sink 完成屏障及一次性通知；`runtime_round_reset_test` 验证设备计时到时即归零（无新相机帧且保存仍阻塞）、保存未完成或归零写入失败均阻止重布防、旧通知不重复切代、第二轮重新校准/发射、非零触发与相机帧号配对及新时间轴；`local_recorders_test` 验证没有窗口结束帧时仍排空队列并保存两轮独立配对文件、保存失败及停止保存部分窗口不触发复位。
- **断流看门狗**：`runtime_stream_watchdog_test` 验证无首样本、源阻塞时独立报警、单次去重、恢复再报警、相机发射前不布防、发射位写入失败时只报输出等待超时、写入恢复后重新等待首帧、布防后发送失败不解除监测、触发序号诊断、固定时间戳持续供数不误报、报警不停止/清零、停止与重启重置，以及非法阈值拒绝启动；默认算法测试验证阈值配置解析。
- **运行时集成**：`runtime_output_isolation_test` 在视频 worker 被同步屏障阻塞期间，逐帧释放相机输入并验证 command submit 与遥测 worker 仍继续；`runtime_supervisor_lifecycle_test` 覆盖故障取消、输出完成后保留发射状态与代际、停止和重启。
- **观测坐标与时间**：`runtime_supervisor_test` 验证建基准帧的导航系角度及有效滤波帧的同源 LOS 角度/速率；`output_mapping_test` 验证曝光矩阵的三轴姿态提取、时间插值和俯仰极点约定；`local_recorders_test` 验证 39 列 CSV 表头不含原始 IMU 重复项、无效姿态留空、独立于输出快照的补偿速率、限幅前 P/Y 精度与有效零值，以及 CSV 与显示数据一致，并通过真实遥测 worker 和 CSV writer 验证异步发送回执、首次输出不被重发覆盖、未发送留空与已发送零指令的区别，以及未提交、被覆盖、等待超时、重置、回执失配和 I/O 失败的状态原因码。
- **设备相对时间**：`test_hard_sync` 验证无 SDK 时间也可配对、首包时间有效但姿态未初始化、回绕/丢包、相机及触发计数的重复/回退拒绝、首批 IMU 丢包首触发锚定及回填不足超时、半曝光和标定偏移；`imu_pipeline_test` 验证无相机时完整记录初始化及发射前后样本、保留原始零偏、拒绝重复/倒退及切代日志去重；`runtime_supervisor_test` 验证无图像时也有初始化等待和完成日志；`serial_output_consistency_test` 使用真实硬同步、两阶段发射判据和伪终端，验证没有相机首帧或视觉命令时也能下发发射位、每轮仅输出一次发射确认且重启重置；`command_output_mapper_test` 验证 `launch_delay` 与 `target_detected` 均只随 IMU 时间推进；Nori 测试验证开流前的参数配置顺序、重复配置时明确写入硬触发、曝光失败/模式读回不一致不启动采集、所选视频格式元数据，以及无时间标志首帧仍交付且帧号基准不变。
- **记录器和故障语义**：`local_recorders_test` 通过真实 IMU CSV worker 验证没有相机时初始化/发射前后所有有效样本完整落盘，验证设备采样时间与主机接收时间独立且触发序号保留，同时检查视频/CSV、窗口完成后不重复录制及部分停止保存；`output_sink_diagnostics_test` 和 `imu_pipeline_test` 检查 IMU 队列故障传播以及日志丢弃/写入/flush 故障不升级为 runtime fault。
- **模式组合**：`mode_composition_test` 验证 debug/match/rtsp 组合、所有模式的 IMU recorder/logger、路径分配，以及 RTSP 适配器的懒启动/错误/重置；无线关闭时验证拒绝真实 RTSP 组装。
- **发射触发**：`launch_detection_test`、`flight_state_estimator_test` 验证默认加速触发、可选两阶段确认、误触发拒绝、超时边界、断流/异常样本及复位重校准；`body_vector_runtime_test` 在两种模式及两种 PN 下验证触发前不建立飞行滤波状态、跨触发边界不下发、使用触发后的动态速度；默认算法和仿真测试覆盖参数解析、缺省/非法模式、确认时刻元数据及两种模式下真实 Socket 录制链路。
- **控制通道**：`guidance_adapter_test`、`body_vector_pn_guidance_test` 验证滚转后的单通道选择、关闭轴精确置零、正负指令、两级限幅及诊断一致性；`default_guidance_algorithms_test` 验证 `both/pitch/yaw` 解析、缺省、非法值和两种算法的工厂输出；`png_calculation_trace_test` 验证各通道下只读追踪不改变计算结果。
- **主机时间隔离与输出精度**：`command_output_mapper_test` 验证主机时钟偏移、曝光及姿态年龄不影响有效映射，并覆盖量化后通道、两级限幅和坐标诊断。`serial_output_consistency_test` 使用真实 PTY 串口及 CSV worker，验证旧曝光和主机处理延迟不会拒绝有效请求，以及 0.01 g 半 LSB、近零、双轴合成限幅、加速度限幅和固定模式下实际字节／回执／CSV 一致。硬同步和原始 IMU 接收／解码测试验证接收时间缺失或非法时仍按有效设备数据处理，延迟统计不阻断配对。
- **协议回归**：串口协议测试验证 31-byte 上行帧、外环 Y/P 三位量化及边界、完整数据区 CRC 覆盖、旧帧拒绝；硬同步和伪终端测试验证设备序号驱动的丢帧、重复/回退拒绝、16 位 trigger 经 0 回绕、跨回绕补号及显式复位、拆粘包及真实接收时间传递。下行测试继续验证固定帧长、过载量化、两个标志独立为 0/1 且都参与 CRC；命令适配器和运行时测试验证正常制导、首帧速率不可用、目标丢失及故障清零的状态标志，并保持所选判据触发前不提交制导命令。`command_output_mapper_test` 和 `serial_command_sink_test` 验证正常模式无视觉命令时独立发布 IMU 发射位、识别首帧零过载及发射前历史请求门控；后者使用 Linux 伪终端验证启动零过载、120 Hz 结果按 100 Hz 采样、慢更新时持续重发且不按提交时刻过期、显式失效归零、代际隔离、重启和可中断停止；触发前的周期串口帧始终为零过载。

设置 `MOSAS_BUILD_APPLICATION=OFF`、`MOSAS_BUILD_OPENCV_ADAPTERS=ON`、`BUILD_TESTING=ON` 可构建本地输出及模式组合测试，无需配置 Nori SDK；`MOSAS_BUILD_WIRELESS` 控制是否构建 RTSP 适配器及链接 FFmpeg。纯 runtime 测试不需要 OpenCV。

这些 host 测试使用 fake sources/sinks，不依赖 Nori 硬件。A133P 实时性能、同步误差和 watchdog 行为仍须在目标板验收中测量，不从 host 测试推断。

## 10. 可选 Gazebo Socket 仿真边界

`MOSAS_BUILD_SIMULATION_APPLICATION=ON` 构建 `mosas_simulation_app`，要求 OpenCV adapters 和已安装的 `dart_sim_transport::dart_sim_transport`，不要求 Nori、ROS 或 Gazebo。原 `config/mosas_guidance.conf` 是相机/IMU、算法、起飞/速度及输出策略的唯一来源，通过同一 `AppConfigLoader` 加载且只读；硬件设备和曝光不用于仿真，软件时间戳 bias 配置已删除。

`config/mosas_simulation.conf` 仅接受 `[simulation]`：必填 `app_config`、`recording_directory`，可选 `socket_directory`、`sync_budget_ms`。相对路径按包装 INI 目录解析。原 recording_path 的基础文件名保留，只重定向父目录；旧私有 `[guidance]`/`[output]`、rtsp 和不可表示的 K 明确拒绝，不再要求或支持 free_run 配置。ROS 管理器/CLI 的配置引用须与 app_config 一致，更改原配置后两侧重启并重装模型。

- `SimulationSession` 拥有双 Socket 和独立接收线程；IMU 有界 FIFO、图像 latest-only。不可恢复的失图、缺样/溢出、回退或断开使该 session 失败，不在同一 session 重启算法。
- `SimulationImuSource`/`SimulationCameraSource` 实现原 runtime ports；RGB8 拥有型帧只转 BGR，不更改几何。Gazebo (+X 前,+Y 左,+Z 上) 转 Dart 为 `(x,z,-y)`，安装旋转为 `A*R*Aᵀ`。
- `SimulationSyncEngine` 在仿真层按本地 IMU/相机序号查有界会话时间关联，并持有软件估计器和 256 条状态历史；不把仿真时间装进 SDK 曝光或主机接收字段，不量化为硬件 1 ms。监督器仅接收显式注入。
- `SimulationClock` 仅返回 session 仿真时间。采集元数据使用 `ClockDomain::simulation`、`TimestampSource::simulation`、`TimestampQuality::simulation`；`monotonic_ns` 在此 session 内是仿真 ns，不是主机单调时钟。
- 相机等待 `latest_state()` 的已处理水位，默认预算为 10 ms 仿真时间。预算不足丢帧；主机短时等待超时保留待处理帧。水位不代替原历史插值和 generation 验证。
- `SimulationCommandSink` 先通过共享 `CommandOutputProcessor` 完成输出映射，再从 `MappedGuidanceCommand::overload_g` 取镖体系分量，按 `left_g=-overload_g.z`、`up_g=overload_g.y` 提交，保留来源图像时间及 frame ID。Socket session 与 MOSAS generation 分别检查；generation 切换清除未发送旧命令。
- `validate_simulation_metadata` 核对握手尺寸/RGB8、相机频率、内参、安装旋转、世界重力和 g0，保持 1e-6 相对/绝对容差；IMU 频率取有效握手元数据，不与硬件固定周期绑定。实际渲染须使用原非中心 K，Gazebo 侧恢复已知 XML 序列化精度后校验完整投影才报告 camera_ready，不只修改握手标定。
- `SimulationRunner` 为每个 ready 新 session 创建 RuntimeSupervisor，复用原算法、输出工厂并注入仿真 clock。启动/请求速度使用原配置，不从物理真值更新；不匹配则拒绝。配置的输出 sink 在报告 ready 前及运行中须健康；这是仿真应用层策略，不改变硬件 Runtime 的非致命 IMU/logger 故障策略。
- `SimulationRunner::timing()` / `output_diagnostics()` 只读封装原诊断。`timing()` 通过监督器所有权互斥锁与创建、销毁同步，可由其他线程查询，但运行器对象须保持存活；它不是无等待接口。其他公开方法、输出诊断和析构均由同一生命周期线程调用。finish 先 stop/join、编码/刷新，再报告各 sink 的 accepted/dropped/failures/last_error，最后清水位并销毁 session。配置 Hz 与主机实测吞吐分别报告；SimulationCameraSource 不把握手标称 Hz 冒充实际 capture FPS。
- 原 debug/match 输出使用独立运行目录，保存 AVI、遥测 CSV 和全程 IMU CSV。match 由原起飞判据自然触发，未满窗口正常停止也保存部分数据；下一 session 不覆盖上一发。当前 800×600 / 120 Hz、match 4000 ms 的 BGR 窗口约 691.2 MB，内存上限仍为 1,105,920,000 bytes，超限启动前拒绝；默认父目录 `/home/panshenghe/dart_sim_ws/recordings/`。

`simulation_config_test`、`simulation_contract_test` 验证原配置与握手；`simulation_sources_test`、`simulation_command_sink_test`、`simulation_sync_test`、`simulation_runner_test` 覆盖适配器、丢流/溢出、同步屏障、原插值拒绝及生命周期。`simulation_recording_test` 使用真实 Socket 来源、原算法和原输出，验证两发 match 部分落盘、完整 IMU、debug/prelaunch、文件隔离及错误可见，临时文件由 RAII 清理。这些不构成 Gazebo 闭环验收。

实际步骤、DSIM v1 和验收状态见 SIM 仓库 `docs/mosas-simulation.md`。2026-10-14 的实际尝试受无可用 X/Ogre 渲染及 DDS 服务未 ready 阻塞，没有发射/实际录制；历史 PNG 非零执行证据采用旧参数，不能替代当前配置验收。

## 11. 设备入口与安装

设备入口为 `main/mosas_guidance_app.cpp` / `scripts/run_guidance.sh`，默认读取 `config/mosas_guidance.conf`，仅硬触发。自由采集标定应用、源装饰器、专用配置、启动脚本和离线分析脚本均已删除。

入口 `main(argc,argv)` 只转发至 `app::run_device_application(argc,argv)` 并返回退出码。程序支持 `--config PATH` 和 `--help`，其余参数、重复选择、空路径或缺少参数值均在设备 I/O 前报错。显式路径相对调用时工作目录解析，不覆盖配置，不做运行中热切换，指定文件缺失或无效时不回退。未指定时源码默认 `config/mosas_guidance.conf`；安装版仍通过 `/proc/self/exe` 定位 `<prefix>/etc/mosas/mosas_guidance.conf`，缺失时不回退到工作目录。配置加载成功前即打印所选绝对路径，便于排查误用。

配置加载、设备和命令输出端组装、信号处理、等待退出及异常收尾均在 app 层；组件持有结构和启动辅助函数保持私有。正常退出/帮助返回 0，启动或运行失败返回 1，参数或配置错误返回 2。源码脚本保留构建选项并接受 `--config PATH`，在切换项目根目录前将所选路径转为调用目录下的绝对路径；安装脚本直接执行同目录二进制，不调用 CMake。

```bash
# 默认 SVGA 800×600 配置
scripts/run_guidance.sh
# 选择 QVGA 配置，不覆盖 SVGA 文件
scripts/run_guidance.sh --config config/mosas_guidance_qvga.conf
# 已编译时仅切配置
scripts/run_guidance.sh --skip-build --config config/mosas_guidance_qvga.conf
# 安装版（按实际安装前缀替换路径）
/usr/local/bin/run_guidance.sh --config /usr/local/etc/mosas/mosas_guidance_qvga.conf
```

`device_application_entry_test` 验证默认/显式配置、非法参数、帮助、相对路径和空格路径、旧键拒绝及配置只读；`device_application_install_test` 在临时安装前缀验证默认定位、显式选择、模板安装及缺失文件不回退。入口测试只使用不存在的串口，不访问真实设备。`nori_hard_trigger_test` 用 SDK 替身验证旧缓冲归还、重启清理、开流同步首帧保留及错误拒绝启动；V4L2 实机缓冲清理与物理首曝光对应关系仍须台架验证。
