# unistackbot_common

[UniStackBot](https://github.com/UniStackBot/UniStackBot) 以机器人模型和统一控制契约为基础，以纯 C++ 实时控制为核心。本仓负责实时基础组件与算法契约。详见 [v0.0.1 变更记录](CHANGELOG.md)。

`unistackbot_common::ruckig` 仅为按需可选的轨迹整形库。`UnifiedController` 和 `AlgorithmRuntime` 均不要求经过 Ruckig。

**UniStackBot 生态的零 ROS 基础底座仓库**：提供硬实时 C++17 通用基础组件与跨仓库冻结的 **ABI v6 控制算法契约（`ControlAlgorithm`）**。

本仓库 **100% 零 ROS 依赖**，支持在任意 Linux C++17 环境（桌面开发机、ARM64 工控板、纯离线仿真或独立嵌入式控制程序）下通过纯 CMake 独立编译安装，也可直接放入 ROS 2 `colcon` 工作区被所有上层仓库统一消费。

```mermaid
flowchart LR
  COMMON["unistackbot_common<br/>(零ROS基础组件 + ABI v6契约)"]
  IF["unistackbot_interfaces<br/>(ROS 2 msg/srv)"]
  HW["unistackbot_hardware<br/>(零ROS总线/协议/状态机)"]
  CORE["UniStackBot<br/>(UnifiedController / Runtime / Sim / Bringup)"]
  ALG["unistackbot_algorithms<br/>& 各业务团队算法插件仓"]

  IF --> COMMON
  HW --> COMMON
  CORE --> COMMON
  ALG --> COMMON
```

---

## 仓库包含的两个独立包

| 目录 / 包名 | 构建类型 | 定位 | 导出 CMake Target |
|---|---|---|---|
| [unistackbot_common/](unistackbot_common/README.md) | 纯 CMake (`cmake`) | 硬实时跨线程无锁交换原语、1 kHz MCAP 飞行黑匣子、无锁日志、Linux 实时调优、数值滤波与 Ruckig 在线轨迹生成 | `unistackbot_common::unistackbot_common` |
| `unistackbot_contract/` | 纯 CMake (`cmake`) | 形态无关、控制流派无关的 **ABI v6 控制算法接口契约**与零分配 POD 视图类型 | `unistackbot_contract::unistackbot_contract`（兼容导出 `unistackbot_algorithm::contract`） |

---

## 一、`unistackbot_common` 核心组件一览

所有组件按**实时热路径零堆分配、无锁确定性**原则设计；全框架跨线程实时数据交换统一归口本库，禁止业务包各自手写无锁缓冲。

| 组件目录 | 核心头文件 / 类型 | 职责与典型场景 |
|---|---|---|
| `sp_latest/` | `SpscExchangeBuffer`、`SpscSlotExchange` | SPSC 三槽最新值原子交换（状态快照、目标参考值交换；无锁、零堆分配、支持可变容量预分配槽） |
| `sp_ring/` | `SpscRing`、`SpscSlotQueue` | SPSC 定容有界无锁队列（命令受理、事务事件交付、高频采样缓冲） |
| `mpsc_ring/` | `MpscRing` | 多生产者单消费者无锁环（多源事件/告警汇聚） |
| `flight_recorder/` | `FlightRecorder` + 标准 MCAP v0 写入器 | **1 kHz RT 内存黑匣子**：双环原子翻转 + 后台低优先级异步落盘标准 `.mcap`（CRC32 完整校验，零第三方依赖，60 轴实测热路径 `heap_calls = 0`、P99 < 2 μs） |
| `ulog/` | `ULOG_INFO` / `WARN` / `ERROR` 及限流宏 | 统一无锁异步日志，支持 RT 线程安全限流输出（512 B 消息槽，正文最多 511 B） |
| `rt_tune/` | `rt_tune.hpp` | Linux `SCHED_FIFO`、CPU 亲和绑定、`mlockall` 锁页，以及显式 opt-in 的 `/proc/sys/kernel/sched_rt_runtime_us` 查询/关闭/恢复接口 |
| `rt_stats/` | `rt_stats.hpp` | 周期抖动与执行耗时在线统计（P50 / P99 / P99.9 / Max） |
| `rt_filter/` | `rt_filter.hpp` | 实时一阶低通 / 速度微分等轻量数值滤波器 |
| `stale_watch/` | `stale_watch.hpp` | 单调时钟失鲜监视器（反馈超时与心跳断流判定） |
| `ruckig/` | `OtgStreamDyn` 等 | 内嵌 Ruckig 在线时间最优轨迹生成（C2 平滑插值、支持动态重锚与受控刹停） |

详细设计、线程模型与约束见 [unistackbot_common/README.md](unistackbot_common/README.md)。

---

## 二、`unistackbot_contract`（ABI v6 算法契约）一览

独立算法团队（手臂、底盘、末端/灵巧手、人形 WBC / RL）只需依赖本包即可编写可动态挂载到 `UnifiedController` 的 C++ 控制算法插件：

| 头文件 | 核心内容 |
|---|---|
| [contract_version.hpp](unistackbot_contract/include/unistackbot_algorithm/control/contract_version.hpp) | `kAlgorithmAbiVersion = 5`、通道掩码（`position`/`velocity`/`effort`）、状态/拒绝原因码枚举（`Status` / `AdmissionReason` / `AlgorithmState` / `CommandType`） |
| [types.hpp](unistackbot_contract/include/unistackbot_algorithm/control/types.hpp) | 零分配 POD 视图 `Span<T>` / `MutableSpan<T>`、`AlgorithmConfig`、`ObservationView`、`AlgorithmCommand`、`StepOutput`、`InterfaceReference`、`CommandReceipt` |
| [algorithm.hpp](unistackbot_contract/include/unistackbot_algorithm/control/algorithm.hpp) | `ControlAlgorithm` 纯虚基类：**5 方法契约**（`configure` / `activate` / `submit` / `step` / `deactivate`），无自主线程，由宿主确定性驱动 |
| [capabilities.hpp](unistackbot_contract/include/unistackbot_algorithm/control/capabilities.hpp) | 原子资源组与观测绑定校验纯函数助手 |
| [redundancy.hpp](unistackbot_contract/include/unistackbot_contract/redundancy.hpp) | 冗余机械臂求解偏好纯 POD（`RedundancyType` / `RedundancyPreference`） |

### 最小 CMake 消费示例（外部纯 C++ 或算法插件仓库）

```cmake
find_package(unistackbot_common REQUIRED)
find_package(unistackbot_contract 5 REQUIRED)

add_library(my_algorithm SHARED src/my_algorithm.cpp)
target_link_libraries(my_algorithm PUBLIC
  unistackbot_common::unistackbot_common
  unistackbot_contract::unistackbot_contract
)
```

> 兼容提示：原 `find_package(unistackbot_algorithm_contract REQUIRED)` 与 `unistackbot_algorithm::contract` 目标仍保留兼容导出。

---

## 进程内控制算法

[AlgorithmBase](unistackbot_contract/include/unistackbot_contract/algorithm_base.hpp) 实现 ABI v6 生命周期，配置时绑定观测并分配缓冲。以下位置跟随器只演示 mock 接入，不包含产品限位。

```cpp
#include <unistackbot_contract/algorithm_base.hpp>
using namespace unistackbot_algorithm;

class Follow : public AlgorithmBase {
  bool onInit(const InitContext &ctx, std::string &) override {
    capabilities.supports[unsigned(CommandType::kBodyTwist)] = false;
    capabilities.supports[unsigned(CommandType::kDirectReference)] = false;
    for (auto mask : ctx.channel_masks)
      if (mask != kChannelMaskPosition) return false;
    return true;
  }

  void onStep(const StateView &s, const TargetView &target, CommandWriter &out) override {
    for (std::size_t i = 0; i < s.size(); ++i) {
      const double delta = .1 * s.dtS();
      const double error = target.jointTarget(i) - s.pos(i);
      out.setPosition(i, s.pos(i) + std::clamp(error, -delta, delta));
    }
  }
};
UNISTACKBOT_EXPORT_ALGORITHM(Follow, "follow")
```

编译共享库时链接 `unistackbot_contract::unistackbot_contract`。[导出宏](unistackbot_contract/include/unistackbot_contract/plugin_export.hpp) 暴露 C 符号 `unistackbot_list_algorithm_plugins`。工厂和析构均在插件内运行。若同库导出多个算法，将多个 `UNISTACKBOT_ALGORITHM_ENTRY(Type, "name")` 传给 `UNISTACKBOT_EXPORT_ALGORITHMS`。配置和状态视图仅在回调期间有效。示例见[完整接入指南](https://github.com/UniStackBot/UniStackBot/blob/unistackbot_22.04/docs/guides/writing_control_algorithm_plugin.md)。

## 三、构建与自测

### 1. 零 ROS 纯 CMake 独立构建与测试（无需安装 ROS 2）

仓内 package.xml 使用统一发行版本 0.1.0。控制契约单独按 ABI 主版本导出，CMake 消费方继续使用 `find_package(unistackbot_contract 5 CONFIG REQUIRED)`。

前置系统依赖：C++17 编译器（GCC/Clang）、CMake ≥ 3.18、`libeigen3-dev`。在仓库根目录执行：

```bash
out=$(mktemp -d)
for pkg in unistackbot_common unistackbot_contract; do
  env -i PATH=/usr/bin:/bin HOME="$HOME" cmake -S "$pkg" -B "$out/$pkg" \
    -DCMAKE_INSTALL_PREFIX="$out/install" -DCMAKE_BUILD_TYPE=Release
  env -i PATH=/usr/bin:/bin HOME="$HOME" cmake --build "$out/$pkg" -j"$(nproc)"
  env -i PATH=/usr/bin:/bin HOME="$HOME" cmake --install "$out/$pkg"
done

# 运行 ABI v6 契约静态断言单测
ctest --test-dir "$out/unistackbot_contract" --output-on-failure

# 运行全部实时基础组件单测（注：sp_latest 含多段 1 kHz 长测，耗时约 2~3 分钟）
for src in unistackbot_common/*/test_*.cpp; do
  exe="$out/$(basename "$src" .cpp)"
  g++ -std=c++17 -O2 -pthread -I/usr/include/eigen3 -I"$out/install/include" -Iunistackbot_common \
    "$src" "$out/install/lib/libunistackbot_ruckig.a" -o "$exe" && "$exe" || break
done
```

### 2. 并入 ROS 2 Humble 工作区构建

将本仓放入工作区 `src/` 后，与其他 UniStackBot 仓库一起编译：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select unistackbot_common unistackbot_contract
```

---

## 四、目录结构

```text
unistackbot_common/
├── LICENSE
├── README.md
├── unistackbot_common/           # 零 ROS 实时基础组件包
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── sp_latest/                # SpscExchangeBuffer / SpscSlotExchange
│   ├── sp_ring/                  # SpscRing / SpscSlotQueue
│   ├── mpsc_ring/                # MpscRing
│   ├── flight_recorder/          # 双环原子翻转 1 kHz MCAP v0 黑匣子
│   ├── ulog/                     # 无锁日志
│   ├── rt_tune/                  # Linux RT 调度、锁页与节流开关
│   ├── rt_stats/                 # 延迟与抖动统计
│   ├── rt_filter/                # 轻量实时滤波
│   ├── stale_watch/              # 单调时钟失鲜看门狗
│   └── ruckig/                   # 在线轨迹生成
└── unistackbot_contract/         # 零 ROS ABI v6 控制算法契约包
    ├── CMakeLists.txt
    ├── package.xml
    ├── include/
    └── test/
```

---

## 五、UniStackBot 生态仓库导航

| 仓库 | 定位 |
|---|---|
| [unistackbot_common](https://github.com/UniStackBot/unistackbot_common)（本仓） | 零 ROS 实时基础组件与 ABI v6 控制算法契约 |
| [unistackbot_interfaces](https://github.com/UniStackBot/unistackbot_interfaces) | ROS 2 消息与服务定义 |
| [unistackbot_hardware](https://github.com/UniStackBot/unistackbot_hardware) | 零 ROS 硬件总线、电机协议与安全状态机 |
| [unistackbot_robots](https://github.com/UniStackBot/unistackbot_robots) | 开源多形态机器人 URDF / MuJoCo 模型资产 |
| [UniStackBot](https://github.com/UniStackBot/UniStackBot) | 控制框架主仓（UnifiedController、仿真、统一启动与全栈验收） |
| [unistackbot_algorithms](https://github.com/UniStackBot/unistackbot_algorithms) | 官方通用运动学与参考求解器 |

## 许可证

本仓库源码采用 [Apache-2.0](LICENSE) 许可证；内嵌第三方组件遵循其各自目录内保留的原始许可条款。
