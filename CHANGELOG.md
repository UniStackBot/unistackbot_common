# 变更记录

## v0.0.1 · 实时基础组件与算法契约

保留零 ROS 的 C++17 组件和 ABI v5。最新值交接使用 `SpscExchangeBuffer` 或 `SpscSlotExchange`，移除旧动态快照实现。`unistackbot_common::ruckig` 仅为按需可选轨迹整形库，控制器与运行时核心不依赖它。
