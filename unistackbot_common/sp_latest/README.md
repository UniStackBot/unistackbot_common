# 单写单读最新帧交换

一条通道只允许一个写者和一个读者。慢读者允许跳过中间帧。需要逐条处理的事件应使用队列。

| 类型 | 使用方式 | 没有新发布时 |
|---|---|---|
| [SpLatest](sp_latest.hpp) | 固定大小、可平凡复制的值。init 后初值帧序为 2，真实发布从 4 起每次加 2 | 重读当前值。尚未初始化且从未发布时返回 false，输出不变 |
| [SpscExchangeBuffer](spsc_exchange_buffer.hpp) | init 预分配数组，首次发布帧序为 1。载荷、帧序与发布时刻在同一槽 | 重读当前帧。未发布时返回 false |
| [SpscSlotExchange](spsc_slot_exchange.hpp) | 配置期初始化复合槽。写者使用 writeSlot() 和 publishSlot()，读者使用 takeSlot() | 返回空指针 |

## 交接规则

三个槽分别归写者、原子中转索引和读者所有。写者写完私有槽后，以一次 `middle_.exchange()` 发布索引和未读位，取回原来的中间槽。读者看到未读位后，以一次交换归还旧读槽，使用交换返回的索引。只有读者会清除未读位。

双方使用 acquire/release 保证完整写入先于读取、读取完成先于槽复用。索引交换次数有界，正常路径无锁、无重试、无分配。值通道的拷贝耗时随载荷大小增长。测试专用门闩不得用于运行期。

- 在两端停止后才能重新初始化。复合槽引用在交还所有权后立即失效。
- seq() 仅供轮询。使用读取返回的帧序识别实际数据，允许跳帧或重复读取同一帧。
- SpLatest::readLastFrame() 单次读取后区分 kNone、kInit、kLive。兼容接口 tears() 恒为 0。使用 32 位计数的平台绕回时跳过 0，序号 2 仍按初始化帧解释。
- SpscExchangeBuffer 的发布时刻是本机单调纳秒。设备采样时间须由设备独立提供。

## 验证

在本目录执行 `g++ -std=c++17 -O2 -pthread test_sp_latest.cpp -o /tmp/test_sp_latest && /tmp/test_sp_latest`。同样运行 test_spsc_exchange.cpp、test_spsc_handoff.cpp 和 test_slot_exchange.cpp。竞争检测使用 `-O1 -g -fsanitize=thread`。
