# optical_comm 可见光通信组件：设计说明与实机移植指南

> 适用代码版本：精简协议版（2 bit 类型 / 2 bit 地址 / 4 bit 长度 / CRC-4，周期 0.2 s）。
> 包路径：`src/algorithm/optical_comm/`。下文路径都相对这个目录。
> 旧文档 `src/doc/optical_communication.md` 描述的是已删除的旧协议（OPEN/END/会话号），请不要参考。

本文写给负责编写实机代码的工程师或 agent。目标是：读完后不用通读源码，就能知道要写什么、接口约定是什么、哪些代码不能动。

---

## 1. 组件做什么

每台机器人有一组 LED 灯带和一个 RGB 相机。机器人之间不用无线电，而是**用灯的颜色和亮度传少量 bit**，对方用相机看灯来接收。

- 一台 **Leader**（编号 1），若干 **Follower**（编号 2、3）。
- **只有 Leader 能主动发起通信，Follower 只应答**，所以任何时刻只有一盏灯在发数据，不会冲突。
- 每次只传 0–15 bit 的业务数据，业务含义由上层决定，本组件不解释。
- 仿真里已验证能用（旧协议版本）。本版本在仿真中只通过了离线测试，还没有在 Stonefish 里跑过。

## 2. 分层结构与数据流

```
上层业务（ROS 话题 ~request / ~event）
   │
ros_bridge.py ─── 总接线：不做决策，只按时间把下面各单元连起来
   │
   ├─ protocol/state_machine.py  管理单元：决定发什么帧、等回应、超时重发
   ├─ protocol/frame.py          组帧 / 拆帧：加帧头和 CRC，或校验后取出业务 bit
   ├─ codecs/base.py             bit ↔ 颜色符号
   ├─ physical/link.py           发送：生成"什么时刻亮什么"的时间表
   │                             接收：找同步头、对齐格子、投票还原出 bit
   ├─ vision/color_brightness.py 从一张相机图像判断当前是什么颜色和亮度
   └─ drivers/stonefish_led.py   把颜色符号变成仿真灯指令  ← 实机要替换的部分
```

**发送路径**由 50 Hz 定时器 `_tick` 驱动：

```
protocol.tick(now)           检查超时，必要时把帧重新放回发送队列
frame = protocol.pop_tx()    发送单元空闲，且已过收发转换等待时间时，取下一帧
tx.start(frame, now)         排好时间表
symbol = tx.step(now)        "现在这一刻应该亮什么？"
led.set_symbol(symbol)       让灯亮成这个样子
发完 → protocol.tx_done()    开始计时，等对方回应
```

**接收路径**由相机图像回调 `_image` 驱动：

```
obs = vision.classify(图像)                  → "BLUE_HIGH" / "OFF" / "UNKNOWN" …
frame = rx.observe(now, obs.symbol, obs.confidence)   收满一帧才返回，否则返回 None
protocol.receive(frame, now)                  管理单元处理，必要时排一个回应帧
事件 → ~event 话题                             业务 bit 在这一步交给上层
```

**不依赖 ROS、实机上原样复用**的模块：`codecs/`、`protocol/`、`physical/`、`vision/`、`runtime_config.py`。

## 3. 协议

### 3.1 帧格式（`protocol/frame.py`）

```
类型 2 bit | 地址 2 bit | 长度 4 bit | 业务数据 0–15 bit | CRC 4 bit
```

| 字段 | 说明 |
|---|---|
| 类型 | `00` WRITE，`01` READ，`10` REPLY，`11` ACK |
| 地址 | 对应的 Follower 编号。Leader 发的帧表示"发给谁"，Follower 发的帧表示"我是谁" |
| 长度 | 业务数据的 bit 数，0–15。接收方读完前 8 bit 就知道整帧有多长 |
| CRC-4 | 多项式 x⁴+x+1（0x3），初值 0，高位在前，覆盖前面所有 bit |

| 类型 | 方向 | 业务数据长度 | 收到后的动作 |
|---|---|---|---|
| WRITE | L→F | 1–15 | Follower 把数据交给上层（`DATA_RECEIVED`），回 ACK |
| READ | L→F | 0 | Follower 向上层要数据（`DATA_REQUEST`），上层 PROVIDE 后回 REPLY |
| REPLY | F→L | 0–15 | Leader 交给上层（`READ_COMPLETED`） |
| ACK | F→L | 0 | Leader 通知上层（`WRITE_CONFIRMED`） |

例：WRITE 给 2 号，业务数据 `10110010`：

```
00 | 10 | 1000 | 10110010 | CRC4   共 20 bit = 10 个颜色符号
```

### 3.2 交互与容错（`protocol/state_machine.py`）

```
写：Leader ──WRITE──► Follower ──ACK────► Leader
读：Leader ──READ───► Follower ──REPLY──► Leader
```

- Leader 同一时刻只能有 1 个操作在等回应，第二个请求会被拒绝（`REJECTED`）。
- 等待计时从**整帧发完**才开始。超时后重发 `max_retries` 次（默认 1 次），仍无回应就上报 `FAILED`。
- CRC 错误、长度不合法、地址不是自己的帧，一律丢弃，不回应。
- Follower 的上层要在 `app_timeout`（默认 2 s）内 PROVIDE，否则这次请求作废，Leader 那边会超时重发 READ。
- **已知取舍**：没有序号。ACK 丢失时 Leader 会重发 WRITE，Follower 会把同一份数据再交给上层一次。

### 3.3 bit → 颜色（`codecs/base.py`）

| bit | 符号 | 说明 |
|---|---|---|
| `00` | BLUE_HIGH | 同时用作同步符号 |
| `01` | BLUE_LOW | |
| `10` | GREEN_HIGH | |
| `11` | GREEN_LOW | |

另有 `OFF`（灭）。**数据符号都是亮的，永远不会是 OFF**，所以同步头不会出现在数据中间。bit 数为奇数时末尾补 0，接收端会校验并去掉补位。

### 3.4 灯光波形（`physical/link.py`）

```
OFF×guard | (BLUE_HIGH, OFF)×preamble_pairs | 数据符号… | OFF×guard
 保护段            同步头                                   保护段
```

默认 `guard_symbols=1`、`preamble_pairs=2`、`period=0.2 s`。

- **保护段**：保证每帧开头都有一个清楚的"灭→亮"跳变，也把前后两帧隔开。
- **同步头**：两台机器人没有共同时钟。接收端用第一个"灭→蓝"跳变确定格子边界：取跳变前后两张图的时间中点作为起点，之后每 `period` 秒一格。再核对整个"蓝灭蓝灭"图案，排除反光等噪声。
- **逐格投票**：每格只用中间 `1-2×edge_margin`（默认 60%）时间内的图像。有效图像不少于 `min_samples`（2），且同一符号占比不低于 `vote_fraction`（0.65），才判定这一格；否则整帧丢弃（`RX_REJECTED`）。

一帧耗时 =（2×guard + 2×preamble_pairs + 数据符号数）× period：

| 帧 | bit | 耗时（默认参数） |
|---|---|---|
| WRITE，8 bit 业务 | 20 | 3.2 s |
| READ / ACK | 12 | 2.4 s |
| REPLY，15 bit 业务 | 27 | 4.0 s |

### 3.5 颜色识别（`vision/color_brightness.py`）

1. 启动后的前 `background_frames` 张图作为**背景**，此时灯必须是灭的。
2. 之后每张图逐像素和背景比较。变化足够大、足够亮、足够饱和，且蓝（或绿）分量明显占优的像素，计为蓝像素（或绿像素）。
3. 蓝、绿像素都少于 `min_pixels` → `OFF`。两色差不多多 → `UNKNOWN`。否则取占优的颜色。
4. 对占优颜色的像素取亮度中值，和这个颜色的阈值（`blue_high_threshold` / `green_high_threshold`）比较，得出 HIGH 或 LOW。离阈值 `threshold_margin` 以内的判为 `UNKNOWN`。

这里分析的是**整幅图像，不做目标检测，也没有 ROI**。

## 4. ROS 接口（每台机器人一个节点，命名空间 `/<vehicle>/optical_comm/`）

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/<vehicle>/rgb/image_color` | sensor_msgs/Image | 本机相机 |
| 订阅 | `~request` | optical_comm/CommRequest | 上层请求 |
| 发布 | `~event` | optical_comm/CommEvent | 事件 |
| 发布 | `~state` | std_msgs/String（JSON，latch，1 Hz） | 状态 |
| 发布 | `~observation` | std_msgs/String（JSON，5 Hz） | 颜色识别结果，**实机标定时最有用** |
| 发布 | `/<vehicle>/lights/{left,right}/cmd` | stonefish_ros/LightStripCommand | 仅仿真驱动使用 |

**CommRequest**：`operation`（`WRITE=1`、`READ=2`、`PROVIDE=3`）、`peer_id`、`bits`（"0"/"1" 字符串）、`request_id`。PROVIDE 时 `request_id` 填 `DATA_REQUEST` 事件里的那个值。

**CommEvent.kind** 的取值：

| 事件 | 谁上报 | 含义 |
|---|---|---|
| `WRITE_CONFIRMED` | Leader | 收到 ACK |
| `READ_COMPLETED` | Leader | 收到 REPLY，`bits` 为业务数据 |
| `RETRY` / `FAILED` | Leader | 重发 / 最终失败 |
| `DATA_RECEIVED` | Follower | 收到 WRITE，`bits` 为业务数据 |
| `DATA_REQUEST` | Follower | 被 READ，上层需要 PROVIDE |
| `FAILED` | Follower | 上层回复超时 |
| `REJECTED` | 双方 | 请求不合法或节点未就绪，`detail` 为原因 |
| `RX_REJECTED` | 双方 | 收到坏帧（投票失败、CRC 错误等），`detail` 为原因 |
| `FRAME_SENT` / `TX_FAILED` | 双方 | 一帧发完 / 发送定时没跟上 |

**`~observation` 的 JSON 字段**：`symbol`、`confidence`、`brightness`（占优颜色的亮度中值）、`blue_pixels`、`green_pixels`。

**`~state` 中的关键字段**：`ready`、`vision_ready`、`state`、`tx_busy`、`rx_errors`、`rx_last_error`、`appearance_supported`（即驱动的 `capabilities`）、`operation_wait_bound`。

## 5. 配置文件（`config/`）

| 文件 | 内容 | 实机是否要改 |
|---|---|---|
| `robots.yaml` | `leader_id`、`peers` | 按实际编号设置（0–3） |
| `symbols.yaml` | 每个符号的 `rgb` 和 `brightness`（0–1] | **要改**，按实际灯珠设置 |
| `timing.yaml` | `period`、`guard_symbols`、`preamble_pairs`、投票参数、`turnaround_symbols`、`tick_hz`、`startup_settle` | **要按实测帧率调** |
| `protocol.yaml` | 超时（0 表示自动推算）、`app_timeout`、`max_retries` | 一般不改 |
| `vision.yaml` | 背景帧数、像素数、各颜色亮度阈值 | **必须用实拍画面重新标定** |

## 6. 节点必须遵守的时序约定

1. **发送时不接收**：本机 `tx.busy` 期间，图像回调直接丢弃图像，避免把自己的灯当成对方的信号。发完后接收端会复位。
2. **收发转换**：收到一帧后，至少等 `turnaround_symbols × period` 才允许开始发送，留给对方的结尾保护段和相机延迟。
3. **发送定时**：`tx.step()` 两次调用的间隔超过 `0.75 × period`，这一帧就作废（`TX_FAILED`），然后按重发规则处理。所以**灯驱动的 `set_symbol` 不能阻塞**。
4. **时间戳**：接收端用的是**图像到达回调时的本机单调时钟**（`MonotonicClock`），没有用 `header.stamp`。实机上，相机传输延迟的抖动会直接变成格子对齐误差。
5. **就绪条件**：`led.ready` 为真、背景已建好、启动等待 `startup_settle` 已过，三者都满足才接受请求。一旦从就绪变为不就绪，当前操作会以 `FAILED` 中止。
6. **周期与帧率**：每格需要大约 3–4 张有效图像。经验规则是 **period ≥ 6 ÷ 相机实际帧率**（30 fps → 0.2 s）。

## 7. 实机移植：要做什么

### 7.1 新写一个灯驱动（`drivers/` 下新文件）

ros_bridge 对驱动的全部要求如下。可以参考 `drivers/stonefish_led.py`，它只有 49 行。

```python
class XxxLedDriver:
    def __init__(self, vehicle, codec, profile):
        # profile 即 symbols.yaml 的 symbols 字典；建议沿用 validate_profile(codec, profile) 做校验
        ...

    @property
    def ready(self) -> bool:
        # 硬件已连接、可以输出时为 True；为 False 时节点不会通信
        ...

    @property  # 也可以是普通属性
    def capabilities(self) -> dict:
        # 会写进 ~state 的 JSON，必须能被 JSON 序列化，例如 {"left": True, "right": True}
        ...

    def set_symbol(self, symbol: str, force: bool = False) -> None:
        # symbol ∈ {"OFF","BLUE_HIGH","BLUE_LOW","GREEN_HIGH","GREEN_LOW"}
        # 约 50 Hz 被调用（在 ROS 定时器线程中，已持有节点锁）
        # 必须快速返回，不能阻塞；建议和上次相同就跳过（force=True 时除外），
        # 或者把写入硬件的动作放到后台线程或队列里
        ...
```

- 节点关闭时会调用 `set_symbol("OFF", force=True)`，确保灯被关掉。
- 左右两条灯带始终显示同一个符号。

### 7.2 让 ros_bridge 能选择驱动（唯一需要改 ros_bridge 的地方）

`ros_bridge.py` 第 48 行写死了 `self.led=LedDriver(...)`。建议加一个参数 `~led_driver`，默认 `stonefish`，以免影响仿真：

```python
driver = rospy.get_param("~led_driver", "stonefish")
if driver == "stonefish":
    from .drivers.stonefish_led import LedDriver
elif driver == "xxx":
    from .drivers.xxx_led import XxxLedDriver as LedDriver
else:
    raise ValueError("unknown led_driver: " + driver)
self.led = LedDriver(self.vehicle, self.codec, rospy.get_param("~symbols"))
```

`ready` 里的错误提示 `"need patched light backend..."` 是仿真专用的，可以顺手改成通用说法。另外建议新建实机用的 launch 文件，比如 `launch/robot_comm_hw.launch`，不要启动仿真器，并传入 `led_driver` 和实机配置文件。

### 7.3 相机：通常不用写代码

只要实机相机节点（如 `usb_cam`、厂商驱动）把 BGR 或 RGB 图像发到 `/<vehicle>/rgb/image_color`，或者在 launch 里 remap 过去即可。`cv_bridge` 会转成 `bgr8`。

**必须关闭自动曝光、自动白平衡和自动增益。** 背景只在启动时建一次。自动曝光会在灯亮时把整幅画面调暗，导致大量像素都和背景不一样，识别结果全错。

### 7.4 标定流程（实机最费时的一步）

1. 所有灯灭，启动节点，等 `~state` 里 `vision_ready=true`。
2. 让发送端的灯依次常亮 4 种符号，可以临时写一个小脚本直接调驱动的 `set_symbol`。同时 `rostopic echo /<接收端>/optical_comm/observation`，记录每种符号的 `blue_pixels`、`green_pixels`、`brightness`。
3. 按记录修改 `vision.yaml`：
   - `min_pixels`：取在"灯灭时的像素数"和"最暗符号的像素数"之间。
   - `blue_high_threshold` / `green_high_threshold`：取在同色 LOW 和 HIGH 的亮度之间。蓝和绿要分开设。
   - 如果 HIGH 和 LOW 分不开，就加大 `symbols.yaml` 里亮、暗两档的亮度差。
4. 用 `rostopic hz` 测相机实际帧率，按 period ≥ 6 ÷ 帧率设置 `timing.yaml`。
5. 跑 `scripts/communication_demo.py`（Leader 一端）做端到端验证，观察 `RX_REJECTED` 的出现频率。如果同步头经常对不上，把 `preamble_pairs` 改为 3。

### 7.5 不要修改的部分

- `protocol/`、`codecs/`、`physical/`、`vision/` 的逻辑。实机问题应该通过配置和驱动解决。如果确实要改，先补测试。
- `CommRequest.msg` / `CommEvent.msg` 的语义，上层业务依赖它们。

## 8. 实机上的已知风险

| 风险 | 表现 | 应对 |
|---|---|---|
| 环境光变化（人走动、其他灯光） | 背景失效，误判为 OFF 以外的符号 | 固定曝光；必要时重启节点重建背景；后续可以考虑加 ROI 或定期更新背景 |
| 画面里同时出现别人的灯 | 只有 Leader 主动发，正常情况下同一时刻只有一盏灯亮；但如果有其他无关的蓝绿光源会干扰 | 调整视野，或者在 vision 前加 ROI 裁剪 |
| 相机延迟抖动大 | 格子对齐偏移，投票失败 | 提高帧率，或者加大 period |
| `set_symbol` 阻塞（例如串口写入慢） | `TX_FAILED: scheduler missed a symbol deadline` | 驱动内部异步写入 |
| 灯的响应慢或有余辉 | 格子边缘的图像颜色混杂 | 已经只用中间 60%；不够时加大 `edge_margin`（< 0.45）或 period |
| CRC-4 漏检（随机错误约 1/16） | 偶尔收到错误数据 | 需要时把 CRC 扩到 8 bit，涉及 `frame.py` 中的 `CRC_BITS` 和 `crc4`，并更新测试 |

## 9. 测试

```bash
cd src/algorithm/optical_comm
PYTHONPATH="$(pwd)/src:$(pwd)/test" python -m pytest -q test
```

| 测试文件 | 覆盖内容 |
|---|---|
| `test_codec.py` | 帧格式，包括设计示例的逐位检查和 CRC 单 bit 检错 |
| `test_physical.py` | 波形顺序、不同时钟下的收发、噪声闪光不被当成同步头 |
| `test_protocol.py` | 写、读、重发、超时、错误地址 |
| `test_stack.py` | 三台机器人用合成图像完整收发 |
| `test_scene_vision.py` | 按仿真画面统计生成的图像，30 fps |
| `test_runtime_contract.py` | 超时推算、配置校验 |
| `test_resources.py` | 场景文件和 launch 的一致性，包括相机必须是 30 fps |

新驱动建议用假硬件对象写单元测试，验证 `set_symbol` 的映射和"不阻塞"。可以仿照 `test_runtime_contract.py` 里对 `validate_profile` 的测试。

## 10. 相关文件

- 仿真场景：`src/aquaflow_stonefish/scenarios/three_robot_optical_comm.scn`（3 台机器人面对面放置），以及 `bricsbot_optical_reference.scn`（单台机器人：8 颗 LED、RGB 相机 30 fps）。
- 仿真启动：`launch/three_robot_comm.launch`。它不启动 Leader 端的演示，需要另外手动运行：`rosrun optical_comm communication_demo.py --role leader --vehicle leader`。
- `src/optical_comm/managed.py` 和 `legacy/managed_mode_ros_bridge.patch`：旧的"托管模式"，配套另一个包 MultiCooperate，**和本次实机工作无关，忽略即可**。
