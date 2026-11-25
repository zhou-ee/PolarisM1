# IMU 模块通信对接用户手册（协议 v1）

本手册面向**上位机 / 主控端集成开发**，说明本 IMU 模块的硬件接口、通信协议格式、配置与请求指令、24 向安装方向映射、物理量换算关系、上电/异常行为，以及可直接复制使用的 C 参考代码（CRC 直接调用 PYRo 库）。

---

## 1. 快速概览与硬件接线

模块上电后自动完成传感器初始化与六轴姿态融合，**无需主控先发初始化指令**，默认以 **主动模式 1000 Hz** 同步通过 **CAN** 和 **UART** 对外发布四元数、三轴加速度和三轴角速度（运行期配置仅存于 RAM，掉电不保存）。

| 项目 | 硬件引脚（STM32G431K6U6） | 链路参数 | 默认协议 / ID / 负载 |
| --- | --- | --- | --- |
| **UART** (`USART1`) | `PB6` (`TX` → 接上位机 `RX`)<br>`PB7` (`RX` → 接上位机 `TX`) | `921600 bps`，8N1（3.3 V TTL） | `0xA5 0x5A` 帧头 + CRC-16<br>测量帧 `28 B`（1 kHz 约占 `30.4%` 带宽）<br>指令/应答帧 `14 B` |
| **经典 CAN** (`FDCAN1`) | `PA12` (`CAN_TX`)<br>`PA11` (`CAN_RX`) | `1 Mbit/s`（采样点 `80%`）<br>标准 11-bit 数据帧，`DLC = 8` | 默认 `node_id = 1`（`base_id = 0x310`）<br>测量：`0x310` / `0x311` / `0x312`（1 kHz 约占 `40.5%` 总线负载）<br>指令收/发：`0x318` / `0x319` |

> **硬件连接注意事项**
> - **UART**：必须保证双方 **`GND` 共地**；仅接收数据时接 `PB6 (TX) → 上位机 RX`，需要下发配置/请求指令时接 `PB7 (RX) ← 上位机 TX`。
> - **CAN**：模块芯片引脚输出逻辑电平，须外接 CAN 收发器接入总线；`1 Mbit/s` 高速 CAN 总线两端须各接一个 **`120 Ω` 终端电阻**。

---

## 2. 测量数据约定与物理量换算

每次测量发布来自同一时刻的内部融合快照，公共负载包含 **1 个无符号 `uint16_t` 帧序号 `seq`（位于载荷最前面）+ 10 个小端序 `int16_t`（全量程统一编码范围 `-32767 ~ 32767`）**，共 `22 B`：

| 序号 | 字段 | 类型 | 编码范围 | 物理含义 |
| --- | --- | --- | --- | --- |
| 0 | `seq` | `uint16` | `0 ~ 65535` | 无符号帧序号（位于载荷最前面，逐帧 `+1`，`65535` 后自动回绕至 `0`） |
| 1 | `qw` | `int16` | `-32767 ~ 32767` | 姿态四元数 $w$ 分量（安装系） |
| 2 | `qx` | `int16` | `-32767 ~ 32767` | 姿态四元数 $x$ 分量（安装系） |
| 3 | `qy` | `int16` | `-32767 ~ 32767` | 姿态四元数 $y$ 分量（安装系） |
| 4 | `qz` | `int16` | `-32767 ~ 32767` | 姿态四元数 $z$ 分量（安装系） |
| 5 | `ax_raw` | `int16` | `-32767 ~ 32767` | 器件 X 轴加速度编码（量程 `±4 g`） |
| 6 | `ay_raw` | `int16` | `-32767 ~ 32767` | 器件 Y 轴加速度编码（量程 `±4 g`） |
| 7 | `az_raw` | `int16` | `-32767 ~ 32767` | 器件 Z 轴加速度编码（量程 `±4 g`） |
| 8 | `gx_raw` | `int16` | `-32767 ~ 32767` | 器件 X 轴角速度编码（量程 `±2000 °/s`，已扣零偏） |
| 9 | `gy_raw` | `int16` | `-32767 ~ 32767` | 器件 Y 轴角速度编码（量程 `±2000 °/s`，已扣零偏） |
| 10 | `gz_raw` | `int16` | `-32767 ~ 32767` | 器件 Z 轴角速度编码（量程 `±2000 °/s`，已扣零偏） |

> **坐标系约定说明**
> 默认 `DIRECT_1` 下器件本体轴与安装坐标系一致；若通过 `0x02` 指令或编译期切换过安装方向，**四元数输出对应安装坐标系，而加速度与角速度仍按传感器器件本体 X/Y/Z 轴编码输出**（接收端若需使用三轴加速度/角速度，应按第 5.3 节同一 `direct` 映射转换；其中角速度已在模块内扣除在线陀螺零偏）。

### 2.1 精确换算公式

- **四元数**（表示安装坐标系到 **Z-up** 世界参考系的旋转，顺序 `[w, x, y, z]`）：
  ```text
  w = qw / 32767.0
  x = qx / 32767.0
  y = qy / 32767.0
  z = qz / 32767.0
  ```
  - **有效性判断**：若 `qw == 0 && qx == 0 && qy == 0 && qz == 0`，表示**当前姿态无效**（如上电前 `0.2 s` 内或断流复位期间），接收端应丢弃该帧姿态；非零时建议再做一次归一化。
- **欧拉角**（ZYX 内旋，$R_z(\text{yaw}) R_y(\text{pitch}) R_x(\text{roll})$，单位：弧度）：
  ```text
  roll  = atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
  pitch = asin(clamp(2 * (w*y - z*x), -1, 1))
  yaw   = atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
  ```
- **加速度**（量程 `±4 g`，重力常数 $g = 9.80665\ \text{m/s}^2$）：
  ```text
  ax_mps2 = ax_raw * (4.0 * 9.80665 / 32767.0)   // ≈ ax_raw * 0.0011971374 m/s²
  ax_g    = ax_raw * (4.0 / 32767.0)             // ≈ ax_raw * 0.00012207404 g
  ```
- **角速度**（量程 `±2000 °/s`）：
  ```text
  gx_dps = gx_raw * (2000.0 / 32767.0)           // ≈ gx_raw * 0.061037019 °/s
  gx_rps = gx_dps * (pi / 180.0)                 // ≈ gx_raw * 0.0010652969 rad/s
  ```

---

## 3. CAN 通信协议

- **帧类型**：经典 CAN 标准数据帧（11-bit ID，不使用扩展帧或 CAN-FD BRS），固定 **`DLC = 8`**。
- **ID 分配规则**（默认出厂 `node_id = 1`，即 `base_id = 0x310`）：
  ```text
  base_id = 0x300 + (node_id & 0x1F) * 0x10
  ```

### 3.1 CAN 报文一览

| CAN ID | 方向 | Byte 0..1 | Byte 2..3 | Byte 4..5 | Byte 6..7 |
| --- | --- | --- | --- | --- | --- |
| `base_id + 0` (`0x310`) | 模块 → 主控 | `qw` (LE `int16`) | `qx` (LE `int16`) | `qy` (LE `int16`) | `qz` (LE `int16`) |
| `base_id + 1` (`0x311`) | 模块 → 主控 | `seq` (LE `uint16`) | `ax_raw` (LE `int16`) | `ay_raw` (LE `int16`) | `az_raw` (LE `int16`) |
| `base_id + 2` (`0x312`) | 模块 → 主控 | `seq` (LE `uint16`) | `gx_raw` (LE `int16`) | `gy_raw` (LE `int16`) | `gz_raw` (LE `int16`) |
| `base_id + 8` (`0x318`) | 主控 → 模块 | `cmd_id`, `arg0` | `arg1..2` | `arg3..4` | `arg5..6`（见第 5 节） |
| `base_id + 9` (`0x319`) | 模块 → 主控 | `resp_id`, `status` | `cur0..1` | `cur2..3` | `cur4..5`（见第 5 节） |

### 3.2 CAN 接收过滤与组帧建议

- **接收过滤器**：主控端建议放行 **`0x310`、`0x311`、`0x312`**（测量数据）及 **`0x319`**（指令应答）；发送配置/请求指令使用 **`0x318`**。
- **组帧配对建议**（主动发布或同时请求加速度+角速度时，模块依次发送 `0x310 → 0x311 → 0x312`，其中同一次发布的 `0x311` 与 `0x312` 携带相同的 `seq`）：
  1. **收到 `base_id + 0`**：直接更新姿态四元数（若四分量全为 `0` 则判为姿态未就绪）。
  2. **收到 `base_id + 1`**：暂存加速度及其 `seq`。
  3. **收到 `base_id + 2`**：若其 `seq` 与暂存的 `base_id + 1` 一致（且间隔未超过 **`5 ms`**），则配对交付同一时刻加速度 + 角速度，并可用 `(uint16_t)(cur_seq - prev_seq) != 1` 检测是否丢帧。
  > 若被动模式下通过 `0x03` 掩码仅单独请求加速度（`0x02`）或仅角速度（`0x04`），请直接按单帧更新，不依赖另一帧配对；每成功发送一轮含 `0x311`/`0x312` 的 CAN 测量帧，CAN 侧 `seq` 独立 `+1`（`0..65535` 自动回绕）。

---

## 4. UART 通信协议

- **链路参数**：`921600 bps`，8 数据位，无校验，1 停止位（8N1）。
- **帧结构**：收发统一采用 **`0xA5 0x5A` + 小端 `len` + `len` 字节载荷 + 小端 `2 B` CRC-16**（总长 `6 + len` 字节）：

| 字节偏移 | 长度 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0..1` | 2 B | 帧头 (`sync`) | 固定 **`0xA5 0x5A`** |
| `2..3` | 2 B | 负载长度 (`len`) | 小端 `uint16`：测量帧 **`22`** (`16 00`，总长 `28 B`)；指令/应答 **`8`** (`08 00`，总长 `14 B`) |
| `4..4+len-1` | `22 B` / `8 B` | 负载 (`payload`) | `len = 22` 见第 2 节测量载荷（`2 B seq` 在最前 + `20 B` 测量数据）；`len = 8` 见第 5 节指令/应答载荷 |
| `4+len..5+len` | 2 B | `crc16` | 小端 `uint16`，覆盖偏移 `0..3+len`（包含帧头和 `len`） |

### 4.1 CRC-16 校验与打包（直接调用 PYRo 库）

串口 CRC-16 完全兼容 PYRo 库既有实现（`pyro_crc.h`），**主控端无需自行实现 CRC 算法**，直接包含 `pyro_crc.h` 即可：

- **接收校验（测量帧 `len = 22` 传 `28U`，应答帧 `len = 8` 传 `14U`）**：
  `verify_crc16_check_sum(frame, 6U + len)` —— 返回 `1` 表示通过，`0` 表示校验失败。
- **发送命令打包（下发 `14 B` 指令帧）**：
  填好前 `12 B`（`A5 5A 08 00` + `8 B` 指令）后，调用 `uint16_t crc = get_crc16_check_sum(frame, 12U, 0xFFFFU)`，将 `crc` 按低字节在前写入 `frame[12..13]`。

> **底层参数备忘（仅作非 PYRo 平台/Python 对接参考）**：CRC-16/MCRF4XX，`poly = 0x1021`（反射 `0x8408`）、`init = 0xFFFF`、`refin = true`、`refout = true`、`xorout = 0x0000`，低字节在前，`"123456789" → 0x6F91`。

### 4.2 UART 接收解析流程

1. 在字节流滑窗/环形缓冲中搜索连续帧头 `0xA5 0x5A`；
2. 读取偏移 `2..3` 的小端 `len`，仅接受 `len == 22`（`28 B` 测量帧）或 `len == 8`（`14 B` 命令应答帧）；
3. 收齐 `6 + len` 字节后，调用 `verify_crc16_check_sum(frame, 6U + len)`；
4. 校验通过则按 `len` 分发解码并消费整帧；若 `len` 合法性或 CRC 不通过，从候选帧头后的**下一字节**继续搜同步头。

---

## 5. 配置与请求指令（CAN / UART 共用 8 B 载荷）

> **重要行为说明**
> - **RAM 生效（不写 Flash）**：所有配置仅在本次上电周期有效，断电重启恢复默认（主动 `1000 Hz`，`DIRECT_1`）。
> - **双总线同步生效、原路应答**：无论经 CAN (`0x318`) 还是 UART 下发配置，`mode` / `rate_hz` / `direct` 均立即全局生效（同时影响 CAN 与 UART 输出）；命令应答则固定回发至**下发该指令的总线**。

### 5.1 下行指令格式（`cmd[0..7]`）

| 指令名称 | `B0` (`cmd_id`) | `B1` | `B2..B3` | `B4` | `B5..B7` | 行为说明 |
| --- | --- | --- | --- | --- | --- | --- |
| **主被动模式配置** | `0x01` | `mode`：<br>`0` = 主动连续发送<br>`1` = 被动请求应答 | `rate_hz`（小端 `uint16` 2 B）：<br>范围 **`0..1000` Hz** | **CAN**：`active_mask`（同 `0x03`，`0`→`0x07`）<br>**UART**：不设此字段（填 `0`） | `0` | 主动模式按 `rate_hz` 周期上报（`0` 表示主动态但暂停上报；`> 1000` 报错并维持原设置）。CAN 下 `B4` 控制开启/关闭四元数/加速度/角速度某路主动输出；UART 固定全反馈。被动模式忽略 `rate_hz` 与 `B4` 并将内部反馈频率清零；内部 1 kHz 姿态融合仍照常运行 |
| **安装方向配置** | `0x02` | `direct`：<br>**`1..24`**（见第 5.3 节） | `0` | `0` | `0` | 即时切换四元数的安装坐标系方向（加速度/角速度仍按器件本体轴输出），**立即重建航向零点**，并刷新快照 |
| **请求测量数据** | `0x03` | **CAN**：`req_mask`<br>**UART**：忽略（填 `0`） | `0` | `0` | `0` | 无论处于主动还是被动模式，立即回发当前最新快照 |

**CAN 通道选择掩码（`0x01` 主动 `B4` 与 `0x03` 请求 `B1` 共用）**：
- `bit0 (0x01)`：开启 / 请求四元数帧（`base_id + 0`，默认 `0x310`）
- `bit1 (0x02)`：开启 / 请求加速度帧（`base_id + 1`，默认 `0x311`）
- `bit2 (0x04)`：开启 / 请求角速度帧（`base_id + 2`，默认 `0x312`）
- `0x00`：等价于 `0x07`（全部开启 / 请求三帧）；支持任意位或组合（如 `0x05` = 仅四元数 + 角速度）；若含有高于 `bit2` 的非法位（`> 0x07`）则报错并保持原配置。
- **UART 通信不设分路开关**：UART 主动发布和 `0x03` 请求固定全反馈完整 **`28 B`** 测量帧（`0x03` 不另发 `14 B` 命令应答）。

### 5.2 上行命令应答格式（`resp[0..7]`）

- `0x01`、`0x02` 执行后固定返回对应应答帧；`0x03` 正常直接回发测量数据本身，仅当 CAN `req_mask > 0x07`（含未定义高位）时才返回 `0x83` 错误应答。

| 触发指令 | `B0` | `B1` (`status`) | `B2` | `B3` | `B4..B5` (`uint16 LE`) | `B6` | `B7` |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 主被动配置 (`0x01`) | `0x81` | `0x00` = 成功<br>`0x01` = 参数越界 | 当前生效 `mode`<br>（`0` 主动 / `1` 被动） | `0` | **当前反馈频率 `rate_hz`**<br>（主动为 `0..1000` Hz；被动为 `0`） | **CAN**：当前 `active_mask`（主动 `0x01..0x07`，被动为 `0`）<br>**UART**：固定 `0` | `0` |
| 方向配置 (`0x02`) | `0x82` | `0x00` = 成功<br>`0x01` = 参数越界 | 当前生效 `direct`<br>（`1..24`） | `0` | `0` | `0` | `0` |
| 请求掩码错误 (`0x03`) | `0x83` | `0x01` = 掩码非法 | 收到的非法 `mask` | `0` | `0` | `0` | `0` |
| 未知指令 | `cmd \| 0x80` | `0x02` = 未知指令 | `0` | `0` | `0` | `0` | `0` |

### 5.3 24 向安装方向编号对照表（`direct = 1..24`）

设模块器件本体坐标系为 `(X_dev, Y_dev, Z_dev)`（其中 `+Z_dev` 为器件正面法向），配置后的目标安装坐标系 `(X_inst, Y_inst, Z_inst)` 按下表映射（全部为右手正交坐标系）：

| 摆放方式 | 编号 `direct` | 映射关系 `(X_inst, Y_inst, Z_inst)` | 说明 |
| --- | --- | --- | --- |
| **平放正面朝上**<br>(`+Z_dev → +Z_inst`) | `1`（默认）<br>`2`<br>`3`<br>`4` | `(+X_dev, +Y_dev, +Z_dev)`<br>`(+Y_dev, -X_dev, +Z_dev)`<br>`(-X_dev, -Y_dev, +Z_dev)`<br>`(-Y_dev, +X_dev, +Z_dev)` | 默认基准 `0°`<br>绕 Z 旋转 `90°`（`+Y` 朝前）<br>绕 Z 旋转 `180°`<br>绕 Z 旋转 `270°`（`-Y` 朝前） |
| **平放反面朝上**<br>(`+Z_dev → -Z_inst`) | `5`<br>`6`<br>`7`<br>`8` | `(+X_dev, -Y_dev, -Z_dev)`<br>`(-Y_dev, -X_dev, -Z_dev)`<br>`(-X_dev, +Y_dev, -Z_dev)`<br>`(+Y_dev, +X_dev, -Z_dev)` | 翻面后 `+X` 朝前<br>翻面后 `-Y` 朝前<br>翻面后 `-X` 朝前<br>翻面后 `+Y` 朝前 |
| **前立（正面朝 `+X_inst`）**<br>(`+Z_dev → +X_inst`) | `9`<br>`10`<br>`11`<br>`12` | `(+Z_dev, +X_dev, +Y_dev)`<br>`(+Z_dev, +Y_dev, -X_dev)`<br>`(+Z_dev, -X_dev, -Y_dev)`<br>`(+Z_dev, -Y_dev, +X_dev)` | `+Y_dev` 朝上（`+Z_inst`）<br>`-X_dev` 朝上（`+Z_inst`）<br>`-Y_dev` 朝上（`+Z_inst`）<br>`+X_dev` 朝上（`+Z_inst`） |
| **后立（正面朝 `-X_inst`）**<br>(`+Z_dev → -X_inst`) | `13`<br>`14`<br>`15`<br>`16` | `(-Z_dev, -X_dev, +Y_dev)`<br>`(-Z_dev, -Y_dev, -X_dev)`<br>`(-Z_dev, +X_dev, -Y_dev)`<br>`(-Z_dev, +Y_dev, +X_dev)` | `+Y_dev` 朝上<br>`-X_dev` 朝上<br>`-Y_dev` 朝上<br>`+X_dev` 朝上 |
| **左立（正面朝 `+Y_inst`）**<br>(`+Z_dev → +Y_inst`) | `17`<br>`18`<br>`19`<br>`20` | `(-X_dev, +Z_dev, +Y_dev)`<br>`(-Y_dev, +Z_dev, -X_dev)`<br>`(+X_dev, +Z_dev, -Y_dev)`<br>`(+Y_dev, +Z_dev, +X_dev)` | `+Y_dev` 朝上<br>`-X_dev` 朝上<br>`-Y_dev` 朝上<br>`+X_dev` 朝上 |
| **右立（正面朝 `-Y_inst`）**<br>(`+Z_dev → -Y_inst`) | `21`<br>`22`<br>`23`<br>`24` | `(+X_dev, -Z_dev, +Y_dev)`<br>`(+Y_dev, -Z_dev, -X_dev)`<br>`(-X_dev, -Z_dev, -Y_dev)`<br>`(-Y_dev, -Z_dev, +X_dev)` | `+Y_dev` 朝上<br>`-X_dev` 朝上<br>`-Y_dev` 朝上<br>`+X_dev` 朝上 |

---

## 6. 标准测试向量（验证编解码与 CRC）

### 6.1 测量报文测试向量

假设模块输出：帧序号 `seq = 1`（`01 00`），四元数 `[1.0, 0.0, 0.0, 0.0]` → `[32767, 0, 0, 0]`，加速度原始码 `[0, 0, 8192]`，角速度原始码 `[1000, -2000, 3000]`：

- **UART 测量帧（`28 B`，CRC16 = `0x9F74`）**：
  ```text
  A5 5A 16 00 01 00 FF 7F 00 00 00 00 00 00 00 00 00 00 00 20 E8 03 30 F8 B8 0B 74 9F
  ```
- **CAN 测量三帧（`node_id = 1`，`seq = 1` 在载荷最前面）**：
  ```text
  ID 0x310 : FF 7F 00 00 00 00 00 00
  ID 0x311 : 01 00 00 00 00 00 00 20
  ID 0x312 : 01 00 E8 03 30 F8 B8 0B
  ```

### 6.2 常用指令 / 应答测试向量

> UART 收发使用完整 `14 B` 帧；CAN `0x318`（下行）/ `0x319`（应答）仅取中间 `8 B` 载荷（即偏移 `4..11`）。

| 操作 | 方向 | UART `14 B` 十六进制帧 | CAN `8 B` 载荷（`0x318` / `0x319`） |
| --- | --- | --- | --- |
| **切被动模式** | 下行<br>应答 | `A5 5A 08 00 01 01 00 00 00 00 00 00 F9 46`<br>`A5 5A 08 00 81 00 01 00 00 00 00 00 E5 16` | `01 01 00 00 00 00 00 00`<br>`81 00 01 00 00 00 00 00` |
| **切主动 `200 Hz`（全开）** | 下行<br>应答 | `A5 5A 08 00 01 00 C8 00 00 00 00 00 07 FF`<br>`A5 5A 08 00 81 00 00 00 C8 00 00 00 CF CC` | `01 00 C8 00 00 00 00 00`<br>`81 00 00 00 C8 00 07 00` |
| **CAN 切主动 `200 Hz`（仅四元数+角速度）** | 下行<br>应答 | —（UART 固定全反馈） | `01 00 C8 00 05 00 00 00`<br>`81 00 00 00 C8 00 05 00` |
| **切方向 `DIRECT_9`** | 下行<br>应答 | `A5 5A 08 00 02 09 00 00 00 00 00 00 C5 12`<br>`A5 5A 08 00 82 00 09 00 00 00 00 00 6D BD` | `02 09 00 00 00 00 00 00`<br>`82 00 09 00 00 00 00 00` |
| **UART 请求整帧** | 下行 | `A5 5A 08 00 03 00 00 00 00 00 00 00 43 D2` | —（模块回 `28 B` 测量帧） |
| **CAN 请求四元数+角速度** | 下行 | — | `0x318`: `03 05 00 00 00 00 00 00`<br>模块回发 `0x310` 和 `0x312` |

---

## 7. 参考 C 接收解码与发包代码（基于 PYRo CRC）

```c
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "pyro_crc.h"

typedef struct {
    float    q[4];       /* [w, x, y, z]（安装坐标系） */
    float    acc[3];     /* m/s^2（传感器器件本体轴向） */
    float    gyro[3];    /* rad/s（传感器器件本体轴向，已扣零偏） */
    uint16_t seq;        /* 无符号帧序号，逐帧 +1，65535→0 自动回绕 */
    bool     quat_valid; /* false 表示上电初始/断流重置期间，四元数无效 */
} imu_rx_data_t;

typedef enum {
    IMU_UART_PKT_NONE = 0,
    IMU_UART_PKT_MEAS = 22, /* 28 B 测量帧 */
    IMU_UART_PKT_RESP = 8,  /* 14 B 命令应答帧 */
} imu_uart_pkt_type_t;

static inline int16_t read_le_i16(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint16_t read_le_u16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

/* 解码 22 B UART 测量负载（UART 为 frame+4，seq 位于最前；CAN 由 base+0/1/2 按各帧自身偏移解包） */
void imu_decode_payload(const uint8_t payload[22], imu_rx_data_t *out) {
    const float acc_scale  = 4.0f * 9.80665f / 32767.0f;
    const float gyro_scale = (2000.0f / 32767.0f) * (3.14159265358979f / 180.0f);

    out->seq   = read_le_u16(&payload[0]);
    int16_t qw = read_le_i16(&payload[2]);
    int16_t qx = read_le_i16(&payload[4]);
    int16_t qy = read_le_i16(&payload[6]);
    int16_t qz = read_le_i16(&payload[8]);

    out->quat_valid = (qw != 0 || qx != 0 || qy != 0 || qz != 0);
    if (out->quat_valid) {
        float w = qw / 32767.0f, x = qx / 32767.0f, y = qy / 32767.0f, z = qz / 32767.0f;
        float inv_n = 1.0f / sqrtf(w * w + x * x + y * y + z * z);
        out->q[0] = w * inv_n; out->q[1] = x * inv_n; out->q[2] = y * inv_n; out->q[3] = z * inv_n;
    } else {
        out->q[0] = out->q[1] = out->q[2] = out->q[3] = 0.0f;
    }

    for (int i = 0; i < 3; ++i) {
        out->acc[i]  = (float)read_le_i16(&payload[10 + 2 * i]) * acc_scale;
        out->gyro[i] = (float)read_le_i16(&payload[16 + 2 * i]) * gyro_scale;
    }
}

/* 解析一帧完整 UART 报文（自动区分 28 B 测量帧与 14 B 应答帧），调用 PYRo 校验 */
imu_uart_pkt_type_t imu_parse_uart_packet(const uint8_t *frame, uint16_t frame_bytes,
                                          imu_rx_data_t *meas_out, uint8_t resp_out[8]) {
    if (frame_bytes < 14U || frame[0] != 0xA5U || frame[1] != 0x5AU) {
        return IMU_UART_PKT_NONE;
    }
    uint16_t len = read_le_u16(&frame[2]);
    if ((len != 22U && len != 8U) || frame_bytes < (uint16_t)(6U + len)) {
        return IMU_UART_PKT_NONE;
    }
    if (verify_crc16_check_sum(frame, (uint32_t)(6U + len)) == 0U) {
        return IMU_UART_PKT_NONE;
    }
    if (len == 22U) {
        if (meas_out != NULL) imu_decode_payload(&frame[4], meas_out);
        return IMU_UART_PKT_MEAS;
    }
    if (resp_out != NULL) memcpy(resp_out, &frame[4], 8U);
    return IMU_UART_PKT_RESP;
}

/* 构造 14 B UART 下行指令帧（调用 PYRo get_crc16_check_sum 计算 CRC） */
void imu_build_uart_cmd(const uint8_t cmd_payload[8], uint8_t out_frame[14]) {
    out_frame[0] = 0xA5U;
    out_frame[1] = 0x5AU;
    out_frame[2] = 0x08U;
    out_frame[3] = 0x00U;
    memcpy(&out_frame[4], cmd_payload, 8U);
    uint16_t crc = get_crc16_check_sum(out_frame, 12U, 0xFFFFU);
    out_frame[12] = (uint8_t)(crc & 0xFFU);
    out_frame[13] = (uint8_t)(crc >> 8);
}
```
