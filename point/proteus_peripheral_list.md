# Proteus 外设摆放清单（基本要求 1-5 + 提高要求 1-3）

文件用途：按当前 `basic_master_node.ino` 和 `basic_slave_node.ino` 的实际引脚调用，指导搭建两个独立 Proteus 工程。当前版本为双 LCD 调试版：一块 LCD 固定显示菜单，一块 LCD 固定显示通信结果，不再自动切换页面。

## 1. 当前任务范围

| 要求 | 当前实现方式 |
| --- | --- |
| 基本要求 1 | 两个独立 Proteus 工程，各放一块 Arduino Mega2560，并加载对应 `.hex` |
| 基本要求 2 | 从机工程采集 `PF0/ADC0` 电位器和 `PF1/ADC1` LM35 |
| 基本要求 3 | 从机工程使用两块 1602 LCD：菜单 LCD 和通信 LCD |
| 基本要求 4 | 主从代码均使用 `millis()` 完成周期发送、采样、刷新、超时和 LED 定时；主机控制帧周期为 5 秒 |
| 基本要求 5 | 主从通过 `Serial0` 多字节成帧通信，实现 ACK、超时重传和 IO13 告警 |
| 提高要求 1 | 帧中加入 Modbus CRC16，CRC 低字节在前，高字节在后 |
| 提高要求 2 | 主机每 5 秒通过报文控制从机 Proteus 中 3 个不同颜色 LED 的颜色、数量和点亮时间 |
| 提高要求 3 | 从机 Proteus 中通过 4 个虚拟按键和菜单 LCD 设置 LED 控制参数 |

引脚命名约定：本文优先使用 ATmega2560 端口位名称，例如 `PE0/RX0`、`PE1/TX0`、`PB7`、`PF0/ADC0`。为方便核对 Arduino 代码，必要时在括号中补充 Arduino API 编号。

## 2. COMPIM 连接原则

COMPIM 在本双工程方案里相当于把虚拟 Arduino 接入 PC 虚拟串口对的导线接口。虚拟 Arduino 与本工程内的 COMPIM 之间不要交叉连接，必须同名端连接：

| Arduino Mega2560 | COMPIM | 含义 |
| --- | --- | --- |
| `PE1/TX0` | `TXD` | 本板发送数据进入 PC 虚拟串口 |
| `PE0/RX0` | `RXD` | PC 虚拟串口数据进入本板接收端 |
| `GND` | `GND` | 公共地 |

错误接法：`PE1/TX0` 接 COMPIM `RXD`、`PE0/RX0` 接 COMPIM `TXD`。这个方案中不要这样接。

## 3. 系统结构

| 工程 | 角色 | 对应源码 | 外设边界 |
| --- | --- | --- | --- |
| 主机工程 | 协议主控端 | `D:\arduino_project\basic_master_node\basic_master_node.ino` | 只使用 `Serial0` 和 `PB7`/IO13 告警 LED |
| 从机工程 | Proteus 外设端 | `D:\arduino_project\basic_slave_node\basic_slave_node.ino` | 两块 LCD、传感器、三色 LED、菜单按键全部在这里 |

两个工程之间通过 PC 虚拟串口对通信，例如：

```text
主机工程 COMPIM Port = COM10
从机工程 COMPIM Port = COM11
PC 虚拟串口对：COM10 <-> COM11
```

主机到从机的数据路径：

```text
主机 Arduino PE1/TX0
-> 主机 COMPIM TXD
-> COM10
-> PC 虚拟串口对
-> COM11
-> 从机 COMPIM RXD
-> 从机 Arduino PE0/RX0
```

从机到主机的数据路径：

```text
从机 Arduino PE1/TX0
-> 从机 COMPIM TXD
-> COM11
-> PC 虚拟串口对
-> COM10
-> 主机 COMPIM RXD
-> 主机 Arduino PE0/RX0
```

## 4. 协议帧说明

当前代码使用二进制帧，调试文字不要混入 `Serial0`。

```text
55 AA dst src seq type len payload... crcLo crcHi
```

| 项目 | 说明 |
| --- | --- |
| CRC 算法 | Modbus CRC16，初值 `0xFFFF`，多项式反向形式 `0xA001` |
| CRC 范围 | `dst`、`src`、`seq`、`type`、`len` 和 `payload` |
| CRC 字节序 | 低字节在前 `crcLo`，高字节在后 `crcHi` |
| CRC 错误处理 | 接收端丢弃该帧，不执行 LED 控制命令 |

| 类型 | 值 | 方向 | 用途 |
| --- | ---: | --- | --- |
| `TYPE_CONTROL` | `0x10` | 主机 -> 从机 | 控制三色 LED，载荷为颜色起点、数量、时间 |
| `TYPE_MENU_REPORT` | `0x20` | 从机 -> 主机 | 从机菜单把参数上报给主机 |
| `TYPE_ACK` | `0x80` | 双向 | 确认收到合法帧，载荷为被确认帧序号、类型、状态 |

LED 控制载荷：

| 字节 | 含义 | 取值 |
| --- | --- | --- |
| `payload[0]` | 颜色起点 | `0` 红，`1` 绿，`2` 蓝 |
| `payload[1]` | 点亮数量 | `1` 到 `3` |
| `payload[2]` | 点亮时间 | `1` 到 `9` 秒 |

流程：从机菜单先通过 `TYPE_MENU_REPORT` 上报参数，主机收到后再发送 `TYPE_CONTROL`。从机只有收到主机发来的、CRC 正确的 `TYPE_CONTROL` 帧，才真正点亮 LED。主机也会按 5 秒周期继续发送当前参数，便于观察 LED 定时熄灭。

## 5. PC 侧准备

| 项目 | 数量 | 用途 | 示例 |
| --- | ---: | --- | --- |
| 虚拟串口对 | 1 对 | 连接两个 Proteus 工程 | `COM10 <-> COM11` |
| 虚拟串口工具 | 1 个 | 创建互联 COM 口 | com0com、VSPD、Virtual Serial Port Driver 等 |

`COM10` 和 `COM11` 只是示例，实际端口号以虚拟串口工具创建结果为准。两个 Proteus 工程不能使用同一个 COM 口，必须分别占用虚拟串口对的两端。

## 6. 主机工程器件与接线

主机侧保持简单，只放虚拟 Arduino Mega2560、COMPIM 和 IO13 告警 LED。主机不接 LCD、不接菜单按键、不接传感器。

### 6.1 主机器件清单

| 序号 | Proteus 搜索名称 | 数量 | 用途 | 对应代码依据 |
| --- | --- | ---: | --- | --- |
| 1 | `ARDUINO MEGA 2560` 或 `ARDUINO MEGA` | 1 | 虚拟主机 | `Serial.begin(9600)`，`Serial.write/read` |
| 2 | `COMPIM` | 1 | 接入虚拟串口对一端 | 主机使用 `Serial0` |
| 3 | `LED-RED` 或普通 LED | 1 | ACK 多次超时后的告警指示 | `ALARM_PB7 = 13` |
| 4 | `RES` / `RESISTOR` | 1 | LED 限流 | 与告警 LED 串联 |
| 5 | `GROUND` / `GND` | 若干 | 公共地 | 所有模块共地 |

### 6.2 主机 Serial0 到 COMPIM

| ATmega2560 端口位 | 连接到 | 作用 |
| --- | --- | --- |
| `PE1/TX0` | COMPIM `TXD` | 主机发送控制帧和 ACK |
| `PE0/RX0` | COMPIM `RXD` | 主机接收菜单上报帧和 ACK |
| `GND` | COMPIM `GND` | 公共地 |

主机 COMPIM 参数：

```text
Port: COM10
Baud Rate: 9600
Data Bits: 8
Parity: None
Stop Bits: 1
Flow Control: None
```

### 6.3 主机 IO13 告警 LED

| ATmega2560 端口位 | Arduino API 对应 | 连接到 | 作用 |
| --- | --- | --- | --- |
| `PB7` | `13` | 限流电阻 -> LED -> `GND` | 控制帧重发两次后仍等不到 ACK，则闪烁告警 |

如果后续把主机替换为实物 Mega2560，可以直接观察板载 IO13 LED。

## 7. 从机工程器件与接线

### 7.1 从机器件清单

| 序号 | Proteus 搜索名称 | 数量 | 用途 | 对应代码依据 |
| --- | --- | ---: | --- | --- |
| 1 | `ARDUINO MEGA 2560` 或 `ARDUINO MEGA` | 1 | 虚拟从机 | `Serial`、`LiquidCrystal`、`analogRead`、`digitalRead/write` |
| 2 | `COMPIM` | 1 | 接入虚拟串口对另一端 | 从机使用 `Serial0` |
| 3 | `LM016L` 或 `LCD 16x2` | 1 | 菜单 LCD，固定显示 LED 参数菜单 | `menuLcd(...)` |
| 4 | `LM016L` 或 `LCD 16x2` | 1 | 通信 LCD，固定显示通信/ACK/CRC/传感器状态 | `commLcd(...)` |
| 5 | `POT-HG` / `POTENTIOMETER` | 1 | 可调模拟量传感器 | `analogRead(A0)` |
| 6 | `LM35` | 1 | 温度传感器 | `analogRead(A1)` |
| 7 | `LED-RED` | 1 | 红色 LED | `LED_RED_PA0 = 22` |
| 8 | `LED-GREEN` | 1 | 绿色 LED | `LED_GREEN_PA1 = 23` |
| 9 | `LED-BLUE` | 1 | 蓝色 LED | `LED_BLUE_PA2 = 24` |
| 10 | `BUTTON` / `SW-SPST` | 4 | 菜单按键：MODE、UP、DOWN、OK | `PA3` 到 `PA6` |
| 11 | `RES` / `RESISTOR` | 按需 | LED 限流、LCD 对比度或按键辅助 | 依元件模型需要 |
| 12 | `GROUND` / `GND` | 若干 | 公共地 | 所有模块共地 |
| 13 | `VCC` / `+5V` | 若干 | 电源网络 | LCD、传感器等供电 |

### 7.2 从机 Serial0 到 COMPIM

| ATmega2560 端口位 | 连接到 | 作用 |
| --- | --- | --- |
| `PE1/TX0` | COMPIM `TXD` | 从机发送菜单上报帧和 ACK |
| `PE0/RX0` | COMPIM `RXD` | 从机接收主机控制帧和 ACK |
| `GND` | COMPIM `GND` | 公共地 |

从机 COMPIM 参数：

```text
Port: COM11
Baud Rate: 9600
Data Bits: 8
Parity: None
Stop Bits: 1
Flow Control: None
```

### 7.3 菜单 LCD 接线

菜单 LCD 是第一块 `LM016L`，固定显示当前菜单项、颜色、LED 数量和点亮时间。它使用原来那组 LCD 引脚。

| 菜单 LCD 引脚 | ATmega2560 端口位 | Arduino API 对应 | 连接说明 |
| --- | --- | --- | --- |
| `RS` | `PH4` | `7` | 菜单 LCD 寄存器选择 |
| `E` | `PH5` | `8` | 菜单 LCD 使能 |
| `D4` | `PH6` | `9` | 菜单 LCD 数据位 4 |
| `D5` | `PB4` | `10` | 菜单 LCD 数据位 5 |
| `D6` | `PB5` | `11` | 菜单 LCD 数据位 6 |
| `D7` | `PB6` | `12` | 菜单 LCD 数据位 7 |
| `RW` | `GND` | - | 固定写模式，必须接地 |
| `VSS` | `GND` | - | LCD 地 |
| `VDD` | `+5V` | - | LCD 电源 |
| `VEE` | 对比度电位器中间端 | - | 调整字符对比度 |

菜单 LCD 的对比度电位器建议这样接：电位器两端分别接 `+5V` 和 `GND`，中间端接菜单 LCD 的 `VEE`。

### 7.4 通信 LCD 接线

通信 LCD 是第二块 `LM016L`，固定显示通信状态、帧序号、ACK 次数、CRC 错误次数和传感器值。它使用 `PL0` 到 `PL5`，不要和菜单 LCD 共用数据线。

| 通信 LCD 引脚 | ATmega2560 端口位 | Arduino API 对应 | 连接说明 |
| --- | --- | --- | --- |
| `RS` | `PL0` | `49` | 通信 LCD 寄存器选择 |
| `E` | `PL1` | `48` | 通信 LCD 使能 |
| `D4` | `PL2` | `47` | 通信 LCD 数据位 4 |
| `D5` | `PL3` | `46` | 通信 LCD 数据位 5 |
| `D6` | `PL4` | `45` | 通信 LCD 数据位 6 |
| `D7` | `PL5` | `44` | 通信 LCD 数据位 7 |
| `RW` | `GND` | - | 固定写模式，必须接地 |
| `VSS` | `GND` | - | LCD 地 |
| `VDD` | `+5V` | - | LCD 电源 |
| `VEE` | 对比度电位器中间端 | - | 调整字符对比度 |

通信 LCD 也需要对比度电压。最稳的做法是给第二块 LCD 单独放一个电位器：电位器两端接 `+5V` 和 `GND`，中间端接通信 LCD 的 `VEE`。如果为了简化，也可以先用同一个合适的对比度电压同时接两块 LCD 的 `VEE`。

### 7.5 从机两种传感器

| 传感器 | 连接到 ATmega2560 端口位 | Arduino API 对应 | 作用 |
| --- | --- | --- | --- |
| 电位器中间端 | `PF0/ADC0` | `A0` | 读取可调模拟量并换算成百分比 |
| LM35 输出端 | `PF1/ADC1` | `A1` | 读取温度电压并换算成摄氏度 |

电位器两端分别接 `+5V` 和 `GND`。LM35 电源端接 `+5V`，地端接 `GND`。

### 7.6 从机三色 LED

| LED | ATmega2560 端口位 | Arduino API 对应 | 推荐连接 |
| --- | --- | --- | --- |
| 红 LED | `PA0` | `22` | `PA0` -> 限流电阻 -> LED -> `GND` |
| 绿 LED | `PA1` | `23` | `PA1` -> 限流电阻 -> LED -> `GND` |
| 蓝 LED | `PA2` | `24` | `PA2` -> 限流电阻 -> LED -> `GND` |

代码输出 `HIGH` 时 LED 点亮。如果你的 Proteus LED 接法相反，例如 LED 接到 `+5V` 后由引脚灌电流，现象会反相，应按上表推荐接法调整。

### 7.7 从机菜单按键

代码使用 `INPUT_PULLUP`，因此按键按下时应把输入脚拉到 `GND`。

| 按键 | ATmega2560 端口位 | Arduino API 对应 | 推荐连接 | 作用 |
| --- | --- | --- | --- | --- |
| MODE | `PA3` | `25` | `PA3` -> 按键 -> `GND` | 切换菜单项：颜色、数量、时间 |
| UP | `PA4` | `26` | `PA4` -> 按键 -> `GND` | 当前菜单项加一或循环 |
| DOWN | `PA5` | `27` | `PA5` -> 按键 -> `GND` | 当前菜单项减一或循环 |
| OK | `PA6` | `28` | `PA6` -> 按键 -> `GND` | 上报菜单参数给主机 |

## 8. 两块 LCD 的固定显示内容

### 8.1 菜单 LCD

菜单 LCD 不再换页，固定显示菜单：

```text
>C RGB N3 T03
MODE UP DN OK
```

含义：

| 显示字段 | 含义 |
| --- | --- |
| `>` 后的 `C/N/T` | 当前正在修改的菜单项：颜色、数量、时间 |
| `R`、`RG`、`RGB` 等 | 当前实际会点亮的颜色组合，组合固定占 3 个字符宽度，`RGB` 和 `N3` 之间会保留空格 |
| `N1` 到 `N3` | 点亮 LED 数量 |
| `T01` 到 `T09` | 点亮时间，单位秒 |

### 8.2 通信 LCD

通信 LCD 不再换页，固定显示通信和传感器状态：

```text
RXOK  S001 A001
T25 P050 E00
```

含义：

| 显示字段 | 含义 |
| --- | --- |
| `WAIT` | 等待主机控制帧 |
| `SEND` | 从机正在向主机上报菜单参数 |
| `MACK` | 主机已经 ACK 菜单上报帧 |
| `MFAIL` | 菜单上报帧重发后仍未收到 ACK |
| `RXOK` | 从机收到主机控制帧，CRC 正确并已执行 LED 控制 |
| `CRC` | 收到 CRC 错误帧，已丢弃，不执行 LED 控制 |
| `S001` | 最近一次收到的主机控制帧序号 |
| `A001` | 从机发出的 ACK 次数 |
| `T25` | LM35 温度，约等于 25 摄氏度 |
| `P050` | `PF0/ADC0` 电位器百分比 |
| `E00` | CRC 错误计数 |

## 9. 推荐验证顺序

1. 只运行从机工程，先看两块 LCD：菜单 LCD 应显示 `MENU LCD` 或菜单内容，通信 LCD 应显示 `COMM LCD` 或等待状态。
2. 按 MODE，菜单 LCD 第一行 `>` 后面的选项应在 `C`、`N`、`T` 之间切换。
3. 按 UP/DOWN，菜单 LCD 上的颜色、数量或时间应变化。
4. 调电位器和 LM35，通信 LCD 第二行的 `P` 和 `T` 应变化。
5. 再启动主机工程和虚拟串口对，按 OK 后通信 LCD 应先出现 `SEND`，随后出现 `MACK` 或 `RXOK`。
6. 观察三色 LED：只有主机返回控制帧且 CRC 正确后，`PA0`、`PA1`、`PA2` 中对应 LED 才会按菜单参数点亮。主机控制帧周期为 5 秒，因此可以明显验证 `T01`、`T02`、`T03`、`T04` 的熄灭间隔。
7. 如果主机 IO13 闪烁，说明主机控制帧没有收到从机 ACK，应检查两个 COMPIM 的端口号、虚拟串口对和同名端连接。