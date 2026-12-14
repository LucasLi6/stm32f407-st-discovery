# 陶晶驰（TJC）USART HMI 串口屏代码

功能：上电与单片机握手；按"购买"按钮后屏发 `RFID_START`，单片机扫描 RC522 并
回复刷卡结果；当 `rfid auto on` 时，刷卡成功会继续运行现有 `main` 脚本，屏同步
显示制作开始/完成/停止状态。

串口参数：**115200-8-N-1**，3.3V TTL，共地。屏工作在 **被动解析模式 `recmod=0`**。

## 1. 接线（与 MCU UART3 对应）

| STM32F407 | 方向 | TJC 屏 |
| :--- | :---: | :--- |
| PB10 (USART3_TX) | → | RX |
| PB11 (USART3_RX) | ← | TX |
| GND | — | GND |

UART1（PA9/PA10 终端）和 UART2（PA2/PA3 ESP8266）不受影响。

## 2. 工程控件准备（USART HMI 上位机）

新建工程，添加主页 `main`（page 0），放以下控件：

| 控件名 | 类型 | 说明 / 属性 |
| :--- | :--- | :--- |
| `b0` | 按钮 | 文本 `Buy` 或 `购买`，代码粘贴到 **按下事件**（`b0_press.txt`） |
| `t0` | 文本 | 刷卡/连接状态，默认 `--` |
| `t1` | 文本 | 制作状态，默认 `Idle`（上电后由 `tm0` 初始化） |
| `tm0` | 定时器 | `tim=100`，`en=1`，代码粘贴到 **定时事件**（`tm0_status.txt`） |
| `tm1` | 定时器 | `tim=500`，`en=1`，代码粘贴到 **定时事件**（`tm1_hello.txt`） |

`Program.s` 标签页：整段粘贴 `Program.s` 内容（变量 + `recmod=0` + `page main`）。

脚本只使用 ASCII 状态文本（`Ready/Please swipe/Valid/Invalid/Timeout/Making/
Finished/Idle`），默认字库即可显示；如需中文可自行替换字符串并准备中文字库。

## 3. 通信协议（`recmod=0`，共 2 条屏→MCU + 7 条 MCU→屏）

### 3.1 屏 → 单片机（HEX 定长帧，6 字节）

| 完整帧（HEX） | 含义 | 屏端发送方式 |
| :--- | :--- | :--- |
| `AA 55 10 FF FF FF` | HELLO 初始化握手 | `printh AA 55 10 FF FF FF` |
| `AA 55 11 FF FF FF` | RFID_START 开始一次扫卡 | `printh AA 55 11 FF FF FF` |

单片机接收端可处理半包、粘包、坏帧和帧头重新同步；重复 `RFID_START` 在扫描
进行中会被忽略，不会创建重复扫描。重复 `HELLO` 只回 ACK 和当前必要的制作状态，
不会重置订单或启动机械动作。

### 3.2 单片机 → 屏（原生 ASCII 指令 + 尾部 `FF FF FF`，无 CR/LF）

| 指令（ASCII） | 实际字节（HEX） | 含义 | 屏显示 |
| :--- | :--- | :--- | :--- |
| `sys0=1` | `73 79 73 30 3D 31 FF FF FF` | 初始化 ACK | `t0="Ready"` |
| `sys1=1` | `73 79 73 31 3D 31 FF FF FF` | RFID 合法，读到 UID | `t0="Valid"` |
| `sys1=2` | `73 79 73 31 3D 32 FF FF FF` | RFID 无效 / 读卡失败 / 读卡器异常 | `t0="Invalid"` |
| `sys1=3` | `73 79 73 31 3D 33 FF FF FF` | 15 秒内未读到卡，超时 | `t0="Timeout"` |
| `sys2=4` | `73 79 73 32 3D 34 FF FF FF` | `main` 脚本开始运行 | `t1="Making"` |
| `sys2=5` | `73 79 73 32 3D 35 FF FF FF` | `main` 正常结束（并行任务全部结束） | `t1="Finished"` |
| `sys2=0` | `73 79 73 32 3D 30 FF FF FF` | `main` 被 `stop` 停止或执行失败 | `t1="Idle"` |

说明：
- 所有 MCU→屏指令均为陶晶驰原生 ASCII 指令，末尾跟随三个 `0xFF` 字节
  （不是字符串 "FF"，也没有 `\r\n`），在 `recmod=0` 下屏直接解析并赋值变量。
- `tm0` 每 100ms 轮询 `sys0/sys1/sys2`；处理后把变量复位（`sys0/sys1` 置 0，
  `sys2` 置 9），因此相同指令再次到达依然会被识别。
- `sys2=4/5/0` 只针对最外层脚本为 `main` 的运行；`bott`/`cap` 等子脚本本身
  不会触发制作状态。

## 4. 流程

1. 上电：`tm1` 每 500ms 发一次 `HELLO`（`AA 55 10 FF FF FF`），直到收到
   `sys0=1` → `online=1`，`t0="Ready"`。
2. 按 `b0`（购买）：`t0="Please swipe"`，发 `RFID_START`（`AA 55 11 FF FF FF`）。
3. 单片机扫卡（15s / 50ms 轮询）：
   - 读到合法卡 → `sys1=1`；`t0="Valid"`。若 `rfid auto on`，紧接着调用
     `thread_store_run(main)`，运行器发 `sys2=4` → `t1="Making"`。
   - 读卡器异常/读卡失败或 RC522 忙 → `sys1=2`；`t0="Invalid"`。
   - 15s 无卡 → `sys1=3`；`t0="Timeout"`。
4. `main` 结束：
   - 正常结束且并行任务全部结束 → `sys2=5`；`t1="Finished"`。
   - 终端 `stop` 或执行失败 → `sys2=0`；`t1="Idle"`（不会显示 `Finished`）。
5. 屏侧兜底：`busy` 后 20 秒未收到 `sys1` 结果，屏自己显示 `Timeout` 并解除
   `busy`（仅用于 MCU 失联时兜底；正常由 MCU 在 15s 发 `sys1=3`）。

## 5. 注意事项

- `recmod=0` 必须写在 `Program.s` 的 `page` 指令之前。
- 屏端不要发送 `\r\n`，也不要发送 "FF" 字符串；需要 `0xFF` 时使用 `printh`。
- `rfid auto` 默认关闭，通过终端 `rfid auto on` / `rfid auto off` 修改并写入
  Flash（位于 Sector 2 中 WiFi mode 与 OTA 配置之间的空闲区 `0x08008900`）。
- 单片机端扫描与终端 `rfid` 命令通过同一 RC522 会话锁互斥，不能同时访问。
