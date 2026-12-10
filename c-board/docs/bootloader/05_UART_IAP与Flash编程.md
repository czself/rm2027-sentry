# 第 5 章 UART IAP 与 Flash 编程

> 本章星级：★★★★　题型：计算、代码、简答
> 一句话：**IAP = 一个帧协议 + 一个状态机 + 两个 Flash API。**

## 5.1 串口选择

| 串口 | 引脚 | 波特率 | 用途 | 适合 Bootloader 吗 |
|---|---|---|---|---|
| USART6 | PG14 TX / PG9 RX | 115200 | 调试、调参遥测 | **推荐**，专用调试口 |
| USART1 | PA9 TX / PB7 RX | 921600 | 视觉链路 | 可以，但升级时会打断视觉 |
| USART3 | — | 100000 | 遥控/其他 | 视接线而定 |

学习阶段用 **USART6 + 115200**。上位机可以接 USB-TTL，也可以使用 DAP 的 CDC 虚拟串口。

## 5.2 帧格式

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 2 | magic | `0xA5 0x5A` |
| 2 | 1 | version | 协议版本，`0x01` |
| 3 | 1 | cmd | 命令字 |
| 4 | 2 | seq | 序号，小端 |
| 6 | 2 | len | payload 长度，小端，≤ 1024 |
| 8 | len | payload | 命令数据 |
| 8+len | 2 | crc16 | 对 `version..payload` 做 CRC16-CCITT，小端 |

命令字：

| 命令 | 值 | payload | 响应 |
|---|---|---|---|
| HELLO | `0x01` | 空 | 版本、APP_BASE、扇区范围 |
| ERASE | `0x02` | 4B 起始地址 + 4B 长度 | ACK / NAK |
| WRITE | `0x03` | 4B 地址 + 数据（4 字节对齐，≤1024） | ACK / NAK |
| VERIFY | `0x04` | 4B 起始地址 + 4B 长度 + 4B CRC32 | ACK / NAK |
| JUMP | `0x05` | 空 | 无（直接跳转） |

示例：一个 WRITE 帧的 body（不含 magic 和 CRC）：

```text
01 03 01 00 04 00 | 00 10 00 00
ver cmd seq=1  len=4   payload=0x00001000
```

对这个 body 计算 CRC16-CCITT-FALSE（poly `0x1021`，init `0xFFFF`，不反射，无最终异或），得到 `0xA129`，按小端写入：

```text
A5 5A 01 03 01 00 04 00 00 10 00 00 29 A1
```

> 注意：多字节字段和 CRC 都约定为小端。如果上位机按大端发，Bootloader 会解析成完全不同的长度和地址。

## 5.3 Bootloader 状态机

```text
BOOT_INIT
  │
  ├─ 应用有效 && 无升级请求 ──► 等待握手 1 s ──► 超时 ──► JUMP
  │
  └─ 收到 HELLO / 应用无效
        │
        ▼
     UPDATE_IDLE ──ERASE──► ERASING ──► UPDATE_IDLE
        │
        ├──WRITE──► WRITING ──► UPDATE_IDLE（每包 ACK/NAK）
        │
        ├──VERIFY─► VERIFYING ──成功──► 写元数据 ──► JUMP
        │                       └─失败──► UPDATE_IDLE
        │
        └─ 超时 30 s 且应用无效 ──► 继续等待（不要跳无效 App）
```

工程要点：

1. 每包带序号，重复包要能识别并丢弃；
2. 超时重传，连续失败 N 次退出升级；
3. 地址必须落在 App 区内，防止写坏 Bootloader；
4. 长度必须 4 字节对齐，最后一包不足补 `0xFF`；
5. 只有 VERIFY 成功后才写元数据并允许 JUMP。

## 5.4 Flash 擦写

```c
#define APP_SECTOR_FIRST  FLASH_SECTOR_4   /* 0x08010000 */
#define APP_SECTOR_COUNT  8                /* 扇区 4..11 */

static int flash_erase_app(void)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_error = 0;
    HAL_StatusTypeDef st;

    __disable_irq();                        /* 擦写期间不要进中断 */
    HAL_FLASH_Unlock();

    erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;  /* 2.7–3.6 V，32 位并行 */
    erase.Sector       = APP_SECTOR_FIRST;
    erase.NbSectors    = APP_SECTOR_COUNT;

    st = HAL_FLASHEx_Erase(&erase, &sector_error);

    HAL_FLASH_Lock();
    __enable_irq();

    /* HAL 约定：sector_error == 0xFFFFFFFF 表示没有失败扇区 */
    return (st == HAL_OK) && (sector_error == 0xFFFFFFFFUL);
}

static int flash_write_words(uint32_t addr, const uint32_t *words, uint32_t count)
{
    HAL_FLASH_Unlock();
    for (uint32_t i = 0; i < count; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                              addr + i * 4UL, words[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return 0;
        }
    }
    HAL_FLASH_Lock();
    return 1;
}
```

注意：

- 写之前必须擦除；
- 地址和长度都要 4 字节对齐；
- `FLASH_VOLTAGE_RANGE_3` 对应 2.7–3.6 V、32 位并行；
- 擦除 960 KB 大约 1–2 秒，期间 CPU 取指停顿；
- 中断服务函数如果也在 Flash 里，擦写期间不要开中断。

## 5.5 上位机脚本骨架

```python
import struct, zlib
import serial

APP_BASE = 0x08010000
PORT = "/dev/ttyUSB0"      # 或 DAP 的虚拟串口
BAUD = 115200
APP = "build-app-08010000/output/app.bin"

def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    body = struct.pack("<BBH", 0x01, cmd, seq) + struct.pack("<H", len(payload)) + payload
    return b"\xA5\x5A" + body + struct.pack("<H", crc16_ccitt(body))

data = open(APP, "rb").read()
data += b"\xFF" * (-len(data) % 4)          # 4 字节对齐

ser = serial.Serial(PORT, BAUD, timeout=2)
# 1) HELLO
# 2) ERASE APP_BASE, len(data)
# 3) 每 1024 字节一包 WRITE，等 ACK
# 4) VERIFY 起始地址 + 长度 + zlib.crc32(data)
# 5) JUMP
```

CRC 约定：

- 学习阶段两边都用**软件 CRC32（与 zlib 兼容）**，最容易对上；
- STM32F4 硬件 CRC 单元的参数是 poly `0x04C11DB7`、init `0xFFFFFFFF`、不反射、无最终异或（等价于 CRC-32/MPEG-2），和 `zlib.crc32` **不同**；
- 硬件 CRC 按 32 位字处理，字内字节序也要约定，学习阶段不建议用。

## 5.6 传输时间计算

题目：App 大小 300 KB，UART 115200 8N1，payload 每包 1024 字节，帧头 8 字节、CRC 2 字节。求理想传输时间。

步骤：

1. 300 KB = 300 × 1024 = 307200 字节；
2. 每包 1024 字节，正好 307200 ÷ 1024 = **300 包**；
3. 每帧总字节 = 1024 + 8 + 2 = **1034 字节**；
4. 总字节 = 300 × 1034 = **310200 字节**；
5. 8N1 每字节 10 bit，总 bit = 3,102,000；
6. 时间 = 3,102,000 ÷ 115200 ≈ **26.93 秒**。

再加上擦除（1–2 秒）和 ACK 开销，实际约 **28–30 秒**。

> 注意：如果每包 512 字节，包数翻倍，总开销变成 600 × 522 = 313200 字节，时间约 27.19 秒。包越小，协议开销占比越大。

## 5.7 典型考题 QA

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>为什么每个 WRITE 包都要 4 字节对齐？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>F407 的字编程按 32 位写入，地址必须 4 字节对齐；包长不足 4 字节时最后一包要补齐，否则剩余字节无法写入。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>为什么擦除时要关中断？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>擦除期间 Flash 控制器忙，CPU 从 Flash 取指会停顿。如果此时进入中断，中断向量和中断服务函数通常也在 Flash 里，可能导致异常或长时间阻塞。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>ACK/NAK 机制解决了什么问题？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>串口可能丢包或误码。ACK/NAK + 序号 + 超时重传让上位机知道每包是否写入成功，失败可以重发，而不是默默写坏固件。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>为什么 VERIFY 通过后才允许 JUMP？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>避免把不完整的固件标记为有效。只有整段 CRC 校验通过，才写元数据并跳转；否则留在 Bootloader，允许重新升级。</p></div>
</div>