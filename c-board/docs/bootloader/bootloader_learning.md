# STM32F407 Bootloader 学习文档

> 以 RM2027 C 板固件仓库为例
> 文档日期：2026-11-13
> 适用仓库：`/data/coderepo/RM2027/RM2027/c-board`
> 适用硬件：STM32F407IGT6（RoboMaster C 板），1 MB Flash，128 KB SRAM + 64 KB CCM

---

## 目录

- [0. 学习目标](#0-学习目标)
- [1. 先读现场：这个仓库现在怎么启动](#1-先读现场这个仓库现在怎么启动)
- [2. 原理](#2-原理)
- [3. 实验一：读出启动现场（只读）](#3-实验一读出启动现场只读)
- [4. 实验二：最小 Bootloader + 测试 App](#4-实验二最小-bootloader--测试-app)
- [5. 实验三：把正式 App 搬到-0x08010000](#5-实验三把正式-app-搬到-0x08010000)
- [6. 实验四：UART IAP](#6-实验四uart-iap)
- [7. 实验五：可靠性与回滚](#7-实验五可靠性与回滚)
- [8. 总验收清单](#8-总验收清单)
- [9. 排障手册](#9-排障手册)
- [10. 思考题](#10-思考题)
- [附录 A：OpenOCD 速查](#附录-aopenocd-速查)
- [附录 B：术语表](#附录-b术语表)
- [附录 C：参考资料](#附录-c参考资料)

---

## 0. 学习目标

学完并做完本文的实验后，你应该能：

1. 说清楚 STM32F4 复位后 MSP、PC 从哪里来，以及 `Reset_Handler` 到 `main()` 的完整调用链；
2. 写出一段正确的 `jump_to_app()`，并解释每一步为什么不能省；
3. 把现有 App 从 `0x08000000` 重定位到 `0x08010000`，并正确处理 `SCB->VTOR`；
4. 实现一个最小可用的 UART IAP：擦除、分包写入、CRC 校验、跳转；
5. 说清楚这个仓库里 IWDG、FreeRTOS、扇区擦除分别会给 Bootloader 带来什么坑；
6. 知道板子“变砖”时有哪些恢复手段。

建议节奏：**4 个半天**。实验一只读不写；实验二、三用测试 App 验证跳转；实验四再动正式 App。

---

## 1. 先读现场：这个仓库现在怎么启动

### 1.1 启动链

当前仓库**没有 Bootloader**，`app.elf` 直接占据 `0x08000000`。启动过程是：

```text
上电/复位
  │
  ├─ 硬件从 0x08000000 读 4 字节 → MSP
  ├─ 硬件从 0x08000004 读 4 字节 → PC（Reset_Handler，最低位必须为 1）
  │
  └─ Reset_Handler                platform/boards/rm_f407/startup/startup_stm32f407xx.s
       ├─ ldr sp, =_estack        设置栈顶
       ├─ 复制 .data 初值 (Flash → SRAM)
       ├─ 清零 .bss
       ├─ bl SystemInit           platform/boards/rm_f407/generated/system_stm32f4xx.c
       ├─ bl __libc_init_array
       └─ bl main                 firmware/rm_f407/main.c:78
            ├─ HAL_Init()          （注意：这里会启动 SysTick 中断）
            ├─ SystemClock_Config() → 168 MHz
            ├─ MX_xxx_Init()        （UART、CAN、SPI、RTC、CRC…）
            ├─ RobotFirmware_Init()
            └─ osKernelStart()      FreeRTOS 接管，不再返回
```

### 1.2 关键文件

| 内容 | 文件 |
|---|---|
| 启动汇编、向量表、Reset_Handler | `platform/boards/rm_f407/startup/startup_stm32f407xx.s` |
| 链接脚本（Flash/SRAM 布局） | `platform/boards/rm_f407/linker/STM32F407IGHx_FLASH.ld` |
| `SystemInit()`、VTOR 设置 | `platform/boards/rm_f407/generated/system_stm32f4xx.c:94,179` |
| 正式固件入口 | `firmware/rm_f407/main.c:78` |
| 烧录脚本 | `scripts/upload.sh`（默认 bin → `0x08000000`） |
| OpenOCD 配置 | `platform/boards/rm_f407/openocd/openocd_dap.cfg` |
| IWDG 驱动 | `platform/stm32f4/watchdog/rm_watchdog.c` |
| IWDG 超时配置 | `applications/robot/config/robot_config.h:197`（1000 ms） |

### 1.3 实测基线

2026-11-12 在 C 板上通过两个 DAP 读到：

```text
0x08000000: 20020000 08017389 08002c69 08002c6d
```

含义：

- `0x08000000 = 0x20020000`：初始 MSP（SRAM 128 KB 的栈顶）；
- `0x08000004 = 0x08017389`：Reset_Handler 地址（Thumb 位为 1）。

而当前 `build/output/app.bin`（2026-10-23 15:46 构建）头部是：

```text
0x08000000: 20020000 08017289 08002c69 08002c6d
```

**两者不一致**，说明板上跑的不是这份构建。做 Bootloader 实验前，先重新烧一次当前 App，保证基线一致；否则后面 App 跑飞时，你无法判断是跳转代码的问题还是固件本身的问题。

> 教学点：每次实验前先记录“板上实际是什么”，不要假设它就是 `build/output` 里的东西。

---

## 2. 原理

### 2.1 Bootloader 的本质

Bootloader 是**占据 `0x08000000` 的一小段固件**。因为 Cortex-M 复位时硬件只认这个地址，所以谁在这里，谁就先执行。

它只做三件事：

```text
复位
  │
  ├─ 判断：App 是否有效？是否有升级请求？
  │
  ├─ 如果要升级 → 留在 Bootloader，通过 UART/CAN/USB 收固件
  │                擦除 App 扇区 → 写入 → 校验 → 写元数据
  │
  └─ 否则       → 校验向量表 → 关中断/清外设 → 设 MSP、VTOR → 跳到 App
```

### 2.2 内存布局

推荐给 C 板的学习布局（扇区对齐）：

```text
0x08000000 ┌────────────────────────────┐
           │ Bootloader                 │  扇区 0–2（最多 48 KB）
0x0800C000 ├────────────────────────────┤
           │ 元数据 metadata            │  扇区 3（16 KB，只用前几十字节）
0x08010000 ├────────────────────────────┤
           │ App                        │  扇区 4–11（960 KB）
           │ ...                        │
0x080FFFFF └────────────────────────────┘
```

也可以把 Bootloader 放满 64 KB（扇区 0–3），把元数据放进 RTC 备份寄存器。学习阶段建议先用“扇区 3 存元数据”，地址直观。

### 2.3 STM32F407 的 Flash 扇区

F407IG 是 **1 MB 单 Bank**，擦除单位是**扇区**，不是字节：

| 扇区 | 地址范围 | 大小 |
|---|---|---|
| 0 | `0x08000000 – 0x08003FFF` | 16 KB |
| 1 | `0x08004000 – 0x08007FFF` | 16 KB |
| 2 | `0x08008000 – 0x0800BFFF` | 16 KB |
| 3 | `0x0800C000 – 0x0800FFFF` | 16 KB |
| 4 | `0x08010000 – 0x0801FFFF` | 64 KB |
| 5 | `0x08020000 – 0x0803FFFF` | 128 KB |
| 6 | `0x08040000 – 0x0805FFFF` | 128 KB |
| 7 | `0x08060000 – 0x0807FFFF` | 128 KB |
| 8 | `0x08080000 – 0x0809FFFF` | 128 KB |
| 9 | `0x080A0000 – 0x080BFFFF` | 128 KB |
| 10 | `0x080C0000 – 0x080DFFFF` | 128 KB |
| 11 | `0x080E0000 – 0x080FFFFF` | 128 KB |

结论：

1. App 起始地址必须落在扇区边界上。`0x08010000` 是扇区 4 的起点，最省事；
2. 擦 App 时一次擦扇区 4–11，刚好不会碰 Bootloader 和元数据；
3. 写 Flash 以 **32 位字**为单位（`FLASH_TYPEPROGRAM_WORD`），所以升级数据要 4 字节对齐，包长也要按 4 字节补齐。

### 2.4 中断向量表为什么必须搬

Cortex-M 的中断入口不是固定地址，而是由 `SCB->VTOR` 指向的**向量表**决定：

```text
VTOR ──► 向量表
          0x00: 初始 MSP
          0x04: Reset
          0x08: NMI
          0x0C: HardFault
          ...
```

复位时 VTOR 的复位值是 `0x00000000`。STM32 从 Flash 启动时，`0x00000000` 被映射到 `0x08000000`，所以 App 放在 `0x08000000` 时“什么都不设”也能工作。

一旦 App 搬到 `0x08010000`：

- 如果 VTOR 还指向 `0x08000000`，App 里任何中断都会跳进 **Bootloader 的向量表**；
- 典型症状是“主循环能跑，一开串口中断/定时器中断就 HardFault 或跑飞”。

本仓库的 `SystemInit()` 目前**没有**设置 VTOR：

```c
/* platform/boards/rm_f407/generated/system_stm32f4xx.c:94 */
/* #define USER_VECT_TAB_ADDRESS */
```

所以 App 重定位后，必须自己补上这一步（见实验三）。

---

## 3. 实验一：读出启动现场（只读）

**目的**：确认你能独立找到 MSP、Reset 向量和 Flash 内容，建立“地址 → 二进制 → 代码”的对应关系。

### 3.1 从 ELF 看

```bash
cd /data/coderepo/RM2027/RM2027/c-board

# 段布局：确认 .isr_vector 在最前面
arm-none-eabi-objdump -h build/output/app.elf

# 向量表内容
arm-none-eabi-objdump -s -j .isr_vector build/output/app.elf | head -8

# 入口地址
arm-none-eabi-readelf -h build/output/app.elf | grep Entry
```

你应该看到：

- `.isr_vector` 的 VMA 是 `0x08000000`；
- 第一个字是 `20020000`；
- `Entry point address` 与向量表第二个字（去掉最低位）一致。

### 3.2 从板上看

无线 DAP（`b9f44c58`，默认后端）：

```bash
openocd -f platform/boards/rm_f407/openocd/openocd_dap.cfg \
  -c "adapter serial b9f44c58" \
  -c "init" -c "halt" \
  -c "reg pc" \
  -c "mdw 0x08000000 4" \
  -c "mdw 0xE0042000 1" \
  -c "shutdown"
```

直连 DAP（`507874001134`，必须用 HID 后端 + USB 位置）：

```bash
openocd -f platform/boards/rm_f407/openocd/openocd_dap.cfg \
  -c "cmsis_dap_backend hid" -c "adapter usb location 1-4" \
  -c "init" -c "halt" \
  -c "reg pc" \
  -c "mdw 0x08000000 4" \
  -c "mdw 0xE0042000 1" \
  -c "shutdown"
```

`0xE0042000` 是 DBGMCU_IDCODE：`0x10076413` 表示 STM32F407，`0x413` 是 device ID。

### 3.3 记录表

| 项目 | 你读到的值 |
|---|---|
| 板上 `0x08000000` | |
| 板上 `0x08000004` | |
| `build/output/app.bin` 前 8 字节 | |
| DBGMCU_IDCODE | |
| 板上 PC | |
| 两者是否一致 | |

**验收**：能解释“为什么 `0x08017389` 的最低位是 1”。

---

## 4. 实验二：最小 Bootloader + 测试 App

**目的**：先不碰正式 App，用两个很小的程序把“跳转”这件事跑通。

### 4.1 目录建议

```text
firmware/bootloader/
├── CMakeLists.txt
├── main.c
├── boot_jump.c
└── boot_jump.h

platform/boards/rm_f407/linker/
├── STM32F407IGHx_FLASH.ld          # 现有正式 App 脚本，不动
├── STM32F407IGHx_BOOT.ld           # 新：Bootloader，64 KB
└── STM32F407IGHx_APP_08010000.ld   # 新：App，960 KB
```

### 4.2 Bootloader 链接脚本

复制现有脚本，只改 `MEMORY`：

```ld
MEMORY
{
  RAM (rw)    : ORIGIN = 0x20000000, LENGTH = 128K
  CCMRAM (rw) : ORIGIN = 0x10000000, LENGTH = 64K
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 64K
}
```

`.isr_vector` 仍然放在最前面。Bootloader 不要链接 FreeRTOS 和机器人应用库，保持小而可控。

### 4.3 跳转代码

```c
/* boot_jump.h */
#ifndef BOOT_JUMP_H
#define BOOT_JUMP_H

#include <stdint.h>

#define APP_BASE   0x08010000UL
#define APP_LIMIT  0x08100000UL
#define SRAM_BASE  0x20000000UL
#define SRAM_END   0x20020000UL   /* 128 KB */

int  app_is_valid(void);
void jump_to_app(void) __attribute__((noreturn));

#endif
```

```c
/* boot_jump.c */
#include "boot_jump.h"
#include "stm32f4xx_hal.h"

typedef void (*app_entry_t)(void);

int app_is_valid(void)
{
    const uint32_t *vt = (const uint32_t *)APP_BASE;
    uint32_t sp = vt[0];
    uint32_t pc = vt[1];

    if ((sp & 0x3UL) != 0UL)                    return 0; /* 栈必须 4 字节对齐 */
    if (sp < SRAM_BASE || sp > SRAM_END)        return 0;
    if (pc < APP_BASE || pc >= APP_LIMIT)       return 0;
    if ((pc & 1UL) == 0UL)                      return 0; /* Thumb 位 */
    return 1;
}

void jump_to_app(void)
{
    const uint32_t *vt = (const uint32_t *)APP_BASE;
    uint32_t sp = vt[0];
    uint32_t pc = vt[1];

    __disable_irq();

    /* 1. 把 Bootloader 开过的外设和时钟尽量还原 */
    HAL_DeInit();
    HAL_RCC_DeInit();

    /* 2. 关掉 SysTick */
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL  = 0;

    /* 3. 清 NVIC：关中断、清挂起 */
    for (uint32_t i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }

    /* 4. 搬向量表，并保证对后续取指/中断立即生效 */
    SCB->VTOR = APP_BASE;
    __DSB();
    __ISB();

    /* 5. 用 App 的初始栈，跳到 App 的 Reset_Handler */
    __set_MSP(sp);
    __enable_irq();          /* 复位后 PRIMASK=0，App 期望如此 */
    ((app_entry_t)pc)();
    __builtin_unreachable();
}
```

### 4.4 Bootloader main

```c
#include "stm32f4xx_hal.h"
#include "boot_jump.h"

int main(void)
{
    HAL_Init();                 /* 先用 HSI 16 MHz 跑起来即可 */
    console_init();             /* 自己的 USART6: PG14 TX / PG9 RX, 115200 */
    console_puts("BOOT v0.1\r\n");

    if (app_is_valid()) {
        console_puts("app valid, jump\r\n");
        jump_to_app();          /* 不返回 */
    }

    console_puts("app invalid, stay in boot\r\n");
    for (;;) {
        /* 实验四在这里加入升级协议 */
    }
}
```

### 4.5 测试 App

先不重定位正式固件。写一个最小测试 App（串口打印 + LED 闪烁即可），链接脚本用：

```ld
FLASH (rx) : ORIGIN = 0x08010000, LENGTH = 960K
```

并在 `main()` 第一行（`HAL_Init()` 之前）加：

```c
SCB->VTOR = 0x08010000UL;
```

> 为什么必须在 `HAL_Init()` 之前？因为 `HAL_Init()` 会启动 SysTick 中断；如果那时 VTOR 还指向 Bootloader，第一次 SysTick 就会进错向量表。

### 4.6 烧录与验证

```bash
# Bootloader → 0x08000000（ELF 自带地址）
openocd -f platform/boards/rm_f407/openocd/openocd_dap.cfg \
  -c "cmsis_dap_backend hid" -c "adapter usb location 1-4" \
  -c "program build-boot/output/bootloader.elf verify reset exit"

# 测试 App → 0x08010000（ELF 自带地址）
openocd -f platform/boards/rm_f407/openocd/openocd_dap.cfg \
  -c "cmsis_dap_backend hid" -c "adapter usb location 1-4" \
  -c "program build-test/output/test_app.elf verify reset exit"
```

预期串口输出：

```text
BOOT v0.1
app valid, jump
APP running
```

### 4.7 记录表

| 现象 | 是否出现 | 备注 |
|---|---|---|
| Bootloader 串口有输出 | | |
| `app_is_valid()` 返回 1 | | |
| 跳过 App 后串口/ LED 正常 | | |
| 按复位能重复进入 | | |

**验收**：能指出“如果去掉 `SCB->VTOR = APP_BASE`，现象会变成什么”。

---

## 5. 实验三：把正式 App 搬到 `0x08010000`

### 5.1 新增 App 链接脚本

复制 `STM32F407IGHx_FLASH.ld` 为 `STM32F407IGHx_APP_08010000.ld`，只改：

```ld
FLASH (rx) : ORIGIN = 0x08010000, LENGTH = 960K
```

`RAM`、`CCMRAM`、`.isr_vector`、`.data AT> FLASH` 等都不需要动。

### 5.2 设置 VTOR

**方案 A（推荐，正式做法）**：改 `SystemInit()` 的配置。

```c
/* platform/boards/rm_f407/generated/system_stm32f4xx.c */
#define USER_VECT_TAB_ADDRESS
...
#define VECT_TAB_BASE_ADDRESS   FLASH_BASE
#define VECT_TAB_OFFSET         0x00010000U
```

这样 `SystemInit()` 会在 `main()` 之前设置 `SCB->VTOR = 0x08010000`，所有后续代码和中断都安全。

**方案 B（最快）**：在 `firmware/rm_f407/main.c` 的 `main()` 第一行，`HAL_Init()` 之前：

```c
SCB->VTOR = 0x08010000UL;
```

方案 B 足够学习用，但依赖“`main()` 之前没有中断”这个前提。正式固件建议用方案 A。

### 5.3 让构建使用新链接脚本

`firmware/rm_f407/CMakeLists.txt` 已经支持外部传入 `LINKER_SCRIPT`：

```bash
cmake -S . -B build-app-08010000 \
  -DCMAKE_BUILD_TYPE=Debug \
  -DLINKER_SCRIPT=$PWD/platform/boards/rm_f407/linker/STM32F407IGHx_APP_08010000.ld
cmake --build build-app-08010000 --target app.elf --parallel
```

检查：

```bash
arm-none-eabi-objdump -h build-app-08010000/output/app.elf | grep isr_vector
# 期望 VMA = 0x08010000
```

### 5.4 烧录与验证

```bash
openocd -f platform/boards/rm_f407/openocd/openocd_dap.cfg \
  -c "cmsis_dap_backend hid" -c "adapter usb location 1-4" \
  -c "program build-app-08010000/output/app.elf verify reset exit"
```

验证点：

1. 串口/RTT 有正常启动日志；
2. FreeRTOS 能跑起来（任务调度正常）；
3. CAN、IMU、遥控等中断功能正常；
4. 按复位能重复启动；
5. 用 OpenOCD 读 `0x08010000`，前两个字应与 App 向量表一致。

### 5.5 常见失败现象

| 现象 | 最可能的原因 |
|---|---|
| 跳转后完全无输出 | VTOR 没设 / App 向量表不在 `0x08010000` / App 没烧进去 |
| 主循环跑，一开中断就 HardFault | VTOR 指向 Bootloader |
| 串口输出乱码 | `SystemClock_Config()` 没执行，或 Bootloader 留下的时钟状态异常（先 `HAL_RCC_DeInit()`） |
| 卡在 `Error_Handler` | 外设初始化失败；先确认 App 单独烧到 `0x08000000` 时正常 |
| 复位后仍进 Bootloader | `app_is_valid()` 判断失败，读 `0x08010000` 检查 SP/PC |

---

## 6. 实验四：UART IAP

### 6.1 选哪路串口

| 串口 | 引脚 | 波特率 | 用途 | 是否适合 Bootloader |
|---|---|---|---|---|
| USART6 | PG14 TX / PG9 RX | 115200 | 调试/调参遥测 | **推荐**，专用调试口 |
| USART1 | PA9 TX / PB7 RX | 921600 | 视觉链路 | 升级时可用，但会打断视觉 |
| USART3 | — | 100000 | 遥控/其他 | 视接线而定 |

学习阶段用 **USART6 + 115200**。上位机可以通过 USB-TTL 接到 PG14/PG9，也可以使用 DAP 自带的 CDC 虚拟串口（Horco DAP 的 USB 复合设备里有 CDC 接口）。

### 6.2 帧格式

建议自定义一个简单协议：

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 2 | magic | `0xA5 0x5A` |
| 2 | 1 | version | 协议版本，先写 `0x01` |
| 3 | 1 | cmd | 命令字 |
| 4 | 2 | seq | 序号，小端 |
| 6 | 2 | len | payload 长度，小端，≤ 1024 |
| 8 | len | payload | 命令数据 |
| 8+len | 2 | crc16 | 对 `version..payload` 做 CRC16-CCITT |

命令字：

| 命令 | 值 | payload | 响应 |
|---|---|---|---|
| HELLO | `0x01` | 空 | 版本、APP_BASE、扇区范围 |
| ERASE | `0x02` | 4B 起始地址 + 4B 长度 | ACK / NAK |
| WRITE | `0x03` | 4B 地址 + 数据（4 字节对齐，≤1024） | ACK / NAK |
| VERIFY | `0x04` | 4B 起始地址 + 4B 长度 + 4B CRC32 | ACK / NAK |
| JUMP | `0x05` | 空 | 无（直接跳转） |

响应统一用 `cmd | 0x80`，payload 第一个字节是状态：`0x00` 成功，非 0 为错误码。

### 6.3 Bootloader 状态机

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

### 6.4 Flash 操作

```c
#include "stm32f4xx_hal.h"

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

- 擦除 960 KB 大约需要 **1–2 秒**，期间 CPU 取指会停顿；
- 写之前必须擦除；F4 不支持“覆盖写”；
- 数据要 4 字节对齐，不足 4 字节在最后一包补齐（通常补 `0xFF`）；
- 每包写完后可以读回比较，也可以最后统一 CRC。

### 6.5 升级触发

App 收到“升级”命令后，不要直接跳 Bootloader（IWDG 还在跑），而是：

```c
/* 使用 .noinit 段，跨 NVIC_SystemReset 保留，掉电丢失 */
__attribute__((section(".noinit"))) static volatile uint32_t boot_request;

boot_request = 0x424F4F54UL;   /* 'BOOT' */
__DSB();
NVIC_SystemReset();
```

`.noinit` 段需要在链接脚本里显式定义，否则变量会落到 `.bss`，复位时被启动代码清零：

```ld
.noinit (NOLOAD) :
{
  . = ALIGN(4);
  *(.noinit)
  *(.noinit*)
  . = ALIGN(4);
} >RAM
```

Bootloader 启动后检查该标志；如果想跨掉电保留，改用 **RTC 备份寄存器**（`RTC->BKP0R`，需要先使能备份域写访问）或 Flash 元数据。

### 6.6 上位机脚本骨架

```python
import serial, struct, zlib, time

PORT = "/dev/ttyUSB0"      # 或 DAP 的虚拟串口
BAUD = 115200
APP  = "build-app-08010000/output/app.bin"

def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def frame(cmd, seq, payload=b""):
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

> 上面的脚本假定固件用的是**与 zlib 兼容的软件 CRC32**（学习阶段推荐，两边最容易对上）。
> 如果改用 STM32F4 硬件 CRC 单元，注意它的参数是 **poly=0x04C11DB7、init=0xFFFFFFFF、不反射、无最终异或**（等价于 CRC-32/MPEG-2），和 `zlib.crc32`（反射版 CRC-32/ISO-HDLC）**不一样**；而且硬件按 32 位字处理，字内字节序也要在两边约定好。最省事的做法是：**学习阶段两边都用软件 CRC32，先不要碰硬件 CRC**。

### 6.7 端到端验收

| 步骤 | 期望 |
|---|---|
| App 正常运行 | 串口有日志，任务正常 |
| 发送升级命令 | 系统复位，进入 Bootloader |
| HELLO | 返回版本和 APP_BASE |
| ERASE | 返回 ACK，耗时 1–2 s |
| 逐包 WRITE | 每包 ACK，无超时 |
| VERIFY | CRC 一致，返回 ACK |
| JUMP | 新 App 正常启动，版本号变化 |
| 升级中途断电 | 重新上电后停在 Bootloader，可重新升级 |

---

## 7. 实验五：可靠性与回滚

### 7.1 元数据

在扇区 3（`0x0800C000`）放一个结构体，升级成功后最后写入：

```c
typedef struct {
    uint32_t magic;       /* 'RMUP' = 0x50554D52 */
    uint32_t version;     /* 递增 */
    uint32_t size;        /* App 字节数 */
    uint32_t crc32;       /* App 内容 CRC32 */
    uint32_t state;       /* 0=INVALID, 1=VALID, 2=PENDING */
    uint32_t boot_count;  /* 启动尝试次数 */
    uint32_t reserved[2];
} app_meta_t;
```

启动流程：

```text
读元数据
  ├─ magic 不对 / state != VALID → 停在 Bootloader
  ├─ crc32 与 App 内容不符      → 停在 Bootloader
  ├─ boot_count > 3             → 停在 Bootloader（或回滚）
  └─ 否则 → boot_count++ → 跳 App
```

App 启动成功后，在稳定运行一段时间（例如 5 s）后把 `boot_count` 清零，表示“这次启动成功”。这样即使新 App 一启动就崩，Bootloader 也能在几次尝试后停下来，而不是无限重启。

### 7.2 A/B 双槽

F407 是单 Bank，但 1 MB 可以放两个槽：

```text
扇区 0–2  Bootloader
扇区 3    元数据
扇区 4–7  Slot A（448 KB）
扇区 8–11 Slot B（512 KB）
```

槽必须按扇区边界划分，所以两个槽大小不一定相等。升级时写非当前槽，校验通过后改元数据切槽；失败则保留旧槽。

### 7.3 IWDG 规则

本仓库的 IWDG 由 `platform/stm32f4/watchdog/rm_watchdog.c` 直接操作寄存器启动，超时 1000 ms（`robot_config.h:197`）。

| 场景 | 做法 |
|---|---|
| App → Bootloader | 写升级标志后 `NVIC_SystemReset()`；复位会关闭 IWDG |
| Bootloader 内升级 | **不要启动 IWDG**；擦除 960 KB 可能超过 1 s |
| Bootloader 必须用 IWDG | 在每个擦除扇区之间、每包写入之间喂狗 |
| Bootloader → App | 若 IWDG 已启动，跳转前喂一次，App 启动后重新初始化 |

**永远不要**在 App 里直接 `jump_to_app()` 到 Bootloader——IWDG 停不下来，Bootloader 会在擦除中途被复位。

### 7.4 变砖恢复

学习阶段至少保留三条后路：

1. **SWD**：直连 DAP / 无线 DAP + OpenOCD，随时可以整片擦除重烧；
2. **BOOT0 系统 Bootloader**：BOOT0=1 上电，STM32 内置 bootloader 可通过 USART1/USART3/USB DFU 下载；
3. **整片擦除**：`openocd ... -c "init; reset halt; flash erase_sector 0 0 11; reset; shutdown"`。

只要 SWD 还能连上，就不会真正变砖。

---

## 8. 总验收清单

- [ ] 能画出复位 → `Reset_Handler` → `SystemInit` → `main` 的调用链
- [ ] 能从 ELF 和板上分别读出向量表并对比
- [ ] 能解释 `0x08000004` 的最低位为什么是 1
- [ ] 跳转代码包含：合法性检查、关中断、清 NVIC、设 VTOR、设 MSP、开中断
- [ ] App 重定位后 `.isr_vector` 的 VMA 是 `0x08010000`
- [ ] VTOR 在 `HAL_Init()` 之前设置
- [ ] UART 升级能完成 ERASE / WRITE / VERIFY / JUMP
- [ ] 升级中途断电后能重新进入 Bootloader
- [ ] 知道 IWDG 为什么要求 App → Bootloader 必须走复位
- [ ] 知道 CRC 硬件单元和 `zlib.crc32` 的参数差异

---

## 9. 排障手册

| 现象 | 检查顺序 |
|---|---|
| Bootloader 无串口输出 | 时钟（HSI 是否够用）、USART6 引脚 PG14/PG9、波特率、TX/RX 是否交叉 |
| 跳转后无输出 | `app_is_valid()` 返回值 → `0x08010000` 前两个字 → `SCB->VTOR` → 是否烧到正确地址 |
| 跳转后 HardFault | VTOR、栈顶、App 是否用了 Bootloader 没清的中断 |
| 一收数据就重启 | IWDG 超时、栈溢出、Flash 擦写期间进中断 |
| 新 App 校验失败 | 包长是否 4 字节对齐、CRC 参数是否一致、地址是否越界 |
| 复位后又进 Bootloader | 元数据 state / CRC / boot_count |
| OpenOCD 找不到直连 DAP | 加 `cmsis_dap_backend hid` 和 `adapter usb location 1-4`；不要用 `adapter serial` 配 HID |
| `pyocd flash` 显示成功但没写进去 | 已知问题，改用 OpenOCD（见附录 A） |

---

## 10. 思考题

1. 如果把 App 放在 `0x08008000`（扇区 2 起点），Bootloader 的扇区范围应该怎么改？擦除 App 时会不会误擦元数据？
2. `jump_to_app()` 里为什么先 `__disable_irq()`，最后又 `__enable_irq()`？如果忘记开中断，App 会表现成什么样？
3. 为什么 `SCB->VTOR` 写入后要加 `__DSB()` / `__ISB()`？
4. App 里 `HAL_Init()` 会启动 SysTick。如果 VTOR 在 `HAL_Init()` 之后才设置，第一次 SysTick 会发生什么？
5. 单槽升级时，如果 ERASE 完、WRITE 到一半断电，重新上电后 Bootloader 应该怎么判断？A/B 双槽又如何避免这个问题？
6. 为什么 Bootloader 里不建议启动 IWDG？如果一定要用，擦除 960 KB 期间应该怎么喂狗？
7. 硬件 CRC 和 `zlib.crc32` 的结果为什么不同？如果要让两边一致，有哪两种改法？

---

## 附录 A：OpenOCD 速查

### A.1 两套 DAP

| 调试器 | 序列号 | USB | 用法 |
|---|---|---|---|
| 直连 DAP | `507874001134` | `faed:4870`，位置 `1-4` | `-c "cmsis_dap_backend hid" -c "adapter usb location 1-4"` |
| 无线 master | `b9f44c58` | `faed:4874`，位置 `1-13` | `-c "adapter serial b9f44c58"` |

直连 DAP 用默认的 USB bulk/v2 后端会报 `CMSIS-DAP command CMD_INFO failed`；HID 后端 + `adapter serial` 会触发 OpenOCD 0.12 的 `buffer overflow detected`，所以只能按 USB 位置选。

### A.2 常用命令

```bash
CFG=platform/boards/rm_f407/openocd/openocd_dap.cfg
DAP='-c "cmsis_dap_backend hid" -c "adapter usb location 1-4"'

# 读 Flash
openocd -f $CFG -c "cmsis_dap_backend hid" -c "adapter usb location 1-4" \
  -c "init" -c "halt" -c "mdw 0x08000000 8" -c "shutdown"

# 烧 ELF（地址由 ELF 决定）
openocd -f $CFG -c "cmsis_dap_backend hid" -c "adapter usb location 1-4" \
  -c "program build-app-08010000/output/app.elf verify reset exit"

# 整片擦除
openocd -f $CFG -c "cmsis_dap_backend hid" -c "adapter usb location 1-4" \
  -c "init; reset halt" -c "flash erase_sector 0 0 11" -c "reset; shutdown"
```

仓库脚本 `scripts/upload.sh` 默认使用 `openocd_dap.cfg` 且按自动后端选择，**当前不能直接驱动直连 DAP**；走直连 DAP 时用上面的 OpenOCD 命令，或先用无线 DAP / 给脚本补 HID 配置。

### A.3 已验证事实（2026-11-12）

- 两个 DAP 都能连到同一个 STM32F407（IDCODE `0x10076413`），PC 均为 `0x080141be`；
- 板上 `0x08000000` 读出 `20020000 08017389 ...`；
- `build/output/app.bin` 为 `20020000 08017289 ...`（2026-10-23 构建）。

---

## 附录 B：术语表

| 术语 | 含义 |
|---|---|
| MSP | Main Stack Pointer，复位时从向量表第一个字加载 |
| PC | Program Counter，复位时从向量表第二个字加载 |
| VTOR | Vector Table Offset Register，向量表基址 |
| IAP | In-Application Programming，程序自己擦写 Flash |
| ICP | In-Circuit Programming，通过 SWD/BOOT0 等外部手段烧录 |
| A/B | 两个可启动槽，升级失败可回滚 |
| IWDG | Independent Watchdog，独立看门狗，启动后只能靠复位停止 |
| Thumb 位 | 函数地址最低位为 1，表示 Thumb 指令集 |

---

## 附录 C：参考资料

- STM32F407 数据手册（Flash 扇区、DBGMCU_IDCODE）
- ST RM0090：STM32F405/407/415/417 参考手册（Flash、RCC、CRC、IWDG）
- ST PM0214：Cortex-M4 编程手册（VTOR、异常模型）
- ARM CMSIS：`__set_MSP`、`SCB->VTOR`
- 本仓库：`docs/RoboMaster 开发板 C 型用户手册 (1).pdf`
- 本仓库：`platform/boards/rm_f407/startup/startup_stm32f407xx.s`
- 本仓库：`platform/boards/rm_f407/linker/STM32F407IGHx_FLASH.ld`
- 本仓库：`docs/debug/openocd_RTT.md`