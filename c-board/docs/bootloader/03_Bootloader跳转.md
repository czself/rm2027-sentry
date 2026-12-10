# 第 3 章 Bootloader 跳转

> 本章星级：★★★★★　题型：简答、代码、计算
> 一句话：**跳转不是一条 `goto`，而是一次“把 CPU 恢复到 App 期望的复位状态”的交接。**

## 3.1 App 合法性检查

跳转前先确认 App 向量表“像那么回事”，否则跳到空白 Flash 会直接 HardFault。

```c
#define APP_BASE   0x08010000UL
#define APP_LIMIT  0x08100000UL
#define SRAM_BASE  0x20000000UL
#define SRAM_END   0x20020000UL   /* 128 KB */

int app_is_valid(void)
{
    const uint32_t *vt = (const uint32_t *)APP_BASE;
    uint32_t sp = vt[0];
    uint32_t pc = vt[1];

    if ((sp & 0x3UL) != 0UL)               return 0; /* 4 字节对齐 */
    if (sp < SRAM_BASE || sp > SRAM_END)   return 0; /* 栈在 SRAM 内 */
    if (pc < APP_BASE || pc >= APP_LIMIT)  return 0; /* 入口在 App 区内 */
    if ((pc & 1UL) == 0UL)                 return 0; /* Thumb 位 */
    return 1;
}
```

三条规则：

| 检查 | 目的 | 失败后果 |
|---|---|---|
| SP 在 SRAM 且 4 字节对齐 | 保证栈可用 | 一压栈就 HardFault |
| PC 在 App 区内 | 防止跳到 Bootloader 或空白区 | 跑飞或锁死 |
| PC 最低位为 1 | 确保 Thumb 状态 | UsageFault |

> 注意：SP 等于 `0x20020000` 是合法的（栈顶是“最后一个字节的下一个地址”），所以判断用 `>` 而不是 `>=`。

## 3.2 跳转六步

| 步骤 | 操作 | 原因 |
|---|---|---|
| 1 | `__disable_irq()` | 防止交接过程中进中断 |
| 2 | 关 SysTick、清 NVIC | 清掉 Bootloader 留下的中断状态 |
| 3 | `HAL_DeInit()` / `HAL_RCC_DeInit()` | 尽量把外设和时钟还原 |
| 4 | `SCB->VTOR = APP_BASE` + `DSB/ISB` | 让中断去 App 的向量表 |
| 5 | `__set_MSP(sp)` | 用 App 的初始栈 |
| 6 | `__enable_irq()` 后调用 App 的 Reset_Handler | 恢复复位后的中断状态并交权 |

顺序不能乱：

- 先关中断，再清 NVIC；
- 先搬 VTOR，再跳；
- 先设 MSP，再调用入口函数；
- 跳转前必须开中断，因为复位后 `PRIMASK=0`，App 默认期望中断可用。

## 3.3 完整跳转代码

```c
typedef void (*app_entry_t)(void);

void jump_to_app(void)
{
    const uint32_t *vt = (const uint32_t *)APP_BASE;
    uint32_t sp = vt[0];
    uint32_t pc = vt[1];

    __disable_irq();

    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL  = 0;

    for (uint32_t i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }

    HAL_DeInit();
    HAL_RCC_DeInit();

    SCB->VTOR = APP_BASE;
    __DSB();
    __ISB();

    __set_MSP(sp);
    __enable_irq();
    ((app_entry_t)pc)();
    __builtin_unreachable();
}
```

## 3.4 外设与中断清理

Bootloader 自己用过的外设要尽量还原：

| 外设 | 清理方式 |
|---|---|
| UART | `HAL_UART_DeInit()`，关闭时钟 |
| GPIO | `HAL_GPIO_DeInit()` 或交给 `HAL_RCC_DeInit()` |
| SysTick | `SysTick->CTRL = 0` |
| NVIC | `ICER` 关中断，`ICPR` 清挂起 |
| 时钟 | `HAL_RCC_DeInit()` 回到 HSI |

不清理会怎样？

- 时钟还停在 PLL 168 MHz，App 的 `SystemClock_Config()` 可能重复配置失败；
- 串口还开着，App 初始化时可能收到脏数据；
- 中断还挂着，跳转后立刻触发 Bootloader 的中断处理函数。

## 3.5 IWDG 的特殊规则

本仓库的 IWDG 在 `platform/stm32f4/watchdog/rm_watchdog.c` 中直接操作寄存器启动，超时配置在 `applications/robot/config/robot_config.h:197`，默认 **1000 ms**。

关键事实：

1. IWDG 一旦启动，软件**不能关闭**，只能靠复位停止；
2. 系统复位会关闭 IWDG（除非 option byte 开了硬件看门狗）；
3. 擦除 960 KB 可能超过 1 秒。

因此：

| 场景 | 正确做法 |
|---|---|
| App → Bootloader | 写升级标志后 `NVIC_SystemReset()`，不要直接跳 |
| Bootloader 内升级 | 不要启动 IWDG |
| Bootloader 必须用 IWDG | 每个扇区擦除之间、每包写入之间喂狗 |
| Bootloader → App | 若 IWDG 已启动，跳转前喂一次，App 启动后重新初始化 |

> 坑：在 App 里直接调用 `jump_to_app()` 进入 Bootloader，IWDG 仍在倒计时，Bootloader 很可能在擦除中途被复位，表现为“升级到一半板子重启”。

## 3.6 常见错误

| 现象 | 原因 | 修正 |
|---|---|---|
| 跳转后无输出 | VTOR 没设 / PC 取错 / App 没烧进去 | 读 `0x08010000` 前两个字 |
| 主循环跑，一开中断就崩 | VTOR 仍指向 Bootloader | 在 `HAL_Init()` 前设 VTOR |
| 跳转后串口乱码 | 时钟没还原或 App 没重配时钟 | `HAL_RCC_DeInit()` |
| 跳转后立刻 HardFault | SP 非法或 PC 最低位为 0 | 用 `app_is_valid()` 检查 |
| 升级中途重启 | IWDG 超时 | App → Bootloader 走复位；升级时喂狗 |
| 跳转后卡在 `Error_Handler` | 外设状态残留 | 清理 Bootloader 用过的外设 |

## 3.7 典型考题 QA

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>为什么跳转前要 `__disable_irq()`，跳转前又要 `__enable_irq()`？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>关中断是为了让清 NVIC、搬 VTOR、设 MSP 的过程原子，不被打断；开中断是因为复位后 PRIMASK 默认为 0，App 期望中断可用。若忘记开，App 的 SysTick 和串口中断都不会响应。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>为什么先设 VTOR 再设 MSP？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>两者之间如果有中断插入，CPU 需要正确的向量表；MSP 在调用入口函数前设置即可。更稳妥的顺序是全程关中断，直到最后一步再开。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>跳转时可以直接调用 `Reset_Handler` 的地址吗？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>可以，但要使用向量表第二项的值（最低位为 1）。不能调用向量表第一项（那是 MSP，不是函数）。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>为什么 App → Bootloader 推荐复位而不是直接跳？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>IWDG 启动后无法关闭。直接跳会让 Bootloader 继承正在倒计时的看门狗，擦除时间稍长就复位。复位能清掉 IWDG、时钟和外设状态，是最干净的交接。</p></div>
</div>