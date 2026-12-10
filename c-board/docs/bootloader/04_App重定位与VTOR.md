# 第 4 章 App 重定位与 VTOR

> 本章星级：★★★★★　题型：选择、简答、排障
> 一句话：**改链接地址只是把代码搬走，改 VTOR 才是把中断也搬走。**

## 4.1 链接脚本重定位

复制 `platform/boards/rm_f407/linker/STM32F407IGHx_FLASH.ld`，只改 `FLASH` 一行：

```ld
MEMORY
{
  RAM (rw)    : ORIGIN = 0x20000000, LENGTH = 128K
  CCMRAM (rw) : ORIGIN = 0x10000000, LENGTH = 64K
  FLASH (rx)  : ORIGIN = 0x08010000, LENGTH = 960K
}
```

其他部分不用动：

- `.isr_vector` 仍然放在最前面；
- `.data` 的加载地址由 `AT> FLASH` 自动跟着新起点走；
- `_estack` 仍在 SRAM 末尾。

构建时传入新脚本：

```bash
cmake -S . -B build-app-08010000 \
  -DCMAKE_BUILD_TYPE=Debug \
  -DLINKER_SCRIPT=$PWD/platform/boards/rm_f407/linker/STM32F407IGHx_APP_08010000.ld
cmake --build build-app-08010000 --target app.elf --parallel
```

验证：

```bash
arm-none-eabi-objdump -h build-app-08010000/output/app.elf | grep isr_vector
# 期望 .isr_vector 的 VMA = 0x08010000
```

## 4.2 VTOR 设置时机

这是本章最重要的考点。

`HAL_Init()` 会调用 `HAL_InitTick()`，进而配置并**使能 SysTick 中断**。因此：

- 如果在 `HAL_Init()` 之后才设置 VTOR，第一次 SysTick 就会按旧 VTOR 取向量；
- 旧 VTOR 指向 Bootloader 的表，SysTick 可能进入 Bootloader 的处理函数，或者进入未定义区域。

正确写法（最快的学习方案）：

```c
int main(void)
{
    SCB->VTOR = 0x08010000UL;   /* 必须在 HAL_Init 之前 */
    __DSB();
    __ISB();

    HAL_Init();
    SystemClock_Config();
    /* ... */
}
```

更正规的写法是改 `SystemInit()`，见下一节。

## 4.3 SystemInit 方案

`platform/boards/rm_f407/generated/system_stm32f4xx.c` 里已经有现成的 VTOR 配置框架，只是默认关闭：

```c
/* #define USER_VECT_TAB_ADDRESS */
#if defined(USER_VECT_TAB_ADDRESS)
#define VECT_TAB_BASE_ADDRESS   FLASH_BASE
#define VECT_TAB_OFFSET         0x00000000U
#endif
```

改成：

```c
#define USER_VECT_TAB_ADDRESS
...
#define VECT_TAB_BASE_ADDRESS   FLASH_BASE
#define VECT_TAB_OFFSET         0x00010000U
```

这样 `SystemInit()` 会在 `Reset_Handler` 中、`main()` 之前设置：

```c
SCB->VTOR = VECT_TAB_BASE_ADDRESS | VECT_TAB_OFFSET;
```

优点：

- 比 `main()` 更早；
- 不需要在每个入口重复写；
- 与 CubeMX 的配置方式一致。

缺点：

- 修改了生成文件，CubeMX 重新生成时要注意保留；
- 同一份 App 源码只能对应一个偏移量，做双槽时需要更灵活的方案。

## 4.4 FreeRTOS 与中断

FreeRTOS 会使用：

| 异常 | 用途 |
|---|---|
| SVC | 启动调度器、系统调用 |
| PendSV | 任务切换 |
| SysTick | 系统节拍 |

这些异常都通过向量表进入。只要 VTOR 正确指向 App 的向量表，FreeRTOS 就能正常工作。

注意：

1. VTOR 必须在 `osKernelStart()` 之前设置（实际上要在 `HAL_Init()` 之前）；
2. Bootloader 不要链接 FreeRTOS，保持简单；
3. App 启动后，FreeRTOS 会重新配置 SysTick 和 PendSV 优先级，不需要 Bootloader 代劳。

## 4.5 验证与排障

| 检查 | 命令 / 方法 | 期望 |
|---|---|---|
| 向量表位置 | `objdump -h ... \| grep isr_vector` | VMA `0x08010000` |
| 向量表内容 | `objdump -s -j .isr_vector ...` | 第一个字是合法 SP |
| 板上内容 | OpenOCD `mdw 0x08010000 4` | 与 ELF 头部一致 |
| 串口日志 | USART6 115200 | App 正常启动 |
| 中断 | 开 SysTick、串口、CAN | 不 HardFault |
| 复位 | 按复位键 | 能重复启动 |

常见错误：

| 现象 | 原因 |
|---|---|
| 跳转后完全无输出 | App 没烧到 `0x08010000`，或 PC 取错 |
| 主循环正常，开中断就崩 | VTOR 没设或设晚了 |
| 串口乱码 | 时钟没重配，或 Bootloader 的时钟没还原 |
| 卡在 `Error_Handler` | 外设初始化失败，先单独烧到 `0x08000000` 验证 App 本身 |
| 复位后回到 Bootloader | `app_is_valid()` 失败，读向量表检查 |

## 4.6 典型考题 QA

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>App 重定位需要改哪两处？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>第一，链接脚本的 <code>FLASH ORIGIN</code> 改成新地址；第二，设置 <code>SCB->VTOR</code> 指向新向量表。前者搬代码，后者搬中断。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>为什么 VTOR 必须在 HAL_Init 之前设置？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p><code>HAL_Init()</code> 会启动 SysTick 中断。若此时 VTOR 还指向 Bootloader，第一次 SysTick 就会进入错误的向量表。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>只改链接脚本、不改 VTOR，App 能跑吗？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>主循环可能能跑，但任何中断都会进 Bootloader 的向量表，通常很快 HardFault。不能算“能跑”。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>FreeRTOS 需要额外设置 VTOR 吗？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>不需要。FreeRTOS 使用 SVC/PendSV/SysTick，这些异常都走当前 VTOR 指向的表。只要 App 的向量表正确，FreeRTOS 就能工作。</p></div>
</div>