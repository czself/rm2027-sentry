# 第 2 章 Flash 存储与扇区

> 本章星级：★★★★★　题型：选择、填空、计算
> 一句话：**F407 的擦除单位是扇区，不是字节；分区必须先对齐扇区。**

## 2.1 F407 Flash 组织

STM32F407IGT6 的片上 Flash：

| 项目 | 参数 |
|---|---|
| 容量 | 1 MB = 1024 KB |
| Bank 数 | 1（单 Bank） |
| 起始地址 | `0x08000000` |
| 结束地址 | `0x080FFFFF` |
| 擦除单位 | 扇区（Sector） |
| 写入单位 | 32 位字（也可按电压范围选半字/字节） |

单 Bank 的直接后果：

- 擦除或编程时，Flash 控制器忙，CPU 从 Flash 取指会停顿；
- 不建议在 Flash 操作期间处理中断（中断向量和代码通常都在 Flash 里）；
- Bootloader 和 App 必须位于**不同扇区**，否则擦 App 会把 Bootloader 自己擦掉。

## 2.2 扇区表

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

记忆方法：

- 前 4 个扇区都是 16 KB；
- 扇区 4 单独是 64 KB；
- 扇区 5–11 每个 128 KB。

> 注意：`0x0800C000` 是**扇区 3 的起点**，不是扇区 4；`0x08010000` 才是扇区 4 的起点。这是最常见的地址判断错误。

## 2.3 擦除与写入粒度

| 操作 | 粒度 | 说明 |
|---|---|---|
| 擦除 | 整扇区 | 只能整个扇区擦，不能擦某个字节 |
| 写入 | 32 位字 | 地址必须 4 字节对齐 |
| 读 | 字节/半字/字 | 可以按任意宽度读 |
| 覆盖写 | 不允许 | 写过的位不能再从 0 变 1，必须先擦除 |

因此升级数据必须：

1. 按 4 字节对齐；
2. 包长按 4 字节补齐（不足补 `0xFF`）；
3. 写之前先擦除目标扇区；
4. 擦除期间关中断，避免 Flash 忙时取中断向量。

## 2.4 Bootloader 分区设计

学习用的推荐布局：

```text
0x08000000  ┌────────────────────────────┐
            │ Bootloader                 │  扇区 0–2：48 KB
0x0800C000  ├────────────────────────────┤
            │ 元数据 metadata            │  扇区 3：16 KB
0x08010000  ├────────────────────────────┤
            │ App                        │  扇区 4–11：960 KB
            │                            │
0x080FFFFF  └────────────────────────────┘
```

校验：

- Bootloader：3 × 16 KB = 48 KB；
- 元数据：16 KB；
- App：64 KB + 7 × 128 KB = 960 KB；
- 合计：48 + 16 + 960 = **1024 KB**，正好 1 MB。

如果 Bootloader 需要更大空间，可以改用扇区 0–3（64 KB），App 仍然从 `0x08010000` 开始，但元数据就要另找位置（例如 RTC 备份寄存器或 App 区之后）。

## 2.5 扇区计算模板

### 2.5.1 地址 → 扇区

先找“不大于该地址的最大扇区起点”：

- `0x0800BFFF` → 扇区 2（`0x08008000–0x0800BFFF`）；
- `0x0800C000` → 扇区 3；
- `0x0801FFFF` → 扇区 4。

### 2.5.2 区间大小

```text
大小 = 结束地址 − 起始地址 + 1
```

但考试里通常直接给出“某段地址范围”，按扇区表累加更快，也更不容易错。

### 2.5.3 按实际长度算擦除扇区

例：App 实际 300 KB，从扇区 4 开始，只擦实际覆盖的扇区：

| 步骤 | 累计长度 | 是否还需下一扇区 |
|---|---|---|
| 扇区 4（64 KB） | 64 KB | 剩余 236 KB，需要 |
| 扇区 5（128 KB） | 192 KB | 剩余 108 KB，需要 |
| 扇区 6（128 KB） | 320 KB ≥ 300 KB | 结束 |

结论：**擦扇区 4、5、6，共 3 个扇区**，而不是 8 个。

> 注意：如果无法确定 App 实际长度，安全做法是擦除整个 App 区（扇区 4–11），避免旧数据残留。

## 2.6 典型考题 QA

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>为什么 F407 不能像 EEPROM 那样按字节擦除？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>F407 的 Flash 擦除粒度由硬件固定为扇区，最小 16 KB。写入也只能在已擦除的区域内按 32 位字编程；位只能从 1 变 0，不能从 0 变 1。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>0x0800C000 属于哪个扇区？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>扇区 3。扇区 3 的范围是 <code>0x0800C000–0x0800FFFF</code>；扇区 4 从 <code>0x08010000</code> 开始。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>为什么 Bootloader 和 App 必须放在不同扇区？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>擦除 App 时是以扇区为单位的。如果 Bootloader 和 App 在同一个扇区，擦 App 会把正在运行的 Bootloader 代码一起擦掉，系统立即失控。</p></div>
</div>

<div class="qa-item">
  <button class="qa-q" type="button" aria-expanded="false" onclick="toggleQA(this)"><span>擦除 960 KB 大约要多久？为什么要在意？</span><span class="qa-arrow">▸</span></button>
  <div class="qa-a"><p>典型需要 1–2 秒，具体取决于芯片和电压。期间 Flash 忙、CPU 取指停顿。如果 Bootloader 或 App 的 IWDG 超时是 1 秒，就可能在擦除中途被复位，因此升级期间要关 IWDG 或分段喂狗。</p></div>
</div>