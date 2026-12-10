# Bootloader 复习题（一）

> 题量：选择 8 · 填空 5 · 简答 3 · 计算分析 4
> 说明：题目为模型生成，计算题已在 [accuracy-check.md](accuracy-check.md) 中独立复算。做题时先遮住答案，再逐题对照。

## 一、选择题（8 题）

<div class="q-row" id="q1">
  <div class="q-num">1</div>
  <div class="q-body">
    <p class="q-stem">STM32F407 复位后，硬件从哪个地址读取初始 MSP？</p>
    <div class="q-options"><span>A. 0x08000000</span><span>B. 0x08000004</span><span>C. 0x20000000</span><span>D. 0x00000000</span></div>
    <div class="q-tags"><a class="tag tag-blue" href="ch01.html#s11">1.1 复位瞬间</a></div>
    <div class="q-answer">
      <p><strong>答案：A</strong></p>
      <p><strong>解析：</strong>向量表第一个字是初始栈顶。硬件把它装入 MSP，再从 0x08000004 读 Reset_Handler 地址装入 PC。0x20000000 是 SRAM 起点，不是读取地址。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q2">
  <div class="q-num">2</div>
  <div class="q-body">
    <p class="q-stem">向量表中 Reset_Handler 地址的最低位的含义是？</p>
    <div class="q-options"><span>A. 地址对齐标志</span><span>B. Thumb 状态标志</span><span>C. 中断优先级</span><span>D. 栈大小</span></div>
    <div class="q-tags"><a class="tag tag-blue" href="ch01.html#s13">1.3 向量表结构</a></div>
    <div class="q-answer">
      <p><strong>答案：B</strong></p>
      <p><strong>解析：</strong>Cortex-M 只支持 Thumb 指令集，函数地址最低位为 1 表示 Thumb 状态。若为 0，跳转后可能触发 UsageFault。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q3">
  <div class="q-num">3</div>
  <div class="q-body">
    <p class="q-stem">STM32F407 的扇区 4 大小是多少？</p>
    <div class="q-options"><span>A. 16 KB</span><span>B. 32 KB</span><span>C. 64 KB</span><span>D. 128 KB</span></div>
    <div class="q-tags"><a class="tag tag-green" href="ch02.html#s22">2.2 扇区表</a></div>
    <div class="q-answer">
      <p><strong>答案：C</strong></p>
      <p><strong>解析：</strong>前 4 个扇区各 16 KB，扇区 4 是 64 KB，扇区 5–11 各 128 KB。扇区 4 的范围是 0x08010000–0x0801FFFF。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q4">
  <div class="q-num">4</div>
  <div class="q-body">
    <p class="q-stem">App 链接到 0x08010000 后，SCB-&gt;VTOR 应设为？</p>
    <div class="q-options"><span>A. 0x08000000</span><span>B. 0x08010000</span><span>C. 0x20000000</span><span>D. 0</span></div>
    <div class="q-tags"><a class="tag tag-accent" href="ch04.html#s42">4.2 VTOR 设置时机</a></div>
    <div class="q-answer">
      <p><strong>答案：B</strong></p>
      <p><strong>解析：</strong>VTOR 必须指向 App 自己的向量表。设成 0x08000000 会让中断进入 Bootloader 的表，设成 0 则依赖 Flash 别名，同样指向 Bootloader。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q5">
  <div class="q-num">5</div>
  <div class="q-body">
    <p class="q-stem">STM32F407 擦除 Flash 的最小单位是？</p>
    <div class="q-options"><span>A. 字节</span><span>B. 半字</span><span>C. 32 位字</span><span>D. 扇区</span></div>
    <div class="q-tags"><a class="tag tag-green" href="ch02.html#s23">2.3 擦除与写入粒度</a></div>
    <div class="q-answer">
      <p><strong>答案：D</strong></p>
      <p><strong>解析：</strong>擦除只能整扇区进行；写入按 32 位字。字节/半字是读取或（某些电压范围下的）编程粒度，不是擦除粒度。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q6">
  <div class="q-num">6</div>
  <div class="q-body">
    <p class="q-stem">系统复位后，IWDG 的状态通常是？</p>
    <div class="q-options"><span>A. 继续计数</span><span>B. 关闭</span><span>C. 立即触发复位</span><span>D. 进入中断</span></div>
    <div class="q-tags"><a class="tag tag-amber" href="ch03.html#s35">3.5 IWDG 规则</a></div>
    <div class="q-answer">
      <p><strong>答案：B</strong></p>
      <p><strong>解析：</strong>系统复位会关闭 IWDG（除非 option byte 启用了硬件看门狗）。但 IWDG 一旦运行，软件无法关闭，只能靠复位停止。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q7">
  <div class="q-num">7</div>
  <div class="q-body">
    <p class="q-stem">STM32F4 硬件 CRC 单元等价于哪个标准？</p>
    <div class="q-options"><span>A. CRC-32/ISO-HDLC（zlib）</span><span>B. CRC-32/MPEG-2</span><span>C. CRC-16/CCITT</span><span>D. CRC-8</span></div>
    <div class="q-tags"><a class="tag tag-amber" href="ch06.html#s62">6.2 CRC32 参数</a></div>
    <div class="q-answer">
      <p><strong>答案：B</strong></p>
      <p><strong>解析：</strong>硬件参数为 poly 0x04C11DB7、init 0xFFFFFFFF、不反射、无最终异或，等价于 CRC-32/MPEG-2。zlib.crc32 是反射版本，结果不同。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q8">
  <div class="q-num">8</div>
  <div class="q-body">
    <p class="q-stem">Bootloader 必须位于哪个地址开始？</p>
    <div class="q-options"><span>A. 0x08000000</span><span>B. 0x08010000</span><span>C. 0x20000000</span><span>D. 任意地址</span></div>
    <div class="q-tags"><a class="tag tag-blue" href="ch01.html#s11">1.1 复位瞬间</a></div>
    <div class="q-answer">
      <p><strong>答案：A</strong></p>
      <p><strong>解析：</strong>Cortex-M 复位时固定从 0x08000000 取 MSP、从 0x08000004 取 PC。谁占据这里，谁就先执行。</p>
    </div>
  </div>
</div>

## 二、填空题（5 题）

<div class="q-row" id="q9">
  <div class="q-num">9</div>
  <div class="q-body">
    <p class="q-stem">向量表第 2 个字是 ________ 的地址。</p>
    <div class="q-tags"><a class="tag tag-blue" href="ch01.html#s13">1.3 向量表结构</a></div>
    <div class="q-answer">
      <p><strong>答案：</strong>Reset_Handler（复位入口）</p>
      <p><strong>解析：</strong>第 1 个字是初始 MSP，第 2 个字才是复位入口地址，最低位为 1。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q10">
  <div class="q-num">10</div>
  <div class="q-body">
    <p class="q-stem">地址 0x0800C000 属于扇区 ________。</p>
    <div class="q-tags"><a class="tag tag-green" href="ch02.html#s22">2.2 扇区表</a></div>
    <div class="q-answer">
      <p><strong>答案：</strong>3</p>
      <p><strong>解析：</strong>扇区 3 的范围是 0x0800C000–0x0800FFFF；扇区 4 从 0x08010000 开始。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q11">
  <div class="q-num">11</div>
  <div class="q-body">
    <p class="q-stem">跳转前通过写 ________ 寄存器把中断向量表搬到 App。</p>
    <div class="q-tags"><a class="tag tag-accent" href="ch01.html#s14">1.4 VTOR</a></div>
    <div class="q-answer">
      <p><strong>答案：</strong>SCB-&gt;VTOR</p>
      <p><strong>解析：</strong>写入 App 向量表基址后，加 __DSB()/__ISB() 保证立即生效。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q12">
  <div class="q-num">12</div>
  <div class="q-body">
    <p class="q-stem">App 从 0x08010000 开始，到 0x080FFFFF 结束，可用 Flash 大小为 ________ KB。</p>
    <div class="q-tags"><a class="tag tag-green" href="ch02.html#s24">2.4 分区设计</a></div>
    <div class="q-answer">
      <p><strong>答案：</strong>960</p>
      <p><strong>解析：</strong>0x08100000 − 0x08010000 = 0xF0000 = 960 KB；也可按扇区累加：64 + 7 × 128 = 960 KB。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q13">
  <div class="q-num">13</div>
  <div class="q-body">
    <p class="q-stem">.noinit 段常用于保存 ________。</p>
    <div class="q-tags"><a class="tag tag-amber" href="ch06.html#s65">6.5 断电与回滚</a></div>
    <div class="q-answer">
      <p><strong>答案：</strong>跨系统复位保留的升级请求标志（升级 magic）</p>
      <p><strong>解析：</strong>.noinit 不会被启动代码清零，能跨 NVIC_SystemReset 保留；掉电后仍会丢失，若要跨掉电需用 RTC 备份寄存器或 Flash 元数据。</p>
    </div>
  </div>
</div>

## 三、简答题（3 题）

<div class="q-row" id="q14">
  <div class="q-num">14</div>
  <div class="q-body">
    <p class="q-stem">为什么 App 重定位后必须设置 VTOR？不设会发生什么？</p>
    <div class="q-tags"><a class="tag tag-accent" href="ch04.html#s42">4.2 VTOR 设置时机</a></div>
    <div class="q-answer">
      <p><strong>答题点：</strong></p>
      <p>1. VTOR 决定 CPU 从哪里取中断向量；<br>2. App 搬到 0x08010000 后，向量表也在 0x08010000；<br>3. 不设置则 VTOR 仍指向 0x08000000（Bootloader）；<br>4. 表现为主循环可能正常，但 SysTick、串口、CAN 等中断进入错误向量表，通常 HardFault 或跑飞；<br>5. 必须在 HAL_Init() 之前设置，因为 HAL_Init() 会启动 SysTick 中断。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q15">
  <div class="q-num">15</div>
  <div class="q-body">
    <p class="q-stem">写出 jump_to_app() 的关键步骤（至少 5 步），并说明顺序理由。</p>
    <div class="q-tags"><a class="tag tag-accent" href="ch03.html#s32">3.2 跳转六步</a></div>
    <div class="q-answer">
      <p><strong>答题点：</strong></p>
      <p>1. 校验 App 向量表（SP 在 SRAM、PC 在 App 区且为奇数）；<br>2. __disable_irq()；<br>3. 关 SysTick，清 NVIC（ICER/ICPR）；<br>4. HAL_DeInit() / HAL_RCC_DeInit() 还原外设与时钟；<br>5. SCB-&gt;VTOR = APP_BASE，随后 __DSB()/__ISB()；<br>6. __set_MSP(sp)，__enable_irq()，调用 Reset_Handler。<br>顺序理由：交接过程必须原子；VTOR 要先于任何中断；MSP 要在调用入口前设置；最后恢复中断状态。</p>
    </div>
  </div>
</div>

<div class="q-row" id="q16">
  <div class="q-num">16</div>
  <div class="q-body">
    <p class="q-stem">为什么 App → Bootloader 推荐 NVIC_SystemReset() 而不是直接跳转？</p>
    <div class="q-tags"><a class="tag tag-amber" href="ch03.html#s35">3.5 IWDG 规则</a></div>
    <div class="q-answer">
      <p><strong>答题点：</strong></p>
      <p>1. App 里 IWDG 可能已经启动，且软件无法关闭；<br>2. 直接跳转会让 Bootloader 继承正在倒计时的看门狗；<br>3. 擦除 960 KB 约 1–2 秒，可能超过 1 秒超时，导致升级中途复位；<br>4. 复位能清掉 IWDG、时钟和外设状态，是最干净的交接；<br>5. 复位前用 .noinit 或 RTC 备份寄存器留下升级标志。</p>
    </div>
  </div>
</div>

## 四、计算与分析题（4 题）

<div class="q-row" id="q17">
  <div class="q-num">17</div>
  <div class="q-body">
    <p class="q-stem">分区方案：Bootloader 占扇区 0–2，元数据占扇区 3，App 从 0x08010000 开始。</p>
    <p>（1）写出三段地址范围和大小；（2）验证三段总和为 1 MB；（3）若 App 实际只有 300 KB，从扇区 4 开始按实际长度擦除，需要擦哪几个扇区？</p>
    <div class="q-tags"><a class="tag tag-green" href="ch02.html#s25">2.5 扇区计算</a></div>
    <div class="q-answer">
      <p><strong>答案：</strong></p>
      <p>（1）Bootloader：0x08000000–0x0800BFFF，48 KB；元数据：0x0800C000–0x0800FFFF，16 KB；App：0x08010000–0x080FFFFF，960 KB。</p>
      <p>（2）48 + 16 + 960 = 1024 KB = 1 MB。</p>
      <p>（3）扇区 4 提供 64 KB，累计 64 KB；扇区 5 提供 128 KB，累计 192 KB；扇区 6 提供 128 KB，累计 320 KB ≥ 300 KB。因此擦 <strong>扇区 4、5、6</strong>，共 3 个扇区。</p>
      <p><span class="q-result">擦除扇区数 = 3</span></p>
    </div>
  </div>
</div>

<div class="q-row" id="q18">
  <div class="q-num">18</div>
  <div class="q-body">
    <p class="q-stem">App 大小 300 KB，UART 115200 8N1，payload 每包 1024 字节，帧头 8 字节、CRC 2 字节。求：（1）包数；（2）总字节数；（3）理想传输时间。</p>
    <div class="q-tags"><a class="tag tag-blue" href="ch05.html#s56">5.6 传输时间计算</a></div>
    <div class="q-answer">
      <p><strong>答案：</strong></p>
      <p>（1）300 × 1024 ÷ 1024 = <strong>300 包</strong>。</p>
      <p>（2）每帧 1024 + 8 + 2 = 1034 字节，总计 300 × 1034 = <strong>310200 字节</strong>。</p>
      <p>（3）8N1 每字节 10 bit，总计 3102000 bit；3102000 ÷ 115200 ≈ <strong>26.93 秒</strong>。</p>
      <p><span class="q-result">约 26.9 s（不含擦除与 ACK）</span></p>
    </div>
  </div>
</div>

<div class="q-row" id="q19">
  <div class="q-num">19</div>
  <div class="q-body">
    <p class="q-stem">已知 APP_BASE = 0x08010000，APP_LIMIT = 0x08100000，SRAM 0x20000000–0x20020000。判断下列向量表是否允许跳转：</p>
    <div class="tbl-wrap">
      <table>
        <thead><tr><th>用例</th><th>SP</th><th>PC</th><th>结论</th></tr></thead>
        <tbody>
          <tr><td>A</td><td>0x20020000</td><td>0x08010401</td><td>?</td></tr>
          <tr><td>B</td><td>0x20030000</td><td>0x08010401</td><td>?</td></tr>
          <tr><td>C</td><td>0x2001FFE0</td><td>0x08010400</td><td>?</td></tr>
          <tr><td>D</td><td>0x10000000</td><td>0x08010401</td><td>?</td></tr>
          <tr><td>E</td><td>0x2001FFF8</td><td>0x0800FFFD</td><td>?</td></tr>
        </tbody>
      </table>
    </div>
    <div class="q-tags"><a class="tag tag-accent" href="ch03.html#s31">3.1 合法性检查</a></div>
    <div class="q-answer">
      <p><strong>答案：</strong></p>
      <p>A 合法：SP 等于栈顶上限且 4 字节对齐；PC 在 App 区且最低位为 1。</p>
      <p>B 非法：SP = 0x20030000 超出 SRAM 结束地址 0x20020000。</p>
      <p>C 非法：PC = 0x08010400 最低位为 0，不满足 Thumb 位。</p>
      <p>D 非法：SP = 0x10000000 落在 CCM，不在规则允许的 SRAM 区间。</p>
      <p>E 非法：PC = 0x0800FFFD 小于 APP_BASE，落在 Bootloader/元数据区。</p>
      <p><span class="q-result">只有 A 合法</span></p>
    </div>
  </div>
</div>

<div class="q-row" id="q20">
  <div class="q-num">20</div>
  <div class="q-body">
    <p class="q-stem">协议使用 CRC16-CCITT-FALSE（poly 0x1021，init 0xFFFF，不反射，无最终异或），CRC 字段小端。计算下面 WRITE 帧 body 的 CRC，并写出完整帧：</p>
    <div class="code-block"><pre><code>body = 01 03 01 00 04 00 00 10 00 00
       ver cmd seq=1  len=4   payload=0x00001000</code></pre></div>
    <div class="q-tags"><a class="tag tag-blue" href="ch05.html#s52">5.2 帧格式</a></div>
    <div class="q-answer">
      <p><strong>答案：</strong>CRC16 = 0xA129，按小端写成 <code>29 A1</code>。</p>
      <p>完整帧：<code>A5 5A 01 03 01 00 04 00 00 10 00 00 29 A1</code>。</p>
      <p><strong>复核：</strong>用逐位算法和查表算法分别计算，结果均为 0xA129；详见 <a href="accuracy-check.html">准确性检查</a>。</p>
      <p><span class="q-result">CRC16 = 0xA129</span></p>
    </div>
  </div>
</div>

## 五、答案速查

| 题号 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| 答案 | A | B | C | B | D | B | B | A | Reset_Handler | 3 |

| 题号 | 11 | 12 | 13 | 14 | 15 | 16 | 17 | 18 | 19 | 20 |
|---|---|---|---|---|---|---|---|---|---|---|
| 答案 | SCB-&gt;VTOR | 960 | 升级标志 | 见解析 | 见解析 | 见解析 | 扇区 4/5/6 | ≈26.9 s | 仅 A | 0xA129 |