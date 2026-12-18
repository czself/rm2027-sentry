#!/usr/bin/env python3
"""Build the static review site for docs/bootloader.

Usage:
  python3 tools/bootloader_site/build_site.py

The generated site is plain HTML/CSS/JS and opens directly from the
filesystem (file://); no server or build tool is needed to read it.
"""
from __future__ import annotations

import html
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "docs" / "bootloader"
OUT = SRC / "webui"

COURSE = "STM32F407 Bootloader"
FOOTER = "STM32F407 Bootloader 复习资料 · 基于 RM2027 C 板仓库整理 · 2026-11-13"

NAV_CHAPTERS = [
    ("ch01.html", "01 启动流程"),
    ("ch02.html", "02 Flash 扇区"),
    ("ch03.html", "03 Bootloader 跳转"),
    ("ch04.html", "04 App 重定位"),
    ("ch05.html", "05 UART IAP"),
    ("ch06.html", "06 可靠性与回滚"),
    ("ch07.html", "07 调试与恢复"),
]
NAV_REVIEW = [
    ("review01.html", "复习题（一）"),
    ("accuracy-check.html", "准确性检查"),
    ("sitemap.html", "站点地图"),
]

PAGES: list[dict] = [
    dict(
        key="ch01", num=1, src="01_启动流程与向量表.md", out="ch01.html",
        eyebrow="第 1 章 · 基础",
        title="启动流程与向量表",
        subtitle="复位后 CPU 从哪里取栈顶和入口？向量表为什么决定了一切？",
        stars=5, tags=["必考", "基础"],
        desc="STM32F407 复位序列、MSP/PC、Reset_Handler、向量表与 VTOR。",
    ),
    dict(
        key="ch02", num=2, src="02_Flash存储与扇区.md", out="ch02.html",
        eyebrow="第 2 章 · 存储",
        title="Flash 存储与扇区",
        subtitle="1 MB 单 Bank 的擦除粒度，决定了 Bootloader 怎么分区。",
        stars=5, tags=["必考", "计算"],
        desc="STM32F407 Flash 扇区表、擦除/写入粒度、Bootloader 分区设计。",
    ),
    dict(
        key="ch03", num=3, src="03_Bootloader跳转.md", out="ch03.html",
        eyebrow="第 3 章 · 核心",
        title="Bootloader 跳转",
        subtitle="合法性检查、关中断、清 NVIC、设 MSP、搬 VTOR，一步都不能少。",
        stars=5, tags=["必考", "代码"],
        desc="App 合法性检查、jump_to_app 的完整步骤、IWDG 与常见错误。",
    ),
    dict(
        key="ch04", num=4, src="04_App重定位与VTOR.md", out="ch04.html",
        eyebrow="第 4 章 · 重定位",
        title="App 重定位与 VTOR",
        subtitle="把 App 从 0x08000000 搬到 0x08010000，需要改哪两处？",
        stars=5, tags=["必考", "易错"],
        desc="App 链接脚本重定位、SCB->VTOR 设置时机、FreeRTOS 与中断。",
    ),
    dict(
        key="ch05", num=5, src="05_UART_IAP与Flash编程.md", out="ch05.html",
        eyebrow="第 5 章 · 升级",
        title="UART IAP 与 Flash 编程",
        subtitle="帧格式、状态机、擦写 API 和上位机脚本的最小闭环。",
        stars=4, tags=["高频", "代码"],
        desc="UART IAP 协议帧、Bootloader 状态机、Flash 擦除与字编程、传输时间计算。",
    ),
    dict(
        key="ch06", num=6, src="06_可靠性与回滚.md", out="ch06.html",
        eyebrow="第 6 章 · 可靠性",
        title="可靠性与回滚",
        subtitle="元数据、CRC、A/B 双槽、IWDG 规则和断电恢复。",
        stars=3, tags=["中频", "综合"],
        desc="升级元数据、CRC32 参数、A/B 双槽、IWDG 规则与断电恢复。",
    ),
    dict(
        key="ch07", num=7, src="07_调试烧录与恢复.md", out="ch07.html",
        eyebrow="第 7 章 · 实践",
        title="调试、烧录与恢复",
        subtitle="两套 DAP、OpenOCD 命令、故障表，以及永远不会变砖的后路。",
        stars=3, tags=["实践", "保底"],
        desc="直连/无线 DAP、OpenOCD 烧录与读回、故障排查、变砖恢复。",
    ),
]

REVIEW: dict = dict(
    key="review01", num=8, src="review01.md", out="review01.html",
    eyebrow="习题集 · 20 题",
    title="Bootloader 复习题（一）",
    subtitle="选择 8 · 填空 5 · 简答 3 · 计算分析 4",
    stars=5, tags=["已解析", "模型生成"],
    desc="20 道 Bootloader 复习题：选择、填空、简答、计算分析，全部带解析。",
)

ACCURACY: dict = dict(
    key="accuracy", num=9, src="accuracy-check.md", out="accuracy-check.html",
    eyebrow="复核记录",
    title="答案准确性检查",
    subtitle="计算题复算方法、结果一致性、来源与待确认项。",
    stars=0, tags=["复核"],
    desc="Bootloader 复习资料的计算题复核记录与来源说明。",
)

CONTENT_PAGES = PAGES + [REVIEW, ACCURACY]


# ---------------------------------------------------------------------------
# Markdown -> HTML (the small, controlled subset used by this course)
# ---------------------------------------------------------------------------

def esc(text: str) -> str:
    return html.escape(text, quote=False)


def inline(text: str) -> str:
    """Inline formatting. Raw inline HTML is intentionally preserved."""
    stash: list[str] = []

    def keep_code(m: re.Match[str]) -> str:
        stash.append("<code>" + esc(m.group(1)) + "</code>")
        return f"\x00{len(stash) - 1}\x00"

    text = re.sub(r"`([^`]+)`", keep_code, text)
    text = re.sub(r"\*\*(.+?)\*\*", r"<strong>\1</strong>", text)
    text = re.sub(r"(?<!\*)\*(?!\*)(.+?)(?<!\*)\*(?!\*)", r"<em>\1</em>", text)
    text = re.sub(r"\[([^\]]+)\]\(([^)]+)\)", r'<a href="\2">\1</a>', text)
    for i, value in enumerate(stash):
        text = text.replace(f"\x00{i}\x00", value)
    return text


def code_block(code: str, lang: str) -> str:
    label = f'<span class="code-lang">{esc(lang)}</span>' if lang else ""
    return (
        '<div class="code-block">'
        f"{label}"
        f"<pre><code>{esc(code)}</code></pre>"
        '<button class="code-copy" type="button">复制</button>'
        "</div>"
    )


def render_table(rows: list[str]) -> str:
    def cells(row: str) -> list[str]:
        row = row.strip()
        if row.startswith("|"):
            row = row[1:]
        if row.endswith("|"):
            row = row[:-1]
        return [c.strip() for c in row.split("|")]

    header = cells(rows[0])
    body = [cells(r) for r in rows[2:] if r.strip()]
    out = ['<div class="tbl-wrap"><table><thead><tr>']
    out += [f"<th>{inline(h)}</th>" for h in header]
    out.append("</tr></thead><tbody>")
    for row in body:
        out.append("<tr>" + "".join(f"<td>{inline(c)}</td>" for c in row) + "</tr>")
    out.append("</tbody></table></div>")
    return "".join(out)


def render_list(items: list[str], ordered: bool) -> str:
    tag = "ol" if ordered else "ul"
    body = "".join(f"<li>{inline(item)}</li>" for item in items)
    return f"<{tag}>{body}</{tag}>"


def render_quote(lines: list[str]) -> str:
    text = " ".join(line[1:].strip() for line in lines).strip()
    label = "提示"
    m = re.match(r"^(注意|教学点|结论|坑|提示|说明)[：:]\s*(.*)$", text)
    if m:
        label, text = m.group(1), m.group(2)
    return f'<div class="quote"><p class="quote-label">{esc(label)}</p><p>{inline(text)}</p></div>'


def heading_id(number: str, chapter: int, counter: int) -> str:
    if number:
        return "s" + number.replace(".", "")
    return f"sec-{chapter}-{counter}"


def md_to_html(md: str, chapter: int) -> tuple[str, list[tuple[str, str, int]]]:
    lines = md.splitlines()
    out: list[str] = []
    toc: list[tuple[str, str, int]] = []
    i = 0
    h2_count = 0
    h3_count = 0
    list_items: list[str] = []
    list_ordered = False

    def flush_list() -> None:
        nonlocal list_items
        if list_items:
            out.append(render_list(list_items, list_ordered))
            list_items = []

    while i < len(lines):
        line = lines[i]

        if line.startswith("```"):
            flush_list()
            lang = line[3:].strip()
            j = i + 1
            code: list[str] = []
            while j < len(lines) and not lines[j].startswith("```"):
                code.append(lines[j])
                j += 1
            out.append(code_block("\n".join(code), lang))
            i = j + 1
            continue

        if not line.strip():
            flush_list()
            i += 1
            continue

        if line.startswith("# "):
            i += 1
            continue

        m = re.match(r"^(#{2,4})\s+(.*)$", line)
        if m:
            flush_list()
            level = len(m.group(1))
            heading_text = m.group(2).strip()
            num = ""
            title = heading_text
            nm = re.match(r"^(\d+(?:\.\d+)+)\s+(.*)$", heading_text)
            if nm:
                num, title = nm.group(1), nm.group(2)
            if level == 2:
                h2_count += 1
                h3_count = 0
                hid = heading_id(num, chapter, h2_count)
                toc.append((hid, (num + " " + title).strip(), 2))
                num_html = f'<span class="num">{esc(num)}</span>' if num else ""
                out.append(f'<h2 id="{hid}" class="section-title">{num_html}{inline(title)}</h2>')
            elif level == 3:
                h3_count += 1
                hid = heading_id(num, chapter, h2_count * 100 + h3_count)
                toc.append((hid, (num + " " + title).strip(), 3))
                num_html = f'<span class="num">{esc(num)}</span>' if num else ""
                out.append(f'<h3 id="{hid}">{num_html}{inline(title)}</h3>')
            else:
                out.append(f"<h4>{inline(title)}</h4>")
            i += 1
            continue

        if line.lstrip().startswith("|") and i + 1 < len(lines) and re.match(
            r"^\s*\|?[\s:|-]+\|?\s*$", lines[i + 1]
        ):
            flush_list()
            rows = [line]
            j = i + 1
            while j < len(lines) and lines[j].lstrip().startswith("|"):
                rows.append(lines[j])
                j += 1
            out.append(render_table(rows))
            i = j
            continue

        if line.lstrip().startswith(">"):
            flush_list()
            quote_lines: list[str] = []
            while i < len(lines) and lines[i].lstrip().startswith(">"):
                quote_lines.append(lines[i].lstrip())
                i += 1
            out.append(render_quote(quote_lines))
            continue

        if re.match(r"^\s*[-*]\s+", line):
            item = re.sub(r"^\s*[-*]\s+", "", line)
            if list_items and list_ordered:
                flush_list()
            list_ordered = False
            list_items.append(item)
            i += 1
            continue

        if re.match(r"^\s*\d+\.\s+", line):
            item = re.sub(r"^\s*\d+\.\s+", "", line)
            if list_items and not list_ordered:
                flush_list()
            list_ordered = True
            list_items.append(item)
            i += 1
            continue

        stripped = line.lstrip()
        block = re.match(r"^<(div|table|section|details|figure)\b", stripped)
        if block:
            flush_list()
            tag = block.group(1)
            depth = 0
            raw: list[str] = []
            while i < len(lines):
                current = lines[i]
                raw.append(current)
                depth += len(re.findall(rf"<{tag}\b", current))
                depth -= len(re.findall(rf"</{tag}>", current))
                i += 1
                if depth <= 0:
                    break
            out.append("\n".join(raw))
            continue

        flush_list()
        para: list[str] = []
        while i < len(lines):
            current = lines[i]
            if not current.strip() or current.startswith("#") or current.startswith("```"):
                break
            if current.lstrip().startswith(("|", ">")):
                break
            if re.match(r"^\s*[-*]\s+", current) or re.match(r"^\s*\d+\.\s+", current):
                break
            if re.match(r"^<(div|table|section|details|figure)\b", current.lstrip()):
                break
            para.append(current.strip())
            i += 1
        out.append(f"<p>{inline(' '.join(para))}</p>")

    flush_list()
    return "\n".join(out), toc


# ---------------------------------------------------------------------------
# Page shell
# ---------------------------------------------------------------------------

def nav_html(active: str) -> str:
    chapters = "".join(
        f'<a class="nav-link{" active" if active == href else ""}" href="{href}">{label}</a>'
        for href, label in NAV_CHAPTERS
    )
    reviews = "".join(
        f'<a class="nav-link{" active" if active == href else ""}" href="{href}">{label}</a>'
        for href, label in NAV_REVIEW
    )
    home = f'<a class="nav-link{" active" if active == "index.html" else ""}" href="index.html">首页</a>'
    return f"""
  <nav class="nav" aria-label="主导航">
    <div class="nav-inner">
      <a class="nav-brand" href="index.html"><span class="nav-mark">B</span>{esc(COURSE)}</a>
      <button class="nav-toggle" type="button" aria-label="展开导航" aria-expanded="false">☰</button>
      <div class="nav-menu">
        {home}
        <span class="nav-group-label">章节</span>
        {chapters}
        <span class="nav-group-label">复习题</span>
        {reviews}
      </div>
    </div>
  </nav>"""


def stars_html(count: int) -> str:
    if count <= 0:
        return ""
    return f'<span class="stars" aria-label="{count} 星重点">{"★" * count}</span>'


def tags_html(tags: list[str], stars: int = 0) -> str:
    out = [stars_html(stars)]
    classes = ["tag-blue", "tag-accent", "tag-green", "tag-amber", "tag-ghost"]
    for idx, tag in enumerate(tags):
        out.append(f'<span class="tag {classes[idx % len(classes)]}">{esc(tag)}</span>')
    return '<div class="page-tags">' + "".join(out) + "</div>"


def toc_html(toc: list[tuple[str, str, int]]) -> str:
    if not toc:
        return ""
    links = "".join(
        f'<a class="toc-link toc-l{level}" href="#{hid}">{esc(text)}</a>'
        for hid, text, level in toc
    )
    return f"""
      <aside class="toc">
        <p class="toc-title">本页目录</p>
        {links}
      </aside>"""


def pager_html(prev: dict | None, nxt: dict | None) -> str:
    parts = ['<nav class="pager" aria-label="翻页">']
    if prev:
        parts.append(
            f'<a class="pager-link pager-prev" href="{prev["out"]}">'
            f'<span class="pager-label">上一页</span><span>{esc(prev["title"])}</span></a>'
        )
    else:
        parts.append('<span class="pager-link pager-empty"></span>')
    if nxt:
        parts.append(
            f'<a class="pager-link pager-next" href="{nxt["out"]}">'
            f'<span class="pager-label">下一页</span><span>{esc(nxt["title"])}</span></a>'
        )
    parts.append("</nav>")
    return "".join(parts)


def page_shell(
    page: dict,
    body: str,
    toc: list[tuple[str, str, int]],
    prev: dict | None,
    nxt: dict | None,
    show_head: bool = True,
) -> str:
    meta_tags = tags_html(page.get("tags", []), page.get("stars", 0))
    head = f"""
  <header class="page-head">
    <p class="eyebrow">{esc(page['eyebrow'])}</p>
    <h1>{esc(page['title'])}</h1>
    <p class="subtitle">{esc(page['subtitle'])}</p>
    {meta_tags}
  </header>""" if show_head else ""
    layout_class = "layout" if toc else "layout no-toc"
    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <meta name="description" content="{esc(page.get('desc', ''))}">
  <title>{esc(page['title'])} · {esc(COURSE)} 复习</title>
  <link rel="icon" type="image/svg+xml" href="assets/favicon.svg">
  <link rel="stylesheet" href="assets/css/base.css">
  <link rel="stylesheet" href="assets/css/components.css">
  <link rel="stylesheet" href="assets/css/animations.css">
</head>
<body>
  <div class="read-progress" aria-hidden="true"></div>
{nav_html(page['out'])}{head}
  <div class="container">
    <div class="{layout_class}">{toc_html(toc)}
      <main>
{body}
      </main>
    </div>
  </div>
{pager_html(prev, nxt)}
  <footer class="footer">
    <p>{esc(FOOTER)}</p>
    <p><a href="sitemap.html">站点地图</a> · <a href="index.html">返回首页</a></p>
  </footer>
  <a href="#" class="back-top" aria-label="返回顶部">↑</a>
  <script src="assets/js/main.js"></script>
</body>
</html>
"""


# ---------------------------------------------------------------------------
# Index / sitemap
# ---------------------------------------------------------------------------

def build_index() -> str:
    chapter_cards = "".join(
        f"""
        <a class="card chapter-card reveal" href="{p['out']}">
          <div class="chapter-card-top">
            <span class="chapter-num">{p['num']:02d}</span>
            {stars_html(p['stars'])}
          </div>
          <h3>{esc(p['title'])}</h3>
          <p>{esc(p['desc'])}</p>
          <div class="card-tags">{''.join(f'<span class="tag tag-ghost">{esc(t)}</span>' for t in p['tags'])}</div>
        </a>"""
        for p in PAGES
    )
    body = f"""
      <!-- ===== Hero ===== -->
      <section class="hero reveal">
        <p class="eyebrow">RM2027 C 板 · 嵌入式复习</p>
        <h1>STM32F407 Bootloader 复习</h1>
        <p class="subtitle">从复位向量、Flash 扇区，到跳转、UART IAP 与回滚</p>
        <div class="hero-meta">
          <span class="tag tag-accent">7 章</span>
          <span class="tag tag-blue">20 道习题</span>
          <span class="tag tag-green">计算已复核</span>
          <span class="tag tag-amber">模型生成，待人工确认</span>
        </div>
      </section>

      <!-- ===== Star cards ===== -->
      <section class="reveal reveal-d1">
        <h2 class="section-title">重点星级</h2>
        <div class="grid-3">
          <div class="card star-card">
            <div class="stars">★★★★★</div>
            <h3>必考核心</h3>
            <p>启动流程、Flash 扇区、跳转步骤、App 重定位与 VTOR。这四块是后面所有内容的地基。</p>
          </div>
          <div class="card star-card">
            <div class="stars">★★★★</div>
            <h3>高频应用</h3>
            <p>UART IAP 协议、Flash 擦写、包长对齐、传输时间估算。会写代码也要会算。</p>
          </div>
          <div class="card star-card">
            <div class="stars">★★★</div>
            <h3>低频保底</h3>
            <p>元数据、CRC、A/B 双槽、IWDG、OpenOCD 故障排查。理解原则即可拿分。</p>
          </div>
        </div>
      </section>

      <!-- ===== Review entry ===== -->
      <section class="reveal reveal-d2">
        <h2 class="section-title">复习题入口</h2>
        <div class="grid-2">
          <a class="card entry-card" href="review01.html">
            <p class="eyebrow">习题集</p>
            <h3>Bootloader 复习题（一）</h3>
            <p>选择 8 · 填空 5 · 简答 4 · 计算分析 3，全部带知识点标签和解析。</p>
            <span class="entry-cta">开始做题 →</span>
          </a>
          <a class="card entry-card" href="accuracy-check.html">
            <p class="eyebrow">复核记录</p>
            <h3>答案准确性检查</h3>
            <p>扇区算术、升级时间、跳转合法性、CRC 帧，全部按 skill 的硬规则独立复算。</p>
            <span class="entry-cta">查看复核 →</span>
          </a>
        </div>
      </section>

      <!-- ===== Chapters ===== -->
      <section class="reveal reveal-d3">
        <h2 class="section-title">全章节</h2>
        <div class="grid-3">{chapter_cards}
        </div>
      </section>

      <!-- ===== Quick reference ===== -->
      <section class="reveal reveal-d3">
        <h2 class="section-title">计算题速查</h2>
        <div class="tbl-wrap">
          <table>
            <thead><tr><th>题型</th><th>关键公式 / 结论</th><th>常见坑</th></tr></thead>
            <tbody>
              <tr><td>地址 → 扇区</td><td>先对照扇区表，不要按 4 KB 页算</td><td>0x0800C000 是扇区 3，不是扇区 4</td></tr>
              <tr><td>分区大小</td><td>结束地址 − 起始地址 = 大小</td><td>区间是闭区间，末地址 = 下一段起点 − 1</td></tr>
              <tr><td>传输时间</td><td>总字节 × 10 bit ÷ 115200</td><td>8N1 每字节 10 bit；别忘包头/CRC</td></tr>
              <tr><td>跳转合法性</td><td>SP 在 SRAM 内、PC 在 App 区内且为奇数</td><td>Thumb 位、4 字节对齐</td></tr>
              <tr><td>CRC</td><td>硬件 CRC = CRC-32/MPEG-2，≠ zlib.crc32</td><td>参数和字内字节序</td></tr>
            </tbody>
          </table>
        </div>
      </section>

      <!-- ===== Contrasts ===== -->
      <section class="reveal reveal-d4">
        <h2 class="section-title">易混概念</h2>
        <div class="grid-2">
          <div class="contrast">
            <div class="contrast-a"><h4>复位向量</h4><p>向量表第 2 个字，决定复位后第一条指令，最低位为 1。</p></div>
            <div class="contrast-b"><h4>中断向量</h4><p>向量表后续表项，由 VTOR 指向的表统一管理。</p></div>
          </div>
          <div class="contrast">
            <div class="contrast-a"><h4>单槽升级</h4><p>只有一个 App 区，省 Flash；升级中断电需要 Bootloader 兜底。</p></div>
            <div class="contrast-b"><h4>A/B 双槽</h4><p>两个可启动槽，升级失败可回滚；槽必须扇区对齐。</p></div>
          </div>
        </div>
      </section>

      <!-- ===== Sprint route ===== -->
      <section class="reveal reveal-d4">
        <h2 class="section-title">冲刺路线</h2>
        <div class="steps">
          <div class="step"><div class="step-num">1</div><div class="step-body"><h3>Day 1 · 地基</h3><p>第 1–2 章：复位序列、向量表、扇区表。能独立算出任意地址落在哪个扇区。</p></div></div>
          <div class="step"><div class="step-num">2</div><div class="step-body"><h3>Day 2 · 跳转</h3><p>第 3–4 章：默写 jump_to_app 的六步，解释 VTOR 为什么必须在 HAL_Init 之前设置。</p></div></div>
          <div class="step"><div class="step-num">3</div><div class="step-body"><h3>Day 3 · 升级</h3><p>第 5–6 章：画帧格式、状态机；算一遍 300 KB 固件的传输时间。</p></div></div>
          <div class="step"><div class="step-num">4</div><div class="step-body"><h3>Day 4 · 实战</h3><p>第 7 章 + 复习题：OpenOCD 命令、故障表、20 题限时完成。</p></div></div>
        </div>
      </section>

      <div class="note-box reveal">
        <p><strong>资料说明：</strong>本课程没有官方 PPT、真题或教师答案；章节结构来自本仓库代码、STM32F407 数据手册与 RM0090。所有习题为模型生成，计算题已在 <a href="accuracy-check.html">准确性检查</a> 中独立复算，仍建议人工抽查后再用于正式复习。</p>
      </div>
"""
    page = dict(
        key="index", out="index.html", title="复习总览",
        eyebrow="期末复习 · 总纲", subtitle="STM32F407 Bootloader",
        stars=0, tags=[], desc="STM32F407 Bootloader 期末复习总览。",
    )
    return page_shell(page, body, [], None, PAGES[0])


def build_sitemap() -> str:
    items = "".join(
        f'<li><a href="{p["out"]}">{esc(p["title"])}</a><span>{esc(p["desc"])}</span></li>'
        for p in CONTENT_PAGES
    )
    body = f"""
      <section class="reveal">
        <h2 id="pages" class="section-title">全部页面</h2>
        <ul class="sitemap-list">
          <li><a href="index.html">复习总览</a><span>课程目标、星级、冲刺路线</span></li>
          {items}
        </ul>
      </section>
      <section class="reveal reveal-d1">
        <h2 class="section-title">主要锚点</h2>
        <div class="tbl-wrap">
          <table>
            <thead><tr><th>页面</th><th>常用锚点</th></tr></thead>
            <tbody>
              <tr><td>第 1 章</td><td><a href="ch01.html#s11">1.1 复位序列</a> · <a href="ch01.html#s14">1.4 VTOR</a></td></tr>
              <tr><td>第 2 章</td><td><a href="ch02.html#s22">2.2 扇区表</a> · <a href="ch02.html#s24">2.4 分区设计</a></td></tr>
              <tr><td>第 3 章</td><td><a href="ch03.html#s31">3.1 合法性检查</a> · <a href="ch03.html#s32">3.2 跳转步骤</a></td></tr>
              <tr><td>第 4 章</td><td><a href="ch04.html#s42">4.2 VTOR 设置时机</a></td></tr>
              <tr><td>第 5 章</td><td><a href="ch05.html#s52">5.2 帧格式</a> · <a href="ch05.html#s54">5.4 Flash 擦写</a></td></tr>
              <tr><td>第 6 章</td><td><a href="ch06.html#s62">6.2 CRC</a> · <a href="ch06.html#s63">6.3 A/B 双槽</a></td></tr>
            </tbody>
          </table>
        </div>
      </section>
"""
    page = dict(
        key="sitemap", out="sitemap.html", title="站点地图",
        eyebrow="导航", subtitle="全部章节、习题与复核页面",
        stars=0, tags=[], desc="复习站点地图。",
    )
    return page_shell(page, body, [], ACCURACY, None)


# ---------------------------------------------------------------------------
# Build
# ---------------------------------------------------------------------------

def read_src(name: str) -> str:
    path = SRC / name
    if not path.exists():
        raise SystemExit(f"missing source: {path}")
    return path.read_text(encoding="utf-8")


def build() -> None:
    OUT.mkdir(parents=True, exist_ok=True)

    seq: list[dict] = [dict(key="index", out="index.html", title="复习总览")] + CONTENT_PAGES
    for idx, page in enumerate(CONTENT_PAGES):
        md = read_src(page["src"])
        body, toc = md_to_html(md, page.get("num", 1))
        prev = dict(key="index", out="index.html", title="复习总览") if idx == 0 else CONTENT_PAGES[idx - 1]
        nxt = CONTENT_PAGES[idx + 1] if idx + 1 < len(CONTENT_PAGES) else dict(key="sitemap", out="sitemap.html", title="站点地图")
        (OUT / page["out"]).write_text(page_shell(page, body, toc, prev, nxt), encoding="utf-8")

    (OUT / "index.html").write_text(build_index(), encoding="utf-8")
    (OUT / "sitemap.html").write_text(build_sitemap(), encoding="utf-8")

    print(f"built {len(CONTENT_PAGES) + 2} pages in {OUT}")
    for page in seq:
        print("  -", page["out"])


if __name__ == "__main__":
    build()