/* ============================================================================
 *  把 DeepSeek Harness 的会话记录（zstd 多帧 JSONL）导出成可读的 Markdown
 *
 *  用法：
 *    node export.js <session.v4.jsonl.zstd> <输出.md>
 *
 *  说明：会话文件是一串独立的 zstd 帧（每次追加写一帧），
 *        所以不能一次解压，要按魔数 28 B5 2F FD 切开逐帧解。
 * ========================================================================== */
const fs = require('fs');
const path = require('path');
const z = require('zlib');

const src = process.argv[2];
const outMd = process.argv[3];

if (!src || !outMd) {
  console.error('用法: node export.js <session.v4.jsonl.zstd> <输出.md>');
  process.exit(1);
}

/* ---------------- 1. 逐帧解压 ---------------- */
const buf = fs.readFileSync(src);
const magic = Buffer.from([0x28, 0xb5, 0x2f, 0xfd]);

const offs = [];
for (let i = 0; i < buf.length - 4; i++) {
  if (buf.compare(magic, 0, 4, i, i + 4) === 0) offs.push(i);
}

const parts = [];
let okFrames = 0;
for (let i = 0; i < offs.length; i++) {
  const end = i + 1 < offs.length ? offs[i + 1] : buf.length;
  try {
    parts.push(z.zstdDecompressSync(buf.subarray(offs[i], end)));
    okFrames++;
  } catch (e) {
    /* 跳过损坏帧 */
  }
}

const recs = [];
for (const ln of Buffer.concat(parts).toString('utf8').split('\n')) {
  if (!ln.trim()) continue;
  try {
    recs.push(JSON.parse(ln));
  } catch (e) {}
}

/* ---------------- 2. 提取对话 ---------------- */

/* 从 content 数组里取出纯文本；reasoning 单独标记，工具调用只留名字 */
function extractParts(content) {
  const out = [];
  if (typeof content === 'string') return [{ t: 'text', v: content }];
  if (!Array.isArray(content)) return out;

  for (const p of content) {
    if (!p || typeof p !== 'object') continue;

    if (p.type === 'text' && typeof p.text === 'string') {
      out.push({ t: 'text', v: p.text });
    } else if (p.type === 'reasoning' && typeof p.text === 'string') {
      out.push({ t: 'reasoning', v: p.text });
    } else if (p.type === 'tool-call' && p.name) {
      let arg = '';
      try {
        const a = JSON.parse(p.arguments || '{}');
        arg = a.path || a.file_path || a.command || a.query || a.url || a.pattern || '';
      } catch (e) {}
      out.push({ t: 'tool', v: arg ? `${p.name} ${String(arg).slice(0, 80)}` : p.name });
    }
  }
  return out;
}

const items = [];

for (const r of recs) {
  const ty = r.type;
  const d = r.data || {};

  if (ty === 'user/message') {
    const parts = extractParts(d.content || d.message?.content);
    const txt = parts.filter((p) => p.t === 'text').map((p) => p.v).join('\n').trim();
    if (txt) items.push({ kind: 'user', text: txt, time: r.time });
  } else if (ty === 'assistant/message') {
    const parts = extractParts(d.message?.content || d.content);
    const txt = parts.filter((p) => p.t === 'text').map((p) => p.v).join('\n').trim();
    const rsn = parts.filter((p) => p.t === 'reasoning').map((p) => p.v).join('\n').trim();
    const tls = parts.filter((p) => p.t === 'tool').map((p) => p.v);
    if (txt || rsn || tls.length) items.push({ kind: 'assistant', text: txt, reasoning: rsn, tools: tls, time: r.time });
  }
}

/* ---------------- 3. 输出 ---------------- */
const session = recs.find((r) => r.type === 'session') || {};

const t0 = items.length ? items[0].time : session.time;
const t1 = items.length ? items[items.length - 1].time : session.time;
const fmt = (ms) => (ms ? new Date(ms).toLocaleString('zh-CN', { hour12: false }) : '-');

const L = [];
L.push('# AI 协作开发会话记录');
L.push('');
L.push('> 本文档由 DeepSeek Harness 会话记录自动导出，用于保留开发过程的完整推理链。');
L.push('> 原始数据为二进制压缩格式，不适合直接入库，因此转为 Markdown 后提交。');
L.push('');
L.push('| 项目 | 值 |');
L.push('|---|---|');
L.push(`| 会话 ID | \`${session.id || '-'}\` |`);
L.push(`| 工作目录 | \`${session.cwd || '-'}\` |`);
L.push(`| 时间范围 | ${fmt(t0)} ~ ${fmt(t1)} |`);
L.push(`| 记录总条数 | ${recs.length} |`);
L.push(`| 对话轮次 | ${items.filter((i) => i.kind === 'user').length} 次提问 |`);
L.push(`| 压缩帧数 | ${offs.length}（成功解压 ${okFrames}） |`);
L.push('');
L.push('---');
L.push('');

let n = 0;
for (const it of items) {
  if (it.kind === 'user') {
    n++;
    L.push(`## [${n}] 我`);
    L.push('');
    L.push(`*${fmt(it.time)}*`);
    L.push('');
    L.push(it.text.replace(/\r/g, ''));
    L.push('');
  } else {
    if (it.reasoning) {
      L.push('<details><summary>思考过程</summary>');
      L.push('');
      L.push(it.reasoning.replace(/\r/g, ''));
      L.push('');
      L.push('</details>');
      L.push('');
    }
    for (const tl of it.tools || []) {
      L.push(`> 🔧 \`${tl}\``);
      L.push('');
    }
    if (it.text) {
      L.push(it.text.replace(/\r/g, ''));
      L.push('');
    }
  }
}

L.push('---');
L.push('');
L.push('*原始会话数据：`~/.dsh/sessions/` 下的 `session.v4.jsonl.zstd`（zstd 多帧压缩 JSONL）。*');
L.push('*重新导出：`node export.js <session.v4.jsonl.zstd> transcript.md`*');

fs.mkdirSync(path.dirname(outMd), { recursive: true });
fs.writeFileSync(outMd, L.join('\n'), 'utf8');

/* ---------------- 4. 统计 ---------------- */
const uCount = items.filter((i) => i.kind === 'user').length;
const aCount = items.filter((i) => i.kind === 'assistant').length;
const tCount = items.reduce((s, i) => s + (i.tools ? i.tools.length : 0), 0);

console.log(`帧数 ${offs.length}（成功 ${okFrames}）  记录 ${recs.length}`);
console.log(`提问 ${uCount}  回复 ${aCount}  工具调用 ${tCount}`);
console.log(`输出 ${outMd}  ${(fs.statSync(outMd).size / 1024).toFixed(1)} KB`);
