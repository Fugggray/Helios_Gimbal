# 会话记录

本目录保存开发过程中与 AI 助手的完整协作记录，用于留存调试思路与决策过程。

## 文件

| 文件 | 说明 |
|---|---|
| `transcript.md` | 导出的对话全文（提问 / 回复 / 思考过程 / 工具调用） |
| `export.js` | 导出脚本，可重新生成 `transcript.md` |

## 为什么提交 Markdown 而不是原始数据

原始会话是 **zstd 多帧压缩的 JSONL**（`session.v4.jsonl.zstd`，约 8.6 MB），

- 二进制文件：git 无法 diff、无法阅读
- 每次会话追加都会产生新帧，直接入库会让仓库迅速膨胀
- 图片/附件等二进制内容也会被困在历史里

所以把它们**导出成纯文本 Markdown** 后提交，原始数据留在本地：

```
~/.dsh/sessions/--<工作目录转义>--/session-<id>/session.v4.jsonl.zstd
```

## 重新导出

```bash
node export.js <session.v4.jsonl.zstd> transcript.md
```

脚本做的事：

1. 会话文件是**一串独立的 zstd 帧**（每帧对应一次追加写），
   不能用一次 `zstdDecompressSync` 解完 —— 要按魔数 `28 B5 2F FD` 切开逐帧解压
2. 把解压后的 JSONL 按 `user/message` / `assistant/message` 提取文本
3. `reasoning` 段用 `<details>` 折叠，工具调用只保留名字和关键参数
4. 输出带时间范围的 Markdown

## 建议的 .gitignore

如果不想让仓库带上这份大文件，可以只保留统计信息和结论：

```gitignore
# 原始会话数据（二进制压缩，不适合入库）
*.jsonl.zstd
```

当前选择**保留 `transcript.md`**，因为它是纯文本，能 diff、能搜索，
而且能证明调试过程中的每个判断都有依据。
