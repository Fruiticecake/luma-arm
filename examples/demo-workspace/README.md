# Luma-Arm Stage Demo Workspace

This is a **sanitized, open-source demo workspace** bundled with `luma-arm` V4.0 for:

- Safe screen-sharing and live stage demos (`--profile stage-demo`) with zero personal data leakage.
- Instant evaluation of `MarkdownMemoryEngine` (L1 hot board extraction + L2 keyword retrieval) and `@oxgeneral/orch` manual review workflows.

## Directory Layout

- `00_工作台/当前看板.md` — Active sprint board (kept `<= 5 KB`, injected into the foreground voice session as L1 hot memory).
- `01_原则与约定/协作原则.md` — Engineering partner persona and safety rules.
- `02_排障台账/dev-issues.md` — Hardware/audio/firmware issue tracker.
- `03_会议与复盘/2026-12-30_舞台联调复盘.md` — Sample retrospective note searchable via `read_workspace_note`.
