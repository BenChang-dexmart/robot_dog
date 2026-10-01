# Source of this skill (knowledge-only copy)

- Upstream: https://github.com/TheQtCompanyRnD/agent-skills (official Qt Company AI skills), path `skills/qt-ui-design/`
- Pinned commit: `4b3374472ebdaddb1585e6667441baf7028076ee` (2026-09-29, "Bump plugin version to 1.7.1"); skill version 1.1
- License: `LicenseRef-Qt-Commercial OR BSD-3-Clause` (copy of `LICENSE.txt` kept next to `SKILL.md`)
- Copied 2026-10-01 by Claude at the operator's request. Only `SKILL.md` and `LICENSE.txt`; no scripts, hooks, MCP server or Figma tooling from the upstream repo were installed.
- Review before install: `SKILL.md` (25612 bytes) read in full; no commands, network calls, file reads outside the project, or instructions aimed at the agent's own configuration. Byte-identical to upstream (SHA-256 `874112098bd3498219217019fc8cf148f3e5491e076767982ae9735a55e43dd1`).
- Scope here: framework-agnostic UX rules (7-item intake, typography scale, semantic colour tokens, motion budgets, WCAG 2.2, audit mode). The embedded/MCU section and the QML snippets are not used by this project (PySide6 Widgets; QtQuick is not installed on this machine, see `docs/design/ui_inputs.md`).
- Update: re-clone upstream, read the diff in full, copy the new `SKILL.md`, update this file. Never auto-update.
