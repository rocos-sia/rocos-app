---
name: rocos-doc-maintenance
description: 整理 ROCOS-App 文档、迁移或归档设计及试验记录、更新文档导航、排查断链及审查多套 AI 协作规则时使用。普通代码阅读无需触发。
---

# ROCOS-App 文档维护

1. 查看 [共用规则](../../../AGENTS.md)、[文档导航](../../../docs/README.md) 和当前差异。用 `git grep -n -F -- '旧路径'`、文件名及 `git log --follow -- 路径` 查找引用和历史，连同源码注释、配置说明、示例、技能和图片一起核对。
2. 入口说明按实际实现、构建目标和配置校正。涉及接口契约先按 [API 技能](../rocos-api-maintenance/SKILL.md) 核对 Apifox。规则集中写到根 AGENTS.md，其他工具只保留入口、必要边界和特有要求。
3. 区分计划、已实施设计和验证记录。合并前比较独有内容，保留原结论、失败记录、日期、单位、工况及未验证项。失效方案归档并链接后继资料。未经确认不要删原件。
4. 按 [维护约定](../../../docs/README.md#maintenance) 更新索引、相对链接、锚点和引用。外部仓库或未入库的构建产物注明来源与路径，不创建假链接。迁移时核对旧路径的使用者，必要时保留稳定入口。
5. 从仓库根运行 `python3 scripts/check_docs.py` 和 `git diff --check`。逐项复核移动前后的引用及试验数据，报告尚未核实的来源。需要提交时按 [版本技能](../rocos-version-maintenance/SKILL.md) 检查暂存区和版本，单纯编辑不升版。
