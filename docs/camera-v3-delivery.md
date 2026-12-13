# os-bot 相机内核 v3 本地交付说明

2026-12-12 · AKA-00 / SG2002 · StarryOS

**本文记录初版 v3 离线交付包。** 收到整包后请解压到单独目录。当前仓库请从[内核指南](../kernel/README.md)和[实车记录](../kernel/camera-board-test/README.md)开始。板端测试人员只需对应版本的整卡镜像和备用 TF 卡。维护者可选择 Git 补丁或 Git bundle 中的一种，将变更导入已有的 `os-bot` 仓库。

## 交付清单

| 文件 | 用途 |
|---|---|
| `os-bot-camera-v3.patch` | 邮件格式的 Git 补丁序列，含内核源码变更、实车记录、测试工具和交接文档，用 `git am` 导入 |
| `os-bot-camera-v3.bundle` | 同一批提交的离线增量包，保留原提交 ID，依赖下方列出的基点 |
| `kernel/README.md` | 上游版本、补丁、编译依赖、镜像生成、主机和 QEMU 测试入口 |
| `kernel/camera-board-test/README.md` | 实车数据口径、异常分析与下一次测试方案 |
| `kernel/camera-board-test/results/` | v1、三轮 v2 的 28 个原始文件，以及汇总、失败、JPU 超时三张 CSV |
| `kernel/camera-board-test/chenlongos-camera-autotest-v3.img` | 本轮首选，164 MiB 自动取帧测试整卡镜像 |
| `kernel/camera-board-test/chenlongos-camera-autotest-v2.img` | 对照测试及回退用的 v2 基线整卡镜像 |
| `kernel/sg2002-camera-builds/starryos-sd-export-jpu-v3.uimg` | v3 测试镜像中使用的内核，支持 BOOT 日志导出 |
| `kernel/sg2002-camera-builds/starryos-jpu-v3.uimg` | v3 独立内核，保留统计功能，用于后续系统集成 |
| `SHA256SUMS` | 当前交付目录中各文件的 SHA-256，解压后可离线校验 |

工作区的 `delivery/` 里提供整包 `os-bot-camera-v3.zip` 和可单独发送的补丁、bundle 及说明。整包内的 `kernel/` 可直接查看。Git 只追踪代码、文本记录和校验值，镜像由整包单独提供。包中没有整套外部编译器、展开的上游工程或竞赛应用历史。仅拿到补丁时可按内核指南重新构建。

## 导入到已有 os-bot 仓库

原始基点为 `269db2680b8c01856c727c8aaf4f24ca6b6d2edf`。先确认当前工作区干净，且本地含有该提交。下列示例在已有仓库根目录执行，交付文件放在相邻的 `delivery/` 目录。请按实际位置替换路径。**同一份变更只需导入一次。**

```bash
git status --short
git cat-file -t 269db2680b8c01856c727c8aaf4f24ca6b6d2edf
```

### 方式一　用 bundle 保留原提交

```bash
git bundle verify ../delivery/os-bot-camera-v3.bundle
git fetch ../delivery/os-bot-camera-v3.bundle refs/heads/main:refs/heads/import/camera-v3
git log --oneline 269db26..import/camera-v3
git diff --stat 269db26..import/camera-v3
```

核对后，若本地 `main` 仍处于上述基点，可以执行以下快进合并。若其他人已更新 `main`，保留导入分支并审核新增差异，避免覆盖他人的改动。

```bash
git switch main
git merge --ff-only import/camera-v3
```

### 方式二　用邮件补丁重放提交

```bash
git switch -c import/camera-patch 269db2680b8c01856c727c8aaf4f24ca6b6d2edf
git am --keep-cr ../delivery/os-bot-camera-v3.patch
git diff --check 269db26..HEAD
git diff --stat 269db26..HEAD
```

`git am` 会重建提交，提交 ID 可能改变。发生冲突时可用 `git am --show-current-patch=diff` 检查当前补丁。若需放弃本次导入，使用 `git am --abort`。审核通过且本地 `main` 仍在原基点时，可切回 `main` 后执行 `git merge --ff-only import/camera-patch`。

## 校验与实车

在完整解压目录运行 `sha256sum -c SHA256SUMS` 即可校验整包内容。Windows 下可用以下命令单独核验 v3 镜像。

```powershell
Get-FileHash -Algorithm SHA256 .\kernel\camera-board-test\chenlongos-camera-autotest-v3.img
```

本轮 v3 整卡镜像 SHA-256 为 `ec093fa73351175d4477c739b42e2ebba39da65fc805a8710cbf75e866a82295`。

使用备用 TF 卡整卡写入 `.img`，写入会覆盖目标卡。断电插卡后开机，自动测试完成后再断电取卡。无法判断关机状态时，通电满 5 分钟再取卡。Windows 打开 BOOT 中最新的 `RUNxxxx`，检查 `variant=jpu-v3` 和 `csv_rows=1024`。按[板端测试说明](../kernel/camera-board-test/README.md)导入结果并记录异常。

v3 尚未获得实车成绩。测试卡开机后自动执行取帧，比赛运行请换回比赛卡。手工替换 `.uimg` 不会同时安装测试脚本和版本标记。此次交付仅在本地完成，未发布到远端。
