# os-bot

**我们是冠军🏆**

2026「AI原点杯」全国高校机器人网球抓取大赛。小车基于 SG2002 和 StarryOS，使用 Rust 编写的 AKARS 完成找球、抓取、回桶和投放。

## 从哪里开始

| 目录 | 内容 |
| --- | --- |
| [akars](akars/) | [控制逻辑](akars/src/robot.rs)、[规划与地图](akars/src/world_map.rs)、[参数](akars/profiles/)、[模型](akars/models/)和[实车标定](akars/calibration/README.md) |
| [kernel](kernel/BUILD.md) | 板端和 QEMU 内核的构建入口、补丁、驱动验证与[相机实验](kernel/README.md) |
| [race](race/README.md) | P2-race、P3-race 的构建、写卡、读回和恢复工具 |
| [tools](tools/README.md) | Windows 双击入口，涵盖读写卡、网线调试、按版本上传和标定 |
| [card-tools](card-tools/) | 共用卡工具、原厂启动文件和有线服务依赖 |
| [docs](docs/) | [实机测试](docs/实机测试说明.md)、[有线调试](docs/有线调试说明.md)、[刷卡](docs/刷卡说明.md)、[迭代记录](docs/iterations/)和[历史方案](docs/history/) |

有线版上电待机。P0 至 P3 的配置依次为 [06](akars/profiles/06-p0.toml)、[07](akars/profiles/07-p1.toml)、[08](akars/profiles/08-p2.toml)、[09](akars/profiles/09-p3.toml)。双红桶十球比赛使用 [P2 或 P3](race/README.md)。**比赛版插卡上电后会自动启动车轮和机械臂。**

## 本地检查

在仓库根目录用 Linux 或 WSL Ubuntu 执行。主机检查不需要卡或小车。

```bash
git submodule update --init --recursive
(cd akars && cargo +stable test --locked --tests -- --test-threads=1)
(cd akars/models && sha256sum -c SHA256SUMS)
python3 -IB akars/scripts/check_p01.py
python3 -IB -m unittest discover -s kernel/verify -p 'test_ab.py'
```

地图与相机工具测试还需要 Python 3.11 或更新版本、NumPy 和 OpenCV。安装好依赖后运行 `python3 -B -m unittest discover -s akars/tests -p 'test_*.py'`。

## 重建与本地数据

仓库保留源代码、模型、标定样本和必要的板级输入。编译目录、内核镜像、卡分区和发布包都由本机生成。首次重建请先看[内核构建说明](kernel/BUILD.md)和[比赛版说明](race/README.md)。

- 比赛打包和有线整分区重建需要原车 100 MiB 离线根分区。用 WSL 环境变量 `AKA00_ROOTFS` 指向已有文件，或放到 `card-tools/local/aka00-rootfs.img`。脚本会核对固定摘要，普通读卡快照可能与此基线不同。
- 应用输出在 `akars/target/`，有线内核在 `kernel/out/`，比赛版在 `race/build/`、`race/release/` 和 `race/release-p3/`。工具链、SDK 子模块和 WSL 用户目录下的缓存独立管理。
- 本机卡快照和日志在 `card-tools/local/`，比赛读回在 `race/readback/`，实测数据在 `akars/calibration/`。备份路径由 [backup-dir.example.txt](card-tools/backup-dir.example.txt) 对应的本地配置指定。卡备份可能包含主机密钥，请勿提交。
- 历史方案沿用测试时的命令、路径和摘要。复现当前版本请使用上表中的入口。
