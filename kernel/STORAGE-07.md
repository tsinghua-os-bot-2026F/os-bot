# AKA-00 存储修复与复测记录

2026-12-13，北京时间。本文记录 07 版的历史故障、测试与摘要。当前离线内核已合入相应修复，并保留后续的 SD 和 ext4 改动。部署和取回日志见[刷卡说明](../docs/刷卡说明.md)。

## 三轮新增损坏发生在写卡回读之后

以下备份路径以 `E:\OSBACKUP\card-backups` 为起点。每轮取写入时的 `ready.img` 和下一次读回的 `before.img` 配对。核对当次 `Write.log` 末尾的 SHA-256 与 `VERIFIED`，另在临时文件中提取偏移 61 MiB 的 100 MiB 根分区。三份写前分区均通过 `e2fsck -fn`。读回分区有 `needs_recovery` 时只在副本上回放日志，随后做完整检查。

- 12 月 12 日 21:35:37 写入回读 `20261212-213411-697`，摘要前缀 `B7D4B34E`。`20261212-215802-405` 读回发现 inode 65、97 异常。
- 22:29:44 写入回读 `20261212-215802-405`，摘要前缀 `DC0979F7`。`20261212-230534-728` 和 `20261212-232549-880` 两次读回均为 `E4974CB0…`，inode 65、67、145 异常。回放日志后仍然存在。`/root/akars.toml` 对应 inode 65，元数据校验失败即可使按路径导出失败。
- 23:53:08 写入回读 `20261212-232549-880`，摘要前缀 `2545681F`。12 月 13 日 00:14:06 的 `20261213-001351-603` 读回为 `F1FE2E97…`。根 inode 2 丢失目录类型，2、53、417 校验失败，428 被列入孤儿链异常。详见该目录的 `ext4-check.log`。

前两轮前 61 MiB 完全一致。第三轮分区表与启动内核一致，FAT 目录项有少量日期字节变化。第二轮根分区块 50 的 `[128,192)` 与块 17408 同偏移的启动日志正文相同。日志块 22 的 `[128,192)` 则与主块 46 的 `[120,184)` 一致。第三轮受损 inode 可见按 64 字节对齐的清零。页内局部混入其他数据，与缓存行残留、页属性切换和缓冲复用风险相符。仅靠镜像不能还原具体一条出错的指令。

写入内容经过回读核验，新增异常在上车运行后出现。内核存储路径是首要排查对象。下文的队列、日志格式和完成判定缺陷均能独立构造测试。缓存污染的物理触发条件还需实车验证。供电、掉电时刻、介质和读卡器仍需通过对照实验排除。另有旧镜像已经携带且校验和有效的异常，复用旧根分区时也会带入。

## 修复范围

1. `ax-cpu`、`ax-mm`、`axruntime`、`ax-dma`、`axklib` 统一缓存属性切换。C906 逐 64 字节执行 `th.dcache.civa`，使用 `th.sync.s` 和 `fence iorw, iorw` 排序，更新页表并刷新 TLB，再按范围失效并同步。释放之前恢复可缓存映射。恢复失败时阻止页回到分配器，代价是该次异常路径会保留内存。
2. `rdif-block` 与 `sdmmc-protocol` 区分 PIO 和 DMA。`ax-fs-ng` 的 SD PIO 使用普通可缓存缓冲，保持到请求完成，无需每个块修改页表。DMA 设备保留原有地址和生命周期要求。BSP 的 USB、JPU 采用范围缓存维护，DWC2 EP0 补齐接收前的准备和长度检查。
3. `rsext4` 批量读叠加 `commit_queue` 中每个块的最新版本，防止回写同块第二个 inode 时丢失第一个。自动提交沿真实 journal 物理映射运行。本机日志分布在块 20–29、31–45、1647–2645，连续递增会误触块 30 的 inode 位图。提交错误向调用者返回。
4. JBD2 按本机 `0x12` 特性写 16 字节 `CSUM_V3 | 64BIT` 标签和 CRC32C，保留旧格式分支，处理魔数转义并消除逐块整页复制。落盘阶段设置刷写边界。回放先验证校验和、目标和完整事务，再写主块。损坏的日志头触发拒绝挂载。可写挂载在正常同步和回放后仍保留 `needs_recovery`，直至成功卸载。
5. `sdhci-host` 的 FIFO 写入等待 `XFER_COMPLETE` 且 `DAT_INHIBIT` 解除，保留先到的完成事件，优先处理同批 CRC 等错误。复位后清除旧状态。多块已有 Auto CMD12，移除重复的正常结束命令。
6. ext4 根分区默认 `noatime`。只读关闭不再顺带修改 atime、ctime 或触发整盘同步。保留显式时间设置、写入后的时间更新和应用主动 `sync`。

## 根分区与恢复边界

`verify/repair_aka00_snapshot.py` 用 SHA-256 限定两个已知源快照与原厂根分区，只生成新文件。原厂参照取自 `akars/target/round2/original/chenlongos-0.1.0.img`，分区摘要 `85bc9f79b07c92f4f1e801140a788635c4c0dc7e0d5947f8b2f4aa7680720d66`。脚本校验 UUID、布局和数据。它仅适用于这两份历史快照，不应用于后来运行过的卡。

- 通过链接内容或数据区比对后，恢复 inode 13、48、77、80、93、97、113、120、369。`wpa_supplicant` 数据块与原厂相同，末尾 2432 字节为零，恢复原长度 595584 字节。
- 对 `lost+found/#91` 与空设备标记 inode 385，仅清理受污染的元数据字段并重新计算校验和。保留现有文件数据和位置。这两条的部分历史字段无法从原卡复原。
- 比较修复前后分区，差异限于上述 11 个 inode 记录。两个输出分别检查所有已分配的非保留 inode，运行 `e2fsck -fn`。常规检查可能漏掉已被重新计算过校验和的错误字段。
- `07` 镜像及其启动脚本只用于复查本次存储修复。新系统使用独立的离线待机入口。

`card-backups/20261213-011841-097` 中的 `before.img` 与 `Read.log` 复制自 `20261213-001351-603`。`previous-local` 保存替换前的本地文件。`before-inode-repair.img` 是离线对照样本。未改动历史写入记录。备份含 旧设备私钥，请限制访问。

## 历史版本校验摘要

```text
F1FE2E9787DE3D09F24753BA27551F77FFB276D1C99794CF203C54780FF9D355  07/before.img
776F07DBCB08DCE8ACE109CE2A59E02EAFD80C899F7198A0CA1CE8F7E488D32A  07/ready.img
dc71cee690e083b0aa1e3b676d4e789d9ef03fe43c574fd3f786926f84239425  07 中的 ext4 分区
b6e8ec966f26542c901abd7e0a0dccde3d06b85dd6a3e6c51a77b5620f50bd83  本地 aka00-rootfs.img
cf568a00dd7b6e8877daba1e6a32b96b6e4de9d1500bc4c3d9ff5869c3682920  starryos.uimg
d0876eb70bfeb8c36d7cdf62e63eb3a3ea2deda4673f7fd39fa1ce540b2319a4  FIT 内核载荷
c3749b3c8cad3682f2065889b7822a1f0ac08d92ada17b7f3a9cf5e8b5a7ebca  /root/akars
bf0bcd243d452cc28d63a7c7386604274e70f8e57e900f5ced2073c9d55682d3  /root/akars.toml
72d72d2586756f722a69a9e5cecc1586507153acb1c57f906c937328ae418d0d  /root/yolov8n_tennis_v4.cvimodel
```

## 已运行的检查

历史记录归档于 `E:\OSBACKUP\card-backups\20261213-144055-984\history\wifi-storage\verification`。当前版检查见 `out/phase0/verification`、`out/phase0/fit.txt` 和 `out/phase0/storage.txt`。

- `suite3.log` 中 7 个包共 433 项通过，零失败。6 项默认跳过，含另行执行的 2 项镜像测试、2 项性能剖析和 2 个文档示例。`plain.log` 还验证了未开启 ext4 的 `ax-fs-ng`。Clippy 的主机、RISC-V 目标及 BSP 检查均完成，已有警告见 `lint-*.log`。
- `powercut-verified.log` 与 `powercut-local.log` 分别在修复后的 `07` 和本地根分区上通过两项镜像测试。一笔 8 次底层写入的事务设置 0 至 8 共 9 个中断边界。Linux 和 `rsext4` 均在提交前恢复旧值，提交后恢复新值，并检查同块的两个 inode。该测试模拟整次块写入之间的中断，无法覆盖物理扇区撕裂。
- `qemu-verified.log` 与 `boot-*.log` 使用相同存储源码构建的 RISC-V 内核，QEMU `virt`、`thead-c906`、VirtIO 块设备。只在临时根分区替换启动入口，三次启动共执行 96 轮配置复制、重命名、追加和同步，每轮启动完成 32 次后终止虚拟机。每次从副本回放并完整检查，配置内容和三项时间均未变化。该环境没有实车控制器、真实 D-Cache、摄像头和无线芯片。
- `stock-verified.log` 另用 `07` 根分区的原样副本启动，保留原有待机脚本。串口运行 `sh /etc/init.d/chenlongos-akars status` 得到 `akars stopped`。执行 `sync` 后终止虚拟机，回放并通过完整检查。网络诊断日志有新增采样，程序、配置、启动脚本和模型与启动前逐字节一致。虚拟机未启用联网，此项只验证待机与日志落盘。
- `overlay-verified.log` 确认两个仓库的存储补丁均能应用在四组相机基线上，存储源码与 SG2002 构建目录逐文件一致。`verify/check_storage.py` 比较最终 FIT 和 ELF 的 `.text` 并检查指令，找到 `civa`、`sync.s` 和屏障，未发现全局 `ciall`。指令存在只能证明已编入镜像。
- `roundtrip-verified.log` 在隔离目录运行实际 `stage.py` 逻辑。损坏输入在缺少可信参照时停止，`07` 正常提取。无修改重新打包与原 161 MiB 摘要完全一致。临时修改 TOML 后重打包，配置回读、`fsck.fat -n` 与 `e2fsck -fn` 均通过。Windows `-CheckOnly` 校验了读卡器选择和本地文件，实卡内容复核仅在确认写入后执行。

## 复现核心检查

构建要求见 [BUILD.md](BUILD.md)。`phase0` 为原 `workstream-c/` 目录下的历史 07 构建目标；当前板端内核统一使用 `kernel/build.sh`（已包含上述存储补丁）。重新生成 FIT 会改变时间戳。

主机测试在独立 Linux `tgoskits` 目录中运行，使用固定提交、对应的 `phase0` 与 `storage` 补丁，同级放置 BSP。`RSEXT4_TEST_IMAGE` 指向已提取并确认摘要的 100 MiB 根分区普通文件。`VERIFY_DIR` 指向本仓库 `kernel/verify` 的绝对路径。`cargo starry defconfig` 会修改当前构建配置，QEMU 与板端请使用独立目录。

```bash
export PATH="$HOME/.cargo/bin:/usr/sbin:$PATH"
cargo test --offline --locked -p rsext4 -p ax-fs-ng -p sdmmc-protocol -p rdif-block -p sdhci-host -p cv181x-sdhci -p ax-driver --features ax-fs-ng/ext4,sdmmc-protocol/rdif,sdmmc-protocol/sdio,ax-driver/cvsd --no-fail-fast -- --test-threads=1
cargo test --offline --locked -p ax-fs-ng --lib -- --test-threads=1
cargo test --offline --locked -p rsext4 --test linux_image_repro -- --ignored --nocapture --test-threads=1
cargo starry defconfig qemu-riscv64
cargo starry build
python3 -IB "$VERIFY_DIR/storage_qemu.py" target/riscv64gc-unknown-linux-musl/release/starryos.bin "$RSEXT4_TEST_IMAGE" ./guest-check
```

## 实车验收

首次待机后读回，先核对 当前内核摘要、配置和日志，再对备份副本回放并完整检查。单次通过后可延长待机，随后在架空和可安全断电的条件下单独加入相机负载，每次保留前后镜像。若任一次新增损坏，记录供电、关机方式、运行时间和首次出错的块，停止重复刷卡。用另一张可靠卡及稳定供电逐项做对照，区分介质和控制器问题。现阶段没有实车速度、抓球准确率或掉电可靠性结论。
