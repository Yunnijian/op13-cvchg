# 欧加系（一加 / OPPO / 真我）多协议恒压充电控制模块 `cvchg`

适用设备：支持搭载 `oplus_chg_v2` + `/proc/oplus-votable` 的欧加系高通（骁龙 8 Gen3-8 Elite Extreme Gen 6）与联发科（天玑 9300–9600）机型（ColorOS / OxygenOS / realme UI，KernelSU & Magisk）。当前版本 `v2.4.1`（`versionCode=151`）已内置 59 款机型的 DTBO 标定 Profile 和 云端 5 世代 KMI 自动编译的内核负载模块。

模块不刷分区、不改 `dtbo`、不修改原厂 `oplus_chg_v2.ko` 镜像文件，因此支持**伪回锁**和**越狱模式临时ROOT**设备。模块通过 **用户态 `/proc/oplus-votable` 恒压、闭环温控控制器 和 运行期可逆内核辅助模块 `cvchg.ko`（`ko_abi=7`）**，实现了 **UFCS（`15`）、SVOOC（`14`，AP 机型 100 mA 步进去阶梯恒压 / 高通 ADSP 机型 锚定最高功率阶梯）与 PPS（`8`）多协议恒压充电加速**；**PD（`6`）与普通 5V DCP（`4`）默认旁路交还原厂**。停用、卸载、开启系统旁路充电（PLC）或触发 `>= 49.5°C` 突破温控上限时无残留交还原厂（电芯过压红线 `FAILSAFE` 锁存除外）。

**Bug反馈**请通过模块诊断页**一键导出诊断包**，优先使用**GitHub Issues**反馈，要求**必须**附带**ZIP诊断包**，尽量用**清晰的语言**描述遇到的问题，次选在原帖评论区留言或私信联系。

> 模块使用、完整 48 项配置说明与操作指南见：[产物/cvchg/README.md](产物/cvchg/README.md)

---

## 目录结构

```text
.
├── .github/workflows/build.yml 云端多 KMI 自动编译矩阵（Rust + 6.6/6.12/6.1/6.18 GKI `.ko`）
├── Cargo.toml                  零外部依赖纯 std Rust 工程清单（GPL-2.0-only）
├── .cargo/config.toml          aarch64-unknown-linux-musl 内置 rust-lld 静态链接配置
├── abi/                        6.1 / 6.18 实机 11 符号 CRC 覆盖表（`*.symvers`）
├── docs/
│   └── multi-device-refactor-spec.md  v2.2 -> v2.3 多机型架构重构设计归档
├── tools/
│   └── gen_symvers.py          从 Android GKI `abi.stg` 自动生成 `Module.symvers`
├── src/                        源码（构建唯一输入）
│   ├── cvchg.c                 内核辅助模块源码（full/ladder/warm/pdo + SVOOC AP/ADSP + 只读 T_FG，`ko_abi=7`）
│   ├── cvchg.symvers           内核导出符号 CRC 表（modpost 强校验）
│   ├── rust/                   Rust 统一主控源码（main/units/device/sys/config/power/netlink/bundle/service/webui/tests + control/{mod,engine,arbiter,proto,thresholds,thermal,pid,sim,replay}）
│   ├── legacy-shell/           v1.24.5 旧版 Shell + charger_wait.c 历史归档（只读留档，不参与打包）
│   └── build.sh                唯一编译、测试与打包入口（支持单机与多 KMI）
├── 产物/
│   └── cvchg/                  KernelSU / Magisk 模块根目录（编译二进制不入库，构建/CI 生成）
│       ├── module.prop         模块元信息（v2.4.1 / versionCode=151）
│       ├── customize.sh        安装权限设置、平台门禁；覆盖升级保留 cvchg.conf 与 logs/ 并自动迁移旧键
│       ├── service.sh          薄包装 -> exec bin/cvchg service
│       ├── post-fs-data.sh     薄包装 -> exec bin/cvchg post-fs-data
│       ├── uninstall.sh        薄包装 -> exec bin/cvchg uninstall
│       ├── cvchg.conf          默认配置文件模板（48 项，全新安装按机型自动标定）
│       ├── README.md           模块侧配置与使用文档
│       ├── bin/
│       │   └── webui.sh        命令行兼容薄包装 -> exec bin/cvchg webui（构建期同目录生成 `cvchg` 与 `ko/<kmi>.ko`）
│       └── webroot/            COUI 液态玻璃风格三页 WebUI（ksu.spawn 真异步 + 策略/能力自适应）
├── 归档/
│   └── lcffix-legacy/lcffix.c  早期 LCF 修复内核模块历史源码归档（不参与当前构建）
└── .gitignore                  忽略 build/、target/、编译二进制（bin/cvchg、*.ko）与打包产物 产物/*.zip 等
```

---

## 构建与打包

唯一构建与打包入口为 [src/build.sh](src/build.sh)：

```bash
./src/build.sh                   # 仅编译 cvchg.c -> 产物/cvchg.ko & 产物/cvchg/bin/cvchg.ko (0644)
./src/build.sh --rust            # 跑 cargo test + clippy 并交叉编译静态 产物/cvchg/bin/cvchg (0755)
./src/build.sh --all --pack      # 编译 Rust 静态主控 + cvchg.ko，通过全套门禁后打包 zip
./src/build.sh --pack-only       # 跳过编译，执行全套门禁后直接打包 产物/cvchg-<version>.zip
```

常用环境变量（按本机环境配置）：

- `KT` / `KB`：编译 `cvchg.ko` 时必填；通过 `KT` 直接指定内核源码/构建树目录（须包含 `Module.symvers`），或通过 `KB` 指定上级目录。
- `LLVM_BIN`：LLVM 工具链目录（默认优先使用 `/usr/lib/llvm-18/bin`）。
- `RUST_TARGET`：Rust 静态交叉编译目标（默认 `aarch64-unknown-linux-musl`，需先执行 `rustup target add aarch64-unknown-linux-musl`，使用内置 `rust-lld` 链接，无需外置交叉 gcc）。
- `PYTHON_ELF`：安装有 `pyelftools` 的 `python3` 路径（默认 `python3`），用于校验 `.ko` ELF 结构。
- `KO_OUT_NAME` / `EXPECTED_TM_SIZE` / `EXPECTED_INIT_OFF` / `EXPECTED_EXIT_OFF`：多 KMI 构建模式变量（由 `.github/workflows/build.yml` 云端矩阵自动注入，产出 `产物/cvchg/bin/ko/<kmi>.ko` 并按世代强校 `this_module` 大小与 `init`/`exit` 偏移）。
- `EXTRA_SYMVERS`：额外符号 CRC 表路径（默认自动匹配 `src/cvchg.symvers`）。
- `ZIP_NAME`：自定义导出 zip 文件名（默认从 `module.prop` 读取 `version`，生成 `产物/cvchg-<version>.zip`）。

### 多机型侦察与云端编译

- **新机型自助侦察（只读脱敏）**：在目标 Root 设备安装模块，打开诊断页-硬件侦察，无需下载 OTA 包即可一次性采集 `uname -r` / KMI 键、1S/2S 拓扑、原厂 `fv_mv`、votable 节点、本机 11 个 GKI 核心符号 CRC 与 `oplus_chg_v2.ko` 16 个 kprobe 符号存在性。
- **GitHub Actions 云端多 KMI 矩阵**：[.github/workflows/build.yml](.github/workflows/build.yml) 自动在云端浅克隆 `OnePlusOSS` / AOSP GKI 内核树并用 [tools/gen_symvers.py](tools/gen_symvers.py) 生成 `Module.symvers`，免去本地存储多套数 GB 大小的内核树，直接组装包含 `6.6-android15-8-4k`、`6.12-android16-6-4k`、`6.12-android16-5-4k`（及实验性 `6.1` / `6.18`）的通用刷机包。

打包门禁强制检查：

1. 校验 `Cargo.toml`、`src/rust/sys.rs` 与 `产物/cvchg/module.prop` 三处版本号一致，且 `src/cvchg.c` `CVCHG_KO_ABI` 与 `src/rust/sys.rs` `EXPECTED_KO_ABI` 一致；
2. `readelf` 校验 `产物/cvchg/bin/cvchg` 为 AArch64 纯静态可执行文件（不含 `PT_INTERP`）；
3. `pyelftools` 校验全部内置 `.ko` 的 `__versions` / `__version_ext_crcs` 节完整（非空、全部 CRC 非零）且 `.gnu.linkonce.this_module` 大小匹配对应 GKI 世代（`6.1=0x440`、`6.6=0x600`、`6.12=0x640`、`6.18=0x680`）；
4. 若存在顶层 `产物/cvchg.ko`，校验其与 `产物/cvchg/bin/cvchg.ko` 字节一致；
5. 对模块内全部 5 个薄包装 `.sh` 脚本执行 `mksh -n`（宿主机无 `mksh` 时回退 `sh -n` 并警告）；若存在 `node`，同时执行 `node -c webroot/app.js`；
6. 打包时排除 `logs` / `logs/*` / `*.bak` / `*.swp`，生成的 `产物/*.zip` 已被 `.gitignore` 忽略。

---

## 核心架构

### 1. 内核辅助（[src/cvchg.c](src/cvchg.c) → `bin/ko/<kmi>.ko`，`ko_abi=7`）

提供 6 套运行期可逆内核机制（严格零新增 GKI 导出符号，默认加载时全关，仅由用户态按生命周期同步开关）：

- **`vote` kprobe（`full_hook` + SVOOC 满充票协同）**：
  - 通过 `kaddr_valid()` 与逐字节短路 `kname_eq()` 严格过滤 `votable->name`，`full_hook=1` 时**只放行 `PPS_DISABLE` / `PPS_NOT_ALLOW` / `UFCS_DISABLE` / `UFCS_NOT_ALLOW`**（`svooc_full_hook=1` 时独立扩展至 `VOOC_DISABLE` / `VOOC_NOT_ALLOW`），绝不触碰 `CHG_DISABLE` 等节点。
  - 命中 `CHG_FULL_VOTER` 置 `en(x2) = 0`，命中 `CHG_FULL_COOL_VOTER` 或 `CHG_FULL_WARM_VOTER` 置 `en(x2) = 0` 且 `val(x3) = 0`；保留同 votable 内其余温度/超时安全票，且刻意不拦截 `SWITCH_TEMP_RANGE`。
- **`puc_strategy_get_data` kprobe（`ladder_hook`）**：
  - 初始化时以全局符号 `puc2_strategy_register` 为锚点自动解码并定位实际调用的 `puc_strategy_get_data` 实现与结构偏移（支持双向 `ladder_vbat` 热更新，亦保留 `ladder_dup_delta` 手工兜底）。
  - 运行期先校验整张阶梯表的值域与单调性，再在锁内保存原值并将末档 `target_vbat` 调整到 `ladder_vbat`（默认 `4570 mV`）；关闭钩子或 `rmmod` 时按原值写回。原值表满（256 项）或校验异常时 fail-closed 拒写（状态见 `puc_stat`，可用 `ladder_reset=1` 复位）。
- **WARM 温区运行期改写（`warm_hook`，统一 `44.0 → 49.5°C`）**：
  - 跨 C14–C17 自动扫描 `oplus_{ufcs,pps}_monitor_work`（辅以 `normal_range` / `init+reset` 多级回退与 `gauge_update_work` / `pps_charge_allow_check`）指纹，经四重连续字段值域校验（保留原厂 `50.0/51.0°C+` `OVER_HIGH` 过温保护）后，将 UFCS/PPS WARM 门槛统一抬至 `49.5°C`，消除 `44.5°C` `SWITCH_TEMP_RANGE` 退出与 `43.0°C` `BATT_TEMP_VOTER` 锁 5V。
  - ColorOS `17.0.2.30x+` 新状态机（`monitor_work` 无滞回指令）回退到 `normal_range` / `init+reset` 解析 chip 字段后，UFCS 与 PPS 均再从周期运行的 `monitor_work` 序言反解 work 偏移并迁移探针（6.18 PPS 序言多候选按 `x0` 实参使用次数消歧），确保 PPS 在稳态充电中即可捕获而非等待温区切换。
  - 关闭钩子、高温退回、切协议、拔线或卸载模块时原子写回原值 `440`（状态见 15 列 `warm_stat`）。
- **UFCS PDO 就绪位超时自愈（`pdo_hook`）**：
  - 加载期跨 C15–C17 零硬编码扫描 `oplus_chg_adsp_ufcs_pdo_set`，定位 `ufcs_power_ready` 与超时返回点 `mov w0, #-1`（`0x12800000`）；仅在 UFCS 接管期启用，拦截因 ADSP 回包竞态导致 `ufcs_power_ready` 永久清 0 的死锁并复位就绪位，配合用户态 UFCS 50 mA 量化去重根治温控微步刷写引发的 `ibat` 冻结撞高压掉 5V（状态见 `pdo_stat`）。
- **SVOOC AP/ADSP 钩子组（`svooc_ibus_ma` / `svooc_init_cap_ma` / `svooc_full_hook` / `svooc_warm_hook`）**：
  - AP VOOCPHY 机型（`oplus,voocphy_support = 2/3`）：支持 100 mA 细步进恒压去阶梯（含 PCC 旁路与 LR 校验的从 CP 3A 故障限流）、首帧 `ASK_CURRENT_LEVEL` 解锁与协议层确定性回落、`0x5a -> 0x58` 满充退出拦截、以及 VOOC/VPHY 双层 `44.0 → 49.5°C` WARM 抬升；
  - 高通 ADSP 机型（`oplus,voocphy_support = 1`）：AP 直控/满充/首帧钩子天然零侵入（`ap_seen=0`），仅由 `svooc_warm_hook` 协同将 AP 侧 VOOC WARM 上限抬至 `49.5°C`（状态见 18 列 `svooc_stat`）。
- **保护板电量计温度只读探针（`tfg_stat`）**：
  - 只读挂载 `oplus_mms_gauge_real_temp` 采集保护板 NTC/电量计芯片温度（`ok temp01 seq`），绝不篡改原厂 80.0°C `TFG_VOTER` 硬断红线，供用户态在 `72.0–77.5°C` 提前平滑降流。
- **并发与符号最小化**：使用内联 `local_irq_save` + `atomic_cmpxchg_acquire` / `atomic_set_release` 自旋锁，日志输出全部移出关中断临界区；调试探针 `ufcs_probe` 默认由 `#ifdef CVCHG_ENABLE_UFCS_PROBE` 编译期剔除。

### 2. Rust 统一静态主控（[src/rust/](src/rust/) → `bin/cvchg`）

零外部 crate 依赖纯 `std` 单二进制，采用纯函数状态机 `ControlEngine::step_tick`（`ChargePhase` ADT + `DesiredHw` 声明式幂等调谐 + 两级 Min-Vote 仲裁器）、RAII `Drop` + `catch_unwind` 紧急节点释放、开机 `.ko_insmod_pending` 崩溃循环守卫与 `ko_abi=7` 软重启旧 `.ko` 自动热替换、以及纯 Rust `.zip` 脱敏诊断包导出：

主控默认统一接管 `UFCS(15)`、`SVOOC(14)` 与 `PPS(8)`，`PD(6)`、`DCP(4)` 或无效功率旁路交还原厂：

- **三协议独立功率封顶**：结合 `min(adapter_power, cpa_power)`、11V 单调查表、`ADAPTER_IMAX_VOTER` 与独立封顶 `UFCS_CAP_MAX`（`500..13700`，按机型 DTBO 标定，自动兼容迁移旧键 `CAP_MAX`）、`PPS_CAP_MAX`（`500..6000`，与机型表及低 UFCS 解耦）、`SVOOC_CAP_MAX`（`500..12700`，100 mA 步进），并在 Stage B 强制尊重原厂安全选票（`IBUS_OVER_VOTER`、`IBAT_OVER_VOTER`、`SVOOC_CURR_OCP_VOTER` 等）。
- **临界阻尼速度型 PI 温控、只读 `T_FG` 与统一 49.5°C 高温退回**：以 30s 滑动窗计算温升速率，采用匹配 $I^2 R$ 的电流缩放速度型 PI 律、非对称稳态死区（`[target-0.4°C, target+0.1°C]` 锁流）、极缓升流（`<= 22 mA/s`）与 Anti-Windup；叠加全协议只读 `T_FG` 软降流（`72.0–77.5°C`）；温度达到 `ENGAGE_MAX_TEMP`（默认 `495` = `49.5°C`）时清空全部强控节点、关闭内核钩子、还原壳温注入并写入 `logs/.ht_hold` 完整交还原厂，回落至 `<= 47.5°C` 恢复。
- **恒压、CP 压差保护、红线锁存与异常恢复**：低端压段在电量计新鲜采样门控与高 SOC 超前限幅下按 `RAMP_COARSE_MA` 粗调爬升；11V 轨主动保持 `CP_HEADROOM` 压差余量并辅以 `HwTripDetector` 硬断收敛；三方 PPS 启用跟流包络、预刹车与慢刷重触发保护；达到 `SOC_CV_ONLY`（`85%`）或 `VBAT_CV_ONLY` 切入只降不升 `CV_ONLY`；`FAILSAFE` 连续 3 有效拍（极端过压零延迟瞬锁）锁存 `CHG_DISABLE=1`，支持低温压降、无流 `calm_ocv` 与高电量 30s 静置交还原厂恢复；单会话连续 2 次锁存自动熔断交还原厂。
- **按需 `TIMER_RESET`（UFCS 走 `mmi_chg` / AP-SVOOC 走 `VOOC_DISABLE` 软退栈，禁止 PPS）**：采用 20s 滑动窗稳态峰值 + 相对门槛防瞬时尖峰误触发（另保留 180 分钟兜底）；UFCS 隔离 `VOOC_DISABLE=1`，AP-SVOOC 双禁 `UFCS_DISABLE`+`PPS_DISABLE`、闭环等 `charge_type!=14 && vbus<6V` 后重握手，失败立即交还原厂并会话熔断，成功经 40s 恢复/60s 稳态校验防热衰减反复踢断；全协议修复 `renego=0` 宽限期满仍停 5V 的死锁。
- **内核钩子与门控壳温注入统一收口**：`full_hook` / `ladder_hook` / `pdo_hook` / `svooc_full_hook` 仅在对应协议接管期开启；`warm_hook` / `svooc_warm_hook` 在插电在线、`< 49.5°C`、非 `FAILSAFE`、非满充时按协议门控开启（含 ≥41°C 热插预挂防 44°C 原厂 WARM 拦截）；`shell_back` 壳温注入默认开启并采用滞回温度门控（UFCS/PPS ≥37.0°C 介入 / ≤35.0°C 释放，SVOOC ≥33.0°C 介入 / ≤31.5°C 释放），待机、低温、高温、旁路、拔线、停服或卸载一律清 `0` 还原。

### 3. 零轮询监听、守护与 WebUI

- **零轮询插电等待（[src/rust/netlink.rs](src/rust/netlink.rs) → `bin/cvchg wait`）**：直接绑定 `AF_NETLINK` / `NETLINK_KOBJECT_UEVENT` 并复核 `/sys/class/power_supply/usb/online`，未插电时阻塞在 `recvfrom()` 上几乎零 CPU 占用（历史 C 版 `charger_wait.c` 归档于 `src/legacy-shell/`）。
- **守护与生命周期（[src/rust/service.rs](src/rust/service.rs) + 薄包装 `.sh`）**：直接解析 `/proc/<pid>/{stat,cmdline}` 进程树 + 原子 `.service.lock` 防双开、`.ko_insmod_pending` 防开机 `insmod` 崩溃循环、`ko_abi` 软重启旧 `.ko` 自动热替换、`cvchg.log` 按 512KB 轮转并保留 3 份；`.csv`/`.csv.gz` 永久保留；覆盖升级自动保留 `cvchg.conf` 与 `logs/`；卸载自动停服、清钩子、还原壳温、`rmmod cvchg` 并释放全部节点。
- **WebUI（[src/rust/webui.rs](src/rust/webui.rs) + `webroot/`）**：COUI 液态玻璃三页 WebUI（总览、调参、诊断）采用 `window.ksu.spawn` 真异步直调 `bin/cvchg webui`，由后端统一下发 `POLICY_*` 与 `CAPS_*` 实现跨机型零硬编码适配、1S/2S 口径区分、按功能聚合的进程/钩子诊断卡片、一键脱敏诊断包导出与同帧主题切换。

---

## 快速安装

1. 直接使用 Release 或通过 `./src/build.sh --all --pack`（或 `--pack-only`）生成的 `产物/cvchg-<version>.zip`。
2. 在 KernelSU / Magisk 管理器中刷入 zip 并重启设备；覆盖升级会自动保留既有 `cvchg.conf` 与 `logs/`（自动迁移旧键 `CAP_MAX -> UFCS_CAP_MAX`）。
3. 在模块 WebUI 中调整参数并查看实时状态与历史曲线；详细配置表见 [产物/cvchg/README.md](产物/cvchg/README.md)。

---

## 开发与维护备忘

1. **`/proc/oplus-votable/*` 是投票上限，不是电流驱动**：写入 `force_val` 只是限制天花板，实际电流仍受原厂 CV、电池内阻与温控制约，不能把「目标电流 - 实测电流」直接当作控制误差。
2. **64 位整数与单调时间差**：Rust 主控统一使用 64 位整数与 `now_ms()`（读 `/proc/uptime`）`saturating_sub` 差值比较，彻底消除旧版 32 位 `mksh` 整数溢出和分词风险；本地时区由 `localtime_r` + Android `date +%z` 一次性缓存自适配。
3. **1S / 2S 串联电池口径**：配置中的所有电压阈值均为**单芯 mV**（如一加 13 为 `4560 mV`），由 [src/rust/device.rs](src/rust/device.rs) 按已标定 Profile 或设备树 `oplus,batt_num` 自动识别 1S/2S（亦支持 `CELL_SERIES=1|2` 覆盖），实时整包功率与 CSV 积分均按 `CELL_SERIES × vbat × ibat` 计算；未收录机型首启按原厂 `fv_mv` 自动生成保守电压护栏。
4. **内核 `bool` 参数回读为 `Y`/`N`**：`/sys/module/cvchg/parameters/full_hook` 等节点写入接受 `0`/`1`，但读回为 `Y`/`N`，状态比对前须归一化。
5. **跨平台/跨代内核加固**：`cvchg.c` 恪守 11 符号零新增，支持 `oplus_chg_v2:` 前缀回退、`desc+{0x38,0x40,0x48,0x30}` 锚点多偏移探测、双向 `ladder_vbat` 热更新、15 列 `warm_stat`、18 列 `svooc_stat` 与只读 `tfg_stat`；单二进制由 `./src/build.sh --rust` 产出并内置 2RC 闭环物理仿真与实机 CSV 反事实回放回归测试套件。

---

## 致谢与许可证

本项目以 **GNU General Public License v2.0（GPL-2.0-only）** 发布，许可证全文见 [LICENSE](LICENSE)。

Copyright (C) 2025-2026 aapplle

- **你可以**：自由运行、研究、修改与再分发本模块，包括商业用途。
- **你必须**：分发本模块或其衍生作品时，继续以 GPL-2.0 授权，附带完整对应源码与许可证全文，并保留版权声明；不得附加比 GPL-2.0 更严格的额外限制。
- **不提供担保**：依据 GPL-2.0 第 15、16 条，本模块按「原样」提供，不附带任何明示或默示担保。本模块会加载内核辅助模块 `cvchg.ko`、写入 `/proc/oplus-votable` 并接管充电控制，存在损坏电池、充电 IC 或导致设备变砖的风险，由此产生的后果由使用者自行承担。

内核辅助模块 `src/cvchg.c` 声明 `MODULE_LICENSE("GPL")`，与 GPL-2.0 一致；源码文件均以 `SPDX-License-Identifier: GPL-2.0` 标注。
