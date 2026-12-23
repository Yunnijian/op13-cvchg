// SPDX-License-Identifier: GPL-2.0
/*
 * cvchg 内核辅助模块 —— 一加13 多协议恒压充电
 *
 * 四个运行期可逆机制（都在厂商驱动 oplus_chg_v2.ko 内，零硬编码偏移、停用/卸载原子还原）：
 *
 *  A) 阶梯末档改写 kprobe（puc_strategy_get_data 的 v2 实现）
 *     把三方 PPS/UFCS 充电曲线末档的 target_vbat 从 4500mV 抬到 ladder_vbat(默认 4570)，
 *     避免策略在 4500 就 curve exit 掉回 5V。
 *     ∵ 该函数有两份同名 LOCAL 实现、且 delta/结构偏移每个小版本都不同，
 *     故用「puc2_strategy_register 锚点自定位 + 指纹校验」在加载时动态解析，而非硬编码。
 *
 *  B) 满充票拦截 kprobe（vote）
 *     仅针对 PPS_DISABLE / PPS_NOT_ALLOW / UFCS_DISABLE / UFCS_NOT_ALLOW 四条 votable，
 *     将 CHG_FULL_VOTER（en->0）及 CHG_FULL_COOL_VOTER / CHG_FULL_WARM_VOTER（en->0, val->0）
 *     撤票，阻止内核"低电流误判满充"及 WARM 4130mV 满充锁死导致 PPS/UFCS 退 5V，
 *     同时绝不误伤 CHG_DISABLE / VOOC_DISABLE 及 BATT_TEMP/BTB_TEMP/IBAT_OVER 等安全 voter。
 *
 *  C) WARM 温区门槛运行期改写（warm_hook，固定 44.0℃ -> 50.0℃）
 *     跨 C15~C17 动态扫描 oplus_ufcs_monitor_work / oplus_pps_monitor_work 中的 ±1.0℃ 滞回
 *     指纹（ldr + add/sub #10 + str）与 default 回写指纹，定位堆上 default_*_normal_high_temp
 *     与 *_normal_high_temp（并辅以 gauge_update_work / pps_charge_allow_check 覆盖 5V 冷插电
 *     重入检查）；写前四重连续值域指纹校验（强校验 over_high > 500 保留原厂 51.0℃+ 过温保护），
 *     消除 44.5℃ SWITCH_TEMP_RANGE 强退与 43.0℃ BATT_TEMP_VOTER 重入锁死；warm_hook=0 或
 *     rmmod 时持锁原子写回原值 440。
 *
 *  D) UFCS ADSP PDO 就绪位死锁自愈（pdo_hook）
 *     原厂 oplus_chg_adsp_ufcs_pdo_set 先同步阻塞发送 battery_chg_write，返回后才将
 *     bcdev->ufcs_power_ready 清 0；一旦 ADSP 先行回推 msg_id=0x70 或对同档请求秒回/略过，
 *     该字节将被反写覆盖为 0 且 740ms 超时后永不复位，导致 UFCS 电流永久冻结直到 CV 过压掉 5V。
 *     跨 C15~C17 零硬编码动态扫描 oplus_chg_adsp_ufcs_pdo_set（8/8 实机镜像验证），在唯一
 *     return -1 指令（mov w0, #-1）处挂 kprobe：仅当 USB 在线、未置 exit_flag 且
 *     ufcs_power_ready 确为 0（排除 battery_chg_write 写失败路径）时将其复位为 1，
 *     使下一拍 current_work（~200ms 后）立即恢复 PDO 调流，零断充、零 5V 掉落。
 *
 * 历史：v1.6.x 之前的 LCF kretprobe（__lcf_strategy_get_data）已于 v1.7.0 移除 ——
 * 实测 full_hook 完全覆盖其作用（LCF 关闭 + full_hook 开启，3%→100% 零掉压）。
 */
#include <linux/atomic.h>
#include <linux/irqflags.h>
#include <linux/kernel.h>
#include <linux/kprobes.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/types.h>

/* 手写 itoa：只读参数的格式化，避免引入 scnprintf 的未导出符号 */
static int int_str(char *buf, int v)
{
	char rev[12];
	unsigned int u;
	int n = 0, r = 0, i;

	if (v < 0) {
		buf[n++] = '-';
		u = 0U - (unsigned int)v;
	} else {
		u = (unsigned int)v;
	}

	if (u == 0U) {
		buf[n++] = '0';
		return n;
	}

	while (u > 0U) {
		rev[r++] = '0' + (u % 10U);
		u /= 10U;
	}
	for (i = r - 1; i >= 0; i--)
		buf[n++] = rev[i];

	return n;
}

static void puc_restore_all(void);

/* 单调递增 ABI 版本号：钩子/参数契约变更时递增，须与 src/rust/sys.rs EXPECTED_KO_ABI 一致，
 * 供守护进程在软重启/热升级后识别并自动 rmmod + insmod 替换驻留的旧版 cvchg.ko。 */
#define CVCHG_KO_ABI 6

static int ko_abi_get(char *buf, const struct kernel_param *kp)
{
	int n = int_str(buf, CVCHG_KO_ABI);

	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops ko_abi_ops = { .get = ko_abi_get };
module_param_cb(ko_abi, &ko_abi_ops, NULL, 0444);
MODULE_PARM_DESC(ko_abi, "read: monotonic kernel hook ABI version for stale-ko hot-reload");

/* ============================================================================
 * 满充投票屏蔽（full_hook）—— 把第三方 PPS / UFCS 的"满充退出"推迟到 4560mV
 *
 * 背景（见 报告/CI、BF）：
 *   - PPS 满充判定内联在 oplus_pps_monitor_work，读 pps_full_*（cool/normal_sw=4500、
 *     normal_hw=4540、warm=4130），去抖后向 PPS_DISABLE 投 CHG_FULL_VOTER=1，
 *     并向 PPS_NOT_ALLOW 投 CHG_FULL_COOL_VOTER；这两票是"退出 PPS"的两道门。
 *   - UFCS 满充判定在 oplus_ufcs_monitor_work（三方组 4500/4500/4540，原厂组 4600/4600/4610，
 *     warm 4130），同样投 UFCS_DISABLE 的 CHG_FULL_VOTER。
 *   - 这些阈值只在 probe 时解析进 chip 字段，运行期没有 sysfs 回写口；用户态 force 会
 *     压掉整条 votable 的全部 voter（含安全保护），不可用于常驻。
 *
 * 注入点：vote(votable, client_name, en, val)（oplus_chg_v2 的 LOCAL 符号，kallsyms 可见）
 *   双重白名单过滤：
 *     1) votable->name 严格限定为 PPS_DISABLE / PPS_NOT_ALLOW / UFCS_DISABLE / UFCS_NOT_ALLOW；
 *     2) client 为 CHG_FULL_VOTER 时，将入参 en(x2) 置 0（撤票）；
 *        client 为 CHG_FULL_COOL_VOTER 或 CHG_FULL_WARM_VOTER 时，将入参 en(x2) 置 0 且清 val(x3)=0；
 *        真机实测确认 PPS_NOT_ALLOW 与 UFCS_NOT_ALLOW 均为 type=Min，清 en=0 撤票可避免保留
 *        en=1,val=0 时经 Min 聚合屏蔽 BTB_TEMP_OVER / BATT_TEMP 等同 votable 安全票。
 *   ⇒ 注意：刻意不拦截 UFCS_DISABLE 的 SWITCH_TEMP_RANGE（反汇编证实其切入时已将状态置 0x13 且
 *     将温区索引清 0，强拦会卡死在 0x13 每 500ms 重复下发 4000mA PDO + msleep(200)；放行后
 *     oplus_ufcs_switch_check_work 会在 ~2s 内自清并重入，而 CHG_FULL_WARM_VOTER 已拦截，
 *     配合 puc_pre 抬高 strategy_temp_warm 末档 4130->4570mV 即可跨 44.5℃ 稳跑 9V）。
 *   ⇒ 其余 votable（CHG_DISABLE / VOOC_DISABLE 等）及同 votable 内其余安全 voter
 *     （IBAT_OVER/BATT_TEMP/BTB_TEMP/CP_OFFLINE/NO_DATA/TIMEOUT…）全部保持原样。
 *
 * fail-safe：
 *   - 默认 full_hook=0，仅由用户态 cvchg.sh 在 ENGAGE 接管期显式置 1；
 *   - 若指针不合法（NULL / 非内核空间 / ERR_PTR），只累加 full_seen、不修改任何寄存器；
 *   - 真正的电压收口与温度保护由用户态 cvchg.sh 负责（FAILSAFE 及 FULL_HOOK_MAX_TEMP 默认 50.0℃、
 *     切协议/释放/退出时均立即将 full_hook 置 0 交还内核）。
 * ==========================================================================*/
static bool full_hook;
module_param(full_hook, bool, 0644);
MODULE_PARM_DESC(full_hook, "1 = suppress CHG_FULL / CHG_FULL_COOL / CHG_FULL_WARM on PPS/UFCS votables (default 0)");

static bool full_debug;
module_param(full_debug, bool, 0644);
MODULE_PARM_DESC(full_debug, "1 = verbose kmsg for full_hook");

static atomic_t full_seen    = ATOMIC_INIT(0); /* vote() 被调用次数 */
static atomic_t full_blocked = ATOMIC_INIT(0); /* 实际改写次数 */

#define KADDR_MIN 0xffff000000000000UL
#define KADDR_MAX ((unsigned long)-4095UL)

/* 统一内核指针校验：排除 NULL、用户态/非规范地址以及 ERR_PTR(-4095..-1) */
static inline bool kaddr_valid(unsigned long p)
{
	return p >= KADDR_MIN && p < KADDR_MAX;
}

/* 通用纯内联 IRQ 自旋锁（零新增导出符号，供 puc / warm / svooc 共用） */
static inline void cv_irq_lock(atomic_t *lockv, unsigned long *flags)
{
	local_irq_save(*flags);
	while (atomic_cmpxchg_acquire(lockv, 0, 1) != 0)
		cpu_relax();
}

static inline void cv_irq_unlock(atomic_t *lockv, unsigned long flags)
{
	atomic_set_release(lockv, 0);
	local_irq_restore(flags);
}

static bool kname_eq(const char *p, const char *lit, int len)
{
	int i;
	char c;

	if (!kaddr_valid((unsigned long)p))
		return false;
	for (i = 0; i < len; i++) {
		c = READ_ONCE(p[i]);
		if (c != lit[i])
			return false;
	}
	return true;
}

/* 前置声明：字节读取助手（定义在文件后半部） */
static int puc_rd(void *dst, const void *src, size_t n);
static unsigned long puc_rd_u64(const void *src);
static u32 puc_rd_u32(const void *src);

/* 读取并校验 votable->name（+0x0，见 oplus_chg_v2 votable_name(): ldr x0, [x0]） */
static const char *vote_read_name(unsigned long votable)
{
	unsigned long name_ptr;

	if (!kaddr_valid(votable) || (votable & 7))
		return NULL;
	name_ptr = puc_rd_u64((const void *)votable);
	return kaddr_valid(name_ptr) ? (const char *)name_ptr : NULL;
}

/* 严格校验 votable->name，仅放行 PPS_DISABLE / PPS_NOT_ALLOW / UFCS_DISABLE / UFCS_NOT_ALLOW */
static bool vote_target_votable(unsigned long votable)
{
	const char *name = vote_read_name(votable);

	if (!name)
		return false;
	return kname_eq(name, "PPS_DISABLE", 12) ||
	       kname_eq(name, "PPS_NOT_ALLOW", 14) ||
	       kname_eq(name, "UFCS_DISABLE", 13) ||
	       kname_eq(name, "UFCS_NOT_ALLOW", 15);
}

/* SVOOC 专属白名单（仅当 svooc_full_hook=1 时启用，绝不影响 UFCS/PPS 隔离边界） */
static bool svooc_full_hook;
static atomic_t svooc_full_blocked = ATOMIC_INIT(0);

static bool vote_target_vooc_votable(unsigned long votable)
{
	const char *name = vote_read_name(votable);

	if (!name)
		return false;
	return kname_eq(name, "VOOC_DISABLE", 13) ||
	       kname_eq(name, "VOOC_NOT_ALLOW", 15);
}

#ifdef CVCHG_ENABLE_UFCS_PROBE
/* ============================================================================
 * 调试专用只读探针（默认编译宏关闭，需显式 -DCVCHG_ENABLE_UFCS_PROBE 启用）：
 * 确认 UFCS 电流上限的三处落点关系：
 *   chip+0xf1c  = votable MIN 聚合结果（oplus_ufcs_curr_vote_callback 写入）
 *   chip+0xbd4  = MAX_VOTER 的初值来源（本机 9100，来自 DT）
 *   chip+0x101c = ufcs_pr_set_pdo 二次夹断后的实际 PDO 电流
 * 只读、不改任何值。写 ufcs_probe=1 生效，值变化时才打印（上限 400 条）。
 * ==========================================================================*/
static bool ufcs_probe;
module_param(ufcs_probe, bool, 0644);
MODULE_PARM_DESC(ufcs_probe, "1 = dump UFCS_CURR vote + chip{f1c,bd4,pdo} (read-only, debug build)");

static atomic_t ufcs_dumps = ATOMIC_INIT(0);
static u32 ufcs_lf1c, ufcs_lbd4, ufcs_lpdo;

static void ufcs_probe_vote(unsigned long votable, const char *client, u32 en, u32 val)
{
	unsigned long name_ptr, chip;
	u32 f1c, bd4, pdo;

	if (!kaddr_valid(votable) || (votable & 7))
		return;
	/* votable->name 在 +0x0，严格匹配完整字符串 "UFCS_CURR" */
	name_ptr = puc_rd_u64((const void *)votable);
	if (!kname_eq((const char *)name_ptr, "UFCS_CURR", 10))
		return;
	chip = puc_rd_u64((const void *)(votable + 0x168));
	if (!kaddr_valid(chip) || (chip & 7))
		return;
	f1c = puc_rd_u32((const void *)(chip + 0xf1c));
	bd4 = puc_rd_u32((const void *)(chip + 0xbd4));
	pdo = puc_rd_u32((const void *)(chip + 0x101c));
	if (f1c == READ_ONCE(ufcs_lf1c) &&
	    bd4 == READ_ONCE(ufcs_lbd4) &&
	    pdo == READ_ONCE(ufcs_lpdo))
		return;
	WRITE_ONCE(ufcs_lf1c, f1c);
	WRITE_ONCE(ufcs_lbd4, bd4);
	WRITE_ONCE(ufcs_lpdo, pdo);
	if (atomic_inc_return(&ufcs_dumps) > 400)
		return;
	pr_info("cvchg: UFCS_CURR vote cli=%s en=%u val=%u | f1c=%u bd4=%u pdo=%u\n",
		kaddr_valid((unsigned long)client) ? client : "?",
		en, val, f1c, bd4, pdo);
}
#endif /* CVCHG_ENABLE_UFCS_PROBE */

static int cv_register_kprobe_mod(struct kprobe *kp, const char *mod_sym, const char *plain_sym);

static int vote_pre(struct kprobe *kp, struct pt_regs *regs)
{
	const char *client = (const char *)regs->regs[1];	/* x1 = client name */
	unsigned long votable = (unsigned long)regs->regs[0];	/* x0 = votable */
	bool fh = READ_ONCE(full_hook);
	bool sfh = READ_ONCE(svooc_full_hook);

#ifdef CVCHG_ENABLE_UFCS_PROBE
	if (READ_ONCE(ufcs_probe))
		ufcs_probe_vote(votable, client, (u32)regs->regs[2], (u32)regs->regs[3]);
#endif

	if (!fh && !sfh)
		return 0;

	if (fh) {
		bool is_full, is_cw;

		atomic_inc(&full_seen);
		is_full = kname_eq(client, "CHG_FULL_VOTER", 15);
		is_cw   = !is_full && (kname_eq(client, "CHG_FULL_COOL_VOTER", 20) ||
				       kname_eq(client, "CHG_FULL_WARM_VOTER", 20));
		if ((is_full || is_cw) && ((u32)regs->regs[2] & 1u) &&
		    vote_target_votable(votable)) {
			regs->regs[2] = 0;		/* en = 0（明确撤票，防 VOTE_MIN 副效应）*/
			if (is_cw)
				regs->regs[3] = 0;	/* COOL/WARM 同步清 val=0，防锁死 NOT_ALLOW */
			atomic_inc(&full_blocked);
			if (READ_ONCE(full_debug))
				pr_info("cvchg: block %s (en->0%s)\n",
					client, is_cw ? " val->0" : "");
			return 0;
		}
	}

	if (sfh && ((u32)regs->regs[2] & 1u)) {
		if ((kname_eq(client, "CHG_FULL_VOTER", 15) ||
		     kname_eq(client, "CHG_FULL_COOL_VOTER", 20) ||
		     kname_eq(client, "WARM_FULL_VOTER", 16)) &&
		    vote_target_vooc_votable(votable)) {
			regs->regs[2] = 0;
			regs->regs[3] = 0;
			atomic_inc(&svooc_full_blocked);
			if (READ_ONCE(full_debug))
				pr_info("cvchg: block SVOOC %s (en->0 val->0)\n", client);
		}
	}
	return 0;
}

static struct kprobe vote_kp = {
	.symbol_name = "oplus_chg_v2:vote",
	.pre_handler = vote_pre,
};

static bool vote_kp_ok;

static int full_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;

	n += int_str(buf + n, atomic_read(&full_seen));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&full_blocked));
	buf[n++] = ' ';
	n += int_str(buf + n, vote_kp_ok ? 1 : 0);
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops full_stat_ops = { .get = full_stat_get };
module_param_cb(full_stat, &full_stat_ops, NULL, 0444);
MODULE_PARM_DESC(full_stat, "read: vote_seen blocked kprobe_ok");

/* ============================================================================
 * 阶梯表运行期改写参数（见下方 puc_kp）
 *   ladder_hook  1 = 允许改写曲线末档 target_vbat（默认 0，由 cvchg.sh 在 ENGAGE 后开启）
 *   ladder_vbat  末档目标电压 mV（默认 4570 = 原厂 UFCS 末档值；强制校验 4400..4600）
 *   ladder_probe 1 = 打印曲线末档行（诊断用，默认 0）
 * ==========================================================================*/
static int puc_hook_set(const char *val, const struct kernel_param *kp);
static int puc_hook_get(char *buf, const struct kernel_param *kp);
static const struct kernel_param_ops puc_hook_ops = { .set = puc_hook_set, .get = puc_hook_get };
static int ladder_hook;   /* 0/1 */
module_param_cb(ladder_hook, &puc_hook_ops, &ladder_hook, 0644);
MODULE_PARM_DESC(ladder_hook, "1 = allow last-row target_vbat rewrite; 0 = disable and restore (default 0)");

static int ladder_vbat = 4570;

static int ladder_vbat_set(const char *val, const struct kernel_param *kp)
{
	int v = 0, ret = kstrtoint(val, 0, &v);

	if (ret)
		return ret;
	if (v < 4400 || v > 4600)
		return -EINVAL;
	WRITE_ONCE(ladder_vbat, v);
	return 0;
}

static int ladder_vbat_get(char *buf, const struct kernel_param *kp)
{
	int n = int_str(buf, READ_ONCE(ladder_vbat));

	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops ladder_vbat_ops = {
	.set = ladder_vbat_set,
	.get = ladder_vbat_get,
};
module_param_cb(ladder_vbat, &ladder_vbat_ops, &ladder_vbat, 0644);
MODULE_PARM_DESC(ladder_vbat, "target mV for last level (4400..4600, default 4570)");

static bool ladder_probe;
module_param(ladder_probe, bool, 0644);
MODULE_PARM_DESC(ladder_probe, "1 = log puc_strategy last row (read-only)");

/* 调试用：忽略校验中毒状态强制改写（默认 0）*/
static bool ladder_force;
module_param(ladder_force, bool, 0644);
MODULE_PARM_DESC(ladder_force, "1 = ignore poison and patch anyway (debug only)");

/* ============================================================================
 * PPS/UFCS 阶梯表运行期改写（ladder_hook）—— 离线 RE 结论
 *
 * puc_strategy_get_data(puc, out)（copy2，实际由 vtable 调用）：
 *   puc + g_desc_off     -> curve_desc { rows@+0x0, num@+0x8 }
 *                           （g_desc_off 随小版本变化：如 C15=0x2f0 / C16.0.5=0x310 / C16.0.10 & C17=0x378）
 *   puc + g_desc_off + 8 -> cur_level（档位索引）
 *   row = rows + cur_level * 0x14；行结构 5×u32（20B），其中 row[1](+0x04) = target_vbat，
 *   row[3](+0x0c) = flags（bit0=1 标示末档）
 *   推进条件：vbat > row[cur].target_vbat -> cur++；cur >= num -> "curve exit"
 *
 * 所以"改表"= 把**最后一行的 target_vbat** 抬高至 ladder_vbat（默认 4570mV）：
 *   index 到 num-1 就停住，不再越界 -> 不打印 curve exit -> PPS/UFCS 不退。
 *
 * 定位方式：默认通过全局唯一锚点 puc2_strategy_register 动态解析 copy2 入口地址与 g_desc_off；
 *   仅在显式传入加载参数 ladder_dup_delta (>0) 时走 symbol_name + offset 手工兜底。
 * ==========================================================================*/
#define PUC_DUP_DELTA   0x2d1c	/* 参考基线：C16.0.10.501 (0x1a4314 - 0x1a15f8) */
#define PUC_DESC_OFF    0x378	/* 手工 delta 兜底默认偏移（自动锚点模式下动态解析覆盖）*/
#define PUC_ROW_SZ      0x14
#define PUC_ROW_VBAT    0x04

/* 前置声明：入口序言校验 */
static bool puc_entry_ok(u32 insn);

/* ============================================================================
 * 跨版本锚点自定位
 * 问题：puc_strategy_get_data 有两份同名 LOCAL 函数，vtable 用第二份；两份的 delta
 *       每个小版本都不同（实测 0x2654/0x26f0/0x260c/0x2698/0x2d1c/0x2f3c），
 *       结构体偏移也不同（0x2f0 / 0x310 / 0x378）。硬编码必然失效。
 * 做法：puc2_strategy_register 在全部已知版本（C15~C17）里都是唯一的 36 字节 GLOBAL 函数，
 *       其前几条指令用 adrp + add(sh=0) 装载 v2 描述符地址；desc+0x38 就是 get_data 指针。
 *       于是完全不依赖 delta / 结构表，OTA 后自动跟。任一步失败 -> 不注册钩子（fail-closed）。
 * ==========================================================================*/
static unsigned long g_puc_addr;   /* 解析出的 get_data 实际地址 */
static int g_desc_off = PUC_DESC_OFF;
static int g_ladder_src;           /* 0=未启用 1=锚点 2=手工 delta */

static int ladder_dup_delta;       /* >0 = 加载时手工指定 delta（兜底/调试，仅加载时生效）*/
module_param(ladder_dup_delta, int, 0444);
MODULE_PARM_DESC(ladder_dup_delta, "manual dup delta for puc_strategy_get_data (0 = auto anchor, >=0)");

static u32 cv_rd32(unsigned long a)
{
	u32 v = 0;

	puc_rd(&v, (const void *)a, 4);
	return v;
}

/* adrp Xd, imm ; add Xd, Xd, #imm12 (sh=0) -> 绝对地址 */
static unsigned long cv_adrp_add(unsigned long pc, u32 adrp, u32 add)
{
	long immhi = (long)((adrp >> 5) & 0x7FFFFu);
	long immlo = (long)((adrp >> 29) & 0x3u);
	long imm = (immhi << 2) | immlo;

	if (imm & (1L << 20))
		imm -= (1L << 21);
	imm <<= 12;
	return (pc & ~0xFFFUL) + (unsigned long)imm + (unsigned long)((add >> 10) & 0xFFFu);
}

static unsigned long cv_anchor_desc(unsigned long fn)
{
	u32 w[8];
	int i;

	for (i = 0; i < 8; i++)
		w[i] = cv_rd32(fn + i * 4);
	for (i = 0; i + 1 < 8; i++) {
		if ((w[i] & 0x9F000000u) != 0x90000000u)		/* adrp */
			continue;
		if ((w[i + 1] & 0xFFC00000u) != 0x91000000u)	/* add Xd, Xn, #imm12, lsl #0 (sh=0) */
			continue;
		if ((w[i] & 0x1Fu) != (w[i + 1] & 0x1Fu))		/* Rd 相同 */
			continue;
		if ((w[i] & 0x1Fu) != ((w[i + 1] >> 5) & 0x1Fu))/* Rn == Rd */
			continue;
		return cv_adrp_add(fn + i * 4, w[i], w[i + 1]);
	}
	return 0;
}

/* 在 get_data 入口 64 条指令内找来自 puc（x0 或其 mov xM,x0 别名）的
 * ldr Xt,[base,#o1] 与随后同基址家族 ldr Wt,[base,#o1+8]（验证 curve_desc + cur_level 布局）。
 * 跨 C15~C17 7 个实机 OTA 镜像已验证：w[i] 均以 x0 为基址，w[j] 以 x0 或 x20(mov x20,x0) 为基址。 */
static bool cv_fingerprint(unsigned long fn, int *desc_off)
{
	u32 w[64];
	u32 base_mask = 1u << 0; /* 已知持有 puc 指针的寄存器位图，初始仅含 x0 */
	int i, j;

	for (i = 0; i < 64; i++)
		w[i] = cv_rd32(fn + i * 4);
	for (i = 0; i < 64; i++) {
		int o1;
		u32 rn1;

		/* 记录序言中 mov xRd, x0（即 orr xRd, xzr, x0: 0xAA0003E0 | Rd）*/
		if ((w[i] & 0xFFFFFFE0u) == 0xAA0003E0u) {
			u32 rd = w[i] & 0x1Fu;

			if (rd < 31)
				base_mask |= (1u << rd);
			continue;
		}
		if ((w[i] & 0xFFC00000u) != 0xF9400000u)	/* ldr Xt,[Xn,#imm] */
			continue;
		rn1 = (w[i] >> 5) & 0x1Fu;
		if (rn1 != 0 && !(base_mask & (1u << rn1)))	/* 基址必须为 x0 或其别名 */
			continue;
		o1 = (int)(((w[i] >> 10) & 0xFFFu) * 8);
		if (o1 < 0x180 || o1 > 0x800)
			continue;
		{
			u32 inner_mask = base_mask;

			for (j = i + 1; j < 64; j++) {
				int o2;
				u32 rn2;

				if ((w[j] & 0xFFFFFFE0u) == 0xAA0003E0u) {
					u32 rd = w[j] & 0x1Fu;

					if (rd < 31)
						inner_mask |= (1u << rd);
					continue;
				}
				if ((w[j] & 0xFFC00000u) != 0xB9400000u)/* ldr Wt,[Xm,#imm] */
					continue;
				rn2 = (w[j] >> 5) & 0x1Fu;
				if (!(inner_mask & (1u << rn2)))	/* 与 puc 同源基址 */
					continue;
				o2 = (int)(((w[j] >> 10) & 0xFFFu) * 4);
				if (o2 != o1 + 8)
					continue;
				*desc_off = o1;
				return true;
			}
		}
	}
	return false;
}

/* 行步长指纹：函数体内应出现 mov w?,#0x14 */
static bool cv_has_stride(unsigned long fn)
{
	u32 w[64];
	int i;

	for (i = 0; i < 64; i++)
		w[i] = cv_rd32(fn + i * 4);
	for (i = 0; i < 64; i++)
		if ((w[i] & 0xFF800000u) == 0x52800000u && ((w[i] >> 5) & 0xFFFFu) == 0x14u)
			return true;
	return false;
}

/* 返回 0 且 g_puc_addr 非 0 表示锚点解析成功。
 * 兼容 SM8750 (desc+0x38) 及启用 CONFIG_OPLUS_DYNAMIC_CONFIG_CHARGER 的 SM8850 (desc+0x40)：
 * 自动探测候选偏移 {0x38, 0x40, 0x48, 0x30} 并结合入口/结构/步长三重指纹 fail-closed 校验。*/
static int cv_resolve_puc(void)
{
	static const unsigned long gd_offs[] = { 0x38, 0x40, 0x48, 0x30 };
	struct kprobe anchor = { 0 };
	unsigned long an, desc, gd = 0, matched_off = 0;
	int doff = 0, i;

	if (cv_register_kprobe_mod(&anchor, "oplus_chg_v2:puc2_strategy_register",
				   "puc2_strategy_register")) {
		pr_err("cvchg: anchor puc2_strategy_register 不可解析\n");
		return -ENOENT;
	}
	an = (unsigned long)anchor.addr;
	unregister_kprobe(&anchor);

	if (!kaddr_valid(an) || (an & 3)) {
		pr_err("cvchg: anchor 地址非法 %#lx\n", an);
		return -EINVAL;
	}
	desc = cv_anchor_desc(an);
	if (!kaddr_valid(desc) || (desc & 7)) {
		pr_err("cvchg: anchor desc 解码失败 %#lx\n", desc);
		return -EINVAL;
	}
	for (i = 0; i < (int)ARRAY_SIZE(gd_offs); i++) {
		unsigned long cand = puc_rd_u64((const void *)(desc + gd_offs[i]));
		int cand_doff = 0;

		if (!kaddr_valid(cand) || (cand & 3))
			continue;
		if (!puc_entry_ok(cv_rd32(cand)))
			continue;
		if (!cv_fingerprint(cand, &cand_doff))
			continue;
		if (!cv_has_stride(cand))
			continue;
		gd = cand;
		doff = cand_doff;
		matched_off = gd_offs[i];
		break;
	}
	if (!gd) {
		pr_err("cvchg: anchor get_data/指纹未匹配 (desc=%#lx)\n", desc);
		return -EINVAL;
	}
	g_puc_addr = gd;
	g_desc_off = doff;
	g_ladder_src = 1;
	pr_info("cvchg: anchor ok get_data=%px (desc+%#lx) desc_off=%#x\n",
		(void *)gd, matched_off, g_desc_off);
	return 0;
}

static atomic_t puc_calls = ATOMIC_INIT(0);
static atomic_t puc_patch = ATOMIC_INIT(0);

#define PUC_MAXROWS   32
#define PUC_MAXSAVE   256

/* 注意：本内核手工 symvers 仅导出 11 个基础符号（含 memcpy/memset，不含
 * copy_from_kernel_nofault / _raw_spin_lock_irqsave / scnprintf）。
 * 因此这里用纯内联指令实现关中断 + acquire/release 自旋锁以及字节读，
 * 零新增未导出符号；安全边界由「严格指针/值域校验 + 不可恢复错误 fail-closed」保障。*/

struct puc_save {
	unsigned long addr;
	u32 orig;
	u32 patched;
};
static struct puc_save puc_saved[PUC_MAXSAVE];
static int puc_saved_n; /* 仅在 puc_lock 保护下读写 */

/* 关本地中断 + acquire/release 自旋锁（纯 inline 指令，不引入 _raw_spin_lock_irqsave）：
 * - local_irq_save 防止进程上下文（sysfs 写 ladder_hook=0）持锁期间被同核中断/抢占进 kprobe 死锁；
 * - atomic_cmpxchg_acquire / atomic_set_release 确保 ARM64 弱内存序下 puc_saved[] 与
 *   target_vbat 写回对多核完全可见，杜绝撕裂读与关钩子 TOCTOU。*/
static atomic_t puc_lockv = ATOMIC_INIT(0);

static inline void puc_lock(unsigned long *flags)   { cv_irq_lock(&puc_lockv, flags); }
static inline void puc_unlock(unsigned long flags)  { cv_irq_unlock(&puc_lockv, flags); }

/* 1 = 不可恢复错误（入口序言不符或原值保存表已满），永久停写（fail-closed）；
 * 曲线内容或指针异常仅走 puc_skip 跳过本次，不置 poison。*/
static atomic_t puc_poisoned = ATOMIC_INIT(0);
static atomic_t puc_skipped = ATOMIC_INIT(0);
static atomic_t puc_skip_reason = ATOMIC_INIT(0);
static bool puc_skip_logged;

static void puc_poison(const char *why)
{
	if (atomic_xchg(&puc_poisoned, 1) == 0)
		pr_err("cvchg: puc disabled (%s) -> 停写；调试可写 ladder_force=1\n", why);
}

/* 运行期"这条曲线不符合预期" -> 跳过本次改写，不停写。首次打印具体原因与数值。*/
static int puc_skip(int reason, const char *why, u32 num, u32 extra)
{
	atomic_inc(&puc_skipped);
	atomic_set(&puc_skip_reason, reason);
	if (!READ_ONCE(puc_skip_logged)) {
		WRITE_ONCE(puc_skip_logged, true);
		pr_info("cvchg: puc skip curve (%s) num=%u extra=%u -> 本次不改写\n",
			why, num, extra);
	}
	return 0;
}

/* 显式清除 poison（默认 fail-closed：校验失败即永久停写，必须人工 reset）*/
static int ladder_reset_set(const char *val, const struct kernel_param *kp)
{
	int v = 0, ret = kstrtoint(val, 0, &v);

	if (ret)
		return ret;
	if (v) {
		atomic_set(&puc_poisoned, 0);
		pr_info("cvchg: puc poison cleared by user\n");
	}
	return 0;
}

static const struct kernel_param_ops ladder_reset_ops = { .set = ladder_reset_set };
module_param_cb(ladder_reset, &ladder_reset_ops, NULL, 0200);
MODULE_PARM_DESC(ladder_reset, "write 1 to clear poison flag (fail-closed by default)");

static int puc_rd(void *dst, const void *src, size_t n)
{
	u8 *d = (u8 *)dst;
	const u8 *s = (const u8 *)src;
	size_t i;

	for (i = 0; i < n; i++)
		d[i] = READ_ONCE(s[i]);
	return 0;
}

static unsigned long puc_rd_u64(const void *src)
{
	unsigned long v = 0;

	puc_rd(&v, src, sizeof(v));
	return v;
}

static u32 puc_rd_u32(const void *src)
{
	u32 v = 0;

	puc_rd(&v, src, sizeof(v));
	return v;
}

static struct puc_save *puc_find_saved_locked(unsigned long addr)
{
	int i;

	for (i = 0; i < puc_saved_n && i < PUC_MAXSAVE; i++) {
		if (puc_saved[i].addr == addr)
			return &puc_saved[i];
	}
	return NULL;
}

/* 写前保存原值（调用方必须已持 puc_lock）；返回 false 表示保存表已满，调用方必须拒绝写入 */
static bool puc_save_orig_locked(unsigned long addr, u32 orig, u32 patched)
{
	struct puc_save *ent = puc_find_saved_locked(addr);

	if (ent) {
		/* 同一地址再次更新：保留最初 orig，更新 patched */
		ent->patched = patched;
		return true;
	}
	/* N6：保存表已满时拒绝写入，绝不"继续改但记不下原值"（否则无法恢复）*/
	if (puc_saved_n >= PUC_MAXSAVE)
		return false;

	puc_saved[puc_saved_n].addr = addr;
	puc_saved[puc_saved_n].orig = orig;
	puc_saved[puc_saved_n].patched = patched;
	WRITE_ONCE(puc_saved_n, puc_saved_n + 1);
	return true;
}

/* 恢复全部已改写行（调用方必须已持 puc_lock；严禁在关中断临界区内调用 printk）*/
static void puc_restore_all_locked(int *restored, int *skipped, unsigned long *first_skip)
{
	int i, done = 0, skip = 0;
	unsigned long skip_addr = 0;

	for (i = 0; i < puc_saved_n && i < PUC_MAXSAVE; i++) {
		if (!puc_saved[i].addr)
			continue;
		/* N8：仅当当前值仍等于我们上次写入的 patched 时才回写，避免误写被释放/复用的内存 */
		if (puc_rd_u32((const void *)puc_saved[i].addr) != puc_saved[i].patched) {
			if (!skip_addr)
				skip_addr = puc_saved[i].addr;
			skip++;
			puc_saved[i].addr = 0;
			continue;
		}
		WRITE_ONCE(*(u32 *)puc_saved[i].addr, puc_saved[i].orig);
		puc_saved[i].addr = 0;
		done++;
	}
	WRITE_ONCE(puc_saved_n, 0);
	*restored = done;
	*skipped = skip;
	*first_skip = skip_addr;
}

static void puc_restore_log(int done, int skip, unsigned long first_skip)
{
	if (skip)
		pr_warn("cvchg: restore skipped %d row(s) (value changed, first=%px)\n",
			skip, (void *)first_skip);
	if (done)
		pr_info("cvchg: ladder table restored (%d rows)\n", done);
}

static void puc_restore_all(void)
{
	int done = 0, skip = 0;
	unsigned long flags, first_skip = 0;

	puc_lock(&flags);
	puc_restore_all_locked(&done, &skip, &first_skip);
	puc_unlock(flags);
	puc_restore_log(done, skip, first_skip);
}

/* ladder_hook 参数：写 1 = 允许改写（不清 poison，清 poison 需写 ladder_reset=1）；
 * 写 0 = 在同一 puc_lock 下置 0 并恢复原表，彻底消除与 puc_pre 的 TOCTOU 竞态。*/
static int puc_hook_set(const char *val, const struct kernel_param *kp)
{
	int v = 0, ret = kstrtoint(val, 0, &v);
	int done = 0, skip = 0;
	unsigned long flags, first_skip = 0;

	if (ret)
		return ret;
	if (v) {
		puc_lock(&flags);
		WRITE_ONCE(ladder_hook, 1);
		puc_unlock(flags);
	} else {
		puc_lock(&flags);
		WRITE_ONCE(ladder_hook, 0);
		puc_restore_all_locked(&done, &skip, &first_skip);
		puc_unlock(flags);
		puc_restore_log(done, skip, first_skip);
	}
	return 0;
}

static int puc_hook_get(char *buf, const struct kernel_param *kp)
{
	int n = int_str(buf, READ_ONCE(ladder_hook));

	buf[n++] = '\n';
	return n;
}

/* 读路径统一经 puc_rd 逐行校验（仅占 20B 栈帧，避免在 kprobe 栈上分配 640B 数组），
 * 先全表校验再持锁原子保存并写入，任一异常均跳过或 fail-closed。*/
static int puc_pre(struct kprobe *kp, struct pt_regs *regs)
{
	unsigned long puc = (unsigned long)regs->regs[0];
	unsigned long desc, rows;
	u32 num, prev_ibus = 0, row[5];
	int want, i;

	if (!READ_ONCE(ladder_hook) || !kaddr_valid(puc) || (puc & 7))
		return 0;

	atomic_inc(&puc_calls);

	if (atomic_read(&puc_poisoned) && !READ_ONCE(ladder_force))
		return 0;

	desc = puc_rd_u64((const void *)(puc + (unsigned long)g_desc_off));
	if (!kaddr_valid(desc) || (desc & 7))
		return puc_skip(1, "curve_desc ptr", 0, (u32)desc);
	rows = puc_rd_u64((const void *)desc);
	num  = puc_rd_u32((const void *)(desc + 0x8));
	if (!kaddr_valid(rows) || (rows & 3))
		return puc_skip(2, "rows ptr", num, (u32)rows);
	if (num < 1 || num > PUC_MAXROWS)
		return puc_skip(3, "num out of range", num, PUC_MAXROWS);

	/* 全表逐行校验：
	 * 行布局（共 0x14 = 20B，5×u32，struct puc_strategy_data 源码确认）：
	 *   row[0] (+0x00): target_vbus (mV, 合法 0..22000，兼容 11V/15V/20V)
	 *   row[1] (+0x04): target_vbat (mV, 合法 3800..4700；11 款机型 normal_high 允许局部微降)
	 *   row[2] (+0x08): target_ibus (mA, 合法 0..20000，逐行单调不增；54 机型 93586 张表 100% 满足)
	 *   row[3] (+0x0c): flags（仅低 3 位有效，末档 bit0 必须置 1）
	 *   row[4] (+0x10): target_time
	 * 循环正常结束时，row[0..4] 即为末档行（num - 1）。*/
	for (i = 0; i < (int)num; i++) {
		puc_rd(row, (const void *)(rows + (unsigned long)i * PUC_ROW_SZ), PUC_ROW_SZ);
		if (row[1] < 3800 || row[1] > 4700 || row[2] > 20000 ||
		    row[0] > 22000 || (row[3] & ~7u))
			return puc_skip(4, "row range", num, row[1]);
		if (i && row[2] > prev_ibus)
			return puc_skip(5, "row order", num, row[2]);
		prev_ibus = row[2];
	}
	if (!(row[3] & 1u))
		return puc_skip(6, "last flag bit0 not set", num, row[3]);

	want = READ_ONCE(ladder_vbat);

	if (READ_ONCE(ladder_probe) && (atomic_read(&puc_calls) % 50) == 0)
		pr_info("cvchg: puc num=%u last=[%u %u %u %u]\n",
			num, row[0], row[1], row[2], row[3]);

	/* 末档 target_vbat 改写（解除 curve exit，支持已保存槽位 [orig, 4600] 双向热更新）：
	 * 二次检查 ladder_hook + 保存原值 + 写入同一把锁 */
	if (row[1] >= 4000 && want >= 4400 && want <= 4600 &&
	    (want > (int)row[1] || (want < (int)row[1] && READ_ONCE(puc_saved_n) > 0))) {
		unsigned long a = rows + (unsigned long)(num - 1) * PUC_ROW_SZ + PUC_ROW_VBAT;
		unsigned long flags;
		u32 cur_vbat = row[1];
		bool did_patch = false;
		bool table_full = false;

		puc_lock(&flags);
		if (READ_ONCE(ladder_hook) &&
		    (!atomic_read(&puc_poisoned) || READ_ONCE(ladder_force))) {
			struct puc_save *ent;

			cur_vbat = puc_rd_u32((const void *)a);
			ent = puc_find_saved_locked(a);
			if (ent) {
				if ((cur_vbat == ent->patched || cur_vbat == ent->orig) &&
				    want >= (int)ent->orig && want <= 4600 &&
				    want != (int)cur_vbat) {
					ent->patched = (u32)want;
					WRITE_ONCE(*(u32 *)a, (u32)want);
					did_patch = true;
				}
			} else if (cur_vbat >= 4000 && want > (int)cur_vbat && want <= 4600) {
				if (puc_save_orig_locked(a, cur_vbat, (u32)want)) {
					WRITE_ONCE(*(u32 *)a, (u32)want);
					did_patch = true;
				} else {
					table_full = true;
				}
			}
		}
		puc_unlock(flags);

		if (table_full)
			puc_poison("save table full");
		if (did_patch) {
			atomic_inc(&puc_patch);
			pr_info("cvchg: puc last row vbat %u -> %d (num=%u)\n",
				cur_vbat, want, num);
		}
	}

	return 0;
}

/* 确认注入点确实落在函数入口（避免 OTA 后 offset 落到函数中段）*/
static bool puc_entry_ok(u32 insn)
{
	/* 只接受"函数入口风格"的首指令（AArch64 编码精确掩码）：
	 *   paciasp 0xD503233F / pacibsp 0xD503237F
	 *   bti c 0xD503245F / bti j 0xD503249F / bti jc 0xD50324DF
	 *   stp x29,x30,[sp,#-N]!  (insn & 0xFFC07FFF) == 0xA9807BFD
	 *   sub sp,sp,#N           (insn & 0xFF8003FF) == 0xD10003FF  <- 必须 Rn=Rd=SP
	 *   mov x29,sp             0x910003FD */
	switch (insn) {
	case 0xD503233F:
	case 0xD503237F:
	case 0xD503245F:
	case 0xD503249F:
	case 0xD50324DF:
	case 0x910003FD:
		return true;
	default:
		break;
	}
	if ((insn & 0xFFC07FFFu) == 0xA9807BFDu)
		return true;
	if ((insn & 0xFF8003FFu) == 0xD10003FFu)
		return true;
	return false;
}

static struct kprobe puc_kp = {
	.symbol_name = "puc_strategy_get_data",
	.offset      = PUC_DUP_DELTA,
	.pre_handler = puc_pre,
};

static bool puc_kp_ok;

static int puc_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;

	n += int_str(buf + n, atomic_read(&puc_calls));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&puc_patch));
	buf[n++] = ' ';
	n += int_str(buf + n, puc_kp_ok ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&puc_poisoned));
	buf[n++] = ' ';
	n += int_str(buf + n, g_ladder_src);
	buf[n++] = ' ';
	n += int_str(buf + n, g_desc_off);
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&puc_skipped));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&puc_skip_reason));
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops puc_stat_ops = { .get = puc_stat_get };
module_param_cb(puc_stat, &puc_stat_ops, NULL, 0444);
MODULE_PARM_DESC(puc_stat, "read: calls patched kprobe_ok poisoned ladder_src desc_off skipped skip_reason");

/* ============================================================================
 * 钩子 C：WARM 温区门槛运行期可逆改写（warm_hook，固定 44.0℃ -> 50.0℃）
 *
 * 背景（反汇编 C15.126 ~ C17.101 全部 7 版 oplus_chg_v2.ko 确认）：
 *   - UFCS / PPS 的 44.5℃ 触发 SWITCH_TEMP_RANGE(0x13)、44.5℃ 进入 WARM(0x11) 投
 *     CHG_FULL_WARM_VOTER、以及重入检查 shell_temp > 43.0℃ 投 BATT_TEMP_VOTER 锁死 5V，
 *     全部同源读取堆结构体 chip->limits 中的一对相邻配置字段：
 *       default_*_normal_high_temp (初值 440) 与 *_normal_high_temp (初值 440，紧邻 +4 为
 *       *_batt_over_high_temp = 510，紧邻 -4 为 *_normal_low_temp = 350)。
 *   - oplus_chg_v2.ko 在 vendor_dlkm 极早期即完成 probe()，运行期不再调用 OF 读取函数，
 *     因此无法在用户态启动后靠 kretprobe(of_property_read_variable_u32_array) 拦截；
 *     改为运行期直接定位并改写堆上该对字段，同时保留 51.0℃+ 原厂过温强杀，且支持
 *     warm_hook=0 / 高温 50℃ 交还 / rmmod 时持锁原子写回原值 440（零残留）。
 *
 * 跨版本零硬编码自定位（7/7 版本 × UFCS/PPS = 14/14 静态验证零误判）：
 *   1) 对 oplus_{ufcs,pps}_monitor_work 扫至下一个 paciasp/pacibsp（上限 4608 指令）：
 *      全函数唯一出现成对滞回三指令：
 *        ldr wR, [xBase, #nh] ; add wR, wR, #10 ; str wR, [xBase, #nh]
 *        ldr wR, [xBase, #nh] ; sub wR, wR, #10 ; str wR, [xBase, #nh]
 *      的偏移即 nh_off；向 nh_off 重复回写的源偏移即 def_off（delta = nh_off - def_off）。
 *   2) 为覆盖“冷插电在 44~49℃ 尚未进入 monitor_work 就先被重入检查拦截”的边界，额外解析：
 *      - UFCS：oplus_ufcs_gauge_update_work（7/7 存在，5V 下每 5s 运行）中 ldr+sub #10 偏移；
 *      - PPS ：oplus_pps_charge_allow_check（7/7 存在，重入前执行）中 ldr+sub #10 最大偏移；
 *      用同一 delta 推出 def_off，与 monitor_work 共享同一个协议槽位（指向同一堆地址）。
 * ==========================================================================*/
#define WARM_TARGET_TEMP      495	/* 全机型/全协议统一 49.5℃ 安全上限（保留原厂 500/510/530 OVER_HIGH 红线，同时保证 35.0℃ 壳温注入满足 |ΔT|<=14.9℃）*/
#define WARM_SCAN_MAX_INSNS   6144	/* 0x6000B，覆盖高通/天玑 C14~C17 超长 monitor_work（实测最高 4961 条）*/
#define WARM_SUB10_MAX_INSNS  256	/* 0x400B，覆盖 gauge_update / allow_check */
#define WARM_MAX_CANDS        16

enum {
	WARM_SLOT_UFCS = 0,
	WARM_SLOT_PPS  = 1,
	WARM_SLOT_VOOC = 2,
	WARM_SLOT_VPHY = 3,
	WARM_SLOT_NUM  = 4,
};

struct warm_slot {
	const char *tag;
	unsigned long def_addr;
	unsigned long nh_addr;
	s32 orig_def;
	s32 over_high;
	s32 target_temp;
	bool captured;
	bool active;
};

static struct warm_slot warm_slots[WARM_SLOT_NUM] = {
	[WARM_SLOT_UFCS] = { .tag = "ufcs" },
	[WARM_SLOT_PPS]  = { .tag = "pps"  },
	[WARM_SLOT_VOOC] = { .tag = "vooc" },
	[WARM_SLOT_VPHY] = { .tag = "vphy" },
};

static atomic_t warm_lockv   = ATOMIC_INIT(0);
static atomic_t warm_calls   = ATOMIC_INIT(0);
static atomic_t warm_patched = ATOMIC_INIT(0);
static atomic_t warm_skipped = ATOMIC_INIT(0);

static inline void warm_lock(unsigned long *flags)  { cv_irq_lock(&warm_lockv, flags); }
static inline void warm_unlock(unsigned long flags) { cv_irq_unlock(&warm_lockv, flags); }

static int warm_hook;   /* 0/1，默认 0，由 cvchg.sh 控制 */
static int warm_hook_set(const char *val, const struct kernel_param *kp);
static int warm_hook_get(char *buf, const struct kernel_param *kp);
static const struct kernel_param_ops warm_hook_ops = {
	.set = warm_hook_set,
	.get = warm_hook_get,
};
module_param_cb(warm_hook, &warm_hook_ops, &warm_hook, 0644);
MODULE_PARM_DESC(warm_hook, "1 = raise UFCS/PPS WARM threshold 44.0->50.0C; 0 = restore (default 0)");

static bool warm_debug;
module_param(warm_debug, bool, 0644);
MODULE_PARM_DESC(warm_debug, "1 = verbose kmsg for warm_hook");

/* 解析出的各注入点偏移 */
static int g_ufcs_mon_nh, g_ufcs_mon_def;
static int g_ufcs_gw_nh,  g_ufcs_gw_def;
static int g_pps_mon_nh,  g_pps_mon_def;
static int g_pps_ac_nh,   g_pps_ac_def;

static bool warm_ufcs_mon_ok, warm_ufcs_gw_ok;
static bool warm_pps_mon_ok,  warm_pps_ac_ok;

static inline bool a64_is_ldr_w(u32 w)   { return (w & 0xFFC00000u) == 0xB9400000u; }
static inline bool a64_is_str_w(u32 w)   { return (w & 0xFFC00000u) == 0xB9000000u; }
static inline bool a64_is_add_wi(u32 w)  { return (w & 0xFFC00000u) == 0x11000000u; }
static inline bool a64_is_sub_wi(u32 w)  { return (w & 0xFFC00000u) == 0x51000000u; }
static inline u32  a64_rd(u32 w)         { return w & 0x1Fu; }
static inline u32  a64_rn(u32 w)         { return (w >> 5) & 0x1Fu; }
static inline u32  a64_rm(u32 w)         { return (w >> 16) & 0x1Fu; }
static inline u32  a64_imm12(u32 w)      { return (w >> 10) & 0xFFFu; }
static inline bool a64_is_ret(u32 w)     { return (w & 0xFFFFFC1Fu) == 0xD65F0000u || w == 0xD65F0FFFu; }

static inline bool a64_is_branch(u32 w)
{
	u32 b = (w >> 24) & 0xFFu;

	return (b >= 0x14u && b <= 0x17u) || (b >= 0x94u && b <= 0x97u) ||
	       b == 0x54u || b == 0x34u || b == 0x35u || b == 0x36u || b == 0x37u ||
	       b == 0xB4u || b == 0xB5u || b == 0xB6u || b == 0xB7u || b == 0xD6u;
}

static inline bool a64_is_pac_entry(u32 w)
{
	return w == 0xD503233Fu || w == 0xD503237Fu;
}

/* 扫描函数前 24 条指令，收集持有 x0 参数的基址寄存器位图（x0 及 mov xR, x0 别名；
 * 兼容 Clang 19+ shrink-wrapping：函数入口非 paciasp 时允许跳过前 12 条内的首个本函数 paciasp） */
static u32 warm_scan_base_mask(unsigned long fn, int max_n)
{
	u32 mask = 1u << 0;
	int i, lim = max_n < 24 ? max_n : 24;
	bool saw_pac = a64_is_pac_entry(cv_rd32(fn));

	for (i = 0; i < lim; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if (i > 0 && a64_is_pac_entry(w)) {
			if (!saw_pac && i <= 12) {
				saw_pac = true;
				continue;
			}
			break;
		}
		if ((w & 0xFFFFFFE0u) == 0xAA0003E0u) {
			u32 rd = w & 0x1Fu;

			if (rd < 31)
				mask |= (1u << rd);
		}
	}
	return mask;
}

/* 统计函数有效指令数（遇下一函数 paciasp/pacibsp 停止，硬封顶 max_n；
 * 兼容 Clang 19+ shrink-wrapping：跳过前 12 条内延后出现的本函数自身 paciasp） */
static int warm_fn_insns(unsigned long fn, int max_n)
{
	int i;
	bool saw_pac;

	if (max_n <= 1)
		return max_n;
	saw_pac = a64_is_pac_entry(cv_rd32(fn));
	for (i = 1; i < max_n; i++) {
		if (a64_is_pac_entry(cv_rd32(fn + (unsigned long)i * 4))) {
			if (!saw_pac && i <= 12) {
				saw_pac = true;
				continue;
			}
			return i;
		}
	}
	return max_n;
}

/* 从 oplus_{ufcs,pps}_monitor_work 中反解 nh_off 与 def_off（零硬编码，fail-closed） */
static bool warm_scan_monitor_work(unsigned long fn, int *nh_out, int *def_out)
{
	int n_insns = warm_fn_insns(fn, WARM_SCAN_MAX_INSNS);
	u32 base_mask = warm_scan_base_mask(fn, n_insns);
	int add_offs[WARM_MAX_CANDS], sub_offs[WARM_MAX_CANDS];
	int n_add = 0, n_sub = 0;
	int def_offs[WARM_MAX_CANDS], def_cnts[WARM_MAX_CANDS];
	int n_def = 0;
	int nh_off = -1, nh_matches = 0;
	int best_def = -1, best_cnt = 0;
	int i, j, k;

	if (n_insns < 32)
		return false;

	/* 允许 ldr -> add/sub #10 -> str 之间穿插 0..2 条非分支、不覆写 rt/br 的指令
	 * （兼容 Linux 6.1 Clang 17 在 ldr 与 add/sub 间调度 adrp，同时保持 6.6/6.12/6.18 零误报） */
	for (i = 0; i + 2 < n_insns; i++) {
		u32 w0 = cv_rd32(fn + (unsigned long)i * 4);
		u32 rt, br;
		int off, d1, d2, op_idx = -1, op_kind = 0;

		if (!a64_is_ldr_w(w0))
			continue;
		br = a64_rn(w0);
		if (!(base_mask & (1u << br)))
			continue;
		rt = a64_rd(w0);
		off = (int)(a64_imm12(w0) * 4);

		for (d1 = 1; d1 <= 3 && i + d1 < n_insns; d1++) {
			u32 w1 = cv_rd32(fn + (unsigned long)(i + d1) * 4);

			if (a64_is_branch(w1))
				break;
			if (a64_is_add_wi(w1) && a64_rd(w1) == rt &&
			    a64_rn(w1) == rt && a64_imm12(w1) == 10u) {
				op_idx = i + d1;
				op_kind = 1;
				break;
			}
			if (a64_is_sub_wi(w1) && a64_rd(w1) == rt &&
			    a64_rn(w1) == rt && a64_imm12(w1) == 10u) {
				op_idx = i + d1;
				op_kind = -1;
				break;
			}
			if (!a64_is_str_w(w1) && (a64_rd(w1) == rt || a64_rd(w1) == br))
				break;
		}
		if (op_idx < 0)
			continue;

		for (d2 = 1; d2 <= 3 && op_idx + d2 < n_insns; d2++) {
			u32 w2 = cv_rd32(fn + (unsigned long)(op_idx + d2) * 4);

			if (a64_is_branch(w2))
				break;
			if (a64_is_str_w(w2) && a64_rn(w2) == br &&
			    a64_rd(w2) == rt && (int)(a64_imm12(w2) * 4) == off) {
				if (op_kind > 0) {
					if (n_add < WARM_MAX_CANDS)
						add_offs[n_add++] = off;
				} else {
					if (n_sub < WARM_MAX_CANDS)
						sub_offs[n_sub++] = off;
				}
				break;
			}
			if (!a64_is_str_w(w2) && (a64_rd(w2) == rt || a64_rd(w2) == br))
				break;
		}
	}

	/* 必须恰有 1 个偏移同时存在 +10 与 -10 滞回读写 */
	for (i = 0; i < n_add; i++) {
		bool in_sub = false, dup = false;

		for (j = 0; j < i; j++)
			if (add_offs[j] == add_offs[i])
				dup = true;
		if (dup)
			continue;
		for (j = 0; j < n_sub; j++)
			if (sub_offs[j] == add_offs[i]) {
				in_sub = true;
				break;
			}
		if (in_sub) {
			nh_off = add_offs[i];
			nh_matches++;
		}
	}
	if (nh_matches != 1 || nh_off < 0x100)
		return false;

	/* 反向追踪所有 str wR, [xBase, #nh_off] 的源 ldr wR, [xBase, #doff] */
	for (i = 0; i < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);
		u32 treg, br;
		int low_k;

		if (!a64_is_str_w(w))
			continue;
		br = a64_rn(w);
		if (!(base_mask & (1u << br)) || (int)(a64_imm12(w) * 4) != nh_off)
			continue;
		treg = a64_rd(w);
		low_k = i > 13 ? i - 13 : 0;
		for (k = i - 1; k >= low_k; k--) {
			u32 wk = cv_rd32(fn + (unsigned long)k * 4);

			if (a64_is_ldr_w(wk) && a64_rd(wk) == treg) {
				if (a64_rn(wk) == br) {
					int doff = (int)(a64_imm12(wk) * 4);
					int diff = nh_off - doff;

					if (diff >= 0x18 && diff <= 0x80) {
						bool found = false;

						for (j = 0; j < n_def; j++) {
							if (def_offs[j] == doff) {
								def_cnts[j]++;
								found = true;
								break;
							}
						}
						if (!found && n_def < WARM_MAX_CANDS) {
							def_offs[n_def] = doff;
							def_cnts[n_def] = 1;
							n_def++;
						}
					}
				}
				break;
			}
			/* 若目标寄存器被算术/立即数/mov 覆写则终止该条回溯 */
			if (((wk & 0x7F800000u) == 0x11000000u ||
			     (wk & 0x7F800000u) == 0x51000000u ||
			     (wk & 0x7F800000u) == 0x52800000u) && a64_rd(wk) == treg)
				break;
			if ((wk & 0xFFE0FFE0u) == 0x2A0003E0u && a64_rd(wk) == treg)
				break;
		}
	}

	for (j = 0; j < n_def; j++) {
		if (def_cnts[j] > best_cnt) {
			best_cnt = def_cnts[j];
			best_def = def_offs[j];
		}
	}
	if (best_cnt < 2 || best_def < 0)
		return false;

	*nh_out = nh_off;
	*def_out = best_def;
	return true;
}

/* ColorOS 17.0.2.30x+ 驱动把温区状态机从 monitor_work 拆入 set_current_temp_normal_range(chip)：
 *  1) 函数体内恰有 1 处 ldr wR,[xBase,#nh] -> (0..2非分支非覆写指令) -> sub wR,wR,#10 -> str wR,[xBase,#nh]；
 *  2) 反向追踪 str wR,[xBase,#nh] 到源 ldr wR,[xBase,#def]，要求 nh - def ∈ [0x18, 0x80] 且出现 >= 2 次。 */
static bool warm_scan_normal_range(unsigned long fn, int *nh_out, int *def_out)
{
	int n_insns = warm_fn_insns(fn, 1024);
	u32 base_mask = warm_scan_base_mask(fn, n_insns);
	int sub_offs[WARM_MAX_CANDS];
	int n_sub = 0;
	int def_offs[WARM_MAX_CANDS], def_cnts[WARM_MAX_CANDS];
	int n_def = 0;
	int nh_off = -1, nh_uniq = 0;
	int best_def = -1, best_cnt = 0;
	int i, j, k;

	if (n_insns < 32)
		return false;

	for (i = 0; i + 2 < n_insns; i++) {
		u32 w0 = cv_rd32(fn + (unsigned long)i * 4);
		u32 rt, br;
		int off, d1, d2, op_idx = -1;

		if (!a64_is_ldr_w(w0))
			continue;
		br = a64_rn(w0);
		if (!(base_mask & (1u << br)))
			continue;
		rt = a64_rd(w0);
		off = (int)(a64_imm12(w0) * 4);

		for (d1 = 1; d1 <= 3 && i + d1 < n_insns; d1++) {
			u32 w1 = cv_rd32(fn + (unsigned long)(i + d1) * 4);

			if (a64_is_branch(w1))
				break;
			if (a64_is_sub_wi(w1) && a64_rd(w1) == rt &&
			    a64_rn(w1) == rt && a64_imm12(w1) == 10u) {
				op_idx = i + d1;
				break;
			}
			if (!a64_is_str_w(w1) && (a64_rd(w1) == rt || a64_rd(w1) == br))
				break;
		}
		if (op_idx < 0)
			continue;

		for (d2 = 1; d2 <= 3 && op_idx + d2 < n_insns; d2++) {
			u32 w2 = cv_rd32(fn + (unsigned long)(op_idx + d2) * 4);

			if (a64_is_branch(w2))
				break;
			if (a64_is_str_w(w2) && a64_rn(w2) == br &&
			    a64_rd(w2) == rt && (int)(a64_imm12(w2) * 4) == off) {
				if (n_sub < WARM_MAX_CANDS)
					sub_offs[n_sub++] = off;
				break;
			}
			if (!a64_is_str_w(w2) && (a64_rd(w2) == rt || a64_rd(w2) == br))
				break;
		}
	}

	for (i = 0; i < n_sub; i++) {
		bool dup = false;

		for (j = 0; j < i; j++)
			if (sub_offs[j] == sub_offs[i])
				dup = true;
		if (dup)
			continue;
		nh_off = sub_offs[i];
		nh_uniq++;
	}
	if (nh_uniq != 1 || nh_off < 0x100)
		return false;

	for (i = 0; i < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);
		u32 treg, br;
		int low_k;

		if (!a64_is_str_w(w))
			continue;
		br = a64_rn(w);
		if (!(base_mask & (1u << br)) || (int)(a64_imm12(w) * 4) != nh_off)
			continue;
		treg = a64_rd(w);
		low_k = i > 15 ? i - 15 : 0;
		for (k = i - 1; k >= low_k; k--) {
			u32 wk = cv_rd32(fn + (unsigned long)k * 4);

			if (a64_is_ldr_w(wk) && a64_rd(wk) == treg) {
				if (a64_rn(wk) == br) {
					int doff = (int)(a64_imm12(wk) * 4);
					int diff = nh_off - doff;

					if (diff >= 0x18 && diff <= 0x80) {
						bool found = false;

						for (j = 0; j < n_def; j++) {
							if (def_offs[j] == doff) {
								def_cnts[j]++;
								found = true;
								break;
							}
						}
						if (!found && n_def < WARM_MAX_CANDS) {
							def_offs[n_def] = doff;
							def_cnts[n_def] = 1;
							n_def++;
						}
					}
				}
				break;
			}
			if (((wk & 0x7F800000u) == 0x11000000u ||
			     (wk & 0x7F800000u) == 0x51000000u ||
			     (wk & 0x7F800000u) == 0x52800000u) && a64_rd(wk) == treg)
				break;
			if ((wk & 0xFFE0FFE0u) == 0x2A0003E0u && a64_rd(wk) == treg)
				break;
		}
	}

	for (j = 0; j < n_def; j++) {
		if (def_cnts[j] > best_cnt) {
			best_cnt = def_cnts[j];
			best_def = def_offs[j];
		}
	}
	if (best_cnt < 2 || best_def < 0)
		return false;

	*nh_out = nh_off;
	*def_out = best_def;
	return true;
}

/* 第三级回退：针对未来固件将 reset_temp_range 完全外联、不再内联入 set_current_temp_normal_range 的场景。
 *  1) 扫描 oplus_{ufcs,pps}_init_normal_high_temp_range(chip=x0, temp=w1) 中紧跟 cmn #-22 / cmp w1 的
 *     连续 ldr wR,[x0,#o]（2..4 项），最大偏移即 nh_off；
 *  2) 追踪叶函数 oplus_{ufcs,pps}_reset_temp_range(chip=x0)（至首个 ret），定位精确拷贝到 nh_off 的源 def_off。 */
static bool warm_scan_init_and_reset(unsigned long fn_init, unsigned long fn_rst,
				     int *nh_out, int *def_out)
{
	u32 base_init = warm_scan_base_mask(fn_init, 48);
	u32 base_rst  = warm_scan_base_mask(fn_rst, 48);
	int offs[8], n_offs = 0;
	int reg_w[32], reg_x[32], reg_addr[32];
	int nh_off = -1, def_off = -1;
	int i, j, d;

	if (!fn_init || !fn_rst)
		return false;

	for (i = 0; i < 48; i++) {
		u32 w = cv_rd32(fn_init + (unsigned long)i * 4);
		u32 rt;
		int o;
		bool cmp_ok = false, dup = false;

		if (i > 0 && a64_is_pac_entry(w))
			break;
		if (a64_is_str_w(w))
			break;
		if ((w & 0xFFC00000u) == 0x91000000u && (base_init & (1u << a64_rn(w))))
			break;
		if (!a64_is_ldr_w(w) || !(base_init & (1u << a64_rn(w))))
			continue;
		rt = a64_rd(w);
		o = (int)(a64_imm12(w) * 4);
		if (o < 0x100)
			continue;
		for (d = 1; d <= 4 && i + d < 48; d++) {
			u32 wd = cv_rd32(fn_init + (unsigned long)(i + d) * 4);

			if (a64_is_ret(wd))
				break;
			if ((wd & 0xFFFFFC1Fu) == 0x3100581Fu && a64_rn(wd) == rt) {
				cmp_ok = true;
				break;
			}
			if ((wd & 0xFFE0FC1Fu) == 0x6B00001Fu &&
			    ((a64_rn(wd) == rt && a64_rm(wd) == 1u) ||
			     (a64_rn(wd) == 1u && a64_rm(wd) == rt))) {
				cmp_ok = true;
				break;
			}
		}
		if (!cmp_ok)
			continue;
		for (j = 0; j < n_offs; j++)
			if (offs[j] == o)
				dup = true;
		if (!dup && n_offs < 8)
			offs[n_offs++] = o;
	}
	if (n_offs < 2 || n_offs > 4)
		return false;
	for (i = 0; i < n_offs; i++) {
		for (j = i + 1; j < n_offs; j++) {
			if (offs[j] < offs[i]) {
				int tmp = offs[i];

				offs[i] = offs[j];
				offs[j] = tmp;
			}
		}
	}
	nh_off = offs[n_offs - 1];
	if (nh_off - offs[n_offs - 2] != 4)
		return false;

	for (i = 0; i < 32; i++) {
		reg_w[i] = -1;
		reg_x[i] = -1;
		reg_addr[i] = -1;
	}
	for (i = 0; i < 48; i++) {
		u32 w = cv_rd32(fn_rst + (unsigned long)i * 4);
		u32 rn = a64_rn(w), rd = a64_rd(w);

		if (i > 0 && a64_is_pac_entry(w))
			break;
		if (a64_is_ret(w))
			break;
		if ((w & 0xFFC00000u) == 0x91000000u && (base_rst & (1u << rn))) {
			reg_addr[rd] = (int)a64_imm12(w);
			reg_w[rd] = -1;
			reg_x[rd] = -1;
		} else if (a64_is_ldr_w(w)) {
			if (base_rst & (1u << rn))
				reg_w[rd] = (int)(a64_imm12(w) * 4);
			else if (reg_addr[rn] >= 0 && a64_imm12(w) == 0u)
				reg_w[rd] = reg_addr[rn];
			else
				reg_w[rd] = -1;
			reg_x[rd] = -1;
			reg_addr[rd] = -1;
		} else if ((w & 0xFFC00000u) == 0xF9400000u) {
			if (base_rst & (1u << rn))
				reg_x[rd] = (int)(a64_imm12(w) * 8);
			else if (reg_addr[rn] >= 0 && a64_imm12(w) == 0u)
				reg_x[rd] = reg_addr[rn];
			else
				reg_x[rd] = -1;
			reg_w[rd] = -1;
			reg_addr[rd] = -1;
		} else if ((w & 0xFFE00C00u) == 0xF8400000u) {
			int simm9 = (int)((w >> 12) & 0x1FFu);

			if (simm9 & 0x100)
				simm9 -= 0x200;
			reg_x[rd] = (reg_addr[rn] >= 0) ? (reg_addr[rn] + simm9) : -1;
			reg_w[rd] = -1;
			reg_addr[rd] = -1;
		} else if (a64_is_str_w(w)) {
			int dst = (base_rst & (1u << rn)) ? (int)(a64_imm12(w) * 4) :
				  ((reg_addr[rn] >= 0 && a64_imm12(w) == 0u) ? reg_addr[rn] : -1);

			if (dst == nh_off && reg_w[rd] >= 0) {
				def_off = reg_w[rd];
				break;
			}
		} else if ((w & 0xFFC00000u) == 0xF9000000u) {
			int dst = (base_rst & (1u << rn)) ? (int)(a64_imm12(w) * 8) :
				  ((reg_addr[rn] >= 0 && a64_imm12(w) == 0u) ? reg_addr[rn] : -1);

			if (dst >= 0 && reg_x[rd] >= 0) {
				if (dst == nh_off) {
					def_off = reg_x[rd];
					break;
				}
				if (dst + 4 == nh_off) {
					def_off = reg_x[rd] + 4;
					break;
				}
			}
		}
	}
	if (def_off < 0 || (nh_off - def_off) < 0x18 || (nh_off - def_off) > 0x80)
		return false;

	*nh_out = nh_off;
	*def_out = def_off;
	return true;
}

/* 扫描 monitor_work 序言前 24 条指令，查找唯一 sub xRd, x0, #imm（container_of 偏移） */
static bool warm_scan_work_off(unsigned long fn, int *work_off)
{
	int found = -1, cnt = 0, i;

	for (i = 0; i < 24; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if (i > 0 && a64_is_pac_entry(w))
			break;
		if ((w & 0xFFC003E0u) == 0xD1000000u) {
			u32 rd = w & 0x1Fu;
			int imm = (int)((w >> 10) & 0xFFFu);

			if (rd != 31u && imm >= 0x80) {
				found = imm;
				cnt++;
			}
		}
	}
	if (cnt != 1 || found < 0x80)
		return false;
	*work_off = found;
	return true;
}

/* 从 gauge_update_work / charge_allow_check 中找 ldr wR,[xBase,#off]; sub wR,wR,#10 最大偏移 */
static bool warm_scan_sub10(unsigned long fn, int *nh_out)
{
	int n_insns = warm_fn_insns(fn, WARM_SUB10_MAX_INSNS);
	u32 base_mask = warm_scan_base_mask(fn, n_insns);
	int best = -1;
	int i;

	if (n_insns < 16)
		return false;

	for (i = 0; i + 1 < n_insns; i++) {
		u32 w0 = cv_rd32(fn + (unsigned long)i * 4);
		u32 w1;

		if (!a64_is_ldr_w(w0))
			continue;
		if (!(base_mask & (1u << a64_rn(w0))))
			continue;
		w1 = cv_rd32(fn + (unsigned long)(i + 1) * 4);
		if (a64_is_sub_wi(w1) && a64_imm12(w1) == 10u &&
		    a64_rn(w1) == a64_rd(w0) && a64_rd(w1) == a64_rd(w0)) {
			int off = (int)(a64_imm12(w0) * 4);

			if (off > best)
				best = off;
		}
	}
	if (best < 0x100)
		return false;
	*nh_out = best;
	return true;
}

/* 写前对单个协议槽位做四重连续内存值域校验并写目标温度（需已持 warm_lock） */
static int warm_apply_slot_locked(struct warm_slot *s, unsigned long def_a,
				  unsigned long nh_a, unsigned long hi_a,
				  s32 *out_lo, s32 *out_hi,
				  s32 *out_def, s32 *out_tgt)
{
	s32 v_lo, v_nh, v_hi, v_def, tgt;

	if (!s->captured) {
		/* ColorOS 17.0.2.30x+ 在 normal_low_temp 与 normal_high_temp 间新增了 2 个可选子温区
		 * （normal_mid / normal_high_pre），DT 未配置时内核填 -EINVAL (-22)，顺次向前回退读取。 */
		v_lo  = (s32)puc_rd_u32((const void *)(nh_a - 4));
		if (v_lo == -22)
			v_lo = (s32)puc_rd_u32((const void *)(nh_a - 8));
		if (v_lo == -22)
			v_lo = (s32)puc_rd_u32((const void *)(nh_a - 12));
		v_nh  = (s32)puc_rd_u32((const void *)nh_a);
		v_hi  = (s32)puc_rd_u32((const void *)hi_a);
		v_def = (s32)puc_rd_u32((const void *)def_a);
		/* 全机型/全协议统一写 495(49.5℃)，保留原厂 500/510/530 OVER_HIGH 过温强杀红线 */
		tgt = (v_hi > WARM_TARGET_TEMP) ? WARM_TARGET_TEMP : (v_hi - 5);

		/* 四重连续字段指纹校验（fail-closed）：
		 *  - normal_low_temp   ∈ [250, 420] (实机 350，兼容跳过 -22 未启用子温区)
		 *  - normal_high_temp  ∈ [400, 480] (实机 440, 允许 ±10 滞回)
		 *  - batt_over_high    ∈ [480, 560] (实机 500/510/530)
		 *  - default_nh_temp   ∈ [410, 470] (实机 440)
		 *  - 严格单调：v_lo < v_def < tgt < v_hi */
		if (v_lo < 250 || v_lo > 420 ||
		    v_nh < 400 || v_nh > 480 ||
		    v_hi < 480 || v_hi > 560 ||
		    v_def < 410 || v_def > 470 ||
		    !(v_lo < v_def && v_def < tgt && tgt < v_hi)) {
			return -1;
		}
		s->def_addr    = def_a;
		s->nh_addr     = nh_a;
		s->orig_def    = v_def;
		s->over_high   = v_hi;
		s->target_temp = tgt;
		s->captured    = true;
		*out_lo  = v_lo;
		*out_hi  = v_hi;
		*out_def = v_def;
		*out_tgt = tgt;
	} else {
		/* 地址一致性校验（防异常指针漂移） */
		if (s->def_addr != def_a || s->nh_addr != nh_a)
			return -2;
		*out_lo  = (s32)puc_rd_u32((const void *)(s->nh_addr - 4));
		*out_hi  = s->over_high;
		*out_def = s->orig_def;
		*out_tgt = s->target_temp;
	}

	if (!s->active) {
		WRITE_ONCE(*(s32 *)s->def_addr, s->target_temp);
		WRITE_ONCE(*(s32 *)s->nh_addr, s->target_temp);
		s->active = true;
		return 1;
	}
	/* 若内核在温区边界做了微调且仍开启 warm_hook，确保 default 保持目标值 */
	if ((s32)puc_rd_u32((const void *)s->def_addr) != s->target_temp)
		WRITE_ONCE(*(s32 *)s->def_addr, s->target_temp);
	return 0;
}

/* 恢复指定范围 [start, end) 的已激活协议槽位（调用方必须已持 warm_lock，临界区内禁止 printk） */
static void warm_restore_range_locked(int start, int end, int *restored, int *skipped)
{
	int i, done = 0, skip = 0;

	for (i = start; i < end && i < WARM_SLOT_NUM; i++) {
		struct warm_slot *s = &warm_slots[i];
		s32 cur_def, cur_nh, tgt;

		if (!s->captured || !s->active)
			continue;
		cur_def = (s32)puc_rd_u32((const void *)s->def_addr);
		cur_nh  = (s32)puc_rd_u32((const void *)s->nh_addr);
		tgt     = s->target_temp;
		/* 仅当内存仍在预期改写值范围内（nh 允许 ±20 滞回）时回写，防误写释放内存 */
		if (cur_def == tgt &&
		    cur_nh >= tgt - 20 && cur_nh <= tgt + 20) {
			WRITE_ONCE(*(s32 *)s->def_addr, s->orig_def);
			WRITE_ONCE(*(s32 *)s->nh_addr, s->orig_def);
			done++;
		} else {
			skip++;
		}
		s->active = false;
	}
	*restored = done;
	*skipped = skip;
}

static void warm_restore_all_locked(int *restored, int *skipped)
{
	warm_restore_range_locked(0, WARM_SLOT_NUM, restored, skipped);
}

static void warm_restore_log(int done, int skip)
{
	if (skip)
		pr_warn("cvchg: warm restore skipped %d slot(s) (value changed)\n", skip);
	if (done)
		pr_info("cvchg: warm threshold restored (%d slot(s))\n", done);
}

static void warm_restore_all(void)
{
	int done = 0, skip = 0;
	unsigned long flags;

	warm_lock(&flags);
	warm_restore_all_locked(&done, &skip);
	warm_unlock(flags);
	warm_restore_log(done, skip);
}

static void warm_handle_gated(int slot_idx, unsigned long base, int nh_off, int def_off,
			      int hi_off, const int *gate_var)
{
	struct warm_slot *s = &warm_slots[slot_idx];
	unsigned long def_a, nh_a, hi_a, flags;
	s32 v_lo = 0, v_hi = 0, v_def = 0, v_tgt = WARM_TARGET_TEMP;
	int rc = 0;

	if (!READ_ONCE(*gate_var) || !kaddr_valid(base) || (base & 7))
		return;

	atomic_inc(&warm_calls);

	def_a = base + (unsigned long)def_off;
	nh_a  = base + (unsigned long)nh_off;
	hi_a  = base + (unsigned long)hi_off;
	if (!kaddr_valid(def_a) || (def_a & 3) ||
	    !kaddr_valid(nh_a) || (nh_a & 3) ||
	    !kaddr_valid(hi_a) || (hi_a & 3)) {
		atomic_inc(&warm_skipped);
		return;
	}

	/* 热路径免锁快速短路：已捕获且激活、地址一致且 default 仍等于 target_temp；
	 * 若内核在温区边界改写了 default_nh_temp，则穿透进锁内由 warm_apply_slot_locked() 自愈回写。 */
	if (READ_ONCE(s->active) && READ_ONCE(s->captured)) {
		unsigned long cap_def = READ_ONCE(s->def_addr);
		s32 cap_tgt = READ_ONCE(s->target_temp);

		if (cap_def == def_a && READ_ONCE(s->nh_addr) == nh_a &&
		    (s32)puc_rd_u32((const void *)cap_def) == cap_tgt)
			return;
	}

	warm_lock(&flags);
	if (READ_ONCE(*gate_var))
		rc = warm_apply_slot_locked(s, def_a, nh_a, hi_a, &v_lo, &v_hi, &v_def, &v_tgt);
	warm_unlock(flags);

	if (rc > 0) {
		atomic_inc(&warm_patched);
		pr_info("cvchg: warm %s patched %d -> %d (lo=%d hi=%d def=%px nh=%px)\n",
			s->tag, v_def, v_tgt, v_lo, v_hi,
			(void *)def_a, (void *)nh_a);
	} else if (rc < 0) {
		atomic_inc(&warm_skipped);
		if (READ_ONCE(warm_debug))
			pr_warn("cvchg: warm %s fingerprint skip rc=%d\n", s->tag, rc);
	}
}

static void warm_handle(int slot_idx, unsigned long base, int nh_off, int def_off)
{
	warm_handle_gated(slot_idx, base, nh_off, def_off, nh_off + 4, &warm_hook);
}

static int warm_ufcs_mon_pre(struct kprobe *kp, struct pt_regs *regs)
{
	warm_handle(WARM_SLOT_UFCS, (unsigned long)regs->regs[0], g_ufcs_mon_nh, g_ufcs_mon_def);
	return 0;
}

static int warm_ufcs_gw_pre(struct kprobe *kp, struct pt_regs *regs)
{
	warm_handle(WARM_SLOT_UFCS, (unsigned long)regs->regs[0], g_ufcs_gw_nh, g_ufcs_gw_def);
	return 0;
}

static int warm_pps_mon_pre(struct kprobe *kp, struct pt_regs *regs)
{
	warm_handle(WARM_SLOT_PPS, (unsigned long)regs->regs[0], g_pps_mon_nh, g_pps_mon_def);
	return 0;
}

static int warm_pps_ac_pre(struct kprobe *kp, struct pt_regs *regs)
{
	warm_handle(WARM_SLOT_PPS, (unsigned long)regs->regs[0], g_pps_ac_nh, g_pps_ac_def);
	return 0;
}

static struct kprobe warm_ufcs_mon_kp = {
	.symbol_name = "oplus_ufcs_monitor_work",
	.pre_handler = warm_ufcs_mon_pre,
};
static struct kprobe warm_ufcs_gw_kp = {
	.symbol_name = "oplus_ufcs_gauge_update_work",
	.pre_handler = warm_ufcs_gw_pre,
};
static struct kprobe warm_pps_mon_kp = {
	.symbol_name = "oplus_pps_monitor_work",
	.pre_handler = warm_pps_mon_pre,
};
static struct kprobe warm_pps_ac_kp = {
	.symbol_name = "oplus_pps_charge_allow_check",
	.pre_handler = warm_pps_ac_pre,
};

/* 通用温区开关切换：对 [start, end) 槽位执行原子重应用或恢复（UFCS/PPS 与 SVOOC 共用） */
static int warm_hook_set_range(const char *val, int *gate, int start, int end)
{
	int v = 0, ret = kstrtoint(val, 0, &v);
	int i, done = 0, skip = 0, reapplied = 0;
	bool reapplied_slot[WARM_SLOT_NUM] = { false };
	s32 reapplied_tgt[WARM_SLOT_NUM] = { 0 };
	unsigned long flags;

	if (ret)
		return ret;
	if (v) {
		warm_lock(&flags);
		WRITE_ONCE(*gate, 1);
		for (i = start; i < end; i++) {
			struct warm_slot *s = &warm_slots[i];

			if (s->captured && !s->active) {
				s32 cur_def = (s32)puc_rd_u32((const void *)s->def_addr);

				if (cur_def == s->orig_def) {
					WRITE_ONCE(*(s32 *)s->def_addr, s->target_temp);
					WRITE_ONCE(*(s32 *)s->nh_addr, s->target_temp);
					s->active = true;
					reapplied_slot[i] = true;
					reapplied_tgt[i] = s->target_temp;
					reapplied++;
				}
			}
		}
		warm_unlock(flags);
		if (reapplied) {
			atomic_add(reapplied, &warm_patched);
			for (i = start; i < end; i++) {
				if (reapplied_slot[i])
					pr_info("cvchg: warm %s re-applied -> %d\n",
						warm_slots[i].tag, reapplied_tgt[i]);
			}
		}
	} else {
		warm_lock(&flags);
		WRITE_ONCE(*gate, 0);
		warm_restore_range_locked(start, end, &done, &skip);
		warm_unlock(flags);
		warm_restore_log(done, skip);
	}
	return 0;
}

static int warm_hook_set(const char *val, const struct kernel_param *kp)
{
	return warm_hook_set_range(val, &warm_hook, 0, WARM_SLOT_VOOC);
}

static int warm_hook_get(char *buf, const struct kernel_param *kp)
{
	int n = int_str(buf, READ_ONCE(warm_hook));

	buf[n++] = '\n';
	return n;
}

static int warm_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;
	int u_ok = (warm_ufcs_mon_ok || warm_ufcs_gw_ok) ? 1 : 0;
	int p_ok = (warm_pps_mon_ok || warm_pps_ac_ok) ? 1 : 0;
	bool u_cap = READ_ONCE(warm_slots[WARM_SLOT_UFCS].captured);
	bool p_cap = READ_ONCE(warm_slots[WARM_SLOT_PPS].captured);

	/* 格式（15列，向后兼容前11列）：
	 * u_ok u_cap u_act u_orig p_ok p_cap p_act p_orig calls patched skipped u_tgt u_hi p_tgt p_hi */
	n += int_str(buf + n, u_ok);
	buf[n++] = ' ';
	n += int_str(buf + n, u_cap ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, READ_ONCE(warm_slots[WARM_SLOT_UFCS].active) ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, READ_ONCE(warm_slots[WARM_SLOT_UFCS].orig_def));
	buf[n++] = ' ';
	n += int_str(buf + n, p_ok);
	buf[n++] = ' ';
	n += int_str(buf + n, p_cap ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, READ_ONCE(warm_slots[WARM_SLOT_PPS].active) ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, READ_ONCE(warm_slots[WARM_SLOT_PPS].orig_def));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&warm_calls));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&warm_patched));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&warm_skipped));
	buf[n++] = ' ';
	n += int_str(buf + n, u_cap ? READ_ONCE(warm_slots[WARM_SLOT_UFCS].target_temp) : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, u_cap ? READ_ONCE(warm_slots[WARM_SLOT_UFCS].over_high) : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, p_cap ? READ_ONCE(warm_slots[WARM_SLOT_PPS].target_temp) : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, p_cap ? READ_ONCE(warm_slots[WARM_SLOT_PPS].over_high) : 0);
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops warm_stat_ops = { .get = warm_stat_get };
module_param_cb(warm_stat, &warm_stat_ops, NULL, 0444);
MODULE_PARM_DESC(warm_stat, "read: u_ok u_cap u_act u_orig p_ok p_cap p_act p_orig calls patched skipped u_tgt u_hi p_tgt p_hi");

static bool g_mod_sym_supported;

/* 优先使用模块限定前缀（oplus_chg_v2:sym）防同名 LOCAL 符号撞车，失败时回退无前缀 */
static int cv_register_kprobe_mod(struct kprobe *kp, const char *mod_sym, const char *plain_sym)
{
	int ret;

	kp->addr = NULL;
	kp->symbol_name = mod_sym;
	ret = register_kprobe(kp);
	if (ret == 0) {
		g_mod_sym_supported = true;
		return 0;
	}
	kp->addr = NULL;
	kp->symbol_name = plain_sym;
	return register_kprobe(kp);
}

/* 通过临时 kprobe 取符号地址（不依赖未导出 kallsyms_lookup_name） */
static unsigned long warm_sym_addr_mod(const char *mod_sym, const char *plain_sym)
{
	struct kprobe probe = { 0 };
	unsigned long a;

	if (cv_register_kprobe_mod(&probe, mod_sym, plain_sym))
		return 0;
	a = (unsigned long)probe.addr;
	unregister_kprobe(&probe);
	if (!kaddr_valid(a) || (a & 3))
		return 0;
	return a;
}

static void __init warm_init_hooks(void)
{
	unsigned long fn_mon, fn_norm, fn_aux;
	int delta, chip_nh = 0, chip_def = 0, woff = 0;

	/* ---- UFCS ---- */
	fn_mon = warm_sym_addr_mod("oplus_chg_v2:oplus_ufcs_monitor_work",
				   "oplus_ufcs_monitor_work");
	if (fn_mon && warm_scan_monitor_work(fn_mon, &g_ufcs_mon_nh, &g_ufcs_mon_def)) {
		delta = g_ufcs_mon_nh - g_ufcs_mon_def;
		if (cv_register_kprobe_mod(&warm_ufcs_mon_kp,
					   "oplus_chg_v2:oplus_ufcs_monitor_work",
					   "oplus_ufcs_monitor_work") == 0) {
			warm_ufcs_mon_ok = true;
			pr_info("cvchg: warm ufcs_mon @ %px (nh=%#x def=%#x delta=%#x)\n",
				warm_ufcs_mon_kp.addr, g_ufcs_mon_nh, g_ufcs_mon_def, delta);
		}
		fn_aux = warm_sym_addr_mod("oplus_chg_v2:oplus_ufcs_gauge_update_work",
					   "oplus_ufcs_gauge_update_work");
		if (fn_aux && warm_scan_sub10(fn_aux, &g_ufcs_gw_nh) && g_ufcs_gw_nh > delta) {
			g_ufcs_gw_def = g_ufcs_gw_nh - delta;
			if (cv_register_kprobe_mod(&warm_ufcs_gw_kp,
						   "oplus_chg_v2:oplus_ufcs_gauge_update_work",
						   "oplus_ufcs_gauge_update_work") == 0) {
				warm_ufcs_gw_ok = true;
				pr_info("cvchg: warm ufcs_gw  @ %px (nh=%#x def=%#x)\n",
					warm_ufcs_gw_kp.addr, g_ufcs_gw_nh, g_ufcs_gw_def);
			}
		}
	} else {
		/* ColorOS 17.0.2.30x+ 回退路径：先扫 set_current_temp_normal_range，再兜底 init+reset */
		unsigned long fn_init, fn_rst;
		bool ok30 = false;

		fn_norm = warm_sym_addr_mod("oplus_chg_v2:oplus_ufcs_set_current_temp_normal_range",
					    "oplus_ufcs_set_current_temp_normal_range");
		if (fn_norm && warm_scan_normal_range(fn_norm, &chip_nh, &chip_def)) {
			ok30 = true;
		} else {
			fn_init = warm_sym_addr_mod("oplus_chg_v2:oplus_ufcs_init_normal_high_temp_range",
						    "oplus_ufcs_init_normal_high_temp_range");
			fn_rst  = warm_sym_addr_mod("oplus_chg_v2:oplus_ufcs_reset_temp_range",
						    "oplus_ufcs_reset_temp_range");
			ok30 = warm_scan_init_and_reset(fn_init, fn_rst, &chip_nh, &chip_def);
		}
		if (ok30) {
			delta = chip_nh - chip_def;
			if (fn_mon && warm_scan_work_off(fn_mon, &woff) &&
			    chip_nh > woff && chip_def > woff) {
				g_ufcs_mon_nh  = chip_nh - woff;
				g_ufcs_mon_def = chip_def - woff;
				if (cv_register_kprobe_mod(&warm_ufcs_mon_kp,
							   "oplus_chg_v2:oplus_ufcs_monitor_work",
							   "oplus_ufcs_monitor_work") == 0) {
					warm_ufcs_mon_ok = true;
					pr_info("cvchg: warm ufcs_mon(30x) @ %px (nh=%#x def=%#x woff=%#x delta=%#x)\n",
						warm_ufcs_mon_kp.addr, g_ufcs_mon_nh, g_ufcs_mon_def, woff, delta);
				}
			} else {
				g_ufcs_mon_nh  = chip_nh;
				g_ufcs_mon_def = chip_def;
				if (cv_register_kprobe_mod(&warm_ufcs_mon_kp,
							   "oplus_chg_v2:oplus_ufcs_set_current_temp_normal_range",
							   "oplus_ufcs_set_current_temp_normal_range") == 0) {
					warm_ufcs_mon_ok = true;
					pr_info("cvchg: warm ufcs_norm(30x) @ %px (nh=%#x def=%#x delta=%#x)\n",
						warm_ufcs_mon_kp.addr, g_ufcs_mon_nh, g_ufcs_mon_def, delta);
				}
			}
			fn_aux = warm_sym_addr_mod("oplus_chg_v2:oplus_ufcs_gauge_update_work",
						   "oplus_ufcs_gauge_update_work");
			if (fn_aux && warm_scan_sub10(fn_aux, &g_ufcs_gw_nh) && g_ufcs_gw_nh > delta) {
				g_ufcs_gw_def = g_ufcs_gw_nh - delta;
				if (cv_register_kprobe_mod(&warm_ufcs_gw_kp,
							   "oplus_chg_v2:oplus_ufcs_gauge_update_work",
							   "oplus_ufcs_gauge_update_work") == 0) {
					warm_ufcs_gw_ok = true;
					pr_info("cvchg: warm ufcs_gw(30x) @ %px (nh=%#x def=%#x)\n",
						warm_ufcs_gw_kp.addr, g_ufcs_gw_nh, g_ufcs_gw_def);
				}
			}
		} else {
			pr_warn("cvchg: warm ufcs 跨版本指纹未匹配，跳过 UFCS WARM 钩子\n");
		}
	}

	/* ---- PPS ---- */
	fn_mon = warm_sym_addr_mod("oplus_chg_v2:oplus_pps_monitor_work",
				   "oplus_pps_monitor_work");
	if (fn_mon && warm_scan_monitor_work(fn_mon, &g_pps_mon_nh, &g_pps_mon_def)) {
		delta = g_pps_mon_nh - g_pps_mon_def;
		if (cv_register_kprobe_mod(&warm_pps_mon_kp,
					   "oplus_chg_v2:oplus_pps_monitor_work",
					   "oplus_pps_monitor_work") == 0) {
			warm_pps_mon_ok = true;
			pr_info("cvchg: warm pps_mon  @ %px (nh=%#x def=%#x delta=%#x)\n",
				warm_pps_mon_kp.addr, g_pps_mon_nh, g_pps_mon_def, delta);
		}
		fn_aux = warm_sym_addr_mod("oplus_chg_v2:oplus_pps_charge_allow_check",
					   "oplus_pps_charge_allow_check");
		if (fn_aux && warm_scan_sub10(fn_aux, &g_pps_ac_nh) && g_pps_ac_nh > delta) {
			g_pps_ac_def = g_pps_ac_nh - delta;
			if (cv_register_kprobe_mod(&warm_pps_ac_kp,
						   "oplus_chg_v2:oplus_pps_charge_allow_check",
						   "oplus_pps_charge_allow_check") == 0) {
				warm_pps_ac_ok = true;
				pr_info("cvchg: warm pps_ac   @ %px (nh=%#x def=%#x)\n",
					warm_pps_ac_kp.addr, g_pps_ac_nh, g_pps_ac_def);
			}
		}
	} else {
		/* ColorOS 17.0.2.30x+ 回退路径：normal_range 与 charge_allow_check 均直接以 x0 = chip 传参 */
		unsigned long fn_init, fn_rst;
		bool ok30 = false;

		fn_norm = warm_sym_addr_mod("oplus_chg_v2:oplus_pps_set_current_temp_normal_range",
					    "oplus_pps_set_current_temp_normal_range");
		if (fn_norm && warm_scan_normal_range(fn_norm, &chip_nh, &chip_def)) {
			ok30 = true;
		} else {
			fn_init = warm_sym_addr_mod("oplus_chg_v2:oplus_pps_init_normal_high_temp_range",
						    "oplus_pps_init_normal_high_temp_range");
			fn_rst  = warm_sym_addr_mod("oplus_chg_v2:oplus_pps_reset_temp_range",
						    "oplus_pps_reset_temp_range");
			ok30 = warm_scan_init_and_reset(fn_init, fn_rst, &chip_nh, &chip_def);
		}
		if (ok30) {
			delta = chip_nh - chip_def;
			g_pps_mon_nh  = chip_nh;
			g_pps_mon_def = chip_def;
			if (cv_register_kprobe_mod(&warm_pps_mon_kp,
						   "oplus_chg_v2:oplus_pps_set_current_temp_normal_range",
						   "oplus_pps_set_current_temp_normal_range") == 0) {
				warm_pps_mon_ok = true;
				pr_info("cvchg: warm pps_norm(30x) @ %px (nh=%#x def=%#x delta=%#x)\n",
					warm_pps_mon_kp.addr, g_pps_mon_nh, g_pps_mon_def, delta);
			}
			g_pps_ac_nh  = chip_nh;
			g_pps_ac_def = chip_def;
			if (cv_register_kprobe_mod(&warm_pps_ac_kp,
						   "oplus_chg_v2:oplus_pps_charge_allow_check",
						   "oplus_pps_charge_allow_check") == 0) {
				warm_pps_ac_ok = true;
				pr_info("cvchg: warm pps_ac(30x) @ %px (nh=%#x def=%#x)\n",
					warm_pps_ac_kp.addr, g_pps_ac_nh, g_pps_ac_def);
			}
		} else {
			pr_warn("cvchg: warm pps 跨版本指纹未匹配，跳过 PPS WARM 钩子\n");
		}
	}
}

/* ============================================================================
 * 钩子 D：UFCS ADSP ufcs_power_ready 超时死锁自愈（pdo_hook，跨 C15~C17 零硬编码）
 *
 * 跨版本静态指纹（C15.126 ~ C17.101 + 实机共 8/8 验证零歧义）：
 *   1) 函数内唯一一组连续双指令：mov w0, wzr (0x2A1F03E0) ; strb wzr, [xRn, #imm12]
 *      -> 直接解析出 ready 基址寄存器 ready_rn（C15: x19, C16~C17: x24）与 ready_imm；
 *   2) 函数内唯一一条 mov w0, #-1 (0x12800000) -> 超时/失败返回点 err_off（C15: +0x228, C16~C17: +0x1c8），
 *      且该指令为纯立即数 ALU 指令，kprobe 单步最安全，此时 x19/x24 均为 callee-saved 且仍有效；
 *   3) 唯一等待循环指纹：
 *      [可选 -6/-5: ldrb wR, [xReadyRn, #exit_imm] ; cbnz wR]（C16~C17 为 +7，C15 无此字段）
 *      -4/-3: ldrb wR, [xReadyRn, #ready_imm] ; cbnz wR（与步骤 1 交叉校验完全一致）
 *      -2/-1: ldr  wR, [xOnlineRn, #online_off] ; cbz wR（解析 bcdev->usb_online 偏移）
 *       0   : mov  w0, #0x14 (0x52800280，msleep(20))
 * ==========================================================================*/
#define PDO_SCAN_MAX_INSNS    768
#define A64_MOV_W0_WZR        0x2A1F03E0u
#define A64_MOV_W0_NEG1       0x12800000u
#define A64_MOV_W0_20         0x52800280u

static bool pdo_hook;
module_param(pdo_hook, bool, 0644);
MODULE_PARM_DESC(pdo_hook, "1 = recover bcdev->ufcs_power_ready after 740ms timeout (default 0)");

static bool pdo_debug;
module_param(pdo_debug, bool, 0644);
MODULE_PARM_DESC(pdo_debug, "1 = verbose kmsg for pdo_hook");

static bool pdo_kp_ok;
static int g_pdo_err_off;
static int g_pdo_ready_rn;
static int g_pdo_ready_imm;
static int g_pdo_online_rn;
static int g_pdo_online_off;
static bool g_pdo_has_exit;
static int g_pdo_exit_imm;

static atomic_t pdo_hits      = ATOMIC_INIT(0);
static atomic_t pdo_recovered = ATOMIC_INIT(0);
static atomic_t pdo_skipped   = ATOMIC_INIT(0);

static inline bool a64_is_ldrb_uimm(u32 w)     { return (w & 0xFFC00000u) == 0x39400000u; }
static inline bool a64_is_ldrh_uimm(u32 w)     { return (w & 0xFFC00000u) == 0x79400000u; }
static inline bool a64_is_ldurh(u32 w)         { return (w & 0xFFE00C00u) == 0x78400000u; }
static inline int  a64_imm9_s(u32 w)
{
	int v = (int)((w >> 12) & 0x1FFu);

	return (v & 0x100) ? (v - 512) : v;
}
static inline bool a64_is_bhi(u32 w)           { return (w & 0xFF00001Fu) == 0x54000008u; }
static inline bool a64_is_strb_wzr_uimm(u32 w) { return (w & 0xFFC0001Fu) == 0x3900001Fu; }
static inline bool a64_is_cbz_w(u32 w)         { return (w & 0xFF000000u) == 0x34000000u; }
static inline bool a64_is_cbnz_w(u32 w)        { return (w & 0xFF000000u) == 0x35000000u; }
static inline bool a64_is_tbnz_bit0(u32 w)     { return (w & 0xFFF80000u) == 0x37000000u; }
static inline bool a64_is_cmp_w_1(u32 w)       { return (w & 0xFFFFFC1Fu) == 0x7100041Fu; }
static inline bool a64_is_beq(u32 w)           { return (w & 0xFF00001Fu) == 0x54000000u; }

static bool pdo_scan_adsp_ufcs_pdo_set(unsigned long fn)
{
	int n_insns = warm_fn_insns(fn, PDO_SCAN_MAX_INSNS);
	int strb_cnt = 0, err_cnt = 0, loop_cnt = 0;
	int ready_rn = -1, ready_imm = -1;
	int online_rn = -1, online_off = -1;
	int err_offs[4];
	int err_off = -1, loop_pos = -1;
	bool has_exit = false;
	int exit_imm = -1;
	int i;

	if (n_insns < 64)
		return false;

	for (i = 0; i < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if (i >= 1 && cv_rd32(fn + (unsigned long)(i - 1) * 4) == A64_MOV_W0_WZR &&
		    a64_is_strb_wzr_uimm(w)) {
			ready_rn = (int)a64_rn(w);
			ready_imm = (int)a64_imm12(w);
			strb_cnt++;
		}
		if (w == A64_MOV_W0_NEG1) {
			if (err_cnt < 4)
				err_offs[err_cnt] = i * 4;
			err_cnt++;
		}
	}

	if (strb_cnt != 1 || err_cnt < 1 || err_cnt > 2 || ready_rn < 19 || ready_rn > 28)
		return false;

	for (i = 4; i < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);
		u32 w_cbz, w_ldr;
		int cand_orn, cand_ooff;
		bool matched = false;
		bool cand_has_exit = false;
		int cand_exit_imm = -1;

		if (w != A64_MOV_W0_20)
			continue;
		w_cbz = cv_rd32(fn + (unsigned long)(i - 1) * 4);
		w_ldr = cv_rd32(fn + (unsigned long)(i - 2) * 4);

		if (!a64_is_cbz_w(w_cbz) || !a64_is_ldr_w(w_ldr) ||
		    a64_rd(w_cbz) != a64_rd(w_ldr))
			continue;
		cand_orn = (int)a64_rn(w_ldr);
		cand_ooff = (int)(a64_imm12(w_ldr) * 4);
		if (cand_orn < 19 || cand_orn > 28 || cand_ooff < 0x100)
			continue;

		/* 形态 A（Linux 6.1 / 6.6）：-4 ldrb [xReadyRn,#ready_imm]; -3 cbnz wR */
		{
			u32 w_rcbnz = cv_rd32(fn + (unsigned long)(i - 3) * 4);
			u32 w_rldrb = cv_rd32(fn + (unsigned long)(i - 4) * 4);

			if (a64_is_cbnz_w(w_rcbnz) && a64_is_ldrb_uimm(w_rldrb) &&
			    a64_rd(w_rcbnz) == a64_rd(w_rldrb) &&
			    (int)a64_rn(w_rldrb) == ready_rn &&
			    (int)a64_imm12(w_rldrb) == ready_imm) {
				matched = true;
				if (i >= 6) {
					u32 w_ecbnz = cv_rd32(fn + (unsigned long)(i - 5) * 4);
					u32 w_eldrb = cv_rd32(fn + (unsigned long)(i - 6) * 4);

					if ((a64_is_cbnz_w(w_ecbnz) || a64_is_tbnz_bit0(w_ecbnz)) &&
					    a64_is_ldrb_uimm(w_eldrb) &&
					    a64_rd(w_ecbnz) == a64_rd(w_eldrb) &&
					    (int)a64_rn(w_eldrb) == ready_rn) {
						int ex = (int)a64_imm12(w_eldrb);

						if (ex > ready_imm && ex - ready_imm <= 16) {
							cand_has_exit = true;
							cand_exit_imm = ex;
						}
					}
				}
			}
		}

		/* 形态 B（Linux 6.12 / 6.18）：-5 ldrb [xReadyRn,#ready_imm]; -4 cmp wR,#1; -3 b.eq */
		if (!matched && i >= 5) {
			u32 w_beq   = cv_rd32(fn + (unsigned long)(i - 3) * 4);
			u32 w_cmp   = cv_rd32(fn + (unsigned long)(i - 4) * 4);
			u32 w_rldrb = cv_rd32(fn + (unsigned long)(i - 5) * 4);

			if (a64_is_beq(w_beq) && a64_is_cmp_w_1(w_cmp) &&
			    a64_is_ldrb_uimm(w_rldrb) &&
			    a64_rn(w_cmp) == a64_rd(w_rldrb) &&
			    (int)a64_rn(w_rldrb) == ready_rn &&
			    (int)a64_imm12(w_rldrb) == ready_imm) {
				matched = true;
				if (i >= 7) {
					u32 w_ebr   = cv_rd32(fn + (unsigned long)(i - 6) * 4);
					u32 w_eldrb = cv_rd32(fn + (unsigned long)(i - 7) * 4);

					if ((a64_is_tbnz_bit0(w_ebr) || a64_is_cbnz_w(w_ebr)) &&
					    a64_is_ldrb_uimm(w_eldrb) &&
					    a64_rd(w_ebr) == a64_rd(w_eldrb) &&
					    (int)a64_rn(w_eldrb) == ready_rn) {
						int ex = (int)a64_imm12(w_eldrb);

						if (ex > ready_imm && ex - ready_imm <= 16) {
							cand_has_exit = true;
							cand_exit_imm = ex;
						}
					}
				}
			}
		}

		if (!matched)
			continue;

		online_rn  = cand_orn;
		online_off = cand_ooff;
		has_exit   = cand_has_exit;
		exit_imm   = cand_exit_imm;
		loop_pos   = i * 4;
		loop_cnt++;
	}

	if (loop_cnt != 1)
		return false;

	if (err_cnt == 1) {
		err_off = err_offs[0];
	} else {
		/* 新版 oplus_hal_adsp.c 存在两处 return -1（写属性失败 / 等待超时）：
		 * 优先选取位于 msleep(20) 等待循环之后的超时返回点。 */
		for (i = err_cnt - 1; i >= 0; i--) {
			if (err_offs[i] > loop_pos) {
				err_off = err_offs[i];
				break;
			}
		}
		if (err_off <= 0)
			err_off = err_offs[err_cnt - 1];
	}
	if (err_off <= 0)
		return false;

	g_pdo_err_off    = err_off;
	g_pdo_ready_rn   = ready_rn;
	g_pdo_ready_imm  = ready_imm;
	g_pdo_online_rn  = online_rn;
	g_pdo_online_off = online_off;
	g_pdo_has_exit   = has_exit;
	g_pdo_exit_imm   = exit_imm;
	return true;
}

static int pdo_err_pre(struct kprobe *kp, struct pt_regs *regs)
{
	unsigned long ready_base, online_base, ready_addr, online_addr, exit_addr;
	u32 online_val = 0;
	u8 ready_val = 1, exit_val = 0;
	int rec;

	if (!READ_ONCE(pdo_hook))
		return 0;

	atomic_inc(&pdo_hits);

	ready_base  = (unsigned long)regs->regs[g_pdo_ready_rn];
	online_base = (unsigned long)regs->regs[g_pdo_online_rn];
	if (!kaddr_valid(ready_base) || !kaddr_valid(online_base) || (online_base & 3)) {
		atomic_inc(&pdo_skipped);
		return 0;
	}

	ready_addr  = ready_base + (unsigned long)g_pdo_ready_imm;
	online_addr = online_base + (unsigned long)g_pdo_online_off;
	if (!kaddr_valid(ready_addr) || !kaddr_valid(online_addr) || (online_addr & 3)) {
		atomic_inc(&pdo_skipped);
		return 0;
	}

	/* 仅在 USB 在线时恢复，绝不干扰拔线退出路径 */
	online_val = puc_rd_u32((const void *)online_addr);
	if (online_val == 0) {
		atomic_inc(&pdo_skipped);
		return 0;
	}

	/* 仅在 ufcs_power_ready 确为 0 时恢复（排除 battery_chg_write 失败路径，此时 ready==1）*/
	puc_rd(&ready_val, (const void *)ready_addr, 1);
	if (ready_val != 0) {
		atomic_inc(&pdo_skipped);
		return 0;
	}

	/* C16~C17：若已置 ufcs_exit_flag，绝不干扰正常退出 UFCS */
	if (g_pdo_has_exit) {
		exit_addr = ready_base + (unsigned long)g_pdo_exit_imm;
		if (!kaddr_valid(exit_addr)) {
			atomic_inc(&pdo_skipped);
			return 0;
		}
		puc_rd(&exit_val, (const void *)exit_addr, 1);
		if (exit_val != 0) {
			atomic_inc(&pdo_skipped);
			return 0;
		}
	}

	WRITE_ONCE(*(u8 *)ready_addr, 1);
	rec = atomic_inc_return(&pdo_recovered);
	if (rec <= 10 || (rec % 10) == 0 || READ_ONCE(pdo_debug))
		pr_info("cvchg: ufcs_power_ready timeout recovered (#%d, online=%u)\n",
			rec, online_val);
	return 0;
}

static struct kprobe pdo_err_kp = {
	.pre_handler = pdo_err_pre,
};

static int pdo_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;

	/* 格式：ok err_off ready_rn ready_imm online_off has_exit hits recovered skipped */
	n += int_str(buf + n, pdo_kp_ok ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, g_pdo_err_off);
	buf[n++] = ' ';
	n += int_str(buf + n, g_pdo_ready_rn);
	buf[n++] = ' ';
	n += int_str(buf + n, g_pdo_ready_imm);
	buf[n++] = ' ';
	n += int_str(buf + n, g_pdo_online_off);
	buf[n++] = ' ';
	n += int_str(buf + n, g_pdo_has_exit ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&pdo_hits));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&pdo_recovered));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&pdo_skipped));
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops pdo_stat_ops = { .get = pdo_stat_get };
module_param_cb(pdo_stat, &pdo_stat_ops, NULL, 0444);
MODULE_PARM_DESC(pdo_stat, "read: ok err_off ready_rn ready_imm online_off has_exit hits recovered skipped");

static void __init pdo_init_hook(void)
{
	unsigned long fn = warm_sym_addr_mod("oplus_chg_v2:oplus_chg_adsp_ufcs_pdo_set",
					     "oplus_chg_adsp_ufcs_pdo_set");
	int ret;

	if (!fn || !pdo_scan_adsp_ufcs_pdo_set(fn)) {
		pr_warn("cvchg: pdo 跨版本指纹未匹配，跳过 ufcs_power_ready 自愈钩子\n");
		return;
	}
	pdo_err_kp.symbol_name = NULL;
	pdo_err_kp.offset = 0;
	pdo_err_kp.addr = (kprobe_opcode_t *)(fn + (unsigned long)g_pdo_err_off);
	ret = register_kprobe(&pdo_err_kp);
	if (ret == 0) {
		if ((u32)pdo_err_kp.opcode != A64_MOV_W0_NEG1) {
			unregister_kprobe(&pdo_err_kp);
			pr_warn("cvchg: pdo err opcode mismatch (%#x), unregistered\n",
				(u32)pdo_err_kp.opcode);
			return;
		}
		pdo_kp_ok = true;
		pr_info("cvchg: pdo kprobe @ %px (+%#x, ready=x%d+%#x online=x%d+%#x exit=%d)\n",
			pdo_err_kp.addr, g_pdo_err_off,
			g_pdo_ready_rn, g_pdo_ready_imm,
			g_pdo_online_rn, g_pdo_online_off,
			g_pdo_has_exit ? g_pdo_exit_imm : -1);
	} else {
		pr_warn("cvchg: register_kprobe(pdo) -> %d\n", ret);
	}
}

/* ============================================================================
 * 钩子 E：AP VOOCPHY SVOOC 100 mA 细调流、去阶梯、防提前满充退充与双层 WARM 温区解除
 *
 * 适用范围：搭载 AP 侧内核 VOOCPHY（oplus,voocphy_support = 2/3，覆盖 ColorOS 14–17 / Linux 6.1–6.18）。
 * 高通 ADSP VOOCPHY（voocphy_support = 1）运行期不调用 oplus_voocphy_set_fastchg_current，
 * ap_seen 恒为 0，天然零侵入且由用户态 fail-closed 旁路。
 *
 * 三个独立可逆参数（全部默认 0，卸载/关闭原子还原，零新增 GKI 符号）：
 *   1) svooc_ibus_ma (0 或 300..12700 mA IBUS)：
 *      - 在 oplus_voocphy_set_fastchg_current 入口按动态解码偏移（兼容 C14/15 3-load 与 C16/17 4-load）
 *        写入 req = svooc_ibus_ma / 100 至 current_max / ap_curr 并按需清 full_limit / current_pcc；
 *      - 对 22 款 PCC 策略机型暂存并置 0 pcc_support（off_pcc - 3），避免函数尾部覆写 current_pcc；
 *      - 当 ap_event 定时槽处于 state==0（回调在途，monitor_base_timer 零竞争窗口）时，将 2000ms(400)
 *        周期缩短至 500ms(100) 以消除 2.0s ZOH 滞后；关闭/卸载时调大恢复原厂周期（恒无锁安全），
 *        并原子还原 current_max / ap_curr / pcc_support；
 *      - 保留 temp_curr（DTBO 峰值）、batt_spec_curr（并联均衡）及 LR 判定的从 CP 3A 故障锁存。
 *   2) svooc_full_hook (bool)：
 *      在 oplus_voocphy_set_status_and_notify_ap 将非 safe_event_handle 来源的 0x5a
 *      (FAST_NOTIFY_FULL) 改写为 0x58 (FAST_NOTIFY_ONGOING)，保留硬件超时、BTB 过温 (0x5d)、
 *      山寨头 (0x55)、过温 (0x59)、通信/IC 异常 (0x63/0x64)；同步协同 vote_pre 屏蔽
 *      VOOC_DISABLE / VOOC_NOT_ALLOW 上的满充投票。
 *   3) svooc_warm_hook (bool)：
 *      复用 WARM_SLOT_VOOC（oplus_vooc_query_temp_range / C14-15 oplus_vooc_get_temp_range）与
 *      WARM_SLOT_VPHY（oplus_voocphy_check_fastchg_real_allow），双层协同将 440 -> 495 (49.5℃)，
 *      关闭/卸载原子还原两槽。
 * ==========================================================================*/
#define SVOOC_FAST_AP_PERIOD 100u	/* 100 * 5ms hrtimer = 500ms（原厂 400 = 2000ms）*/

module_param(svooc_full_hook, bool, 0644);
MODULE_PARM_DESC(svooc_full_hook, "1 = suppress premature SVOOC full exit (0x5a->0x58) on AP VOOCPHY (default 0)");

static bool svooc_debug;
module_param(svooc_debug, bool, 0644);
MODULE_PARM_DESC(svooc_debug, "1 = verbose kmsg for SVOOC hooks");

static atomic_t svooc_lockv        = ATOMIC_INIT(0);
static atomic_t svooc_ap_seen      = ATOMIC_INIT(0);
static atomic_t svooc_curr_patched = ATOMIC_INIT(0);
static atomic_t svooc_req_lvl      = ATOMIC_INIT(0);

static inline void svooc_lock(unsigned long *flags)  { cv_irq_lock(&svooc_lockv, flags); }
static inline void svooc_unlock(unsigned long flags) { cv_irq_unlock(&svooc_lockv, flags); }

/* 动态解码出的 struct oplus_voocphy_manager / oplus_vooc_chip 偏移 */
static int g_sv_off_expect, g_sv_off_max, g_sv_off_ap, g_sv_off_temp;
static int g_sv_off_fcl, g_sv_off_pcc, g_sv_off_pcc_en, g_sv_off_ap_slot;
static int g_sv_off_adapter_type, g_sv_off_txbuff, g_sv_off_ask_cmd, g_sv_off_adjust_curr;
static int g_vooc_qtr_nh, g_vooc_qtr_def;
static int g_vphy_ra_nh, g_vphy_ra_hi;

/* 安全辅助函数地址范围（用于 LR 判别从 CP 3A 故障钳流与硬件安全超时） */
static unsigned long g_sv_intr_s, g_sv_intr_e;
static unsigned long g_sv_ibus_s, g_sv_ibus_e;
static unsigned long g_sv_ceh_s,  g_sv_ceh_e;
static unsigned long g_sv_safe_s, g_sv_safe_e;

static bool svooc_curr_kp_ok, svooc_notify_kp_ok, svooc_reset_kp_ok;
static bool svooc_warm_kp_ok, svooc_allow_warm_kp_ok, svooc_vphy_warm_kp_ok;
static bool svooc_txbuff_kp_ok;

/* 运行期会话态（受 svooc_lock 保护） */
static unsigned long g_sv_chip;
static u32 g_sv_stock_max;
static u32 g_sv_stock_ap;
static u32 g_sv_written_max;
static u32 g_sv_cp_fault_cap;
static u8  g_sv_stock_pcc_en;
static bool g_sv_pcc_bypassed;
static u32 g_sv_stock_ap_period;
static bool g_sv_ap_fast_active;

/* 首次 ASK_CURRENT_LEVEL 握手解锁会话态（受 svooc_lock 保护，reset_variables 清零） */
static unsigned long g_sv_init_chip;
static bool g_sv_init_handled;
static bool g_sv_init_sent;
static bool g_sv_init_need_rollback;
static u32  g_sv_init_orig;

static int svooc_ibus_ma;
static int svooc_init_cap_ma;

static void svooc_restore_state_locked(void)
{
	unsigned long chip = g_sv_chip;
	u32 written = g_sv_written_max;

	if (chip && kaddr_valid(chip) && !(chip & 7)) {
		if (g_sv_off_max > 0 && g_sv_stock_max > 0 && g_sv_stock_max <= 127 && written > 0) {
			unsigned long a = chip + (unsigned long)g_sv_off_max;

			if (kaddr_valid(a) && !(a & 3) && puc_rd_u32((const void *)a) == written)
				WRITE_ONCE(*(u32 *)a, g_sv_stock_max);
		}
		if (g_sv_off_ap > 0 && g_sv_stock_ap > 0 && g_sv_stock_ap <= 127 && written > 0) {
			unsigned long a = chip + (unsigned long)g_sv_off_ap;

			if (kaddr_valid(a) && !(a & 3) && puc_rd_u32((const void *)a) == written)
				WRITE_ONCE(*(u32 *)a, g_sv_stock_ap);
		}
		if (g_sv_pcc_bypassed && g_sv_off_pcc_en > 0 && g_sv_stock_pcc_en == 1) {
			unsigned long a = chip + (unsigned long)g_sv_off_pcc_en;

			if (kaddr_valid(a) && READ_ONCE(*(const u8 *)a) == 0)
				WRITE_ONCE(*(u8 *)a, 1);
		}
		/* 调大 period (100 -> 400)：运行中 cnt <= 100 < 400，永远不会越界跳过 cmp ==，任意时刻安全 */
		if (g_sv_ap_fast_active && g_sv_off_ap_slot > 0 &&
		    g_sv_stock_ap_period >= 200 && g_sv_stock_ap_period <= 1000) {
			unsigned long per_a = chip + (unsigned long)g_sv_off_ap_slot + 12;

			if (kaddr_valid(per_a) && !(per_a & 3) &&
			    puc_rd_u32((const void *)per_a) == SVOOC_FAST_AP_PERIOD)
				WRITE_ONCE(*(u32 *)per_a, g_sv_stock_ap_period);
		}
	}
	g_sv_written_max = 0;
	g_sv_pcc_bypassed = false;
	g_sv_ap_fast_active = false;
	atomic_set(&svooc_req_lvl, 0);
}

static inline bool svooc_ma_valid(int v)
{
	return v == 0 || (v >= 300 && v <= 12700);
}

static int svooc_ibus_set(const char *val, const struct kernel_param *kp)
{
	int v = 0, ret = kstrtoint(val, 0, &v);
	unsigned long flags;

	if (ret)
		return ret;
	if (!svooc_ma_valid(v))
		return -EINVAL;
	svooc_lock(&flags);
	WRITE_ONCE(svooc_ibus_ma, v);
	if (v == 0)
		svooc_restore_state_locked();
	svooc_unlock(flags);
	return 0;
}

static int svooc_ibus_get(char *buf, const struct kernel_param *kp)
{
	int n = int_str(buf, READ_ONCE(svooc_ibus_ma));

	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops svooc_ibus_ops = {
	.set = svooc_ibus_set,
	.get = svooc_ibus_get,
};
module_param_cb(svooc_ibus_ma, &svooc_ibus_ops, &svooc_ibus_ma, 0644);
MODULE_PARM_DESC(svooc_ibus_ma, "SVOOC target IBUS in mA (0=passthrough, 300..12700 in 100mA steps)");

static int svooc_init_cap_set(const char *val, const struct kernel_param *kp)
{
	int v = 0, ret = kstrtoint(val, 0, &v);

	if (ret)
		return ret;
	if (!svooc_ma_valid(v))
		return -EINVAL;
	WRITE_ONCE(svooc_init_cap_ma, v);
	return 0;
}

static int svooc_init_cap_get(char *buf, const struct kernel_param *kp)
{
	int n = int_str(buf, READ_ONCE(svooc_init_cap_ma));

	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops svooc_init_cap_ops = {
	.set = svooc_init_cap_set,
	.get = svooc_init_cap_get,
};
module_param_cb(svooc_init_cap_ma, &svooc_init_cap_ops, &svooc_init_cap_ma, 0644);
MODULE_PARM_DESC(svooc_init_cap_ma, "SVOOC first ASK_CURRENT_LEVEL unlock cap in mA (0=off, 300..12700; auto rolls back to stock max in ~100ms)");

static int svooc_warm_hook;
static int svooc_warm_hook_set(const char *val, const struct kernel_param *kp)
{
	return warm_hook_set_range(val, &svooc_warm_hook, WARM_SLOT_VOOC, WARM_SLOT_NUM);
}

static int svooc_warm_hook_get(char *buf, const struct kernel_param *kp)
{
	int n = int_str(buf, READ_ONCE(svooc_warm_hook));

	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops svooc_warm_hook_ops = {
	.set = svooc_warm_hook_set,
	.get = svooc_warm_hook_get,
};
module_param_cb(svooc_warm_hook, &svooc_warm_hook_ops, &svooc_warm_hook, 0644);
MODULE_PARM_DESC(svooc_warm_hook, "1 = raise SVOOC WARM threshold 44.0->49.5C (vooc+voocphy); 0 = restore (default 0)");

/* 兼容 ColorOS 14/15（3-load：max/ap/temp）与 ColorOS 16/17（4-load：max/ap/fcl/temp + pcc/pcc_en） */
static bool svooc_scan_set_fastchg_current(unsigned long fn)
{
	int n_insns = warm_fn_insns(fn, 512);
	int chip_reg = -1, off_expect = -1, store_idx = -1;
	int load_idx[16], load_off[16], n_loads = 0;
	int near[8], n_near = 0;
	int off_max, off_ap, off_fcl = 0, off_temp, off_pcc = 0, off_pcc_en = 0;
	int i, lim;

	if (n_insns < 32)
		return false;

	lim = n_insns < 64 ? n_insns : 64;
	for (i = 0; i < lim; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		/* mov xR, x0 (R >= 19) */
		if ((w & 0xFFE0FFE0u) == 0xAA0003E0u && a64_rm(w) == 0u && a64_rd(w) >= 19u)
			chip_reg = (int)a64_rd(w);
		/* ldrb w*, [x0 or x_chip, #off_expect] */
		if (off_expect < 0 && a64_is_ldrb_uimm(w)) {
			u32 rn = a64_rn(w);
			int off = (int)a64_imm12(w);

			if ((rn == 0u || (chip_reg >= 0 && (int)rn == chip_reg)) &&
			    off >= 0x80 && off <= 0x300)
				off_expect = off;
		}
		if (chip_reg >= 0 && off_expect >= 0) {
			if (a64_is_ldr_w(w) && (int)a64_rn(w) == chip_reg) {
				int off = (int)(a64_imm12(w) * 4);

				if (off > off_expect && off <= off_expect + 0x60 && n_loads < 16) {
					load_idx[n_loads] = i;
					load_off[n_loads] = off;
					n_loads++;
				}
			}
			if (a64_is_str_w(w) && (int)a64_rn(w) == chip_reg &&
			    (int)(a64_imm12(w) * 4) == off_expect) {
				store_idx = i;
				break;
			}
		}
	}
	if (chip_reg < 0 || off_expect < 0 || store_idx < 0)
		return false;

	for (i = 0; i < n_loads; i++) {
		if (load_idx[i] >= store_idx - 16 && load_idx[i] < store_idx && n_near < 8)
			near[n_near++] = load_off[i];
	}

	if (n_near == 4) {
		int cand_pcc, cand_pcc_en;
		bool has_pcc = false, has_pcc_en = false;

		off_max  = near[0];
		off_ap   = near[1];
		off_fcl  = near[2];
		off_temp = near[3];
		if (!(off_expect < off_max && off_max < off_ap && off_ap < off_temp && off_temp < off_fcl))
			return false;

		cand_pcc = off_fcl - 4;
		cand_pcc_en = cand_pcc - 3;
		for (i = store_idx; i < n_insns; i++) {
			u32 w = cv_rd32(fn + (unsigned long)i * 4);

			if (a64_is_str_w(w) && (int)a64_rn(w) == chip_reg &&
			    (int)(a64_imm12(w) * 4) == cand_pcc)
				has_pcc = true;
			if (a64_is_ldrb_uimm(w) && (int)a64_rn(w) == chip_reg &&
			    (int)a64_imm12(w) == cand_pcc_en)
				has_pcc_en = true;
		}
		if (has_pcc) {
			off_pcc = cand_pcc;
			if (has_pcc_en)
				off_pcc_en = cand_pcc_en;
		}
	} else if (n_near == 3) {
		off_max  = near[0];
		off_ap   = near[1];
		off_temp = near[2];
		if (!(off_expect < off_max && off_max < off_ap && off_ap < off_temp))
			return false;
	} else {
		return false;
	}

	g_sv_off_expect = off_expect;
	g_sv_off_max    = off_max;
	g_sv_off_ap     = off_ap;
	g_sv_off_temp   = off_temp;
	g_sv_off_fcl    = off_fcl;
	g_sv_off_pcc    = off_pcc;
	g_sv_off_pcc_en = off_pcc_en;

	/* 顺带解码 adapter_type 偏移（ldr wR, [xChip, #off]; cmp wR, #1; b.hi，55/55 镜像唯一命中） */
	{
		int at_found = -1, at_cnt = 0;

		for (i = 0; i < n_insns; i++) {
			u32 w = cv_rd32(fn + (unsigned long)i * 4);
			u32 rt;
			int off, d, e;

			if (!a64_is_ldr_w(w) || (int)a64_rn(w) != chip_reg)
				continue;
			off = (int)(a64_imm12(w) * 4);
			if (off < 0x180 || off > 0x400)
				continue;
			rt = a64_rd(w);
			for (d = 1; d <= 3 && i + d < n_insns; d++) {
				u32 nw = cv_rd32(fn + (unsigned long)(i + d) * 4);

				if (a64_is_cmp_w_1(nw) && a64_rn(nw) == rt) {
					for (e = 1; e <= 3 && i + d + e < n_insns; e++) {
						u32 bw = cv_rd32(fn + (unsigned long)(i + d + e) * 4);

						if (a64_is_bhi(bw)) {
							if (off != at_found) {
								at_found = off;
								at_cnt++;
							}
							break;
						}
					}
					break;
				}
			}
		}
		if (at_cnt == 1)
			g_sv_off_adapter_type = at_found;
	}
	return true;
}

/* 交叉校验 oplus_voocphy_reset_variables 中 current_default == off_expect - 4
 * （ldr wR, [xChip, #off_expect-4]; ... str wR, [xChip, #off_expect]） */
static bool __init svooc_verify_default_curr(unsigned long fn, int off_expect)
{
	int n_insns = warm_fn_insns(fn, 256);
	int chip_reg = -1, off_def = off_expect - 4;
	int i, d, lim;

	if (off_expect <= 4 || n_insns < 24)
		return false;
	lim = n_insns < 20 ? n_insns : 20;
	for (i = 0; i < lim; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if ((w & 0xFFE0FFE0u) == 0xAA0003E0u && a64_rm(w) == 0u && a64_rd(w) >= 19u) {
			chip_reg = (int)a64_rd(w);
			break;
		}
	}
	if (chip_reg < 0)
		return false;

	for (i = 0; i < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if (a64_is_ldr_w(w) && (int)a64_rn(w) == chip_reg &&
		    (int)(a64_imm12(w) * 4) == off_def) {
			u32 rt = a64_rd(w);

			for (d = 1; d < 20 && i + d < n_insns; d++) {
				u32 nw = cv_rd32(fn + (unsigned long)(i + d) * 4);

				if (a64_is_str_w(nw) && (int)a64_rn(nw) == chip_reg &&
				    a64_rd(nw) == rt &&
				    (int)(a64_imm12(nw) * 4) == off_expect)
					return true;
			}
		}
	}
	return false;
}

/* 扫描 oplus_voocphy_set_txbuff 解码 tx_buff 与 adapter_ask_cmd 偏移（兼容对齐 ldrh 与奇地址 ldurh，
 * 要求唯一满足 off_ask_cmd == off_txbuff + 4 的候选对） */
static bool __init svooc_scan_set_txbuff(unsigned long fn, int *tx_out, int *cmd_out)
{
	int n_insns = warm_fn_insns(fn, 256);
	int chip_reg = -1;
	int tx_offs[8], n_tx = 0, cmd_offs[16], n_cmd = 0;
	int pair_tx = -1, pair_cmd = -1, n_pairs = 0;
	int i, j, lim;

	if (n_insns < 16)
		return false;
	lim = n_insns < 20 ? n_insns : 20;
	for (i = 0; i < lim; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if ((w & 0xFFE0FFE0u) == 0xAA0003E0u && a64_rm(w) == 0u && a64_rd(w) >= 19u) {
			chip_reg = (int)a64_rd(w);
			break;
		}
	}
	if (chip_reg < 0)
		return false;

	for (i = 0; i < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);
		u32 rn = a64_rn(w);

		if ((int)rn != chip_reg && rn != 0u)
			continue;
		if (a64_is_ldrh_uimm(w) || a64_is_ldurh(w)) {
			int off = a64_is_ldrh_uimm(w) ? (int)(a64_imm12(w) * 2) : a64_imm9_s(w);

			if (off >= 0x40 && off <= 0x200) {
				bool dup = false;

				for (j = 0; j < n_tx; j++)
					if (tx_offs[j] == off)
						dup = true;
				if (!dup && n_tx < 8)
					tx_offs[n_tx++] = off;
			}
		}
		if (a64_is_ldrb_uimm(w) && i + 1 < n_insns) {
			u32 nw = cv_rd32(fn + (unsigned long)(i + 1) * 4);
			int off = (int)a64_imm12(w);

			if (off >= 0x40 && off <= 0x200 &&
			    a64_is_cmp_w_1(nw) && a64_rn(nw) == a64_rd(w)) {
				bool dup = false;

				for (j = 0; j < n_cmd; j++)
					if (cmd_offs[j] == off)
						dup = true;
				if (!dup && n_cmd < 16)
					cmd_offs[n_cmd++] = off;
			}
		}
	}
	for (i = 0; i < n_tx; i++) {
		for (j = 0; j < n_cmd; j++) {
			if (cmd_offs[j] == tx_offs[i] + 4) {
				pair_tx = tx_offs[i];
				pair_cmd = cmd_offs[j];
				n_pairs++;
			}
		}
	}
	if (n_pairs != 1)
		return false;
	*tx_out = pair_tx;
	*cmd_out = pair_cmd;
	return true;
}

/* 扫描 oplus_voocphy_ap_event_handle 尾部重装定时槽偏移：
 * 匹配唯一的 strb wzr, [xChip, #slot+8] 与 ±6 指令内的 str x*, [xChip, #slot] */
static bool svooc_scan_ap_event_slot(unsigned long fn, int *slot_out)
{
	int n_insns = warm_fn_insns(fn, 256);
	int chip_reg = -1, found = -1, cnt = 0;
	int i, j, lim;

	if (n_insns < 16)
		return false;

	lim = n_insns < 20 ? n_insns : 20;
	for (i = 0; i < lim; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if ((w & 0xFFC00000u) == 0xF9400000u && a64_rn(w) == 0u && a64_rd(w) >= 19u) {
			chip_reg = (int)a64_rd(w);
			break;
		}
	}
	if (chip_reg < 0)
		return false;

	for (i = 0; i < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);
		int op, slot, lo, hi;

		if ((w & 0xFFC00000u) != 0x39000000u ||
		    (int)a64_rn(w) != chip_reg || a64_rd(w) != 31u)
			continue;
		op = (int)a64_imm12(w);
		if (op < 0x400 || (op & 7) != 0)
			continue;
		slot = op - 8;
		lo = i > 6 ? i - 6 : 0;
		hi = i + 7 < n_insns ? i + 7 : n_insns;
		for (j = lo; j < hi; j++) {
			u32 w2 = cv_rd32(fn + (unsigned long)j * 4);

			if ((w2 & 0xFFC00000u) == 0xF9000000u &&
			    (int)a64_rn(w2) == chip_reg &&
			    (int)(a64_imm12(w2) * 8) == slot) {
				found = slot;
				cnt++;
				break;
			}
		}
	}
	if (cnt != 1 || found < 0x400)
		return false;
	*slot_out = found;
	return true;
}

/* 扫描 oplus_voocphy_ap_event_handle 解码 chip->adjust_curr (u8) 偏移：
 * 匹配唯一的 ldrb [xChip, #off] (-10..-1) + BL (oplus_voocphy_set_fastchg_current) + strb [xChip, #off] (+1..+4) */
static bool __init svooc_scan_ap_adjust_curr(unsigned long fn, int *adj_out)
{
	int n_insns = warm_fn_insns(fn, 256);
	int chip_reg = -1, found = -1, cnt = 0;
	int i, d, b, lim;

	if (n_insns < 16)
		return false;

	lim = n_insns < 20 ? n_insns : 20;
	for (i = 0; i < lim; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if ((w & 0xFFC00000u) == 0xF9400000u && a64_rn(w) == 0u && a64_rd(w) >= 19u) {
			chip_reg = (int)a64_rd(w);
			break;
		}
	}
	if (chip_reg < 0)
		return false;

	for (i = 0; i < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if ((w & 0xFC000000u) != 0x94000000u)
			continue;
		for (d = 1; d <= 4 && i + d < n_insns; d++) {
			u32 nw = cv_rd32(fn + (unsigned long)(i + d) * 4);
			int off;

			if ((nw & 0xFFC00000u) != 0x39000000u || (int)a64_rn(nw) != chip_reg)
				continue;
			off = (int)a64_imm12(nw);
			if (off < 0x100 || off > 0x300)
				continue;
			for (b = 1; b <= 10 && i >= b; b++) {
				u32 pw = cv_rd32(fn + (unsigned long)(i - b) * 4);

				if (a64_is_ldrb_uimm(pw) && (int)a64_rn(pw) == chip_reg &&
				    (int)a64_imm12(pw) == off) {
					if (off != found) {
						found = off;
						cnt++;
					}
					break;
				}
			}
		}
	}
	if (cnt != 1 || found < 0x100)
		return false;
	*adj_out = found;
	return true;
}

static bool svooc_verify_notify_fn(unsigned long fn)
{
	int n_insns = warm_fn_insns(fn, 512);
	bool has_sub4b = false, has_mov58 = false;
	int i, lim;

	if (n_insns < 32)
		return false;
	lim = n_insns < 48 ? n_insns : 48;
	for (i = 0; i < lim; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if ((w & 0x7FC00000u) == 0x51000000u && a64_imm12(w) == 0x4Bu) {
			has_sub4b = true;
			break;
		}
	}
	for (i = 0; i < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if ((w & 0xFFE00000u) == 0x52800000u && (((w >> 5) & 0xFFFFu) == 0x58u)) {
			has_mov58 = true;
			break;
		}
	}
	return has_sub4b && has_mov58;
}

/* 统一扫描 C16/17 oplus_vooc_query_temp_range 与 C14/15 oplus_vooc_get_temp_range：
 * 成对绑定最近的可选默认温区（cmn #-22，允许中间插 0..1 条非分支 mov）与连续活动温区表（cmp wTemp） */
static bool svooc_scan_vooc_temp_range(unsigned long fn, int *nh_out, int *def_out)
{
	int n_insns = warm_fn_insns(fn, 256);
	u32 base_mask = warm_scan_base_mask(fn, n_insns);
	u32 temp_mask = 1u << 1;
	int last_def = -1, best_def = -1, last_act = -1, prev_act = -1, n_act = 0;
	int i, d, lim;

	if (n_insns < 24)
		return false;

	lim = n_insns < 24 ? n_insns : 24;
	for (i = 0; i < lim; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if ((w & 0xFFE0FFE0u) == 0x2A0003E0u && a64_rm(w) == 1u && a64_rd(w) < 31u)
			temp_mask |= (1u << a64_rd(w));
	}

	for (i = 0; i + 1 < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);
		u32 rt;
		int off;
		bool matched_def = false;

		if (!a64_is_ldr_w(w) || !(base_mask & (1u << a64_rn(w))))
			continue;
		rt = a64_rd(w);
		off = (int)(a64_imm12(w) * 4);

		for (d = 1; d <= 2 && i + d < n_insns; d++) {
			u32 nw = cv_rd32(fn + (unsigned long)(i + d) * 4);

			if ((nw & 0xFFC0001Fu) == 0x3100001Fu &&
			    a64_rn(nw) == rt && a64_imm12(nw) == 0x16u &&
			    off >= 0x80 && off <= 0x200) {
				last_def = off;
				matched_def = true;
				break;
			}
			if (a64_is_branch(nw))
				break;
		}
		if (matched_def)
			continue;

		for (d = 1; d <= 2 && i + d < n_insns; d++) {
			u32 nw = cv_rd32(fn + (unsigned long)(i + d) * 4);

			if ((nw & 0xFFE0FC1Fu) == 0x6B00001Fu && off >= 0x400) {
				u32 rn = a64_rn(nw);
				u32 rm = a64_rm(nw);

				if ((rn == rt && (temp_mask & (1u << rm))) ||
				    ((temp_mask & (1u << rn)) && rm == rt)) {
					if (n_act > 0 && off != prev_act + 4)
						break;
					prev_act = off;
					last_act = off;
					if (last_def >= 0x80)
						best_def = last_def;
					n_act++;
					break;
				}
			}
			if (a64_is_branch(nw))
				break;
		}
	}

	if (best_def < 0x80 || last_act < 0x400 || n_act < 4)
		return false;
	*def_out = best_def;
	*nh_out  = last_act;
	return true;
}

/* 扫描 oplus_voocphy_check_fastchg_real_allow 定位 voocphy 侧独立存储的 vooc_normal_high_temp
 * （唯一 ldr + sub #0x14 42℃滞回特征；其备份在 off_nh + 4）与 vooc_high_temp（尾段 4 连载第 4 项） */
static bool svooc_scan_vphy_real_allow(unsigned long fn, int *nh_out, int *hi_out)
{
	int n_insns = warm_fn_insns(fn, 256);
	u32 base_mask = warm_scan_base_mask(fn, n_insns);
	int sub20_idx = -1, off_nh = -1, sub20_cnt = 0;
	int tail_loads[8], n_tail = 0;
	int i, lim;

	if (n_insns < 32)
		return false;

	for (i = 0; i + 1 < n_insns; i++) {
		u32 w0 = cv_rd32(fn + (unsigned long)i * 4);
		u32 w1 = cv_rd32(fn + (unsigned long)(i + 1) * 4);

		if (a64_is_ldr_w(w0) && (base_mask & (1u << a64_rn(w0))) &&
		    a64_is_sub_wi(w1) && a64_imm12(w1) == 0x14u &&
		    a64_rn(w1) == a64_rd(w0) && a64_rd(w1) == a64_rd(w0)) {
			int off = (int)(a64_imm12(w0) * 4);

			if (off >= 0x80 && off <= 0x200) {
				sub20_idx = i;
				off_nh = off;
				sub20_cnt++;
			}
		}
	}
	if (sub20_cnt != 1 || sub20_idx < 0)
		return false;

	lim = sub20_idx + 40 < n_insns ? sub20_idx + 40 : n_insns;
	for (i = sub20_idx + 2; i < lim && n_tail < 8; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if (a64_is_ldr_w(w) && (base_mask & (1u << a64_rn(w)))) {
			int off = (int)(a64_imm12(w) * 4);

			if (off > off_nh && off <= off_nh + 0x60)
				tail_loads[n_tail++] = off;
		}
	}
	if (n_tail < 4 || tail_loads[1] != tail_loads[0] + 4 || tail_loads[3] != tail_loads[2] + 4)
		return false;

	*nh_out = off_nh;
	*hi_out = tail_loads[3];
	return true;
}

static inline bool addr_in_range(unsigned long a, unsigned long s, unsigned long e)
{
	return s != 0 && a >= s && a < e;
}

/* 校验调用点是否为真从 CP 故障 3.0A 钳流路径（53/53 镜像 265/265 故障点实证）：
 * oplus_voocphy_ibus_check_event_handle 含一处常规周期调用（不写 current_max）与一处故障调用；
 * 仅当 bl 前 8 条指令内确有写回 chip->current_max (str w*, [x*, #g_sv_off_max]) 时才判定为故障调用点。 */
static bool svooc_is_cp_fault_lr(unsigned long lr)
{
	unsigned long fn_s = 0;
	int k;

	if (addr_in_range(lr, g_sv_intr_s, g_sv_intr_e))
		fn_s = g_sv_intr_s;
	else if (addr_in_range(lr, g_sv_ibus_s, g_sv_ibus_e))
		fn_s = g_sv_ibus_s;
	else if (addr_in_range(lr, g_sv_ceh_s, g_sv_ceh_e))
		fn_s = g_sv_ceh_s;
	else
		return false;

	if (g_sv_off_max <= 0 || (lr & 3) || lr < fn_s + 8 || !kaddr_valid(lr - 4))
		return false;

	for (k = 2; k <= 9 && lr >= fn_s + (unsigned long)k * 4; k++) {
		unsigned long insn_a = lr - (unsigned long)k * 4;
		u32 w;

		if (!kaddr_valid(insn_a))
			break;
		w = cv_rd32(insn_a);
		if (a64_is_str_w(w) && (int)(a64_imm12(w) * 4) == g_sv_off_max)
			return true;
	}
	return false;
}

static int svooc_curr_pre(struct kprobe *kp, struct pt_regs *regs)
{
	unsigned long chip = (unsigned long)regs->regs[0];
	unsigned long lr   = (unsigned long)regs->regs[30];
	unsigned long flags;
	u32 cur_max, cur_ap, cur_temp, req_lvl;
	int req_ma;

	if (!kaddr_valid(chip) || (chip & 7))
		return 0;

	atomic_inc(&svooc_ap_seen);

	cur_max  = puc_rd_u32((const void *)(chip + (unsigned long)g_sv_off_max));
	cur_ap   = puc_rd_u32((const void *)(chip + (unsigned long)g_sv_off_ap));
	cur_temp = puc_rd_u32((const void *)(chip + (unsigned long)g_sv_off_temp));

	svooc_lock(&flags);
	if (chip != g_sv_chip) {
		g_sv_chip = chip;
		g_sv_stock_max = (cur_max > 0 && cur_max <= 127) ? cur_max : 0;
		g_sv_stock_ap  = (cur_ap > 0 && cur_ap <= 127) ? cur_ap : 0;
		g_sv_written_max = 0;
		g_sv_cp_fault_cap = 0;
		g_sv_stock_pcc_en = 0;
		g_sv_pcc_bypassed = false;
		g_sv_stock_ap_period = 0;
		g_sv_ap_fast_active = false;
	} else {
		if (cur_max > 0 && cur_max <= 127 && cur_max != g_sv_written_max) {
			if (g_sv_stock_max == 0 || cur_max < g_sv_stock_max)
				g_sv_stock_max = cur_max;
		}
		if (cur_ap > 0 && cur_ap <= 127 && cur_ap != g_sv_written_max)
			g_sv_stock_ap = cur_ap;
	}

	/* 从电荷泵异常 / IBUS 故障 3.0A 钳流保护：
	 * 必须同时满足 cur_max != g_sv_written_max（防模块自身 <=3000mA 起步电流自锁死）
	 * 且调用点指令窗确证写回 chip->current_max（排除 ibus_check_event_handle 常规周期调用）。 */
	if (cur_max > 0 && cur_max <= 30 &&
	    cur_max != g_sv_written_max &&
	    svooc_is_cp_fault_lr(lr)) {
		if (g_sv_cp_fault_cap == 0 || cur_max < g_sv_cp_fault_cap)
			g_sv_cp_fault_cap = cur_max;
	}

	req_ma = READ_ONCE(svooc_ibus_ma);
	if (req_ma < 300) {
		svooc_unlock(flags);
		return 0;
	}

	req_lvl = (u32)(req_ma / 100);
	if (req_lvl < 3)
		req_lvl = 3;
	if (req_lvl > 127)
		req_lvl = 127;
	if (g_sv_cp_fault_cap > 0 && req_lvl > g_sv_cp_fault_cap)
		req_lvl = g_sv_cp_fault_cap;
	if (cur_temp >= 10 && cur_temp <= 127 && req_lvl > cur_temp)
		req_lvl = cur_temp;

	/* 1) PCC 绕过：暂存并置 0 pcc_support，防止函数尾部把 current_pcc 写回覆写 current_expect */
	if (g_sv_off_pcc_en > 0) {
		unsigned long pe_a = chip + (unsigned long)g_sv_off_pcc_en;

		if (kaddr_valid(pe_a) && READ_ONCE(*(const u8 *)pe_a) == 1) {
			g_sv_stock_pcc_en = 1;
			WRITE_ONCE(*(u8 *)pe_a, 0);
			g_sv_pcc_bypassed = true;
		}
	}

	/* 2) 消除 2.0s ZOH 滞后：仅当 ap_event 定时槽 state==0（回调在途，hrtimer 跳过，零竞争）
	 *    将原厂周期 (400 = 2000ms) 缩短至 SVOOC_FAST_AP_PERIOD (100 = 500ms) */
	if (g_sv_off_ap_slot > 0) {
		unsigned long slot_a = chip + (unsigned long)g_sv_off_ap_slot;

		if (kaddr_valid(slot_a) && !(slot_a & 7) &&
		    puc_rd_u32((const void *)slot_a) == 0) {
			u32 cur_per = puc_rd_u32((const void *)(slot_a + 12));

			if (cur_per >= 200 && cur_per <= 1000) {
				g_sv_stock_ap_period = cur_per;
				WRITE_ONCE(*(u32 *)(slot_a + 12), SVOOC_FAST_AP_PERIOD);
				g_sv_ap_fast_active = true;
			} else if (cur_per == SVOOC_FAST_AP_PERIOD && g_sv_stock_ap_period >= 200) {
				g_sv_ap_fast_active = true;
			}
		}
	}

	WRITE_ONCE(*(u32 *)(chip + (unsigned long)g_sv_off_max), req_lvl);
	WRITE_ONCE(*(u32 *)(chip + (unsigned long)g_sv_off_ap),  req_lvl);
	if (g_sv_off_fcl > 0)
		WRITE_ONCE(*(u32 *)(chip + (unsigned long)g_sv_off_fcl), 0);
	if (g_sv_off_pcc > 0)
		WRITE_ONCE(*(u32 *)(chip + (unsigned long)g_sv_off_pcc), 0);
	g_sv_written_max = req_lvl;
	svooc_unlock(flags);

	atomic_set(&svooc_req_lvl, (int)req_lvl);
	atomic_inc(&svooc_curr_patched);
	return 0;
}

static int svooc_notify_pre(struct kprobe *kp, struct pt_regs *regs)
{
	unsigned long lr;
	int cnt;

	if (!READ_ONCE(svooc_full_hook))
		return 0;
	if ((u32)regs->regs[1] != 0x5Au)
		return 0;
	/* 严格放行硬件安全定时器超时（oplus_voocphy_safe_event_handle） */
	lr = (unsigned long)regs->regs[30];
	if (addr_in_range(lr, g_sv_safe_s, g_sv_safe_e))
		return 0;

	/* FAST_NOTIFY_ONGOING：维持通信不复位 VOOCPHY（queue_delayed_work_on 天然幂等去重） */
	regs->regs[1] = 0x58u;
	cnt = atomic_inc_return(&svooc_full_blocked);
	if ((cnt <= 3 || (cnt % 20) == 0) && READ_ONCE(svooc_debug))
		pr_info("cvchg: svooc suppress FAST_NOTIFY_FULL (0x5a->0x58, cnt=%d)\n", cnt);
	return 0;
}

static int svooc_txbuff_pre(struct kprobe *kp, struct pt_regs *regs)
{
	int init_ma = READ_ONCE(svooc_init_cap_ma);
	bool pending_rb = READ_ONCE(g_sv_init_need_rollback);
	unsigned long chip = (unsigned long)regs->regs[0];
	unsigned long tx0_a, tx1_a, cmd_a, atype_a, exp_a, max_a, def_a, temp_a;
	unsigned long flags;
	u8 ask_cmd, tx0, tx1;
	u32 atype, cur_exp, cur_max, cur_def, cur_temp, tgt_lvl;

	/* 无待回落事务时：仅在用户态预授权解锁时放行；
	 * 不因 svooc_ibus_ma >= 300 短路，确保启动瞬断或会话中途掉电重握手仍能解锁首帧上限。 */
	if (!pending_rb && init_ma < 300)
		return 0;
	if (!kaddr_valid(chip) || (chip & 7))
		return 0;

	cmd_a = chip + (unsigned long)g_sv_off_ask_cmd;
	if (!kaddr_valid(cmd_a))
		return 0;
	ask_cmd = READ_ONCE(*(const u8 *)cmd_a);

	/* 第 2 步协议层确定性回落（53/53 全兼容，不依赖 fcl_support / 2000ms ap_event）：
	 * 首次解锁后在紧随其后的首帧 GET_BATT_VOL (0x01) 放行真实电压，并置 adjust_curr=5；
	 * 下一帧 GET_BATT_VOL (~50-100ms) 原厂协议栈自动回 0x1f 触发二次 ASK_CURRENT_LEVEL，
	 * 立即把充电器拉回当前 current_expect（未接管=原厂起步档，已接管=当前安全期望），
	 * 避免 req_lvl == cur_exp 时 set_fastchg_current 返回 0 导致适配器目标与 current_pwd 失步。 */
	if (ask_cmd == 0x01u) {
		bool armed_rb = false;

		if (!pending_rb)
			return 0;
		svooc_lock(&flags);
		if (g_sv_init_need_rollback && chip == g_sv_init_chip) {
			g_sv_init_need_rollback = false;
			if (g_sv_off_adjust_curr > 0) {
				unsigned long adj_a = chip + (unsigned long)g_sv_off_adjust_curr;

				if (kaddr_valid(adj_a) && READ_ONCE(*(const u8 *)adj_a) == 0) {
					WRITE_ONCE(*(u8 *)adj_a, 5u);
					armed_rb = true;
				}
			}
		}
		svooc_unlock(flags);
		if (armed_rb && READ_ONCE(svooc_debug))
			pr_info("cvchg: svooc init handshake rollback armed (adjust_curr=5)\n");
		return 0;
	}

	if (ask_cmd != 0x03u)	/* ASK_CURRENT_LEVEL */
		return 0;
	if (init_ma < 300)
		return 0;

	tx0_a   = chip + (unsigned long)g_sv_off_txbuff;
	tx1_a   = tx0_a + 1;
	atype_a = chip + (unsigned long)g_sv_off_adapter_type;
	exp_a   = chip + (unsigned long)g_sv_off_expect;
	max_a   = chip + (unsigned long)g_sv_off_max;
	def_a   = chip + (unsigned long)(g_sv_off_expect - 4);
	temp_a  = chip + (unsigned long)g_sv_off_temp;

	if (!kaddr_valid(tx0_a) || !kaddr_valid(tx1_a) ||
	    !kaddr_valid(atype_a) || (atype_a & 3) || !kaddr_valid(exp_a) || (exp_a & 3) ||
	    !kaddr_valid(max_a) || (max_a & 3) || !kaddr_valid(def_a) || (def_a & 3) ||
	    !kaddr_valid(temp_a) || (temp_a & 3))
		return 0;

	atype = puc_rd_u32((const void *)atype_a);
	if (atype != 2u)	/* 仅放行 SVOOC，绝不碰 VOOC 2.0/3.0 */
		return 0;

	svooc_lock(&flags);
	if (chip != g_sv_init_chip) {
		g_sv_init_chip = chip;
		g_sv_init_handled = false;
		g_sv_init_sent = false;
		g_sv_init_need_rollback = false;
		g_sv_init_orig = 0;
	}
	if (g_sv_init_handled) {
		svooc_unlock(flags);
		return 0;
	}

	tx0      = READ_ONCE(*(const u8 *)tx0_a);
	tx1      = READ_ONCE(*(const u8 *)tx1_a);
	cur_exp  = puc_rd_u32((const void *)exp_a);
	cur_max  = puc_rd_u32((const void *)max_a);
	cur_def  = puc_rd_u32((const void *)def_a);
	cur_temp = puc_rd_u32((const void *)temp_a);

	/* 逐字节自校验 fail-closed：非标准打包/移位帧/PCC/未知 ROM 格式一律原样放行 */
	if (cur_exp < 1 || cur_exp > 127 || (tx0 & 0x7Fu) != cur_exp || (tx1 & 0xFCu) != 0) {
		svooc_unlock(flags);
		return 0;
	}
	if (cur_max < 1 || cur_max > 127 || cur_def < 10 || cur_def > 127 ||
	    cur_temp < 10 || cur_temp > 127) {
		svooc_unlock(flags);
		return 0;
	}

	tgt_lvl = (u32)(init_ma / 100);
	if (tgt_lvl > 127)
		tgt_lvl = 127;
	if (tgt_lvl > cur_def)
		tgt_lvl = cur_def;
	if (tgt_lvl > cur_temp)
		tgt_lvl = cur_temp;
	if (g_sv_cp_fault_cap > 0 && tgt_lvl > g_sv_cp_fault_cap)
		tgt_lvl = g_sv_cp_fault_cap;

	g_sv_init_orig = cur_exp;
	g_sv_init_handled = true;

	/* 仅覆写 tx_buff[0] 低 7 位向充电器解锁会话上限；当 adjust_curr 偏移已解码时保持
	 * current_expect / current_max / current_pwd 全程为安全原厂值，在首帧 0x01 后立即
	 * 通过协议层 0x1f 确定性拉回 orig_lvl（无 adjust_curr 偏移时退回写 current_expect）。
	 * 放行接管态重握手下 svooc_curr_pre 刚写入 g_sv_written_max 的窄竞态（仍禁止 cur_max < cur_exp）。 */
	if (tgt_lvl > cur_exp &&
	    (cur_max == cur_exp ||
	     (g_sv_written_max > 0 && cur_max == g_sv_written_max && cur_exp <= cur_max))) {
		WRITE_ONCE(*(u8 *)tx0_a, (u8)((tx0 & 0x80u) | (tgt_lvl & 0x7Fu)));
		if (g_sv_off_adjust_curr > 0)
			g_sv_init_need_rollback = true;
		else
			WRITE_ONCE(*(u32 *)exp_a, tgt_lvl);
		g_sv_init_sent = true;
		svooc_unlock(flags);
		if (READ_ONCE(svooc_debug))
			pr_info("cvchg: svooc init handshake unlocked %u -> %u (max stays %u, proto_rb=%d)\n",
				cur_exp, tgt_lvl, cur_max, g_sv_off_adjust_curr > 0 ? 1 : 0);
		return 0;
	}
	svooc_unlock(flags);
	return 0;
}

static int svooc_reset_pre(struct kprobe *kp, struct pt_regs *regs)
{
	unsigned long flags;

	svooc_lock(&flags);
	svooc_restore_state_locked();
	g_sv_chip = 0;
	g_sv_stock_max = 0;
	g_sv_stock_ap = 0;
	g_sv_cp_fault_cap = 0;
	g_sv_stock_pcc_en = 0;
	g_sv_stock_ap_period = 0;
	g_sv_init_chip = 0;
	g_sv_init_handled = false;
	g_sv_init_sent = false;
	g_sv_init_need_rollback = false;
	g_sv_init_orig = 0;
	svooc_unlock(flags);
	return 0;
}

static int svooc_warm_pre(struct kprobe *kp, struct pt_regs *regs)
{
	warm_handle_gated(WARM_SLOT_VOOC, (unsigned long)regs->regs[0],
			  g_vooc_qtr_nh, g_vooc_qtr_def, g_vooc_qtr_def + 4, &svooc_warm_hook);
	return 0;
}

static int svooc_vphy_warm_pre(struct kprobe *kp, struct pt_regs *regs)
{
	warm_handle_gated(WARM_SLOT_VPHY, (unsigned long)regs->regs[0],
			  g_vphy_ra_nh, g_vphy_ra_nh + 4, g_vphy_ra_hi, &svooc_warm_hook);
	return 0;
}

static struct kprobe svooc_curr_kp       = { .pre_handler = svooc_curr_pre      };
static struct kprobe svooc_notify_kp     = { .pre_handler = svooc_notify_pre    };
static struct kprobe svooc_reset_kp      = { .pre_handler = svooc_reset_pre     };
static struct kprobe svooc_warm_kp       = { .pre_handler = svooc_warm_pre      };
static struct kprobe svooc_allow_warm_kp = { .pre_handler = svooc_warm_pre      };
static struct kprobe svooc_vphy_warm_kp  = { .pre_handler = svooc_vphy_warm_pre };
static struct kprobe svooc_txbuff_kp     = { .pre_handler = svooc_txbuff_pre    };

static int svooc_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;
	bool w_cap = READ_ONCE(warm_slots[WARM_SLOT_VOOC].captured);
	bool vw_act = READ_ONCE(warm_slots[WARM_SLOT_VPHY].active);
	unsigned long flags;
	u32 cp_fault, init_orig;
	bool ap_fast, pcc_byp, init_sent;

	svooc_lock(&flags);
	cp_fault  = g_sv_cp_fault_cap;
	ap_fast   = g_sv_ap_fast_active;
	pcc_byp   = g_sv_pcc_bypassed;
	init_orig = g_sv_init_orig;
	init_sent = g_sv_init_sent;
	svooc_unlock(flags);

	/* 19列（前 13 / 16 列向后兼容）：
	 * curr_ok full_ok warm_ok ap_seen req_lvl cp_fault curr_patched full_blocked
	 * warm_cap warm_act warm_orig warm_tgt warm_hi ap_fast pcc_bypass vphy_warm_act
	 * txbuff_ok init_orig init_sent */
	n += int_str(buf + n, svooc_curr_kp_ok ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, svooc_notify_kp_ok ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, (svooc_warm_kp_ok || svooc_allow_warm_kp_ok) ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&svooc_ap_seen));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&svooc_req_lvl));
	buf[n++] = ' ';
	n += int_str(buf + n, (int)cp_fault);
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&svooc_curr_patched));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&svooc_full_blocked));
	buf[n++] = ' ';
	n += int_str(buf + n, w_cap ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, READ_ONCE(warm_slots[WARM_SLOT_VOOC].active) ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, READ_ONCE(warm_slots[WARM_SLOT_VOOC].orig_def));
	buf[n++] = ' ';
	n += int_str(buf + n, w_cap ? READ_ONCE(warm_slots[WARM_SLOT_VOOC].target_temp) : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, w_cap ? READ_ONCE(warm_slots[WARM_SLOT_VOOC].over_high) : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, ap_fast ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, pcc_byp ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, vw_act ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, svooc_txbuff_kp_ok ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, (int)init_orig);
	buf[n++] = ' ';
	n += int_str(buf + n, init_sent ? 1 : 0);
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops svooc_stat_ops = { .get = svooc_stat_get };
module_param_cb(svooc_stat, &svooc_stat_ops, NULL, 0444);
MODULE_PARM_DESC(svooc_stat, "read: curr_ok full_ok warm_ok ap_seen req_lvl cp_fault curr_patched full_blocked warm_cap warm_act warm_orig warm_tgt warm_hi ap_fast pcc_bypass vphy_warm_act txbuff_ok init_orig init_sent");

static void __init svooc_resolve_range(const char *mod_sym, const char *plain_sym,
				       int max_insns, unsigned long *s_out, unsigned long *e_out)
{
	unsigned long a = warm_sym_addr_mod(mod_sym, plain_sym);

	if (a) {
		int n = warm_fn_insns(a, max_insns);

		*s_out = a;
		*e_out = a + (unsigned long)n * 4;
	}
}

/* 验证目标函数以 x0 (struct oplus_vooc_chip *) 为基址同时访问 nh_off 与 def_off */
static bool __init svooc_verify_vooc_fn(unsigned long fn, int nh_off, int def_off)
{
	int n_insns = warm_fn_insns(fn, 1024);
	u32 base_mask;
	bool saw_nh = false, saw_def = false;
	int i;

	if (n_insns < 24)
		return false;
	base_mask = warm_scan_base_mask(fn, n_insns);
	for (i = 0; i < n_insns; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		if (a64_is_ldr_w(w) && (base_mask & (1u << a64_rn(w)))) {
			int off = (int)(a64_imm12(w) * 4);

			if (off == nh_off)
				saw_nh = true;
			else if (off == def_off)
				saw_def = true;
			if (saw_nh && saw_def)
				return true;
		}
	}
	return false;
}

static void __init svooc_init_hooks(void)
{
	unsigned long fn;

	svooc_resolve_range("oplus_chg_v2:oplus_voocphy_interrupt_handler",
			    "oplus_voocphy_interrupt_handler", 2048, &g_sv_intr_s, &g_sv_intr_e);
	svooc_resolve_range("oplus_chg_v2:oplus_voocphy_ibus_check_event_handle",
			    "oplus_voocphy_ibus_check_event_handle", 512, &g_sv_ibus_s, &g_sv_ibus_e);
	svooc_resolve_range("oplus_chg_v2:oplus_voocphy_curr_event_handle",
			    "oplus_voocphy_curr_event_handle", 2560, &g_sv_ceh_s, &g_sv_ceh_e);
	svooc_resolve_range("oplus_chg_v2:oplus_voocphy_safe_event_handle",
			    "oplus_voocphy_safe_event_handle", 256, &g_sv_safe_s, &g_sv_safe_e);

	fn = warm_sym_addr_mod("oplus_chg_v2:oplus_voocphy_ap_event_handle",
			       "oplus_voocphy_ap_event_handle");
	if (fn) {
		if (svooc_scan_ap_event_slot(fn, &g_sv_off_ap_slot))
			pr_info("cvchg: svooc ap_slot=%#x\n", g_sv_off_ap_slot);
		if (svooc_scan_ap_adjust_curr(fn, &g_sv_off_adjust_curr))
			pr_info("cvchg: svooc adjust_curr=%#x\n", g_sv_off_adjust_curr);
	}

	fn = warm_sym_addr_mod("oplus_chg_v2:oplus_voocphy_set_fastchg_current",
			       "oplus_voocphy_set_fastchg_current");
	if (fn && svooc_scan_set_fastchg_current(fn)) {
		if (cv_register_kprobe_mod(&svooc_reset_kp,
					   "oplus_chg_v2:oplus_voocphy_reset_variables",
					   "oplus_voocphy_reset_variables") == 0) {
			svooc_reset_kp_ok = true;
			if (cv_register_kprobe_mod(&svooc_curr_kp,
						   "oplus_chg_v2:oplus_voocphy_set_fastchg_current",
						   "oplus_voocphy_set_fastchg_current") == 0) {
				svooc_curr_kp_ok = true;
				pr_info("cvchg: svooc curr @ %px (exp=%#x max=%#x ap=%#x temp=%#x fcl=%#x pcc=%#x pcc_en=%#x slot=%#x atype=%#x)\n",
					svooc_curr_kp.addr, g_sv_off_expect, g_sv_off_max,
					g_sv_off_ap, g_sv_off_temp, g_sv_off_fcl,
					g_sv_off_pcc, g_sv_off_pcc_en, g_sv_off_ap_slot,
					g_sv_off_adapter_type);
			} else {
				unregister_kprobe(&svooc_reset_kp);
				svooc_reset_kp_ok = false;
			}
		}
	}

	/* 首次握手 ASK_CURRENT_LEVEL 解锁钩子（依赖 curr/reset、default_curr 交叉校验及 unique tx/cmd 对） */
	if (svooc_curr_kp_ok && svooc_reset_kp_ok && g_sv_off_expect > 4 &&
	    g_sv_off_adapter_type > 0) {
		unsigned long rst_fn = warm_sym_addr_mod(
			"oplus_chg_v2:oplus_voocphy_reset_variables",
			"oplus_voocphy_reset_variables");
		unsigned long tx_fn = warm_sym_addr_mod(
			"oplus_chg_v2:oplus_voocphy_set_txbuff",
			"oplus_voocphy_set_txbuff");

		if (rst_fn && tx_fn && svooc_verify_default_curr(rst_fn, g_sv_off_expect) &&
		    svooc_scan_set_txbuff(tx_fn, &g_sv_off_txbuff, &g_sv_off_ask_cmd)) {
			if (cv_register_kprobe_mod(&svooc_txbuff_kp,
						   "oplus_chg_v2:oplus_voocphy_set_txbuff",
						   "oplus_voocphy_set_txbuff") == 0) {
				svooc_txbuff_kp_ok = true;
				pr_info("cvchg: svooc txbuff @ %px (tx=%#x cmd=%#x atype=%#x def=%#x adj=%#x)\n",
					svooc_txbuff_kp.addr, g_sv_off_txbuff,
					g_sv_off_ask_cmd, g_sv_off_adapter_type,
					g_sv_off_expect - 4, g_sv_off_adjust_curr);
			}
		}
	}

	fn = warm_sym_addr_mod("oplus_chg_v2:oplus_voocphy_set_status_and_notify_ap",
			       "oplus_voocphy_set_status_and_notify_ap");
	if (fn && svooc_verify_notify_fn(fn)) {
		if (cv_register_kprobe_mod(&svooc_notify_kp,
					   "oplus_chg_v2:oplus_voocphy_set_status_and_notify_ap",
					   "oplus_voocphy_set_status_and_notify_ap") == 0) {
			svooc_notify_kp_ok = true;
			pr_info("cvchg: svooc notify @ %px (safe=%px..%px)\n",
				svooc_notify_kp.addr, (void *)g_sv_safe_s, (void *)g_sv_safe_e);
		}
	}

	/* 先从 oplus_vooc_{query,get}_temp_range 解码 (nh_off, def_off)，再优先挂周期必执行的
	 * oplus_vooc_check_temp_range（回退 query/get）+ 协同挂冷插电守卫 oplus_vooc_is_allow_fast_chg */
	{
		const char *scan_mod = "oplus_chg_v2:oplus_vooc_query_temp_range";
		const char *scan_plain = "oplus_vooc_query_temp_range";
		bool scanned = false;

		fn = warm_sym_addr_mod(scan_mod, scan_plain);
		if (fn && svooc_scan_vooc_temp_range(fn, &g_vooc_qtr_nh, &g_vooc_qtr_def)) {
			scanned = true;
		} else {
			scan_mod = "oplus_chg_v2:oplus_vooc_get_temp_range";
			scan_plain = "oplus_vooc_get_temp_range";
			fn = warm_sym_addr_mod(scan_mod, scan_plain);
			if (fn && svooc_scan_vooc_temp_range(fn, &g_vooc_qtr_nh, &g_vooc_qtr_def))
				scanned = true;
		}

		if (scanned) {
			unsigned long chk_fn = warm_sym_addr_mod(
				"oplus_chg_v2:oplus_vooc_check_temp_range",
				"oplus_vooc_check_temp_range");
			unsigned long allow_fn = warm_sym_addr_mod(
				"oplus_chg_v2:oplus_vooc_is_allow_fast_chg",
				"oplus_vooc_is_allow_fast_chg");

			if (chk_fn && svooc_verify_vooc_fn(chk_fn, g_vooc_qtr_nh, g_vooc_qtr_def) &&
			    cv_register_kprobe_mod(&svooc_warm_kp,
						   "oplus_chg_v2:oplus_vooc_check_temp_range",
						   "oplus_vooc_check_temp_range") == 0) {
				svooc_warm_kp_ok = true;
				pr_info("cvchg: svooc warm(check) @ %px (nh=%#x def=%#x)\n",
					svooc_warm_kp.addr, g_vooc_qtr_nh, g_vooc_qtr_def);
			} else if (cv_register_kprobe_mod(&svooc_warm_kp, scan_mod, scan_plain) == 0) {
				svooc_warm_kp_ok = true;
				pr_info("cvchg: svooc warm(%s) @ %px (nh=%#x def=%#x)\n",
					scan_plain, svooc_warm_kp.addr,
					g_vooc_qtr_nh, g_vooc_qtr_def);
			}

			if (allow_fn && svooc_verify_vooc_fn(allow_fn, g_vooc_qtr_nh, g_vooc_qtr_def) &&
			    cv_register_kprobe_mod(&svooc_allow_warm_kp,
						   "oplus_chg_v2:oplus_vooc_is_allow_fast_chg",
						   "oplus_vooc_is_allow_fast_chg") == 0) {
				svooc_allow_warm_kp_ok = true;
				pr_info("cvchg: svooc warm(allow) @ %px (nh=%#x def=%#x)\n",
					svooc_allow_warm_kp.addr, g_vooc_qtr_nh, g_vooc_qtr_def);
			}
		}
	}

	/* 协同挂 oplus_voocphy_check_fastchg_real_allow，解除 voocphy 侧独立 440 温区重入拦截 */
	fn = warm_sym_addr_mod("oplus_chg_v2:oplus_voocphy_check_fastchg_real_allow",
			       "oplus_voocphy_check_fastchg_real_allow");
	if (fn && svooc_scan_vphy_real_allow(fn, &g_vphy_ra_nh, &g_vphy_ra_hi)) {
		if (cv_register_kprobe_mod(&svooc_vphy_warm_kp,
					   "oplus_chg_v2:oplus_voocphy_check_fastchg_real_allow",
					   "oplus_voocphy_check_fastchg_real_allow") == 0) {
			svooc_vphy_warm_kp_ok = true;
			pr_info("cvchg: svooc vphy_warm @ %px (nh=%#x hi=%#x)\n",
				svooc_vphy_warm_kp.addr, g_vphy_ra_nh, g_vphy_ra_hi);
		}
	}
}

/* ============================================================================
 * 钩子 F：电量计芯片原始温度 T_FG 只读监测（oplus_mms_gauge_real_temp）
 *
 * 严格纯只读（绝不改写寄存器、绝不屏蔽 TFG_VOTER）：
 * 在 oplus_mms_gauge_real_temp 调用 oplus_gauge_get_batt_temperature 后紧随的
 * `str wRt, [xRn]` 处挂单点 kprobe，捕获保护板电量计 IC 原始温度（0.1°C）导出至
 * 只读参数 tfg_stat（ok temp01 seq），供用户态在 72–76°C 提前平滑回撤电流，
 * 避免 150W 冲破原厂 80.0°C TFG_VOTER 硬断 5V。
 * ============================================================================ */

static bool     tfg_kp_ok;
static u32      g_tfg_str_off;
static u32      g_tfg_reg;
static u32      g_tfg_expect_insn;
static atomic_t g_tfg_temp01 = ATOMIC_INIT(0);
static atomic_t g_tfg_seq    = ATOMIC_INIT(0);

static bool __init tfg_scan_real_temp(unsigned long fn)
{
	const u32 *code = (const u32 *)fn;
	int n = warm_fn_insns(fn, 64);
	int bl_cnt = 0;
	int i, j;

	if (n < 12)
		return false;

	for (i = 0; i < n; i++) {
		if ((code[i] & 0xFC000000u) == 0x94000000u) {
			bl_cnt++;
			if (bl_cnt == 2) {
				for (j = i + 1; j < n && j <= i + 8; j++) {
					u32 insn = code[j];
					/* str wRt, [xRn, #0] */
					if ((insn & 0xFFFFFC00u) == 0xB9000000u) {
						u32 rt = insn & 0x1Fu;
						u32 rn = (insn >> 5) & 0x1Fu;
						if (rt < 31 && rn < 31) {
							g_tfg_str_off = (u32)j * 4u;
							g_tfg_reg = rt;
							g_tfg_expect_insn = insn;
							return true;
						}
					}
				}
				return false;
			}
		}
	}
	return false;
}

static int tfg_pre(struct kprobe *kp, struct pt_regs *regs)
{
	int t = (int)(s32)regs->regs[g_tfg_reg];

	if (t >= -400 && t <= 1500) {
		atomic_set(&g_tfg_temp01, t);
		atomic_inc(&g_tfg_seq);
	}
	return 0;
}

static struct kprobe tfg_kp = { .pre_handler = tfg_pre };

static int tfg_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;

	/* 3列：ok temp01 seq */
	n += int_str(buf + n, tfg_kp_ok ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&g_tfg_temp01));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&g_tfg_seq) & 0x7FFFFFFF);
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops tfg_stat_ops = { .get = tfg_stat_get };
module_param_cb(tfg_stat, &tfg_stat_ops, NULL, 0444);
MODULE_PARM_DESC(tfg_stat, "read-only fuel-gauge die temp: ok temp01 seq");

static void __init tfg_init_hook(void)
{
	unsigned long fn = warm_sym_addr_mod("oplus_chg_v2:oplus_mms_gauge_real_temp",
					     "oplus_mms_gauge_real_temp");
	int ret;

	if (!fn || !tfg_scan_real_temp(fn)) {
		pr_warn("cvchg: tfg 跨版本指纹未匹配，跳过只读 T_FG 监测\n");
		return;
	}
	tfg_kp.symbol_name = NULL;
	tfg_kp.offset = 0;
	tfg_kp.addr = (kprobe_opcode_t *)(fn + (unsigned long)g_tfg_str_off);
	ret = register_kprobe(&tfg_kp);
	if (ret == 0) {
		if ((u32)tfg_kp.opcode != g_tfg_expect_insn) {
			unregister_kprobe(&tfg_kp);
			pr_warn("cvchg: tfg opcode mismatch (%#x != %#x), unregistered\n",
				(u32)tfg_kp.opcode, g_tfg_expect_insn);
			return;
		}
		tfg_kp_ok = true;
		pr_info("cvchg: tfg readonly kprobe @ %px (+%#x, w%u)\n",
			tfg_kp.addr, g_tfg_str_off, g_tfg_reg);
	} else {
		pr_warn("cvchg: register_kprobe(tfg) -> %d\n", ret);
	}
}

/* ============================================================================
 * 钩子 G：UFCS 适配器原始 PDO / PIE 电流能力只读采集（oplus_ufcs_pdo_set）
 *
 * 严格纯只读（绝不改写任何内核寄存器或结构体字段，零新增 GKI 符号）：
 * 一加 13 等 100W 机型在 oplus_ufcs_switch_run_flow 中会把真 150W 充电头的
 * adapter_power / cpa_power / ADAPTER_IMAX_VOTER 全部按手机 100W 规格截断为 9100 mA，
 * 但原始协商表 chip->pdo.data[7] 与 chip->pie.data[7] 仍完整保留在结构体中。
 * 本钩子在加载期静态反解 ufcs_vbus / pdo / pie 偏移，运行期在 oplus_ufcs_pdo_set 入口
 * 只读采样真实同档电压最大电流导出至 ufcs_raw_stat（ok vbus_mv pdo_imax pie_imax raw_imax seq），
 * 并在 oplus_ufcs_force_exit 清零缓存防止跨头串台。
 * ============================================================================ */

static bool     ufcs_raw_kp_ok;
static bool     ufcs_raw_exit_kp_ok;
static int      g_ur_off_vbus;
static int      g_ur_off_pdo;
static int      g_ur_off_pie;
static atomic_t g_ur_vbus_mv  = ATOMIC_INIT(0);
static atomic_t g_ur_pdo_imax = ATOMIC_INIT(0);
static atomic_t g_ur_pie_imax = ATOMIC_INIT(0);
static atomic_t g_ur_raw_imax = ATOMIC_INIT(0);
static atomic_t g_ur_seq      = ATOMIC_INIT(0);

static inline bool a64_is_movz_w(u32 w)   { return (w & 0xFFE00000u) == 0x52800000u; }
static inline u32  a64_movz_imm16(u32 w)  { return (w >> 5) & 0xFFFFu; }
static inline bool a64_is_add_xi(u32 w)   { return (w & 0xFF800000u) == 0x91000000u; }
static inline bool a64_is_add_xr(u32 w)   { return (w & 0xFFE0FC00u) == 0x8B000000u; }
static inline bool a64_is_cmp_wr(u32 w)   { return (w & 0xFFE0FC1Fu) == 0x6B00001Fu; }

static bool __init ufcs_raw_verify_pdo_set(unsigned long fn)
{
	int n = warm_fn_insns(fn, 160);
	int i;

	if (n < 8)
		return false;
	for (i = 0; i < n; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);

		/* OPLUS_IC_FUNC_UFCS_PDO_SET = 0x385 (901) */
		if (a64_is_movz_w(w) && a64_rd(w) == 1u && a64_movz_imm16(w) == 0x385u)
			return true;
	}
	return false;
}

static int __init ufcs_raw_scan_vbus(unsigned long fn)
{
	int n = warm_fn_insns(fn, 256);
	int i, k;

	if (n < 16)
		return 0;
	for (i = 0; i + 1 < n; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);
		u32 w1, rc, rn, rm;
		int vreg = -1;

		/* 11000 mV = 0x2af8 */
		if (!a64_is_movz_w(w) || a64_movz_imm16(w) != 0x2AF8u)
			continue;
		rc = a64_rd(w);
		w1 = cv_rd32(fn + (unsigned long)(i + 1) * 4);
		if (!a64_is_cmp_wr(w1))
			continue;
		rn = a64_rn(w1);
		rm = a64_rm(w1);
		if (rm == rc)
			vreg = (int)rn;
		else if (rn == rc)
			vreg = (int)rm;
		if (vreg < 0 || vreg >= 31)
			continue;

		for (k = i - 1; k >= 0 && k >= i - 25; k--) {
			u32 wk = cv_rd32(fn + (unsigned long)k * 4);

			if (a64_is_ldr_w(wk) && (int)a64_rd(wk) == vreg) {
				int off = (int)(a64_imm12(wk) * 4);

				if (off >= 0x100 && off <= 0x3000)
					return off;
			}
		}
	}
	return 0;
}

static int __init ufcs_raw_scan_ic_buf(unsigned long fn, int max_n, u32 fid)
{
	int n = warm_fn_insns(fn, max_n);
	int i, k;

	if (n < 24)
		return 0;
	for (i = 0; i < n; i++) {
		u32 w = cv_rd32(fn + (unsigned long)i * 4);
		int reg_imm[32];
		int base = -1, chip_reg = -1;

		if (!a64_is_movz_w(w) || a64_rd(w) != 1u || a64_movz_imm16(w) != fid)
			continue;
		for (k = 0; k < 32; k++)
			reg_imm[k] = -1;

		for (k = 1; k < 20 && i + k < n; k++) {
			u32 wk = cv_rd32(fn + (unsigned long)(i + k) * 4);

			if (a64_is_movz_w(wk)) {
				reg_imm[a64_rd(wk)] = (int)a64_movz_imm16(wk);
			} else if (a64_is_add_xr(wk) && a64_rd(wk) == 1u) {
				u32 rm = a64_rm(wk);

				if (reg_imm[rm] >= 0x100) {
					base = reg_imm[rm];
					chip_reg = (int)a64_rn(wk);
					break;
				}
			} else if (a64_is_add_xi(wk) && a64_rd(wk) == 1u) {
				int imm = (int)(a64_imm12(wk) << (((wk >> 22) & 1u) ? 12 : 0));
				u32 rn = a64_rn(wk);

				if (rn == 1u && reg_imm[1] >= 0) {
					base = reg_imm[1] + imm;
					break;
				}
				reg_imm[1] = imm;
				chip_reg = (int)rn;
				if (k + 1 < 20 && i + k + 1 < n) {
					u32 wn = cv_rd32(fn + (unsigned long)(i + k + 1) * 4);

					if (a64_is_add_xi(wn) && a64_rd(wn) == 1u &&
					    a64_rn(wn) == 1u)
						continue;
				}
				if (imm >= 0x100) {
					base = imm;
					break;
				}
			}
		}

		if (base < 0x100 || base > 0x4000 || (base & 7) ||
		    chip_reg < 0 || chip_reg >= 31)
			continue;

		/* 强校验：后文 5..50 条指令内必须存在 str w*, [x_chip, #base+0x38]（写入 .num） */
		for (k = 5; k < 50 && i + k < n; k++) {
			u32 wk = cv_rd32(fn + (unsigned long)(i + k) * 4);

			if (a64_is_str_w(wk) && (int)a64_rn(wk) == chip_reg &&
			    (int)(a64_imm12(wk) * 4) == base + 0x38)
				return base;
		}
	}
	return 0;
}

static int ufcs_raw_pdo_pre(struct kprobe *kp, struct pt_regs *regs)
{
	unsigned long chip = (unsigned long)regs->regs[0];
	int vbus_mv, pdo_max = 0, pie_max = 0, raw_max, i;

	if (!kaddr_valid(chip) || (chip & 7))
		return 0;
	if (!kaddr_valid(chip + (unsigned long)g_ur_off_vbus))
		return 0;

	vbus_mv = (int)puc_rd_u32((const void *)(chip + (unsigned long)g_ur_off_vbus));
	if (vbus_mv < 4500 || vbus_mv > 32000)
		return 0;

	if (g_ur_off_pdo > 0 &&
	    kaddr_valid(chip + (unsigned long)g_ur_off_pdo) &&
	    kaddr_valid(chip + (unsigned long)g_ur_off_pdo + 0x3C)) {
		int num = (int)puc_rd_u32((const void *)(chip + (unsigned long)g_ur_off_pdo + 0x38));

		if (num >= 1 && num <= 7) {
			for (i = 0; i < num; i++) {
				u64 d = (u64)puc_rd_u64(
					(const void *)(chip + (unsigned long)g_ur_off_pdo +
						       (unsigned long)i * 8));
				int max_v = (int)(((d >> 40) & 0xFFFFULL) * 10ULL);
				int min_v = (int)(((d >> 24) & 0xFFFFULL) * 10ULL);
				int max_i = (int)(((d >> 8) & 0xFFFFULL) * 10ULL);

				if (max_v >= vbus_mv && min_v <= vbus_mv &&
				    max_i >= 500 && max_i <= 20000 && max_i > pdo_max)
					pdo_max = max_i;
			}
		}
	}

	if (g_ur_off_pie > 0 &&
	    kaddr_valid(chip + (unsigned long)g_ur_off_pie) &&
	    kaddr_valid(chip + (unsigned long)g_ur_off_pie + 0x3C)) {
		int num = (int)puc_rd_u32((const void *)(chip + (unsigned long)g_ur_off_pie + 0x38));

		if (num >= 1 && num <= 7) {
			for (i = 0; i < num; i++) {
				u64 d = (u64)puc_rd_u64(
					(const void *)(chip + (unsigned long)g_ur_off_pie +
						       (unsigned long)i * 8));
				int ptype = (int)((d >> 32) & 0x7ULL);
				int vol_mv = (int)(((d >> 16) & 0xFFFFULL) * 10ULL);
				int curr_ma = (int)((d & 0xFFFFULL) * 10ULL);

				/* 仅采样 UFCS(ptype==0) 且电压处于当前总线同档 [vbus, vbus+1500mV] */
				if (ptype == 0 && vol_mv >= vbus_mv && vol_mv <= vbus_mv + 1500 &&
				    curr_ma >= 500 && curr_ma <= 20000 && curr_ma > pie_max)
					pie_max = curr_ma;
			}
		}
	}

	raw_max = (pie_max > pdo_max) ? pie_max : pdo_max;
	atomic_set(&g_ur_vbus_mv, vbus_mv);
	atomic_set(&g_ur_pdo_imax, pdo_max);
	atomic_set(&g_ur_pie_imax, pie_max);
	atomic_set(&g_ur_raw_imax, raw_max);
	atomic_inc(&g_ur_seq);
	return 0;
}

static int ufcs_raw_exit_pre(struct kprobe *kp, struct pt_regs *regs)
{
	atomic_set(&g_ur_vbus_mv, 0);
	atomic_set(&g_ur_pdo_imax, 0);
	atomic_set(&g_ur_pie_imax, 0);
	atomic_set(&g_ur_raw_imax, 0);
	atomic_inc(&g_ur_seq);
	return 0;
}

static struct kprobe ufcs_raw_kp      = { .pre_handler = ufcs_raw_pdo_pre };
static struct kprobe ufcs_raw_exit_kp = { .pre_handler = ufcs_raw_exit_pre };

static int ufcs_raw_stat_get(char *buf, const struct kernel_param *kp)
{
	int n = 0;

	/* 6列：ok vbus_mv pdo_imax pie_imax raw_imax seq */
	n += int_str(buf + n, ufcs_raw_kp_ok ? 1 : 0);
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&g_ur_vbus_mv));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&g_ur_pdo_imax));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&g_ur_pie_imax));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&g_ur_raw_imax));
	buf[n++] = ' ';
	n += int_str(buf + n, atomic_read(&g_ur_seq) & 0x7FFFFFFF);
	buf[n++] = '\n';
	return n;
}

static const struct kernel_param_ops ufcs_raw_stat_ops = { .get = ufcs_raw_stat_get };
module_param_cb(ufcs_raw_stat, &ufcs_raw_stat_ops, NULL, 0444);
MODULE_PARM_DESC(ufcs_raw_stat, "read-only raw UFCS PDO/PIE imax: ok vbus_mv pdo_imax pie_imax raw_imax seq");

static void __init ufcs_raw_init_hooks(void)
{
	unsigned long fn_pdo_set, fn_pwr, fn_flow;

	fn_pdo_set = warm_sym_addr_mod("oplus_chg_v2:oplus_ufcs_pdo_set", "oplus_ufcs_pdo_set");
	fn_pwr = warm_sym_addr_mod("oplus_chg_v2:oplus_ufcs_get_ufcs_power",
				   "oplus_ufcs_get_ufcs_power");
	if (!fn_pdo_set || !fn_pwr || !ufcs_raw_verify_pdo_set(fn_pdo_set)) {
		pr_warn("cvchg: ufcs_raw 指纹校验未通过，跳过原始 PDO/PIE 采集\n");
		return;
	}

	g_ur_off_vbus = ufcs_raw_scan_vbus(fn_pwr);
	if (!g_ur_off_vbus) {
		pr_warn("cvchg: ufcs_raw 未解出 ufcs_vbus 偏移，跳过\n");
		return;
	}

	fn_flow = warm_sym_addr_mod("oplus_chg_v2:oplus_ufcs_switch_run_flow",
				    "oplus_ufcs_switch_run_flow");
	if (fn_flow) {
		g_ur_off_pdo = ufcs_raw_scan_ic_buf(fn_flow, 4096, 0x38Du);
		g_ur_off_pie = ufcs_raw_scan_ic_buf(fn_flow, 4096, 0x391u);
	}
	if (!g_ur_off_pie) {
		unsigned long fn_pie = warm_sym_addr_mod("oplus_chg_v2:oplus_ufcs_deal_power_info",
							 "oplus_ufcs_deal_power_info");
		if (fn_pie)
			g_ur_off_pie = ufcs_raw_scan_ic_buf(fn_pie, 512, 0x391u);
	}

	if (!g_ur_off_pdo && !g_ur_off_pie) {
		pr_warn("cvchg: ufcs_raw 未解出 pdo/pie 偏移，跳过\n");
		return;
	}

	if (cv_register_kprobe_mod(&ufcs_raw_kp, "oplus_chg_v2:oplus_ufcs_pdo_set",
				   "oplus_ufcs_pdo_set") == 0) {
		ufcs_raw_kp_ok = true;
		if (cv_register_kprobe_mod(&ufcs_raw_exit_kp, "oplus_chg_v2:oplus_ufcs_force_exit",
					   "oplus_ufcs_force_exit") == 0)
			ufcs_raw_exit_kp_ok = true;
		pr_info("cvchg: ufcs_raw readonly @ %px (vbus=%#x pdo=%#x pie=%#x exit=%d)\n",
			ufcs_raw_kp.addr, g_ur_off_vbus, g_ur_off_pdo, g_ur_off_pie,
			ufcs_raw_exit_kp_ok ? 1 : 0);
	} else {
		pr_warn("cvchg: register_kprobe(ufcs_raw) failed\n");
	}
}

static int __init cvchg_init(void)
{
	int ret;

	if (ladder_dup_delta < 0) {
		pr_err("cvchg: ladder_dup_delta=%d 非法（不得为负），拒绝加载\n",
		       ladder_dup_delta);
		return -EINVAL;
	}

	/* 钩子 A：阶梯末档改写。先确定注入点（锚点自定位 / 手工 delta） */
	if (ladder_dup_delta > 0) {
		puc_kp.offset = (unsigned int)ladder_dup_delta;
		g_ladder_src = 2;
		pr_warn("cvchg: 使用手工 delta %#x\n", ladder_dup_delta);
		ret = cv_register_kprobe_mod(&puc_kp, "oplus_chg_v2:puc_strategy_get_data",
					     "puc_strategy_get_data");
	} else if (cv_resolve_puc() == 0 && g_puc_addr) {
		puc_kp.symbol_name = NULL;
		puc_kp.offset = 0;
		puc_kp.addr = (kprobe_opcode_t *)g_puc_addr;
		ret = register_kprobe(&puc_kp);
	} else {
		pr_err("cvchg: 跨版本锚点解析失败，puc 阶梯改写不启用（fail-closed）\n");
		goto puc_skip;
	}

	if (!ret) {
		puc_kp_ok = true;
		if (!puc_entry_ok((u32)puc_kp.opcode))
			puc_poison("entry prologue mismatch");
		pr_info("cvchg: puc kprobe @ %px (src=%d desc_off=%#x, hook=%d vbat=%d)\n",
			puc_kp.addr, g_ladder_src, g_desc_off, ladder_hook, ladder_vbat);
	} else {
		pr_warn("cvchg: register_kprobe(puc) -> %d\n", ret);
	}
puc_skip:;

	/* 钩子 B：满充票拦截（通用名 "vote" 收紧回退：确认内核支持 mod:sym 时拒绝无前缀回退，
	 * 仅在内核不支持 mod:sym 语法时才带 pr_warn 回退全局 "vote"） */
	vote_kp.addr = NULL;
	vote_kp.symbol_name = "oplus_chg_v2:vote";
	ret = register_kprobe(&vote_kp);
	if (ret == 0) {
		g_mod_sym_supported = true;
	} else if (!g_mod_sym_supported) {
		pr_warn("cvchg: oplus_chg_v2:vote failed (%d), falling back to unqualified \"vote\"\n",
			ret);
		vote_kp.addr = NULL;
		vote_kp.symbol_name = "vote";
		ret = register_kprobe(&vote_kp);
	} else {
		pr_warn("cvchg: oplus_chg_v2:vote failed (%d) while mod:sym is supported; refuse bare \"vote\" fallback\n",
			ret);
	}
	if (!ret) {
		vote_kp_ok = true;
		pr_info("cvchg: vote kprobe @ %px (full_hook=%d)\n", vote_kp.addr, full_hook);
	} else {
		pr_warn("cvchg: register_kprobe(vote) -> %d (full_hook 不可用)\n", ret);
	}

	/* 钩子 C：WARM 温区 44.0->50.0℃ 运行期可逆改写（UFCS + PPS） */
	warm_init_hooks();

	/* 钩子 D：UFCS ADSP ufcs_power_ready 超时死锁自愈 */
	pdo_init_hook();

	/* 钩子 E：AP VOOCPHY SVOOC 100 mA 调流 / 去阶梯 / 防提前满充 / WARM 温区解除 */
	svooc_init_hooks();

	/* 钩子 F：只读电量计保护板温度 T_FG 观测（绝不阻断 TFG_VOTER） */
	tfg_init_hook();

	/* 钩子 G：UFCS 适配器原始 PDO/PIE 电流能力只读采集（绝不改写内核字段） */
	ufcs_raw_init_hooks();

	/* 所有钩子都没挂上 -> 模块没有任何作用，拒绝加载（fail-safe） */
	if (!puc_kp_ok && !vote_kp_ok && !warm_ufcs_mon_ok && !warm_pps_mon_ok &&
	    !pdo_kp_ok && !svooc_curr_kp_ok && !svooc_notify_kp_ok && !svooc_txbuff_kp_ok &&
	    !svooc_warm_kp_ok && !svooc_allow_warm_kp_ok && !svooc_vphy_warm_kp_ok &&
	    !tfg_kp_ok && !ufcs_raw_kp_ok) {
		pr_err("cvchg: 所有钩子都未注册成功，拒绝加载\n");
		return -ENOENT;
	}

	pr_info("cvchg: ready (puc=%d vote=%d warm_ufcs=%d/%d warm_pps=%d/%d pdo=%d svooc=%d/%d/%d+%d/%d+tx=%d tfg=%d ufcs_raw=%d) —— 默认全关\n",
		puc_kp_ok ? 1 : 0, vote_kp_ok ? 1 : 0,
		warm_ufcs_mon_ok ? 1 : 0, warm_ufcs_gw_ok ? 1 : 0,
		warm_pps_mon_ok ? 1 : 0, warm_pps_ac_ok ? 1 : 0,
		pdo_kp_ok ? 1 : 0,
		svooc_curr_kp_ok ? 1 : 0, svooc_notify_kp_ok ? 1 : 0,
		svooc_warm_kp_ok ? 1 : 0, svooc_allow_warm_kp_ok ? 1 : 0,
		svooc_vphy_warm_kp_ok ? 1 : 0, svooc_txbuff_kp_ok ? 1 : 0,
		tfg_kp_ok ? 1 : 0, ufcs_raw_kp_ok ? 1 : 0);
	return 0;
}

static void __exit cvchg_exit(void)
{
	unsigned long sv_flags;

	WRITE_ONCE(full_hook, false);
	WRITE_ONCE(ladder_hook, 0);
	WRITE_ONCE(warm_hook, 0);
	WRITE_ONCE(pdo_hook, false);
	WRITE_ONCE(svooc_full_hook, false);
	WRITE_ONCE(svooc_warm_hook, 0);
	WRITE_ONCE(svooc_ibus_ma, 0);
	WRITE_ONCE(svooc_init_cap_ma, 0);

	/* 先反注册全部 kprobe，确保没有在途回调会在 restore 之后把改写值再写回去 */
	if (ufcs_raw_kp_ok) {
		unregister_kprobe(&ufcs_raw_kp);
		ufcs_raw_kp_ok = false;
	}
	if (ufcs_raw_exit_kp_ok) {
		unregister_kprobe(&ufcs_raw_exit_kp);
		ufcs_raw_exit_kp_ok = false;
	}
	if (tfg_kp_ok) {
		unregister_kprobe(&tfg_kp);
		tfg_kp_ok = false;
	}
	if (svooc_txbuff_kp_ok) {
		unregister_kprobe(&svooc_txbuff_kp);
		svooc_txbuff_kp_ok = false;
	}
	if (svooc_curr_kp_ok) {
		unregister_kprobe(&svooc_curr_kp);
		svooc_curr_kp_ok = false;
	}
	if (svooc_notify_kp_ok) {
		unregister_kprobe(&svooc_notify_kp);
		svooc_notify_kp_ok = false;
	}
	if (svooc_reset_kp_ok) {
		unregister_kprobe(&svooc_reset_kp);
		svooc_reset_kp_ok = false;
	}
	if (svooc_warm_kp_ok) {
		unregister_kprobe(&svooc_warm_kp);
		svooc_warm_kp_ok = false;
	}
	if (svooc_allow_warm_kp_ok) {
		unregister_kprobe(&svooc_allow_warm_kp);
		svooc_allow_warm_kp_ok = false;
	}
	if (svooc_vphy_warm_kp_ok) {
		unregister_kprobe(&svooc_vphy_warm_kp);
		svooc_vphy_warm_kp_ok = false;
	}
	svooc_lock(&sv_flags);
	svooc_restore_state_locked();
	svooc_unlock(sv_flags);

	if (pdo_kp_ok) {
		unregister_kprobe(&pdo_err_kp);
		pdo_kp_ok = false;
	}
	if (warm_ufcs_mon_ok) {
		unregister_kprobe(&warm_ufcs_mon_kp);
		warm_ufcs_mon_ok = false;
	}
	if (warm_ufcs_gw_ok) {
		unregister_kprobe(&warm_ufcs_gw_kp);
		warm_ufcs_gw_ok = false;
	}
	if (warm_pps_mon_ok) {
		unregister_kprobe(&warm_pps_mon_kp);
		warm_pps_mon_ok = false;
	}
	if (warm_pps_ac_ok) {
		unregister_kprobe(&warm_pps_ac_kp);
		warm_pps_ac_ok = false;
	}
	warm_restore_all();

	if (puc_kp_ok) {
		unregister_kprobe(&puc_kp);
		puc_kp_ok = false;
	}
	puc_restore_all();

	if (vote_kp_ok) {
		unregister_kprobe(&vote_kp);
		vote_kp_ok = false;
	}
	pr_info("cvchg: unloaded (full=%d/%d puc=%d/%d warm=%d/%d pdo=%d/%d svooc=%d/%d)\n",
		atomic_read(&full_seen), atomic_read(&full_blocked),
		atomic_read(&puc_calls), atomic_read(&puc_patch),
		atomic_read(&warm_calls), atomic_read(&warm_patched),
		atomic_read(&pdo_hits), atomic_read(&pdo_recovered),
		atomic_read(&svooc_curr_patched), atomic_read(&svooc_full_blocked));
}

module_init(cvchg_init);
module_exit(cvchg_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("OnePlus 13 CV charge helper: ladder rewrite + full-vote block + WARM 50C rewrite + UFCS PDO recovery");
