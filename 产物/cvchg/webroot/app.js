/* cvchg COUI WebUI 前端控制逻辑 */
(function () {
  "use strict";

  var DEFAULT_MODULE_DIR = "/data/adb/modules/cvchg";
  var POLL_MS = 2500;
  var OP_TIMEOUT_MS = 25000;
  var CSV_NAME_RE = /^cvchg-run-[0-9]{1,20}\.csv(\.gz)?$/;

  function $(id) { return document.getElementById(id); }

  function setText(id, text) {
    var el = $(id);
    if (el) el.textContent = text;
  }

  // 安全的 addEventListener：元素缺失只告警不抛错，避免单点缺失阻断后续事件绑定
  function onEl(id, ev, fn, opts) {
    var el = typeof id === "string" ? $(id) : id;
    if (!el) { console.warn("[bind] 缺少元素 #" + id + " ,已跳过 " + ev); return null; }
    el.addEventListener(ev, fn, opts);
    return el;
  }

  var PROTO_MAP = {
    "0": "未接入",
    "1": "USB SDP",
    "2": "USB CDP",
    "4": "DCP 5V",
    "6": "PD (不接管)",
    "8": "PPS",
    "14": "SVOOC",
    "15": "UFCS"
  };

  function canUseSvoocAccel(d) {
    if (!d) return false;
    return d.CAPS_AP_VOOCPHY === "1"
      ? d.HOOK_LOADED === "1"
      : d.CAPS_ADSP_VOOC_ASSIST === "1";
  }

  function liveProtoName(d) {
    var ct = String((d && d.CHARGE_TYPE) || "0");
    if (ct === "14") {
      if (d && d.CFG_SVOOC_CV_ENABLE === "1" && d.CFG_VOOC_ENABLE !== "0") {
        if (d.CAPS_AP_VOOCPHY === "1") return "SVOOC (AP 加速)";
        if (d.CAPS_ADSP_VOOC_ASSIST === "1") return "SVOOC (ADSP 温控)";
      }
      return "SVOOC (原厂旁路)";
    }
    return PROTO_MAP[ct] || ("type=" + ct);
  }

  var PHASE_MAP = {
    engaged:      { text: "模块接管", cls: "ok" },
    cv_only:      { text: "CV 只降不升", cls: "ok" },
    adsp_assist:  { text: "ADSP 温控解限", cls: "ok" },
    terminated:   { text: "满充待拔线", cls: "ok" },
    done_full:    { text: "满充待拔线", cls: "ok" },
    waiting_plug: { text: "等待插电", cls: "" },
    boot_delay:   { text: "启动缓冲", cls: "warn" },
    hard_red:     { text: "红线降流", cls: "warn" },
    emerg:        { text: "急降保护", cls: "warn" },
    bus_drop:     { text: "掉 5V 释放", cls: "warn" },
    drop_latched: { text: "掉 5V 熔断", cls: "warn" },
    high_temp:    { text: "高温交还原厂", cls: "warn" },
    low_temp:     { text: "低温交还原厂", cls: "warn" },
    bypass:       { text: "系统旁路供电", cls: "warn" },
    unsupported:  { text: "原厂供电 (未接管)", cls: "offline" },
    no_cap:       { text: "功率未识别 (未接管)", cls: "offline" },
    failsafe:     { text: "FAILSAFE 锁存", cls: "danger" },
    failsafe_latched: { text: "过压熔断 (原厂)", cls: "danger" },
    stopped:      { text: "服务已停用", cls: "offline" },
    idle:         { text: "待机", cls: "offline" }
  };

  var ERR_MAP = {
    cvchg_not_loaded: "cvchg 内核模块未加载",
    invalid_temp_bounds: "高温退回阈值无效：需满足 30°C ≤ 恢复 < 退回 ≤ 49.5°C",
    invalid_value: "参数超出安全校验范围，请检查输入",
    fv_lt_setpoint: "FV 节点上限 FV_TARGET 不能小于恒压目标 SETPOINT",
    pps_sp_needs_ladder: "关闭阶梯钩子前，请先将 PPS_SETPOINT 降至 ≤4490mV",
    write_failed: "写入配置或节点失败",
    lock_busy: "配置文件正被占用，请稍后重试",
    not_found: "目标文件不存在",
    invalid_filename: "无效的记录文件名",
    csv_in_use: "当前记录正在写入中，请先停止充电接管后再删除",
    delete_failed: "删除记录文件失败",
    mkdir_failed: "创建 Download 导出目录失败",
    copy_failed: "导出复制失败",
    no_ksu: "未检测到 KernelSU WebUI 环境",
    unknown_key: "未知配置键名",
    invalid_arg: "命令参数无效",
    unknown_cmd: "未知后端命令",
    timeout: "命令执行超时，请稍后重试",
    spawn_error: "后台命令启动失败",
    service_start_failed: "启动控制服务失败，请查看运行日志",
    all_protocols_disabled: "至少保留一种快充协议，不能同时关闭 UFCS / VOOC / PPS",
    svooc_cv_needs_vooc: "启用 SVOOC 充电加速前，需先保持 SVOOC 协议开启",
    use_set_conf: "请通过配置开关修改内核钩子，禁止直接启用内核节点",
    controller_running: "充电中请先停止接管"
  };

  var CSV_SERIES_META = [
    { key: "power",   label: "功率", unit: "W",  color: "var(--coui-primary)", dec: 1 },
    { key: "current", label: "电流", unit: "mA", color: "var(--coui-curr)",    dec: 0 },
    { key: "temp",    label: "温度", unit: "°C", color: "var(--coui-amber)",   dec: 1 },
    { key: "soc",     label: "SOC",  unit: "%",  color: "var(--coui-soc)",     dec: 0 },
    { key: "vbat",    label: "电压", unit: "V",  color: "var(--coui-green)",   dec: 3 }
  ];

  // Tab 2 全部表单字段统一定义：[confKey, inputId, label, scale, defaultVal, isHv]
  var FORM_FIELDS = [
    ["THERMAL_TARGET",          "inThermalTarget",    "目标平衡温度",             10, 450,   false],
    ["DERATE_FLOOR_MA",         "inThermalFloor",     "温控最低电流",             1,  910,   false],
    ["SHELL_TEMP_INJECT_VAL",   "inShellInjectVal",   "自定义注入壳温",           10, 360,   false],
    ["ENGAGE_MAX_TEMP",         "inEngageMaxTemp",    "退回阈值 MAX_TEMP",        10, 495,   false],
    ["ENGAGE_RESUME_TEMP",      "inEngageResumeTemp", "恢复阈值 RESUME_TEMP",     10, 475,   false],
    ["CAP_MAX",                 "inCapMax",           "CAP_MAX",                 1,  13700, false],
    ["PPS_CAP_MAX",             "inPpsCapMax",        "PPS_CAP_MAX",             1,  5000,  false],
    ["SVOOC_CAP_MAX",           "inSvoocCapMax",      "SVOOC_CAP_MAX",           1,  9100,  false],
    ["SOC_CV_ONLY",             "inSocCv",            "SOC_CV_ONLY",             1,  85,    false],
    ["VBAT_CV_ONLY",            "inVbatCv",           "VBAT_CV_ONLY",            1,  4560,  false],
    ["MAX_REENGAGE",            "inMaxReengage",      "MAX_REENGAGE",            1,  3,     false],
    ["TIMER_RESET_INTERVAL",    "inTrInterval",       "TIMER_RESET_INTERVAL",    1,  180,   false],
    ["TIMER_RESET_SOC",         "inTrSoc",            "TIMER_RESET_SOC",         1,  80,    false],
    ["TIMER_RESET_MAX",         "inTrMax",            "TIMER_RESET_MAX",         1,  8,     false],
    ["TIMER_RESET_PULSE_MS",    "inTrPulse",          "TIMER_RESET_PULSE_MS",    1,  2000,  false],
    ["TIMER_RESET_VBAT_MARGIN", "inTrMargin",         "TIMER_RESET_VBAT_MARGIN", 1,  25,    false],
    ["KP",                      "inKp",               "KP",                      1,  2,     false],
    ["KI",                      "inKi",               "KI",                      1,  1,     false],
    ["KD",                      "inKd",               "KD",                      1,  6,     false],
    ["TERM_CURR",               "inTermCurr",         "TERM_CURR",               1,  1100,  false],
    ["TERM_SOC",                "inTermSoc",          "TERM_SOC",                1,  100,   false],
    ["FULL_HOOK_MAX_TEMP",      "inFullHookTemp",     "FULL_HOOK_MAX_TEMP",      10, 495,   false],
    ["LADDER_MV_MARGIN",        "inLadderMargin",     "LADDER_MV_MARGIN",        1,  15,    false],
    ["RAMP_COARSE_MA",          "inRampCoarse",       "RAMP_COARSE_MA",          1,  500,   false],
    ["RAMP_COARSE_BELOW_PCT",   "inRampPct",          "RAMP_COARSE_BELOW_PCT",   1,  100,   false],
    ["TERM_COUNT",              "inTermCount",        "TERM_COUNT",              1,  3,     false],
    ["GAUGE_RATE",              "inGaugeRate",        "GAUGE_RATE",              1,  1000,  false],
    ["VOTABLE_DIV",             "inVotableDiv",       "VOTABLE_DIV",             1,  1,     false],
    ["SETPOINT",                "inSetpoint",         "SETPOINT",                1,  4560,  true],
    ["PPS_SETPOINT",            "inPpsSetpoint",      "PPS_SETPOINT",            1,  4550,  true],
    ["FV_TARGET",               "inFvTarget",         "FV_TARGET",               1,  4560,  true],
    ["WARN_ZONE",               "inWarnZone",         "WARN_ZONE",               1,  4500,  true],
    ["STOP_ZONE",               "inStopZone",         "STOP_ZONE",               1,  4530,  true],
    ["VOLT_MAX",                "inVoltMax",          "VOLT_MAX",                1,  4565,  true],
    ["HARD_RED",                "inHardRed",          "HARD_RED",                1,  4570,  true],
    ["FAILSAFE",                "inFailsafe",         "FAILSAFE",                1,  4575,  true],
    ["FAILSAFE_HOLD_TICKS",     "inFsHold",           "FAILSAFE_HOLD_TICKS",     1,  3,     true],
    ["FAILSAFE_RECOVER_MV",     "inFsRecover",        "FAILSAFE_RECOVER_MV",     1,  4200,  true]
  ];

  // Tab 1 全部配置开关：[confKey, switchId, defaultVal]（随右上角应用统一提交保存）
  var SWITCH_FIELDS = [
    ["UFCS_ENABLE",        "ufcsSwitch",        1],
    ["VOOC_ENABLE",        "voocSwitch",        1],
    ["PPS_ENABLE",         "ppsSwitch",         1],
    ["SVOOC_CV_ENABLE",    "svoocCvSwitch",     0],
    ["TIMER_RESET_ENABLE", "timerResetSwitch",  1],
    ["SHELL_TEMP_INJECT",  "shellInjectSwitch", 1],
    ["BYPASS_FORCE_BUCK",  "bypassBuckSwitch",  0],
    ["LADDER_HOOK_ENABLE", "ladderSwitch",      1],
    ["FULL_HOOK_ENABLE",   "fullHookSwitch",    1]
  ];

  var TR_KEYS = {
    TIMER_RESET_INTERVAL: 1,
    TIMER_RESET_SOC: 1,
    TIMER_RESET_MAX: 1,
    TIMER_RESET_PULSE_MS: 1,
    TIMER_RESET_VBAT_MARGIN: 1
  };

  var PID_KEYS = {
    KP: 1,
    KI: 1,
    KD: 1,
    TERM_CURR: 1,
    TERM_SOC: 1,
    FULL_HOOK_MAX_TEMP: 1,
    LADDER_MV_MARGIN: 1,
    RAMP_COARSE_MA: 1,
    RAMP_COARSE_BELOW_PCT: 1,
    TERM_COUNT: 1,
    GAUGE_RATE: 1,
    VOTABLE_DIV: 1
  };

  var NOTE_EVENT_MAP = {
    BUS_DROP:          "掉 5V 释放",
    HARD_RED:          "硬红线降流",
    EMERG:             "急降保护",
    FAILSAFE:          "FAILSAFE 过压锁存",
    FAILSAFE_HOLD:     "FAILSAFE 锁存保持",
    FAILSAFE_RECOVER:  "FAILSAFE 解锁恢复",
    FAILSAFE_BREAKER:  "过压熔断交还原厂",
    SOFT_CAP_LOCK:     "重复过压锁定上限",
    CV_ONLY:           "进入 CV 只降不升",
    TIMER_START:       "开始 Timer Reset",
    TIMER_DONE:        "Timer Reset 完成",
    TIMER_RESET:       "触发 Timer Reset",
    PROTO_LOST:        "协议掉线重协商",
    LADDER_DEAD:       "阶梯钩子停止改写",
    LADDER_NOHOOK:     "阶梯钩子未注册",
    DONE_FULL_RESUME:  "电量回落恢复接管",
    REENGAGE:          "重新接管",
    "RE-ENGAGE":       "重新接管",
    HIGH_TEMP_RELEASE: "高温退回原厂",
    HIGH_TEMP_HOLD:    "高温保持",
    HIGH_TEMP_RESUME:  "高温恢复",
    LOW_TEMP_RELEASE:  "低温退回原厂",
    LOW_TEMP_HOLD:     "低温保持",
    LOW_TEMP_RESUME:   "低温恢复",
    HIGH_R_MODE:       "高内阻保守模式",
    TERMINATE:         "满充终止",
    ENGAGE:            "开始接管"
  };

  var state = {
    tab: "overview",
    status: null,
    formBaseline: null,
    dirty: false,
    hvUnlocked: false,
    logFilter: "all",
    rawLogs: "",
    reconText: "",
    reconLoaded: false,
    filterEmptyCsv: (function () { try { return window.localStorage.getItem("cvchg_filter_empty_csv") !== "0"; } catch (e) { return true; } })(),
    selectedCsv: "",
    csvRawLines: [],
    csvLoaded: false,
    csvLoading: false,
    csvPoints: [],
    csvDetail: null,
    csvSeries: { power: true, current: true, temp: true, soc: false, vbat: false },
    csvScrubIdx: null,
    busy: false
  };

  var csvDetailPlot = null;
  var scrubX = 0, scrubPending = false;
  var csvScrubbing = false;
  var csvScrubEls = null;
  var csvReadoutEls = null;

  var moduleDir = resolveModuleDir();
  var cbSeq = 0;
  var toastTimer = null;
  var polling = false;
  var statusGen = 0;
  var mutationGen = 0;
  var csvLoadGen = 0;
  var mutationQueue = Promise.resolve();
  var pendingMutationCount = 0;
  var modalCallback = null;
  var lastNoticeKey = null;
  var lastTuningCfgKey = null;
  var lastCsvListKey = null;
  var lastTopCsv = "";
  var refreshing = false;
  var lastNodesKey = "";
  var nodeRowRefs = [];

  function dSvgRect(svg) { try { return svg.getBoundingClientRect(); } catch (e) { return { left: 0, width: 0 }; } }

  function hasKsu() {
    return !!(window.ksu && (typeof window.ksu.spawn === "function" || typeof window.ksu.exec === "function"));
  }

  function hasKsuSpawn() {
    return !!(window.ksu && typeof window.ksu.spawn === "function");
  }

  function isSafeDir(dir) {
    return typeof dir === "string" && dir.length > 0 && dir.length <= 200 &&
      dir.charAt(0) === "/" && dir.indexOf("..") < 0 && /^\/[A-Za-z0-9_.\/-]+$/.test(dir);
  }

  function isValidCsvName(name) {
    return typeof name === "string" && CSV_NAME_RE.test(name);
  }

  function resolveModuleDir() {
    var dir = "";
    try {
      if (window.ksu && typeof window.ksu.moduleInfo === "function") {
        var info = window.ksu.moduleInfo();
        if (info && typeof info === "object") {
          dir = info.moduleDir || info.dir || info.path || "";
        } else if (typeof info === "string") {
          var m = info.match(/"moduleDir"\s*:\s*"([^"]+)"/);
          if (m) dir = m[1];
        }
      }
    } catch (e) { dir = ""; }
    return isSafeDir(dir) ? dir : DEFAULT_MODULE_DIR;
  }

  // 通过 KernelSU WebViewInterface.spawn 真异步执行命令，避免 ksu.exec 同步阻塞 WebView JS 主线程
  function execViaSpawn(cmd, timeoutMs) {
    return new Promise(function (resolve) {
      var name = "__cvchg_sp_" + (++cbSeq) + "_" + Date.now();
      var done = false;
      var outLines = [];
      var errLines = [];
      var timer = setTimeout(function () { finish(-2, outLines.join("\n"), "timeout"); }, timeoutMs);

      function finish(code, out, err) {
        if (done) return;
        done = true;
        clearTimeout(timer);
        try { delete window[name]; } catch (e) { window[name] = undefined; }
        var numCode = (code === null || code === undefined || code === "") ? -1 : Number(code);
        if (!isFinite(numCode)) numCode = -1;
        resolve({
          code: numCode,
          out: out == null ? "" : String(out),
          err: err == null ? "" : String(err)
        });
      }

      window[name] = {
        stdout: {
          emit: function (ev, data) {
            if (ev === "data" && data != null) outLines.push(String(data));
          }
        },
        stderr: {
          emit: function (ev, data) {
            if (ev === "data" && data != null) errLines.push(String(data));
          }
        },
        emit: function (ev, arg) {
          if (ev === "exit") {
            finish(arg, outLines.join("\n"), errLines.join("\n"));
          } else if (ev === "error") {
            finish(-1, outLines.join("\n"), String(arg || "spawn_error"));
          }
        }
      };

      try {
        window.ksu.spawn(cmd, "[]", "{}", name);
      } catch (e) {
        finish(-1, "", String((e && e.message) || e));
      }
    });
  }

  function execAsync(cmd, timeoutMs) {
    timeoutMs = timeoutMs || OP_TIMEOUT_MS;
    if (!hasKsu()) {
      return Promise.resolve({ code: -1, out: "", err: "no_ksu" });
    }
    if (hasKsuSpawn()) {
      return execViaSpawn(cmd, timeoutMs);
    }
    return new Promise(function (resolve) {
      var name = "__cvchg_cb_" + (++cbSeq) + "_" + Date.now();
      var done = false;
      var timer = setTimeout(function () { finish(-2, "", "timeout"); }, timeoutMs);

      function finish(code, out, err) {
        if (done) return;
        done = true;
        clearTimeout(timer);
        try { delete window[name]; } catch (e) { window[name] = undefined; }
        var numCode = (code === null || code === undefined || code === "") ? -1 : Number(code);
        if (!isFinite(numCode)) numCode = -1;
        resolve({
          code: numCode,
          out: out == null ? "" : String(out),
          err: err == null ? "" : String(err)
        });
      }

      window[name] = function (a, b, c) {
        if (a && typeof a === "object") finish(a.errno, a.stdout, a.stderr);
        else finish(a, b, c);
      };

      try {
        var ret3 = window.ksu.exec(cmd, "{}", name);
        if (ret3 && typeof ret3.then === "function") {
          ret3.then(function (r) {
            if (r && typeof r === "object") finish(r.errno, r.stdout, r.stderr);
            else finish(0, r, "");
          })["catch"](function (e) { finish(-1, "", String(e)); });
        }
      } catch (e3) {
        try {
          var ret2 = window.ksu.exec(cmd, name);
          if (ret2 && typeof ret2.then === "function") {
            ret2.then(function (r) {
              if (r && typeof r === "object") finish(r.errno, r.stdout, r.stderr);
              else finish(0, r, "");
            })["catch"](function (e) { finish(-1, "", String(e)); });
          }
        } catch (e2) {
          try {
            var out = window.ksu.exec(cmd);
            if (out && typeof out.then === "function") {
              out.then(function (r) {
                if (r && typeof r === "object") finish(r.errno, r.stdout, r.stderr);
                else finish(0, r, "");
              })["catch"](function (e1) { finish(-1, "", String(e1)); });
            } else {
              finish(0, String(out == null ? "" : out), "");
            }
          } catch (e1) {
            finish(-1, "", String((e1 && e1.message) || e1));
          }
        }
      }
    });
  }

  function sh(args) {
    return "MODDIR=" + moduleDir + " " + moduleDir + "/bin/cvchg webui " + args;
  }

  // 串行化所有写配置/节点/删除类操作，避免快速连点导致并发写竞争
  function enqueueMutation(fn) {
    pendingMutationCount++;
    var next = mutationQueue.then(fn, fn).then(function () {
      pendingMutationCount = Math.max(0, pendingMutationCount - 1);
    }, function (err) {
      pendingMutationCount = Math.max(0, pendingMutationCount - 1);
      console.error("[mutation]", err);
    });
    mutationQueue = next;
    return next;
  }

  function parseKV(text) {
    var out = {};
    var bodySplit = String(text || "").split(/\r?\n---BEGIN---(?:\r?\n|$)/);
    var head = bodySplit[0];
    var lines = head.split(/\r?\n/);
    for (var i = 0; i < lines.length; i++) {
      var line = lines[i];
      var eq = line.indexOf("=");
      if (eq <= 0) continue;
      var k = line.slice(0, eq).trim();
      if (!/^[A-Z][A-Z0-9_]*$/.test(k)) continue;
      out[k] = line.slice(eq + 1).trim();
    }
    if (bodySplit.length > 1) out._BODY = bodySplit.slice(1).join("\n---BEGIN---\n");
    return out;
  }

  function isCmdOk(res, kv) {
    return !!(res && res.code === 0 && kv && kv.RESULT === "ok");
  }

  function num(v, fallback) {
    if (v === "" || v === null || v === undefined) return fallback !== undefined ? fallback : 0;
    var n = Number(v);
    return isFinite(n) ? n : (fallback !== undefined ? fallback : 0);
  }

  function valOr(v, fallback) {
    return (v !== undefined && v !== null && v !== "") ? v : fallback;
  }

  function readNumInput(id, label, scale) {
    var el = $(id);
    if (!el) return null;
    var raw = String(el.value || "").trim();
    if (!raw) {
      toast("请填写有效数值: " + label);
      return null;
    }
    var n = Number(raw);
    if (!isFinite(n)) {
      toast("数值格式无效: " + label);
      return null;
    }
    // 前端先按 min/max 预校验，避免无效值下发后端
    var mn = el.min !== "" ? Number(el.min) : NaN;
    var mx = el.max !== "" ? Number(el.max) : NaN;
    if (isFinite(mn) && n < mn) { toast(label + " 不能小于 " + el.min); try { el.focus(); } catch (e) {} return null; }
    if (isFinite(mx) && n > mx) { toast(label + " 不能大于 " + el.max); try { el.focus(); } catch (e) {} return null; }
    var val = Math.round(n * (scale || 1));
    if (!isFinite(val) || val < 0 || val > 1e9) {
      toast("数值超出允许范围: " + label);
      return null;
    }
    return val;
  }

  function setBusy(on) {
    state.busy = !!on;
    var bar = $("busyBar");
    if (bar) bar.hidden = !on;
    updateSavePill();
  }

  function toast(msg) {
    var el = $("toast");
    if (!el) return;
    el.textContent = msg;
    el.hidden = false;
    if (toastTimer) clearTimeout(toastTimer);
    toastTimer = setTimeout(function () { el.hidden = true; }, 2800);
  }

  function blurIfInside(container) {
    try {
      var ae = document.activeElement;
      if (ae && container && container.contains(ae) && typeof ae.blur === "function") {
        ae.blur();
      }
    } catch (_e) {}
  }

  // 按 z-index 从顶到底排列的底部弹层注册表（统一滚动锁、防穿透与 Escape 关闭）
  var SHEET_LAYERS = [
    { mask: "modalBackdrop",    sheet: "modalSheet",    close: closeModal },
    { mask: "csvSheet",         sheet: "csvSheetPanel", close: closeCsvSheet },
    { mask: "reconBackdrop",    sheet: "reconSheet",    close: closeReconSheet },
    { mask: "logBackdrop",      sheet: "logSheet",      close: closeLogSheet },
    { mask: "csvModalBackdrop", sheet: "csvModalSheet", close: closeCsvModal }
  ];

  function isMaskOpen(id) {
    var el = $(id);
    return !!(el && el.classList.contains("open"));
  }

  function syncScrollLock() {
    var anyOpen = false;
    for (var i = 0; i < SHEET_LAYERS.length; i++) {
      if (isMaskOpen(SHEET_LAYERS[i].mask)) { anyOpen = true; break; }
    }
    document.documentElement.classList.toggle("modal-open", anyOpen);
    document.body.classList.toggle("modal-open", anyOpen);
  }

  function openSheetMask(maskId, sheetId) {
    var mask = $(maskId);
    var sheet = $(sheetId);
    if (!mask || !sheet) return;
    sheet.style.transform = "";
    sheet.classList.remove("dragging");
    mask.setAttribute("aria-hidden", "false");
    // 解除 content-visibility: hidden 后强制同步结算初始布局，确保首次弹窗有 translateY(100%) 过渡起点
    void sheet.offsetHeight;
    requestAnimationFrame(function () {
      if (mask.getAttribute("aria-hidden") !== "false") return;
      mask.classList.add("open");
      syncScrollLock();
    });
    syncScrollLock();
  }

  function closeSheetMask(maskId, sheetId) {
    var mask = $(maskId);
    var sheet = $(sheetId);
    if (!mask) return;
    blurIfInside(mask);
    if (sheet) {
      sheet.classList.remove("dragging");
      sheet.style.transform = "";
    }
    mask.classList.remove("open");
    mask.setAttribute("aria-hidden", "true");
    syncScrollLock();
  }

  function bindSheetDragDismiss(zoneId, sheetId, maskId, onClose) {
    var zone = $(zoneId);
    var sheet = $(sheetId);
    var mask = $(maskId);
    if (!zone || !sheet || !mask) return;
    var pid = null;
    var startY = 0;
    var dy = 0;
    zone.addEventListener("pointerdown", function (e) {
      if (pid !== null || !mask.classList.contains("open")) return;
      pid = e.pointerId;
      startY = e.clientY;
      dy = 0;
      sheet.classList.add("dragging");
      try { zone.setPointerCapture(e.pointerId); } catch (_err) {}
    });
    zone.addEventListener("pointermove", function (e) {
      if (e.pointerId !== pid) return;
      dy = Math.max(0, e.clientY - startY);
      sheet.style.transform = "translate3d(0, " + dy.toFixed(1) + "px, 0)";
    });
    function finishDrag() {
      if (pid === null) return;
      pid = null;
      sheet.classList.remove("dragging");
      if (dy > 72) {
        onClose();
      } else {
        sheet.style.transform = "";
      }
      dy = 0;
    }
    zone.addEventListener("pointerup", function (e) {
      if (e.pointerId !== pid) return;
      finishDrag();
    });
    zone.addEventListener("pointercancel", finishDrag);
    zone.addEventListener("lostpointercapture", finishDrag);
  }

  // touchmove guard：任一弹层打开时，起点落在弹层内容区外的拖动直接拦截，防止穿透滚动底层面板
  document.addEventListener("touchmove", function (e) {
    var anyOpen = false;
    var inside = false;
    var t = e.target;
    for (var i = 0; i < SHEET_LAYERS.length; i++) {
      if (!isMaskOpen(SHEET_LAYERS[i].mask)) continue;
      anyOpen = true;
      var sheetEl = $(SHEET_LAYERS[i].sheet);
      if (sheetEl && sheetEl.contains(t)) { inside = true; break; }
    }
    if (anyOpen && !inside && e.cancelable) e.preventDefault();
  }, { passive: false });

  function openModal(title, body, onConfirm, isDanger) {
    $("modalTitle").textContent = title;
    $("modalBody").textContent = body;
    var confirmBtn = $("modalConfirm");
    if (confirmBtn) confirmBtn.className = isDanger ? "coui-danger-btn" : "coui-primary-btn";
    modalCallback = onConfirm || null;
    openSheetMask("modalBackdrop", "modalSheet");
  }

  function closeModal() {
    modalCallback = null;
    closeSheetMask("modalBackdrop", "modalSheet");
  }

  function isSwitchOn(id) {
    var el = $(id);
    return !!(el && el.classList.contains("on"));
  }

  function setSwitch(id, on) {
    var el = $(id);
    if (!el) return;
    el.classList.toggle("on", !!on);
    el.setAttribute("aria-checked", on ? "true" : "false");
  }

  function getPolicy(d) {
    var s = d || state.status || {};
    var fvDefault = num(s.POLICY_FV_DEFAULT, 4560);
    var ppsClamp = num(s.POLICY_PPS_CLAMP_MV, 4480);
    var ppsValMax = num(s.POLICY_PPS_VALIDATE_MAX_MV, Math.min(ppsClamp + 10, 4550));
    var capMax = num(s.POLICY_CAP_MAX, 9100);
    var ufcsMaxW = num(s.POLICY_UFCS_MAX_W, Math.round(capMax * 11 / 1000));
    var svoocMaxW = num(s.POLICY_SVOOC_MAX_W, 0);
    var ufcsLtSvooc = s.POLICY_UFCS_LT_SVOOC === "1" || (svoocMaxW > 0 && ufcsMaxW + 10 <= svoocMaxW);
    var ppsCapMax = num(s.POLICY_PPS_CAP_MAX, 5000);
    var svoocCapMax = num(s.POLICY_SVOOC_CAP_MAX, 9100);
    var warmTarget = num(s.POLICY_WARM_TARGET, 495);
    var overHigh = num(s.POLICY_OVER_HIGH, 510);
    var engageMaxTemp = num(s.POLICY_ENGAGE_MAX_TEMP, 495);
    return {
      fvDefault: fvDefault,
      ppsClamp: ppsClamp,
      ppsValMax: ppsValMax,
      capMax: capMax,
      ufcsMaxW: ufcsMaxW,
      svoocMaxW: svoocMaxW,
      ufcsLtSvooc: ufcsLtSvooc,
      ppsCapMax: ppsCapMax,
      svoocCapMax: svoocCapMax,
      warmTarget: warmTarget,
      overHigh: overHigh,
      engageMaxTemp: engageMaxTemp
    };
  }

  function getSelectedCellSeries() {
    var grp = $("cellSeriesGroup");
    if (!grp) return 0;
    var active = grp.querySelector(".chip-btn.active");
    if (!active) return 0;
    var v = num(active.getAttribute("data-cell-series"), 0);
    return (v === 1 || v === 2) ? v : 0;
  }

  function setSelectedCellSeries(val) {
    var v = (val === 1 || val === 2) ? val : 0;
    var grp = $("cellSeriesGroup");
    if (!grp) return;
    var btns = grp.querySelectorAll(".chip-btn");
    for (var i = 0; i < btns.length; i++) {
      var on = num(btns[i].getAttribute("data-cell-series"), 0) === v;
      btns[i].classList.toggle("active", on);
      btns[i].setAttribute("aria-checked", on ? "true" : "false");
    }
  }

  function formatCmdError(res, kv, fallbackMsg) {
    var code = (kv && (kv.CODE || kv.ERR)) || (res && res.err) || "";
    var pol = getPolicy();
    var base;
    if (code === "pps_sp_needs_ladder") {
      base = "关闭阶梯钩子前，请先将 PPS_SETPOINT 降至 ≤" + pol.ppsValMax + "mV";
    } else if (code === "invalid_temp_bounds") {
      base = "高温退回阈值无效：需满足 30°C ≤ 恢复 < 退回 ≤ 49.5°C";
    } else if (code === "invalid_value" && kv && kv.DETAIL === "THERMAL_TARGET") {
      base = "目标平衡温度需在 30.0 – 49.5°C 范围内";
    } else {
      base = ERR_MAP[code] || (fallbackMsg + (code ? (": " + code) : (res && res.code !== 0 ? (" (exit=" + res.code + ")") : "")));
    }
    if (kv && kv.DETAIL) return base + " (" + kv.DETAIL + ")";
    return base;
  }

  function syncPolicyConstraints(d) {
    var pol = getPolicy(d);
    var maxTempC = (pol.engageMaxTemp / 10).toFixed(1);
    var maxResumeC = ((pol.engageMaxTemp - 1) / 10).toFixed(1);
    var warmC = (pol.warmTarget / 10).toFixed(1);
    var overC = (pol.overHigh / 10).toFixed(1);

    if ($("inPpsCapMax")) $("inPpsCapMax").max = String(pol.ppsCapMax);
    setText("ppsCapMaxSub", "500 – " + pol.ppsCapMax + " mA");
    setText("svoocCapMaxSub", "500 – 12700 mA · 机型标定 " + pol.svoocCapMax + " mA");
    setText("warmDesc", "模块接管期间自动抬升至 " + warmC + "°C，保留原厂 " + overC + "°C 高温保护");
    setText(
      "hvBaselineDesc",
      "默认按机型基线锁定（标定 FV " + pol.fvDefault + " mV · 无阶梯 PPS 钳位 " + pol.ppsClamp + " mV），解锁后可修改"
    );
  }

  function syncFsRecoverMax(warnMv) {
    var fsEl = $("inFsRecover");
    if (!fsEl) return;
    var w = num(warnMv, 4500);
    if (w < 4200 || w > 4580) w = 4500;
    fsEl.max = String(w);
  }

  function updateProtoRowNodeState(pillId, enabled, disActive, disVal, isHt, replugPending, wiredOnline) {
    var el = $(pillId);
    if (!el) return;
    var forcedOff = (disActive === "1" && disVal === "1");
    el.className = "mini-tag";
    if (replugPending) {
      el.classList.add("amber");
      el.textContent = enabled ? "重插后启用" : "重插后禁用";
    } else if (!enabled && wiredOnline && !forcedOff) {
      el.classList.add("amber");
      el.textContent = "重插后禁用";
    } else if (forcedOff) {
      el.classList.add("amber");
      el.textContent = enabled ? "协议仍禁用(重插生效)" : "协议已禁用";
    } else if (!enabled && isHt) {
      el.classList.add("amber");
      el.textContent = "高温启用(延迟生效)";
    } else if (!enabled) {
      el.classList.add("gray");
      el.textContent = "等待同步";
    } else {
      el.classList.add("green");
      el.textContent = "协议已启用";
    }
  }

  function updateHookNodePill(pillId, cfgOn, kernelOn, hookLoaded, isHt) {
    var el = $(pillId);
    if (!el) return;
    el.className = "mini-tag";
    if (!hookLoaded) {
      el.classList.add("gray");
      el.textContent = "模块未加载";
    } else if (kernelOn) {
      if (cfgOn) {
        el.classList.add("green");
        el.textContent = "内核生效中";
      } else {
        el.classList.add("amber");
        el.textContent = "待释放关闭";
      }
    } else if (cfgOn && isHt) {
      el.classList.add("amber");
      el.textContent = "高温已暂关";
    } else {
      el.classList.add("gray");
      el.textContent = cfgOn ? "等待接管启用" : "未启用";
    }
  }

  function createNoticeEl(kind, text) {
    var box = document.createElement("div");
    box.className = "notice " + kind;
    var ico = document.createElement("div");
    ico.className = "notice-ico";
    var sp = document.createElement("span");
    sp.textContent = kind === "ok" ? "✓" : (kind === "danger" ? "!" : "i");
    ico.appendChild(sp);
    var msg = document.createElement("div");
    msg.textContent = text;
    box.appendChild(ico);
    box.appendChild(msg);
    return box;
  }

  // full_stat = "seen blocked kprobe_ok"
  function parseFullStat(d) {
    var p = String((d && d.FULL_STAT) || "").trim().split(/\s+/);
    return {
      seen: p.length >= 1 ? num(p[0], 0) : 0,
      blocked: p.length >= 2 ? num(p[1], 0) : 0,
      kprobeOk: p.length >= 3 ? p[2] !== "0" : true
    };
  }
  function fullBlocked(d) {
    return String(parseFullStat(d).blocked);
  }

  // warm_stat = "u_ok u_cap u_act u_orig p_ok p_cap p_act p_orig calls patched skipped"
  function parseWarmStat(d) {
    var p = String((d && d.WARM_STAT) || "").trim().split(/\s+/);
    if (p.length < 11) {
      return { valid: false, uOk: false, uCap: false, uAct: false, uOrig: 0, pOk: false, pCap: false, pAct: false, pOrig: 0, calls: 0, patched: 0, skipped: 0 };
    }
    return {
      valid: true,
      uOk: p[0] === "1", uCap: p[1] === "1", uAct: p[2] === "1", uOrig: num(p[3], 0),
      pOk: p[4] === "1", pCap: p[5] === "1", pAct: p[6] === "1", pOrig: num(p[7], 0),
      calls: num(p[8], 0), patched: num(p[9], 0), skipped: num(p[10], 0)
    };
  }

  // pdo_stat = "ok err_off ready_rn ready_imm online_off has_exit hits recovered skipped"
  function parsePdoStat(d) {
    var p = String((d && d.PDO_STAT) || "").trim().split(/\s+/);
    if (p.length < 9) {
      return { valid: false, ok: false, hits: 0, recovered: 0, skipped: 0 };
    }
    return {
      valid: true,
      ok: p[0] === "1",
      hits: num(p[6], 0),
      recovered: num(p[7], 0),
      skipped: num(p[8], 0)
    };
  }

  // svooc_stat = "curr_ok full_ok warm_ok ap_seen req_lvl cp_fault curr_patched full_blocked warm_cap warm_act warm_orig warm_tgt warm_hi [ap_fast pcc_bypass vphy_warm_act]"
  function parseSvoocStat(d) {
    var p = String((d && d.SVOOC_STAT) || "").trim().split(/\s+/);
    if (p.length < 13) {
      return { valid: false, currOk: false, fullOk: false, warmOk: false, apSeen: 0, reqLvl: 0, cpFault: 0, currPatched: 0, fullBlocked: 0, warmCap: false, warmAct: false, warmOrig: 0, warmTgt: 0, warmHi: 0, apFast: false, pccBypass: false, vphyWarmAct: false };
    }
    return {
      valid: true,
      currOk: p[0] === "1", fullOk: p[1] === "1", warmOk: p[2] === "1",
      apSeen: num(p[3], 0), reqLvl: num(p[4], 0), cpFault: num(p[5], 0),
      currPatched: num(p[6], 0), fullBlocked: num(p[7], 0),
      warmCap: p[8] === "1", warmAct: p[9] === "1",
      warmOrig: num(p[10], 0), warmTgt: num(p[11], 0), warmHi: num(p[12], 0),
      apFast: p.length >= 16 && p[13] === "1",
      pccBypass: p.length >= 16 && p[14] === "1",
      vphyWarmAct: p.length >= 16 && p[15] === "1"
    };
  }

  // tfg_stat = "ok temp01 seq" (read-only protection-board fuel-gauge die temp; OEM TFG_VOTER cuts at 80.0C)
  function parseTfgStat(d) {
    var p = String((d && d.TFG_STAT) || "").trim().split(/\s+/);
    if (p.length < 3) return { valid: false, ok: false, temp01: 0, seq: 0 };
    return { valid: true, ok: p[0] === "1", temp01: num(p[1], 0), seq: num(p[2], 0) };
  }

  function updateWarmNodePill(pillId, d, isHt) {
    var el = $(pillId);
    if (!el) return;
    var pol = getPolicy(d);
    var warmC = (pol.warmTarget / 10).toFixed(1);
    el.className = "mini-tag";
    if (!d || d.HOOK_LOADED !== "1") {
      el.classList.add("gray");
      el.textContent = "模块未加载";
      return;
    }
    var ws = parseWarmStat(d);
    if (ws.valid && !ws.uOk && !ws.pOk) {
      el.classList.add("amber");
      el.textContent = "探针未注册";
    } else if (d.WARM_HOOK === "1") {
      el.classList.add("green");
      el.textContent = (ws.uAct || ws.pAct) ? ("已升至 " + warmC + "°C") : "已开启待捕获";
    } else if (isHt) {
      el.classList.add("amber");
      el.textContent = "高温已恢复";
    } else {
      el.classList.add("gray");
      el.textContent = "待插电自动启用";
    }
  }

  function renderKvTwoLine(el, mainText, subText) {
    if (!el) return;
    var mainStr = mainText || "—";
    var subStr = subText || "";
    var sig = mainStr + "\0" + subStr;
    if (el._kvSig === sig) return;
    el._kvSig = sig;
    var frag = document.createDocumentFragment();
    frag.appendChild(document.createTextNode(mainStr));
    if (subStr) {
      var sub = document.createElement("small");
      sub.className = "kv-sub";
      sub.textContent = subStr;
      frag.appendChild(sub);
    }
    el.replaceChildren(frag);
  }

  // puc_stat = "calls patched kprobe_ok poisoned src desc_off skipped reason"
  function ladderStateText(d, compact) {
    if (!d || d.HOOK_LOADED !== "1") return compact ? "未加载" : "模块未加载";
    var p = ((d.PUC_STAT) || "").split(/\s+/);
    if (p.length >= 8) {
      if (p[3] === "1") return compact ? "已停止改写 (需重置)" : "已停止改写（校验失败，需重置）";
      if (p[2] === "0") return compact ? "未注册" : "未注册（锚点解析失败）";
    }
    if (d.LADDER_HOOK === "1") return compact ? "生效中" : "内核生效中";
    if (d.CFG_LADDER_HOOK_ENABLE !== "0") return compact ? "等待接管启用" : "已配置（等待接管启用）";
    return "未启用";
  }

  function renderNotices(d) {
    var hasK = hasKsu();
    var isHt = d.CTL_PHASE === "high_temp" || d.HT_HOLD === "1";
    var isBypass = d.CTL_PHASE === "bypass" || d.PLC_BYPASS === "1";
    var key = [
      hasK ? 1 : 0,
      d.MOD_DISABLED || "",
      d.HOOK_LOADED || "",
      d.LADDER_HOOK || "",
      d.FULL_HOOK || "",
      d.WARM_HOOK || "",
      d.CFG_FULL_HOOK_ENABLE || "",
      d.CFG_LADDER_HOOK_ENABLE || "",
      d.CTL_PHASE || "",
      d.HT_HOLD || "",
      d.PLC_BYPASS || "",
      d.ZW_PID || "",
      d.CFG_UFCS_ENABLE || "",
      d.CFG_VOOC_ENABLE || "",
      d.CFG_PPS_ENABLE || "",
      d.WIRED_ONLINE || "",
      d.CHARGE_TYPE || "",
      d.CFG_THERMAL_TARGET || "",
      d.CFG_ENGAGE_MAX_TEMP || "",
      d.CFG_ENGAGE_RESUME_TEMP || "",
      d.CFG_FAILSAFE_RECOVER_MV || "",
      d.POLICY_WARM_TARGET || "",
      d.POLICY_ENGAGE_MAX_TEMP || "",
      d.POLICY_UFCS_LT_SVOOC || "",
      d.POLICY_UFCS_MAX_W || "",
      d.POLICY_SVOOC_MAX_W || ""
    ].join("|");
    if (key === lastNoticeKey) return;
    lastNoticeKey = key;

    var pol = getPolicy(d);
    var warmC = (pol.warmTarget / 10).toFixed(1);
    var host = $("notices");
    var tuningHost = $("tuningNotices");
    if (!host) return;
    var items = [];
    function pushNotice(kind, text) { items.push([kind, text]); }
    function mountNotices(target) {
      if (!target) return;
      var frag = document.createDocumentFragment();
      for (var ni = 0; ni < items.length; ni++) {
        frag.appendChild(createNoticeEl(items[ni][0], items[ni][1]));
      }
      target.replaceChildren(frag);
    }
    if (!hasK) {
      pushNotice("warn", "当前处于浏览器预览或非 KernelSU 环境，无法执行 root 读取与控制操作。");
      mountNotices(host);
      mountNotices(tuningHost);
      return;
    }
    if (d.MOD_DISABLED === "1") {
      pushNotice("warn", "模块在 KernelSU 中处于禁用状态。");
    }
    var fastProtoOn = d.CFG_UFCS_ENABLE === "1" || d.CFG_PPS_ENABLE === "1";
    if (!isHt && fastProtoOn) {
      if (d.HOOK_LOADED !== "1") {
        pushNotice("warn", "内核辅助模块未加载，WARM " + warmC + "°C 扩展/满充判定拦截/阶梯末档电压改写均不可用。");
      } else if (d.CFG_FULL_HOOK_ENABLE !== "1") {
        pushNotice("warn", "满充判定拦截未开启（FULL_HOOK_ENABLE=0），PPS/UFCS 可能在原厂压限附近误判满充而掉回 5V。");
      }
    }
    if (isHt) {
      var effMax = Math.min(num(d.CFG_ENGAGE_MAX_TEMP, pol.engageMaxTemp), pol.engageMaxTemp);
      var effRes = Math.min(num(d.CFG_ENGAGE_RESUME_TEMP, effMax - 20), effMax - 10);
      var mxT = (effMax / 10).toFixed(1);
      var rsT = (effRes / 10).toFixed(1);
      pushNotice("warn", "当前已触发高温退回（≥" + mxT + "°C），强控节点已清零且关闭内核钩子，完全交还原厂；降温至 " + rsT + "°C 以下自动恢复。");
    }
    if (isBypass) {
      pushNotice("warn", "检测到系统旁路充电（PLC）已开启，强控节点与内核钩子已自动释放交还原厂；关闭旁路供电后自动恢复接管。");
    }
    if (d.CTL_PHASE === "failsafe") {
      var recMv = num(d.CFG_FAILSAFE_RECOVER_MV, 4200);
      pushNotice("danger", "已触发 FAILSAFE 过压锁存保护（CHG_DISABLE=1），需单芯电压回落至 " + recMv + "mV 以下或物理拔线恢复。");
    }
    if (d.CTL_PHASE === "failsafe_latched") {
      pushNotice("danger", "本次充电会话已连续触发过压熔断，模块已自动释放强控并交还原厂充电策略，物理拔线重插后恢复。");
    }
    if (pol.ufcsLtSvooc && d.CFG_VOOC_ENABLE === "0") {
      pushNotice("warn", "当前机型原厂 UFCS 最高仅约 " + pol.ufcsMaxW + "W（" + pol.capMax + "mA），低于 SVOOC 的 " + pol.svoocMaxW + "W；禁用 SVOOC 会导致原厂充电器降速，建议恢复开启 SVOOC 或使用第三方 PPS。");
    }
    var protoConflict = d.WIRED_ONLINE === "1" && (
      (d.CHARGE_TYPE === "15" && d.CFG_UFCS_ENABLE === "0") ||
      (d.CHARGE_TYPE === "14" && d.CFG_VOOC_ENABLE === "0") ||
      (d.CHARGE_TYPE === "8"  && d.CFG_PPS_ENABLE === "0")
    );
    if (protoConflict) {
      var curProtoName = liveProtoName(d);
      if (isHt) {
        pushNotice("warn", "当前协议与配置不一致，需重新拔插生效（当前 " + curProtoName + "；高温退回原厂期间配置将在降温恢复后生效）。");
      } else {
        pushNotice("warn", "当前协议与配置不一致，需重新拔插生效（当前仍为 " + curProtoName + "）。");
      }
    }
    mountNotices(host);
    mountNotices(tuningHost);
  }

  function renderOverviewStatus(d, ctx) {
    if (d.DEVICE_MODEL) setText("modelText", d.DEVICE_MODEL);
    setText("verText", d.MOD_VERSION || "—");
    setText("topBadge", d.MOD_VERSION ? ("cvchg " + d.MOD_VERSION) : "cvchg");

    var ph = PHASE_MAP[d.CTL_PHASE] || { text: d.CTL_PHASE || "未知", cls: "offline" };
    var circleCls = ph.cls === "ok" ? "ok"
      : (ph.cls === "warn" ? "warn"
        : (ph.cls === "danger" ? "err"
          : (ph.cls === "offline" ? "idle" : "blue")));
    if ($("heroCircle")) $("heroCircle").className = "status-circle " + circleCls;
    setText("phaseText", ph.text);

    renderNotices(d);

    var pol = getPolicy(d);
    var warmC = (pol.warmTarget / 10).toFixed(1);
    var cellSeries = num(d.CELL_SERIES, 2);
    if (cellSeries !== 1 && cellSeries !== 2) cellSeries = 2;
    var is1s = cellSeries === 1;
    setText("ibatLabel", is1s ? "电芯电流 (1S)" : "电池电流");
    setText("targetLabel", is1s ? "11V 总线目标 / Reset" : "目标电流 / Reset");
    setText("capLabel", is1s ? "11V 总线动态上限" : "动态电流上限");
    setText("thermalCeilLabel", is1s ? "11V 总线温控上限" : "温控电流上限");

    var rawIbat = num(d.IBAT_MA, 0);
    var packMw = num(d.PACK_MW, 0);
    var isDischarging = rawIbat > 0 && packMw > 0;
    var pwrW = (isDischarging && packMw >= 50 ? "-" : "") + (packMw / 1000).toFixed(1);
    setText("heroPower", pwrW);
    setText("heroKicker", d.WIRED_ONLINE === "1"
      ? (isDischarging ? (cellSeries + "S 实时包功率 · 净放电") : (cellSeries + "S 实时包功率"))
      : (isDischarging ? "未接入电源 · 电池待机放电" : "未接入电源 · 电池待机"));

    var protoName = liveProtoName(d);
    setText("protoChip", "协议 " + protoName);
    setText("uiSocVal", d.UI_SOC || "—");
    setText("realSocVal", d.BATT_SOC || "—");

    var hookText = "自动待机";
    if (!ctx.hookLoaded) {
      hookText = "未加载";
    } else if (ctx.isHt) {
      hookText = "高温退回";
    } else if (ctx.isBypass) {
      hookText = "旁路交还原厂";
    } else {
      var activeHooks = [];
      if (d.WARM_HOOK === "1") activeHooks.push("WARM 改写");
      if (d.LADDER_HOOK === "1") activeHooks.push("阶梯改写");
      if (d.FULL_HOOK === "1") activeHooks.push("满充拦截(" + fullBlocked(d) + ")");
      if (d.PDO_HOOK === "1") activeHooks.push("PDO 自愈");
      if (num(d.SVOOC_IBUS_MA, 0) >= 300) activeHooks.push("SVOOC " + d.SVOOC_IBUS_MA + "mA");
      if (d.SVOOC_FULL_HOOK === "1") activeHooks.push("SVOOC 满充拦截");
      if (d.SVOOC_WARM_HOOK === "1") activeHooks.push("SVOOC WARM");
      if (activeHooks.length === 1 && d.WARM_HOOK === "1") {
        hookText = "WARM " + warmC + "°C";
      } else if (activeHooks.length > 0) {
        hookText = activeHooks.join(" · ");
      } else if (d.CFG_FULL_HOOK_ENABLE === "1" || d.CFG_LADDER_HOOK_ENABLE === "1") {
        hookText = "等待接管";
      }
    }
    setText("hookVal", hookText);

    setText("vbatVal", d.VBAT_MV || "—");
    setText("ibatVal", d.IBAT_MA || "—");
    var bt = (num(d.BATT_TEMP, 0) / 10).toFixed(1);
    var st = (num(d.SHELL_TEMP, 0) / 10).toFixed(1);
    setText("tempVal", bt + " / " + st);
    var adpW = (num(d.ADAPTER_POWER, 0) / 1000).toFixed(1);
    setText("vbusVal", d.VBUS_MV || "—");
    setText("vbusUnit", "mV · " + adpW + "W");

    var hasDynCeil = d.DYN_CEILING && num(d.DYN_CEILING, 0) > 0;
    var effCeil = hasDynCeil ? d.DYN_CEILING : "—";
    setText("capVal", d.DYN_CAP || "0");
    var trText = (d.TIMER_COUNT || "0") + "/" + valOr(d.CFG_TIMER_RESET_MAX, 8);
    setText("targetVal", d.LAST_TARGET_MA || "0");
    setText("targetUnit", "mA · TR " + trText);

    // 智能温控（闭环）状态
    setText("thermalTargetVal", (num(d.CFG_THERMAL_TARGET, 450) / 10).toFixed(1));
    setText("thermalCeil", effCeil);
    var thermalActive = hasDynCeil || d.CTL_PHASE === "engaged" || d.CTL_PHASE === "cv_only" || d.CTL_PHASE === "hard_red" || d.CTL_PHASE === "emerg";
    var hasThermalPred = d.THERMAL_PRED !== undefined && d.THERMAL_PRED !== "" && isFinite(Number(d.THERMAL_PRED)) && (thermalActive || num(d.THERMAL_PRED, 0) !== 0);
    setText("thermalPred", hasThermalPred ? (num(d.THERMAL_PRED, 0) / 10).toFixed(1) : "—");

    // 首页服务状态 & 清节点按钮运行态禁用
    setText("svcSummary",
      (ctx.svcUp ? "守护运行中" : "守护未运行") + " · " +
      (ctx.zwUp ? "控制器接管线程活跃" : (ctx.cwUp ? "Netlink 等待插电" : "控制器空闲")));

    var clearBtn = $("clearNodesBtn");
    var clearHint = $("clearNodesHint");
    if (clearBtn) {
      clearBtn.disabled = ctx.zwUp;
      clearBtn.title = ctx.zwUp ? "充电中请先停止接管" : "";
    }
    if (clearHint) clearHint.hidden = !ctx.zwUp;
  }

  function renderTuningPills(d, ctx) {
    var ufcsOn = d.CFG_UFCS_ENABLE === "1";
    var voocOn = d.CFG_VOOC_ENABLE === "1";
    var ppsOn  = d.CFG_PPS_ENABLE === "1";
    var shInjOn = d.CFG_SHELL_TEMP_INJECT === "1";
    var shNodeOk = d.CAPS_SHELL_INJECT !== "0" && d.SHELL_INJECT_NODE_OK !== "0";
    if ($("shellInjectSwitch")) $("shellInjectSwitch").disabled = !shNodeOk;
    if ($("shellInjectPill")) {
      var shEl = $("shellInjectPill");
      shEl.className = "mini-tag";
      if (!shNodeOk) {
        shEl.classList.add("gray");
        shEl.textContent = "节点不可用";
      } else if (d.SHELL_INJECT_ACTIVE === "1") {
        shEl.classList.add("green");
        shEl.textContent = "注入中 " + (num(d.CFG_SHELL_TEMP_INJECT_VAL, 360) / 10).toFixed(1) + "°C";
      } else if (shInjOn && ctx.isHt) {
        shEl.classList.add("amber");
        shEl.textContent = "高温已还原";
      } else if (shInjOn && ctx.isBypass) {
        shEl.classList.add("amber");
        shEl.textContent = "旁路已还原";
      } else if (shInjOn) {
        shEl.classList.add("gray");
        shEl.textContent = "等待插电启用";
      } else {
        shEl.classList.add("gray");
        shEl.textContent = "未启用";
      }
    }

    var bbOn = d.CFG_BYPASS_FORCE_BUCK === "1";
    var bbNodeOk = d.CAPS_PLC_BUCK !== "0" && d.PLC_FORCE_BUCK_NODE_OK !== "0";
    if ($("bypassBuckSwitch")) $("bypassBuckSwitch").disabled = !bbNodeOk;
    if ($("bypassBuckPill")) {
      var bbEl = $("bypassBuckPill");
      bbEl.className = "mini-tag";
      if (!bbNodeOk) {
        bbEl.classList.add("gray");
        bbEl.textContent = "节点不可用";
      } else if (d.PLC_FORCE_BUCK_ACTIVE === "1") {
        bbEl.classList.add("green");
        bbEl.textContent = ctx.isBypass ? "旁路 Buck 生效" : "内核已就绪";
      } else if (bbOn && ctx.isHt) {
        bbEl.classList.add("amber");
        bbEl.textContent = "高温已还原";
      } else if (bbOn) {
        bbEl.classList.add("gray");
        bbEl.textContent = "等待服务同步";
      } else {
        bbEl.classList.add("gray");
        bbEl.textContent = "未启用";
      }
    }

    var ufcsDisCap = d.CAPS_UFCS_DISABLE !== "0";
    var voocDisCap = d.CAPS_VOOC_DISABLE !== "0";
    var ppsDisCap  = d.CAPS_PPS_DISABLE  !== "0";
    var apVphyCap  = d.CAPS_AP_VOOCPHY === "1";
    var adspAssistCap = d.CAPS_ADSP_VOOC_ASSIST === "1";
    var svs = parseSvoocStat(d);
    var svCvOn = d.CFG_SVOOC_CV_ENABLE === "1";
    var effVoocOn = state.dirty && $("voocSwitch") ? isSwitchOn("voocSwitch") : voocOn;
    var svCanUse = canUseSvoocAccel(d);
    if ($("svoocCvSwitch")) $("svoocCvSwitch").disabled = !svCanUse || !effVoocOn;
    setText("svoocCvTitle", apVphyCap ? "SVOOC 去阶梯加速 (AP 架构)" : (adspAssistCap ? "SVOOC 温控协同 (高通 ADSP)" : "SVOOC 充电加速"));
    setText(
      "svoocCvDesc",
      apVphyCap
        ? (!voocOn
            ? "需先保持上方 SVOOC 协议开启后才可启用实验恒压加速"
            : "当前为 AP VOOCPHY 架构：支持 100mA 细步进恒压去阶梯 + 49.5°C 双层温区与温控接管")
        : (adspAssistCap
            ? (!voocOn
                ? "需先保持上方 SVOOC 协议开启后才可启用 ADSP 温控协同"
                : "当前为高通 ADSP 架构（硬件不支持去阶梯，保留原厂电芯阶梯）：仅提供 VOOC_CURR 闭环温控 + 49.5°C 温区；建议配合开启壳温注入解除 38°C+ 壳温降档")
            : "当前设备不支持 SVOOC 加速（已自动旁路原厂）")
    );
    if ($("svoocCvPill")) {
      var svEl = $("svoocCvPill");
      svEl.className = "mini-tag";
      if (!apVphyCap && !adspAssistCap) {
        svEl.classList.add("gray");
        svEl.textContent = "不适用";
      } else if (!voocOn) {
        svEl.classList.add("gray");
        svEl.textContent = "需先开启 SVOOC";
      } else if (apVphyCap && !ctx.hookLoaded) {
        svEl.classList.add("gray");
        svEl.textContent = "需加载内核模块";
      } else if (apVphyCap && svs.valid && (!svs.currOk || !svs.fullOk)) {
        svEl.classList.add("amber");
        svEl.textContent = "探针未就绪";
      } else if (apVphyCap && num(d.SVOOC_IBUS_MA, 0) >= 300) {
        svEl.classList.add("green");
        svEl.textContent = "接管中 " + d.SVOOC_IBUS_MA + "mA";
      } else if (!apVphyCap && d.CTL_PHASE === "adsp_assist") {
        svEl.classList.add("green");
        svEl.textContent = "ADSP 温控中";
      } else if (svCvOn && ctx.isHt) {
        svEl.classList.add("amber");
        svEl.textContent = "高温已退回";
      } else if (svCvOn) {
        svEl.classList.add("blue");
        svEl.textContent = apVphyCap ? "等待 SVOOC 接管" : "等待 SVOOC 接入";
      } else {
        svEl.classList.add("gray");
        svEl.textContent = "未启用(旁路)";
      }
    }
    if ($("ufcsSwitch")) $("ufcsSwitch").disabled = !ufcsDisCap;
    if ($("voocSwitch")) $("voocSwitch").disabled = !voocDisCap;
    if ($("ppsSwitch"))  $("ppsSwitch").disabled  = !ppsDisCap;
    setText("ufcsDesc", ufcsDisCap ? "控制 UFCS 协议开关" : "当前设备缺少 UFCS_DISABLE 节点，由原厂托管");
    setText("voocDesc", voocDisCap ? "控制 SVOOC 协议开关" : "当前设备缺少 VOOC_DISABLE 节点，由原厂托管");
    setText("ppsDesc",  ppsDisCap  ? "控制 PPS 协议开关"   : "当前设备缺少 PPS_DISABLE 节点，由原厂托管");

    var wiredOnline = d.WIRED_ONLINE === "1";
    var replugMask = num(d.PROTO_REPLUG_MASK, 0);
    var ufcsConflict = wiredOnline && d.CHARGE_TYPE === "15" && !ufcsOn;
    var voocConflict = wiredOnline && d.CHARGE_TYPE === "14" && !voocOn;
    var ppsConflict  = wiredOnline && d.CHARGE_TYPE === "8"  && !ppsOn;
    function setProtoMissingPill(pillId) {
      var el = $(pillId);
      if (!el) return;
      el.className = "mini-tag gray";
      el.textContent = "无禁用节点(原厂托管)";
    }
    if (ufcsDisCap) {
      updateProtoRowNodeState("ufcsNodePill", ufcsOn, d.UFCS_DIS_ACTIVE, d.UFCS_DIS_VAL, ctx.isHt, ((replugMask & 1) !== 0) || ufcsConflict, wiredOnline);
    } else {
      setProtoMissingPill("ufcsNodePill");
    }
    if (voocDisCap) {
      updateProtoRowNodeState("voocNodePill", voocOn, d.VOOC_DIS_ACTIVE, d.VOOC_DIS_VAL, ctx.isHt, ((replugMask & 2) !== 0) || voocConflict, wiredOnline);
    } else {
      setProtoMissingPill("voocNodePill");
    }
    if (ppsDisCap) {
      updateProtoRowNodeState("ppsNodePill", ppsOn, d.PPS_DIS_ACTIVE, d.PPS_DIS_VAL, ctx.isHt, ((replugMask & 4) !== 0) || ppsConflict, wiredOnline);
    } else {
      setProtoMissingPill("ppsNodePill");
    }

    var csPill = $("cellSeriesPill");
    if (csPill) {
      var effS = (d.CELL_SERIES === "1" || d.CELL_SERIES === "2") ? d.CELL_SERIES : "2";
      var cfgS = d.CFG_CELL_SERIES === "1" ? "手动 1S" : (d.CFG_CELL_SERIES === "2" ? "手动 2S" : "自动");
      csPill.className = "mini-tag " + (effS === "1" ? "blue" : "green");
      csPill.textContent = "生效 " + effS + "S · " + cfgS;
    }

    // 内核钩子开关：绑定配置意图 + 独立徽标显示内核实时状态
    var cfgLadderOn = d.CFG_LADDER_HOOK_ENABLE === "1";
    var cfgFullOn   = d.CFG_FULL_HOOK_ENABLE === "1";
    if ($("ladderSwitch")) $("ladderSwitch").disabled = !ctx.hookLoaded;
    if ($("fullHookSwitch")) $("fullHookSwitch").disabled = !ctx.hookLoaded;
    if ($("ladderResetBtn")) $("ladderResetBtn").disabled = !ctx.hookLoaded;
    updateHookNodePill("ladderNodePill", cfgLadderOn, d.LADDER_HOOK === "1", ctx.hookLoaded, ctx.isHt);
    updateHookNodePill("fullHookNodePill", cfgFullOn, d.FULL_HOOK === "1", ctx.hookLoaded, ctx.isHt);
    updateWarmNodePill("warmNodePill", d, ctx.isHt);
    setText("ladderResetHint", ladderStateText(d, false));
  }

  function renderDiagMetrics(d, ctx) {
    if ($("diagDeviceSub")) {
      var parts = [];
      if (d.KMI_KEY && d.KMI_KEY !== "unknown") parts.push(d.KMI_KEY);
      if (d.PROFILE_MATCH) parts.push(d.PROFILE_MATCH);
      if (d.CELL_SERIES === "1" || d.CELL_SERIES === "2") parts.push(d.CELL_SERIES + "S");
      $("diagDeviceSub").textContent = parts.length ? parts.join(" · ") : "Rust 守护进程与 kprobe 拦截计数";
    }

    setText("pidSvc", ctx.svcUp ? d.SVC_PID : "未运行");
    setText("pidZw", ctx.zwUp ? d.ZW_PID : "未运行");
    setText("pidCw", ctx.cwUp ? d.CW_PID : "空闲");

    var soh = String(d.BATT_SOH || "").trim();
    var hasRm = d.BATT_RM !== undefined && d.BATT_RM !== "" && isFinite(Number(d.BATT_RM)) && Number(d.BATT_RM) >= 0;
    var rm = hasRm ? Math.round(Number(d.BATT_RM)) : -1;
    var fcc = num(d.BATT_FCC, 0);
    var capText = fcc > 0 ? (rm >= 0 ? (rm + " / " + fcc + " mAh") : (fcc + " mAh")) : "";
    if (soh && soh !== "0") {
      renderKvTwoLine($("battSoh"), soh + "%", capText);
    } else {
      renderKvTwoLine($("battSoh"), capText || "—", "");
    }

    var pol = getPolicy(d);
    var warmC = (pol.warmTarget / 10).toFixed(1);
    var ws = parseWarmStat(d);
    if (!ctx.hookLoaded) {
      renderKvTwoLine($("warmState"), "未加载", "");
    } else if (ws.valid && !ws.uOk && !ws.pOk) {
      renderKvTwoLine($("warmState"), "探针未注册", "见 dmesg");
    } else if (d.WARM_HOOK === "1") {
      var wMain = (ws.uAct || ws.pAct) ? ("生效中 (" + warmC + "°C)") : "已开启 · 等待触发";
      var wSub = "";
      if (ws.uAct && ws.pAct) {
        wSub = "UFCS/PPS · 改写 " + ws.patched + " 次";
      } else if (ws.uAct) {
        wSub = "UFCS" + (ws.uOrig > 0 ? (" 原值 " + (ws.uOrig / 10).toFixed(1) + "°C") : "") + " · 改写 " + ws.patched + " 次";
      } else if (ws.pAct) {
        wSub = "PPS" + (ws.pOrig > 0 ? (" 原值 " + (ws.pOrig / 10).toFixed(1) + "°C") : "") + " · 改写 " + ws.patched + " 次";
      } else {
        wSub = (ws.uOk && ws.pOk ? "UFCS/PPS 就绪" : (ws.uOk ? "UFCS 就绪" : "PPS 就绪"));
      }
      renderKvTwoLine($("warmState"), wMain, wSub);
    } else {
      var wIdleMain = ctx.isHt ? "高温恢复原厂" : "待机 (原厂)";
      var origT = ws.uOrig || ws.pOrig;
      var wIdleSub = origT > 0
        ? ("原值 " + (origT / 10).toFixed(1) + "°C · 改写 " + ws.patched + " 次")
        : ((ws.uOk && ws.pOk ? "UFCS/PPS 就绪" : (ws.uOk ? "UFCS 就绪" : (ws.pOk ? "PPS 就绪" : "就绪"))) + (ws.patched > 0 ? (" · 改写 " + ws.patched + " 次") : ""));
      renderKvTwoLine($("warmState"), wIdleMain, wIdleSub);
    }

    var cfgFullOn = d.CFG_FULL_HOOK_ENABLE === "1";
    var fs = parseFullStat(d);
    if (!ctx.hookLoaded) {
      renderKvTwoLine($("fullHookState"), "未加载", "");
    } else if (!fs.kprobeOk) {
      renderKvTwoLine($("fullHookState"), "未注册", "");
    } else {
      var fMain = d.FULL_HOOK === "1" ? "生效中" : (ctx.isHt ? "高温暂关" : (cfgFullOn ? "等待接管启用" : "未启用"));
      renderKvTwoLine($("fullHookState"), fMain, "已拦截 " + fs.blocked + " 次");
    }

    renderKvTwoLine(
      $("ladderState"),
      ladderStateText(d, true),
      ctx.hookLoaded ? ("改写 " + (d.PUC_PATCHED || "0") + " · 跳过 " + (d.PUC_SKIPPED || "0")) : ""
    );

    if ($("pdoState")) {
      var pds = parsePdoStat(d);
      var isMtk = String(d.SOC_VENDOR || "").toLowerCase() === "mtk";
      if (!ctx.hookLoaded) {
        renderKvTwoLine($("pdoState"), "未加载", "");
      } else if (pds.valid && !pds.ok) {
        if (isMtk) {
          renderKvTwoLine($("pdoState"), "MTK 不适用", "非高通 ADSP");
        } else {
          renderKvTwoLine($("pdoState"), "探针未注册", "见 dmesg");
        }
      } else {
        var pMain = d.PDO_HOOK === "1" ? "生效中" : (ctx.isHt ? "高温暂关" : "等待 UFCS 接管");
        renderKvTwoLine($("pdoState"), pMain, "命中 " + pds.hits + " · 自愈 " + pds.recovered);
      }
    }

    if ($("svoocHookState")) {
      var svsDiag = parseSvoocStat(d);
      var apCap = d.CAPS_AP_VOOCPHY === "1";
      var adspCap = d.CAPS_ADSP_VOOC_ASSIST === "1";
      if (!apCap) {
        if (adspCap && d.CFG_SVOOC_CV_ENABLE === "1") {
          var adspSub = (svsDiag.valid && svsDiag.warmAct
            ? ("49.5°C温区已生效(" + (svsDiag.warmOrig / 10).toFixed(1) + "→" + (svsDiag.warmTgt / 10).toFixed(1) + "°C)")
            : (d.SVOOC_WARM_HOOK === "1" ? "49.5°C温区已开启" : "VOOC_CURR+壳温协同")) + " · 保留原厂阶梯";
          renderKvTwoLine(
            $("svoocHookState"),
            d.CTL_PHASE === "adsp_assist" ? "ADSP 温控中" : "ADSP 温控 (待命)",
            adspSub
          );
        } else {
          renderKvTwoLine($("svoocHookState"), "高通 ADSP (未启用)", "仅支持温控+49.5°C温区 · 不可去阶梯");
        }
      } else if (!ctx.hookLoaded) {
        renderKvTwoLine($("svoocHookState"), "未加载", "");
      } else if (svsDiag.valid && (!svsDiag.currOk || !svsDiag.fullOk)) {
        renderKvTwoLine($("svoocHookState"), "探针未注册", "见 dmesg");
      } else {
        var svMain = num(d.SVOOC_IBUS_MA, 0) >= 300
          ? ("接管中 " + d.SVOOC_IBUS_MA + "mA")
          : (d.CFG_SVOOC_CV_ENABLE === "1" ? "等待 SVOOC 接管" : "已就绪 (未开启)");
        var svSub = "调流 " + svsDiag.currPatched + " · 拦满充 " + svsDiag.fullBlocked +
          (svsDiag.apFast ? " · 500ms快调" : "") +
          (svsDiag.pccBypass ? " · PCC旁路" : "") +
          (svsDiag.vphyWarmAct ? " · 双层温区" : "") +
          (svsDiag.cpFault > 0 ? (" · CP故障钳" + (svsDiag.cpFault * 100) + "mA") : "");
        renderKvTwoLine($("svoocHookState"), svMain, svSub);
      }
    }

    if ($("tfgState")) {
      var tfg = parseTfgStat(d);
      if (!ctx.hookLoaded) {
        renderKvTwoLine($("tfgState"), "未加载", "需加载内核模块");
      } else if (!tfg.valid || !tfg.ok) {
        renderKvTwoLine($("tfgState"), "探针未注册", "见 dmesg");
      } else if (tfg.seq === 0) {
        renderKvTwoLine($("tfgState"), "只读就绪", "待 UFCS/PPS 采样");
      } else {
        var tfgC = (tfg.temp01 / 10).toFixed(1) + "°C";
        var tfgSub = tfg.temp01 >= 720
          ? "主动防断保护中 (红线 80°C)"
          : ("采样 " + tfg.seq + " · 74–76°C 平滑防断");
        renderKvTwoLine($("tfgState"), tfgC, tfgSub);
      }
    }

    var dropCnt = num(d.DROP_COUNT, 0);
    var maxRe = num(d.CFG_MAX_REENGAGE, 3);
    var dropSub = d.CTL_PHASE === "drop_latched" ? "已熔断（降温/5min 恢复）"
      : (d.CTL_PHASE === "bus_drop" ? "掉 5V 释放中"
      : (dropCnt > 0 ? "已触发重接管保护" : (ctx.zwUp ? "本次会话正常" : "待机")));
    renderKvTwoLine($("dropState"), dropCnt + " / " + maxRe + " 次", dropSub);
  }

  function renderStatus(d) {
    d.CFG_UFCS_ENABLE = d.CFG_UFCS_ENABLE === "0" ? "0" : "1";
    d.CFG_VOOC_ENABLE = d.CFG_VOOC_ENABLE === "0" ? "0" : "1";
    d.CFG_PPS_ENABLE  = d.CFG_PPS_ENABLE  === "0" ? "0" : "1";
    d.CFG_SVOOC_CV_ENABLE    = d.CFG_SVOOC_CV_ENABLE    === "1" ? "1" : "0";
    d.CFG_TIMER_RESET_ENABLE = d.CFG_TIMER_RESET_ENABLE === "0" ? "0" : "1";
    d.CFG_FULL_HOOK_ENABLE   = d.CFG_FULL_HOOK_ENABLE   === "0" ? "0" : "1";
    d.CFG_LADDER_HOOK_ENABLE = d.CFG_LADDER_HOOK_ENABLE === "0" ? "0" : "1";
    d.CFG_SHELL_TEMP_INJECT  = d.CFG_SHELL_TEMP_INJECT  === "0" ? "0" : "1";
    d.CFG_BYPASS_FORCE_BUCK  = d.CFG_BYPASS_FORCE_BUCK  === "1" ? "1" : "0";
    if (d.CFG_CELL_SERIES !== "1" && d.CFG_CELL_SERIES !== "2") d.CFG_CELL_SERIES = "0";

    state.status = d;
    syncPolicyConstraints(d);
    var ctx = {
      isHt: d.CTL_PHASE === "high_temp" || d.HT_HOLD === "1",
      isBypass: d.CTL_PHASE === "bypass" || d.PLC_BYPASS === "1",
      hookLoaded: d.HOOK_LOADED === "1",
      svcUp: num(d.SVC_PID, 0) > 0,
      zwUp: num(d.ZW_PID, 0) > 0,
      cwUp: num(d.CW_PID, 0) > 0
    };

    renderOverviewStatus(d, ctx);
    renderTuningPills(d, ctx);
    renderDiagMetrics(d, ctx);

    if (state.tab === "overview" && !state.csvLoaded && !state.csvLoading) {
      triggerLoadDiag(true);
    }

    var activeEl = document.activeElement;
    var editingTuning = !!(activeEl && activeEl.tagName === "INPUT" && $("tab-tuning") && $("tab-tuning").contains(activeEl));
    if (!state.dirty && !editingTuning) {
      var cfgKey = tuningCfgSig(d);
      if (cfgKey !== lastTuningCfgKey || !state.formBaseline) {
        fillTuningForm(d);
        lastTuningCfgKey = cfgKey;
      }
    }
  }

  function tuningCfgSig(d) {
    var parts = [];
    for (var i = 0; i < FORM_FIELDS.length; i++) {
      parts.push(valOr(d["CFG_" + FORM_FIELDS[i][0]], ""));
    }
    for (var s = 0; s < SWITCH_FIELDS.length; s++) {
      parts.push(valOr(d["CFG_" + SWITCH_FIELDS[s][0]], ""));
    }
    parts.push(valOr(d.CFG_CELL_SERIES, "0"));
    return parts.join("|");
  }

  function formatFieldValue(intVal, scale) {
    return scale === 10 ? (intVal / 10).toFixed(1) : String(intVal);
  }

  function fillTuningForm(d) {
    var baseline = {};
    for (var i = 0; i < FORM_FIELDS.length; i++) {
      var f = FORM_FIELDS[i];
      var confKey = f[0], inputId = f[1], scale = f[3], defVal = f[4];
      var intVal = Math.round(num(d["CFG_" + confKey], defVal));
      baseline[confKey] = intVal;
      var el = $(inputId);
      if (el) el.value = formatFieldValue(intVal, scale);
    }
    for (var s = 0; s < SWITCH_FIELDS.length; s++) {
      var sf = SWITCH_FIELDS[s];
      var sKey = sf[0], swId = sf[1], sDef = sf[2];
      var sVal = (d["CFG_" + sKey] !== undefined && d["CFG_" + sKey] !== "")
        ? (num(d["CFG_" + sKey], sDef) === 1 ? 1 : 0)
        : sDef;
      baseline[sKey] = sVal;
      setSwitch(swId, sVal === 1);
    }
    var csVal = num(d.CFG_CELL_SERIES, 0);
    if (csVal !== 1 && csVal !== 2) csVal = 0;
    baseline.CELL_SERIES = csVal;
    setSelectedCellSeries(csVal);
    state.formBaseline = baseline;
    syncFsRecoverMax(baseline.WARN_ZONE);
    setDirty(false);
  }

  function restoreAllFieldsFromBaseline() {
    var base = state.formBaseline;
    if (!base) return;
    for (var i = 0; i < FORM_FIELDS.length; i++) {
      var f = FORM_FIELDS[i];
      var el = $(f[1]);
      if (el && base[f[0]] !== undefined) {
        el.value = formatFieldValue(base[f[0]], f[3]);
      }
    }
    for (var s = 0; s < SWITCH_FIELDS.length; s++) {
      var sf = SWITCH_FIELDS[s];
      if (base[sf[0]] !== undefined) {
        setSwitch(sf[1], base[sf[0]] === 1);
      }
    }
    if (base.CELL_SERIES !== undefined) {
      setSelectedCellSeries(base.CELL_SERIES);
    }
    syncFsRecoverMax(base.WARN_ZONE);
    updateCollapsibleBadges();
  }

  function syncBaselineFromPairs(pairs) {
    if (!pairs || !pairs.length) return;
    var kvMap = {};
    for (var i = 0; i < pairs.length; i++) {
      var eq = pairs[i].indexOf("=");
      if (eq > 0) kvMap[pairs[i].slice(0, eq)] = pairs[i].slice(eq + 1);
    }
    if (state.status) {
      for (var k in kvMap) {
        if (kvMap.hasOwnProperty(k)) state.status["CFG_" + k] = kvMap[k];
      }
    }
    if (!state.formBaseline) return;
    for (var j = 0; j < FORM_FIELDS.length; j++) {
      var f = FORM_FIELDS[j];
      var confKey = f[0];
      if (kvMap.hasOwnProperty(confKey)) {
        state.formBaseline[confKey] = Math.round(num(kvMap[confKey], f[4]));
      }
    }
    for (var s = 0; s < SWITCH_FIELDS.length; s++) {
      var sf = SWITCH_FIELDS[s];
      if (kvMap.hasOwnProperty(sf[0])) {
        state.formBaseline[sf[0]] = num(kvMap[sf[0]], sf[2]) === 1 ? 1 : 0;
      }
    }
    if (kvMap.hasOwnProperty("CELL_SERIES")) {
      var cs = num(kvMap.CELL_SERIES, 0);
      state.formBaseline.CELL_SERIES = (cs === 1 || cs === 2) ? cs : 0;
    }
    if (kvMap.hasOwnProperty("WARN_ZONE")) {
      syncFsRecoverMax(state.formBaseline.WARN_ZONE);
    }
    if (state.status) {
      lastTuningCfgKey = tuningCfgSig(state.status);
    }
  }

  function restoreHvFieldsFromBaseline() {
    var base = state.formBaseline;
    if (!base) return;
    for (var i = 0; i < FORM_FIELDS.length; i++) {
      var f = FORM_FIELDS[i];
      if (!f[5]) continue;
      var el = $(f[1]);
      if (el && base[f[0]] !== undefined) {
        el.value = formatFieldValue(base[f[0]], f[3]);
      }
    }
    syncFsRecoverMax(base.WARN_ZONE);
    updateCollapsibleBadges();
  }

  function isFormDirty() {
    var base = state.formBaseline;
    if (!base) return false;
    for (var i = 0; i < FORM_FIELDS.length; i++) {
      var f = FORM_FIELDS[i];
      if (f[5] && !state.hvUnlocked) continue;
      var el = $(f[1]);
      if (!el) continue;
      var raw = String(el.value || "").trim();
      if (!raw) return true;
      var n = Number(raw);
      if (!isFinite(n)) return true;
      var curInt = Math.round(n * f[3]);
      if (curInt !== base[f[0]]) return true;
    }
    for (var s = 0; s < SWITCH_FIELDS.length; s++) {
      var sf = SWITCH_FIELDS[s];
      if (base[sf[0]] === undefined) continue;
      var curSw = isSwitchOn(sf[1]) ? 1 : 0;
      if (curSw !== base[sf[0]]) return true;
    }
    if (base.CELL_SERIES !== undefined && getSelectedCellSeries() !== base.CELL_SERIES) {
      return true;
    }
    return false;
  }

  function updateSavePill() {
    var on = !!state.dirty;
    var actions = $("topActions");
    var grp = $("topBtnGroup");
    var saveGrp = $("topSaveGroup");
    var discBtn = $("discardBtn");
    var saveBtn = $("saveConfBtn");
    if (!grp || !saveGrp) return;
    if (!on) blurIfInside(saveGrp);
    if (actions) actions.classList.toggle("has-save", on);
    grp.classList.toggle("has-save", on);
    if (on && saveGrp.offsetWidth > 0) {
      grp.style.setProperty("--save-shift", (saveGrp.offsetWidth + 6) + "px");
    }
    saveGrp.setAttribute("aria-hidden", on ? "false" : "true");
    if (discBtn) {
      discBtn.tabIndex = on ? 0 : -1;
      discBtn.disabled = !on || state.busy;
    }
    if (saveBtn) {
      saveBtn.tabIndex = on ? 0 : -1;
      saveBtn.disabled = !on || state.busy;
    }
  }

  function updateCollapsibleBadges() {
    var trSum = $("trSummary");
    if (trSum) {
      var iv = $("inTrInterval") ? $("inTrInterval").value : "180";
      var sc = $("inTrSoc") ? $("inTrSoc").value : "80";
      var mx = $("inTrMax") ? $("inTrMax").value : "8";
      trSum.textContent = (iv || "180") + "s · ≤" + (sc || "80") + "% · 最多 " + (mx || "8") + " 次";
    }
    var base = state.formBaseline;
    var trDirty = false, pidDirty = false;
    if (base) {
      for (var i = 0; i < FORM_FIELDS.length; i++) {
        var f = FORM_FIELDS[i];
        var el = $(f[1]);
        if (!el) continue;
        var curInt = Math.round(Number(String(el.value || "").trim()) * f[3]);
        if (!isFinite(curInt) || curInt !== base[f[0]]) {
          if (TR_KEYS[f[0]]) trDirty = true;
          else if (PID_KEYS[f[0]]) pidDirty = true;
        }
      }
    }
    if ($("trDirtyPill")) $("trDirtyPill").hidden = !trDirty;
    if ($("pidDirtyPill")) $("pidDirtyPill").hidden = !pidDirty;
  }

  function setDirty(on) {
    state.dirty = !!on;
    updateCollapsibleBadges();
    updateSavePill();
  }

  async function loadStatus(force) {
    if (csvScrubbing) return;
    if (polling && !force) return;
    polling = true;
    var myStatusGen = ++statusGen;
    var startMutGen = mutationGen;
    try {
      var res = await execAsync(sh("status"));
      if (myStatusGen !== statusGen || startMutGen !== mutationGen) return;
      var kv = parseKV(res.out);
      if (isCmdOk(res, kv)) {
        renderStatus(kv);
      } else {
        if ($("heroCircle")) $("heroCircle").className = hasKsu() ? "status-circle err" : "status-circle warn";
        if ($("phaseText")) $("phaseText").textContent = hasKsu() ? "读取失败" : "预览模式";
        renderNotices({});
      }
    } finally {
      if (myStatusGen === statusGen) polling = false;
    }
  }

  async function applyConfPairs(pairs, opts) {
    opts = opts || {};
    if (!opts.quiet) setBusy(true);
    mutationGen++;
    try {
      var quotedPairs = [];
      for (var pi = 0; pi < pairs.length; pi++) {
        if (!/^[A-Z][A-Z0-9_]*=[0-9]+$/.test(pairs[pi])) {
          toast("无效的参数格式: " + pairs[pi]);
          if (opts.onRollback) opts.onRollback();
          return false;
        }
        quotedPairs.push("'" + pairs[pi] + "'");
      }
      var res = await execAsync(sh("set_conf " + quotedPairs.join(" ")));
      var kv = parseKV(res.out);
      if (isCmdOk(res, kv)) {
        syncBaselineFromPairs(pairs);
        // 收到 RESULT=ok 后立刻收起悬浮保存条，再在后台异步刷新状态
        if (!opts.keepDirty) setDirty(isFormDirty());
        if (kv.DEFERRED_HIGH_TEMP === "1") {
          toast("配置已保存；当前处于高温退回原厂状态，降温恢复后自动生效");
        } else if (kv.REPLUG_REQUIRED === "1") {
          toast("配置已保存，请物理重新拔插充电器使其生效");
        } else {
          toast("配置已应用并生效");
        }
        if (!opts.deferStatus && pendingMutationCount <= 1) {
          loadStatus(true);
        }
        return true;
      } else {
        toast(formatCmdError(res, kv, "保存失败"));
        if (opts.onRollback) opts.onRollback();
        if (!opts.deferStatus && opts.revertOnFail && pendingMutationCount <= 1) {
          loadStatus(true);
        }
        return false;
      }
    } finally {
      if (!opts.quiet) setBusy(false);
    }
  }

  function renderNodesFromLines(lines) {
    var host = $("nodesList");
    if (!host) return;
    var mmiVal = null;
    var favs = [];
    var effMap = {};
    for (var i = 0; i < lines.length; i++) {
      var line = lines[i];
      if (line.indexOf("MMI=") === 0) {
        mmiVal = line.slice(4);
      } else if (line.indexOf("FAV=") === 0) {
        var p = line.slice(4).split("|");
        favs.push({ name: p[0], fa: p[1], fv: p[2] });
      } else if (line.indexOf("EFF=") === 0) {
        var ep = line.slice(4).split("|");
        effMap[ep[0]] = ep[1] || "NA";
      }
    }

    var rows = [];
      if (mmiVal !== null) {
        rows.push({ name: "mmi_charging_enable", forced: mmiVal === "0", prefix: "当前 ", bold: mmiVal, sub: "" });
      }
      for (var j = 0; j < favs.length; j++) {
        var n = favs[j];
        var eff = effMap[n.name] || "NA";
        rows.push({ name: n.name, forced: n.fa === "1", prefix: "force=", bold: n.fa + ":" + n.fv, sub: "eff=" + eff });
      }

    var subEl = $("nodesSubtitle");
    if (subEl && favs.length > 0) {
      subEl.textContent = favs.length + " 个核心强控节点实时状态";
    }

    if (!rows.length) {
      lastNodesKey = "";
      nodeRowRefs = [];
      var empty = document.createElement("div");
      empty.className = "vot-empty";
      empty.textContent = "未能读取节点信息";
      host.replaceChildren(empty);
      return;
    }

    var sigParts = [];
    for (var s = 0; s < rows.length; s++) {
      var r = rows[s];
      sigParts.push(r.name + "|" + (r.forced ? "1" : "0") + "|" + r.prefix + "|" + r.bold + "|" + r.sub);
    }
    var sig = sigParts.join(";;");
    if (sig === lastNodesKey && nodeRowRefs.length === rows.length) return;
    lastNodesKey = sig;

    // 首次或行数变更时一次性原子替换；后续刷新就地更新文本，零高度坍缩与零滚动跳顶
    if (nodeRowRefs.length !== rows.length) {
      nodeRowRefs = [];
      var frag = document.createDocumentFragment();
      for (var k = 0; k < rows.length; k++) {
        var row = document.createElement("div");
        row.className = "node-item";
        var head = document.createElement("div");
        head.className = "node-head";
        var left = document.createElement("div");
        left.className = "node-left";
        var nEl = document.createElement("span");
        nEl.className = "node-name";
        var fTag = document.createElement("span");
        fTag.className = "mini-tag blue";
        fTag.textContent = "强控";
        left.appendChild(nEl);
        left.appendChild(fTag);
        var mEl = document.createElement("span");
        mEl.className = "node-meta";
        var pNode = document.createTextNode("");
        var bEl = document.createElement("b");
        mEl.appendChild(pNode);
        mEl.appendChild(bEl);
        head.appendChild(left);
        head.appendChild(mEl);
        var subLine = document.createElement("div");
        subLine.className = "node-sub";
        row.appendChild(head);
        row.appendChild(subLine);
        frag.appendChild(row);
        nodeRowRefs.push({ row: row, nEl: nEl, fTag: fTag, pNode: pNode, bEl: bEl, subLine: subLine });
      }
      host.replaceChildren(frag);
    }

    for (var m = 0; m < rows.length; m++) {
      var item = rows[m];
      var ref = nodeRowRefs[m];
      ref.row.className = "node-item" + (item.forced ? " forced" : "");
      ref.nEl.textContent = item.name;
      ref.fTag.hidden = !item.forced;
      ref.pNode.nodeValue = item.prefix;
      ref.bEl.textContent = item.bold;
      ref.subLine.textContent = item.sub;
      ref.subLine.hidden = !item.sub;
    }
  }

  function resetCsvUiEmpty(msg) {
    csvLoadGen++;
    state.csvDetail = null;
    state.csvPoints = [];
    var statsHost = $("csvStats");
    if (statsHost) {
      var frag = document.createDocumentFragment();
      var placeholders = ["点数 —", "峰值功率 —", "峰值温度 —", "Reset —"];
      for (var i = 0; i < placeholders.length; i++) {
        var sp = document.createElement("span");
        sp.textContent = placeholders[i];
        frag.appendChild(sp);
      }
      statsHost.replaceChildren(frag);
    }
    if ($("csvSvg")) {
      $("csvSvg").setAttribute("preserveAspectRatio", "xMidYMid meet");
      var textEl = document.createElementNS("http://www.w3.org/2000/svg", "text");
      textEl.setAttribute("x", "170");
      textEl.setAttribute("y", "78");
      textEl.setAttribute("text-anchor", "middle");
      textEl.setAttribute("fill", "var(--coui-text-muted)");
      textEl.setAttribute("font-size", "12");
      textEl.textContent = msg || "暂无充电会话记录";
      $("csvSvg").replaceChildren(textEl);
    }
  }

  function updateCsvActionButtons(hasCsv) {
    if ($("exportCsvBtn")) $("exportCsvBtn").disabled = !hasCsv;
    if ($("deleteCsvBtn")) $("deleteCsvBtn").disabled = !hasCsv;
  }

  function parseCsvListEntries(csvLines) {
    var all = [], visible = [], empty = [];
    for (var i = 0; i < csvLines.length; i++) {
      var parts = csvLines[i].slice(4).split("|");
      var nm = parts[0];
      var r = num(parts[1], 0);
      var item = { name: nm, rows: r };
      all.push(item);
      if (r <= 1) empty.push(item);
      if (!state.filterEmptyCsv || r > 1) visible.push(item);
    }
    return { all: all, visible: visible, empty: empty };
  }

  function syncCsvSheet(parsed, current) {
    var list = parsed.visible;
    var emptyCount = parsed.empty.length;

    var toggleBtn = $("csvFilterToggle");
    if (toggleBtn) {
      toggleBtn.classList.toggle("active", !!state.filterEmptyCsv);
      toggleBtn.setAttribute("aria-pressed", state.filterEmptyCsv ? "true" : "false");
      toggleBtn.textContent = state.filterEmptyCsv
        ? (emptyCount > 0 ? ("过滤 1 行空会话 · 已隐藏 " + emptyCount + " 份") : "过滤 1 行空会话")
        : "过滤 1 行空会话";
    }
    var pruneBtn = $("pruneEmptyCsvBtn");
    if (pruneBtn) {
      pruneBtn.hidden = emptyCount === 0;
      if (emptyCount > 0) pruneBtn.textContent = "清理 " + emptyCount + " 份空记录";
    }

    var box = $("csvOptions");
    if (box) {
      var frag = document.createDocumentFragment();
      if (!list.length && emptyCount > 0) {
        var tip = document.createElement("div");
        tip.className = "csv-empty-tip";
        tip.textContent = "已自动隐藏 " + emptyCount + " 份未接管 1 行会话；关闭上方过滤可查看，或点击右侧清理";
        frag.appendChild(tip);
      }
      for (var i = 0; i < list.length; i++) {
        var nm = list[i].name, rows = list[i].rows;
        var rowWrap = document.createElement("div");
        rowWrap.className = "csv-opt-row";
        var btn = document.createElement("button");
        btn.type = "button";
        btn.className = "csv-opt";
        btn.setAttribute("role", "option");
        btn.setAttribute("data-v", nm);
        btn.setAttribute("aria-selected", nm === current ? "true" : "false");
        btn.innerHTML = '<span class="coui-radio" aria-hidden="true"></span>' +
          '<span class="csv-opt__text"><span class="csv-opt__title"></span><span class="csv-opt__summary"></span></span>';
        btn.querySelector(".csv-opt__title").textContent = nm;
        btn.querySelector(".csv-opt__summary").textContent = rows + " 行" + (rows <= 1 ? " · 未接管空记录" : "");
        var delBtn = document.createElement("button");
        delBtn.type = "button";
        delBtn.className = "csv-opt__del";
        delBtn.setAttribute("data-del", nm);
        delBtn.setAttribute("aria-label", "删除 " + nm);
        delBtn.setAttribute("title", "删除此记录");
        delBtn.innerHTML = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">' +
          '<polyline points="3 6 5 6 21 6"></polyline>' +
          '<path d="M19 6l-1 14a2 2 0 0 1-2 2H8a2 2 0 0 1-2-2L5 6"></path>' +
          '<path d="M10 11v6"></path><path d="M14 11v6"></path>' +
          '<path d="M9 6V4a1 1 0 0 1 1-1h4a1 1 0 0 1 1 1v2"></path></svg>';
        rowWrap.appendChild(btn);
        rowWrap.appendChild(delBtn);
        frag.appendChild(rowWrap);
      }
      box.replaceChildren(frag);
    }
    setText("csvSelectValue", current || "—");
    var sm = $("csvSelectSummary");
    if (sm) {
      var cur = null;
      for (var m = 0; m < list.length; m++) if (list[m].name === current) cur = list[m];
      if (cur) {
        sm.textContent = "共 " + list.length + " 份会话" + (state.filterEmptyCsv && emptyCount > 0 ? ("\n已隐藏 " + emptyCount + " 份空会话") : "");
      } else if (emptyCount > 0) {
        sm.textContent = "已过滤 " + emptyCount + " 份 1 行空记录 · 点此管理";
      } else {
        sm.textContent = "暂无充电会话记录";
      }
    }
    return current || "";
  }

  function markCsvSelected() {
    var cur = state.selectedCsv || "";
    var box = $("csvOptions");
    if (box) {
      var opts = box.querySelectorAll(".csv-opt");
      for (var i = 0; i < opts.length; i++) {
        opts[i].setAttribute("aria-selected", opts[i].getAttribute("data-v") === cur ? "true" : "false");
      }
    }
    setText("csvSelectValue", cur || "—");
  }

  function openCsvSheet() {
    var layer = $("csvSheet");
    if (!layer || !state.csvRawLines.length) { toast("暂无充电会话记录"); return; }
    markCsvSelected();
    if ($("csvSelectTrigger")) $("csvSelectTrigger").setAttribute("aria-expanded", "true");
    openSheetMask("csvSheet", "csvSheetPanel");
    requestAnimationFrame(function () {
      var box = $("csvOptions");
      var cur = box ? box.querySelector('[aria-selected="true"]') : null;
      if (cur && cur.scrollIntoView) cur.scrollIntoView({ block: "center" });
    });
  }

  function closeCsvSheet() {
    closeSheetMask("csvSheet", "csvSheetPanel");
    if ($("csvSelectTrigger")) $("csvSelectTrigger").setAttribute("aria-expanded", "false");
  }

  function renderCsvSelectFromLines(lines, preferLatest) {
    var csvLines = [];
    for (var i = 0; i < lines.length; i++) {
      if (lines[i].indexOf("CSV=") === 0) csvLines.push(lines[i]);
    }
    state.csvRawLines = csvLines;
    var filterKey = (state.filterEmptyCsv ? "F1:" : "F0:") + csvLines.join("\n");
    if (filterKey === lastCsvListKey) {
      updateCsvActionButtons(!!state.selectedCsv);
      markCsvSelected();
      return state.selectedCsv;
    }
    lastCsvListKey = filterKey;

    var parsed = parseCsvListEntries(csvLines);
    var vis = parsed.visible;
    var prevTop = lastTopCsv;
    var nextTop = vis.length > 0 ? vis[0].name : "";
    lastTopCsv = nextTop;
    if (vis.length > 0) {
      var keep = false;
      var hasNewLatest = !!(nextTop && prevTop && nextTop !== prevTop);
      if (state.selectedCsv && !(preferLatest && hasNewLatest)) {
        for (var k = 0; k < vis.length; k++) {
          if (vis[k].name === state.selectedCsv) { keep = true; break; }
        }
      }
      if (!keep) state.selectedCsv = nextTop;
      updateCsvActionButtons(true);
    } else {
      state.selectedCsv = "";
      updateCsvActionButtons(false);
      resetCsvUiEmpty(parsed.empty.length ? ("已过滤 " + parsed.empty.length + " 份 1 行空会话") : undefined);
    }
    syncCsvSheet(parsed, state.selectedCsv);
    return state.selectedCsv;
  }

  async function loadDiag(includeCsvChart, preferLatest) {
    var res = await execAsync(sh("diag"));
    var kv = parseKV(res.out);
    if (!isCmdOk(res, kv)) {
      if (hasKsu()) toast(formatCmdError(res, kv, "加载诊断信息失败"));
      return false;
    }
    var raw = String(res.out || "");
    var split = raw.split(/\r?\n---BEGIN---(?:\r?\n|$)/);
    var headLines = split[0].split(/\r?\n/);
    renderNodesFromLines(headLines);
    var firstCsv = renderCsvSelectFromLines(headLines, !!preferLatest);
    state.rawLogs = split.length > 1 ? split.slice(1).join("\n---BEGIN---\n") : "(暂无日志)";
    renderLogs();
    if (includeCsvChart) {
      state.csvLoaded = true;
      if (firstCsv) {
        await loadCsvData(firstCsv);
      }
    }
    return true;
  }

  function triggerLoadDiag(includeCsvChart, preferLatest) {
    if (state.csvLoading) return;
    state.csvLoading = true;
    loadDiag(includeCsvChart, !!preferLatest).then(function (ok) {
      if (ok && includeCsvChart) state.csvLoaded = true;
      state.csvLoading = false;
      if (ok && !state.reconLoaded && !reconLoading) {
        setTimeout(function () { loadRecon(false, true); }, 250);
      }
    }, function () {
      state.csvLoading = false;
    });
  }

  async function loadNodes() {
    var res = await execAsync(sh("nodes"));
    var kv = parseKV(res.out);
    if (!isCmdOk(res, kv)) {
      if (hasKsu()) toast(formatCmdError(res, kv, "读取节点失败"));
      return false;
    }
    renderNodesFromLines(String(res.out || "").split(/\r?\n/));
    return true;
  }

  async function loadLogs() {
    var res = await execAsync(sh("logs 120"));
    var kv = parseKV(res.out);
    if (!isCmdOk(res, kv)) {
      if (hasKsu()) toast(formatCmdError(res, kv, "读取日志失败"));
      return false;
    }
    state.rawLogs = kv._BODY || "(暂无日志)";
    renderLogs();
    return true;
  }

  function renderLogs() {
    var lines = String(state.rawLogs || "").split(/\r?\n/);
    var f = state.logFilter;
    var filtered = [];
    for (var i = 0; i < lines.length; i++) {
      var l = lines[i];
      if (!l) continue;
      if (f === "events") {
        if (/ENGAGE|RE-ENGAGE|CAP |CV_ONLY|CV_UNLATCH|HIGH_SOC_GENTLE_RAMP|HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD|HIGH_TEMP_BOOT_HOLD|HIGH_TEMP_RESUME|LOW_TEMP_RELEASE|LOW_TEMP_HOLD|LOW_TEMP_RESUME|HIGH_R_MODE|IR_DROP_HOLD|KERNEL_SAFETY|TFG_PROTECT|ADSP_VOOC_ASSIST|TIMER_RESET|TERMINATE|DONE_FULL_RESUME|WARM_HOOK|FULL_HOOK|LADDER_HOOK|LADDER_MV|PDO_HOOK|SVOOC_FULL_HOOK|SVOOC_WARM_HOOK|PLC_BYPASS|PLC_RESUME|SHELL_INJECT|BYPASS_FORCE_BUCK|BUS_DROP|DROP_RESET|DROP_DECAY|FAILSAFE|SOFT_CAP_LOCKED|HARD_RED|EMERG|PROTO_SWITCH|PROTO_LOST|UFCS_ENABLE|VOOC_ENABLE|PPS_ENABLE|ALL_PROTOCOLS_DISABLED|STOP_AND_CLEAR|CONTROLLER_PANIC|start /.test(l)) filtered.push(l);
      } else if (f === "warn") {
        if (/FAILSAFE|SOFT_CAP_LOCKED|HARD_RED|EMERG|BUS_DROP|DROP_GATE|drop limit|HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD|HIGH_TEMP_BOOT_HOLD|LOW_TEMP_RELEASE|LOW_TEMP_HOLD|HIGH_R_MODE|IR_DROP_HOLD|KERNEL_SAFETY|TFG_PROTECT|ADSP_VOOC_ASSIST_RELEASE|LADDER_HOOK_DEAD|ALL_PROTOCOLS_DISABLED|STOP_AND_CLEAR|CONTROLLER_PANIC|PANIC|FAIL|ERROR|MISSING|REPLUG|RELEASE_ALL|CLEANUP|PROTO_LOST/.test(l)) filtered.push(l);
      } else {
        filtered.push(l);
      }
    }
    $("logPre").textContent = filtered.length ? filtered.join("\n") : "(当前过滤条件下无日志)";
    var meta = $("logEntryMeta");
    if (meta) {
      var totalLines = lines.filter(Boolean).length;
      meta.textContent = totalLines ? (totalLines + " 行") : "cvchg.log";
    }
  }

  var reconLoading = false;
  var reconTimer = null;
  async function loadRecon(force, silent) {
    if (state.reconLoaded && !force && state.reconText) {
      var cachedPre = $("reconPre");
      if (cachedPre && cachedPre.textContent !== state.reconText) cachedPre.textContent = state.reconText;
      return true;
    }
    if (reconLoading) return false;
    reconLoading = true;
    var pre = $("reconPre");
    if (!silent && pre && !state.reconText) pre.textContent = "正在只读采集硬件与内核信息…";
    try {
      var res = await execAsync("MODDIR=" + moduleDir + " " + moduleDir + "/bin/cvchg recon");
      if (res && res.code === 0 && res.out) {
        state.reconText = String(res.out).trim();
        state.reconLoaded = true;
        if (pre) pre.textContent = state.reconText;
        return true;
      }
      var errMsg = (res && (res.err || res.out)) || "未能读取硬件侦察报告（需在 KernelSU WebUI 环境运行）";
      if (!silent && pre && !state.reconText) pre.textContent = errMsg;
      if (!silent && hasKsu()) toast("硬件侦察读取失败");
      return false;
    } finally {
      reconLoading = false;
    }
  }

  function openReconSheet() {
    var pre = $("reconPre");
    if (state.reconLoaded && state.reconText && pre && pre.textContent !== state.reconText) {
      pre.textContent = state.reconText;
    }
    openSheetMask("reconBackdrop", "reconSheet");
    if (state.reconLoaded && state.reconText) return;
    if (reconTimer) clearTimeout(reconTimer);
    reconTimer = setTimeout(function () {
      reconTimer = null;
      if (isMaskOpen("reconBackdrop")) loadRecon(false, false);
    }, 390);
  }
  function closeReconSheet() {
    if (reconTimer) { clearTimeout(reconTimer); reconTimer = null; }
    closeSheetMask("reconBackdrop", "reconSheet");
  }

  function openLogSheet() {
    openSheetMask("logBackdrop", "logSheet");
    if (!state.rawLogs) loadLogs();
  }
  function closeLogSheet() { closeSheetMask("logBackdrop", "logSheet"); }

  function pad2(n) {
    return n < 10 ? "0" + n : String(n);
  }

  function fmtClock(tsSec, withDate) {
    var t = Number(tsSec);
    if (!isFinite(t) || t <= 0) return "—";
    if (t < 1000000000) return fmtDuration(Math.round(t));
    var d = new Date(t * 1000);
    if (isNaN(d.getTime())) return "—";
    var hm = pad2(d.getHours()) + ":" + pad2(d.getMinutes()) + ":" + pad2(d.getSeconds());
    return withDate ? (pad2(d.getMonth() + 1) + "-" + pad2(d.getDate()) + " " + hm) : hm;
  }

  function fmtDuration(sec) {
    var s = Math.max(0, Math.round(Number(sec) || 0));
    var h = Math.floor(s / 3600);
    var m = Math.floor((s % 3600) / 60);
    var r = s % 60;
    if (h > 0) return h + "h " + pad2(m) + "m";
    if (m > 0) return m + "m " + pad2(r) + "s";
    return r + "s";
  }

  function parseCsvPoints(rows, cellSeries) {
    var series = (cellSeries === 1 || cellSeries === 2)
      ? cellSeries
      : ((state.status && num(state.status.CELL_SERIES, 2) === 1) ? 1 : 2);
    var out = [];
    for (var i = 0; i < rows.length; i++) {
      var c = rows[i].split(",");
      var s0 = String(c[0] || "").trim(), s1 = String(c[1] || "").trim(), s2 = String(c[2] || "").trim();
      if (!/^[0-9]+(\.[0-9]+)?$/.test(s0) || !/^[0-9]+$/.test(s1) || !/^[0-9]+$/.test(s2)) continue;
      if (Number(s2) <= 0) continue;
      var vb = num(c[2], 0);
      var ib = Math.abs(num(c[3], 0));
      out.push({
        ts: num(c[0], 0),
        soc: num(c[1], 0),
        vbat: vb,
        ibat: ib,
        temp: num(c[4], 0) / 10,
        vbus: num(c[5], 0),
        chgtype: String(c[6] || "").trim(),
        target: num(c[7], 0),
        note: c.length > 8 ? c.slice(8).join(",").trim() : "",
        power: (series * vb * ib) / 1000000
      });
    }
    return out;
  }

  function getSeriesVal(pt, key) {
    if (key === "power") return pt.power;
    if (key === "current") return pt.ibat;
    if (key === "temp") return pt.temp;
    if (key === "soc") return pt.soc;
    return pt.vbat / 1000;
  }

  function createKvCell(label, valueText, subText) {
    var cell = document.createElement("div");
    cell.className = "kv-cell";
    var sp = document.createElement("span");
    sp.textContent = label;
    var b = document.createElement("b");
    b.textContent = valueText;
    cell.appendChild(sp);
    cell.appendChild(b);
    if (subText) {
      var sm = document.createElement("small");
      sm.textContent = subText;
      cell.appendChild(sm);
    }
    return cell;
  }

  function renderCsvDetailKpis(kv, points) {
    var grid = $("csvDetailGrid");
    if (!grid) return;
    var proto = PROTO_MAP[kv.PROTO] || (kv.PROTO || "—");
    var durS = num(kv.DURATION_S, 0);
    var startSoc = num(kv.START_SOC, points.length ? points[0].soc : 0);
    var endSoc = num(kv.END_SOC, points.length ? points[points.length - 1].soc : 0);
    var dSoc = endSoc - startSoc;
    var ah = num(kv.CHARGE_AH, 0).toFixed(3);
    var wh = num(kv.CHARGE_WH, 0).toFixed(2);
    var minV = (num(kv.MIN_VBAT_MV, 0) / 1000).toFixed(3);
    var maxV = (num(kv.MAX_VBAT_MV, 0) / 1000).toFixed(3);
    var peakVbus = (num(kv.PEAK_VBUS_MV, 0) / 1000).toFixed(1);
    var fccRaw = kv.EST_FCC_AH || "NA";
    var fccVal = fccRaw !== "NA" ? ("~" + fccRaw + " Ah") : "不足以估算";
    var cvSocRaw = kv.CV_ONLY_SOC || "NA";
    var cvText = cvSocRaw !== "NA" ? (cvSocRaw + "% 触发") : "未触发";
    var badRows = num(kv.BAD_ROWS, 0);

    var frag = document.createDocumentFragment();
    frag.appendChild(createKvCell("充电耗时 · 协议", fmtDuration(durS) + " · " + proto, "有效样本 " + valOr(kv.ROWS, points.length) + " 点"));
    frag.appendChild(createKvCell("SOC 变化", startSoc + "% → " + endSoc + "%", "净充入 " + (dSoc >= 0 ? "+" : "") + dSoc + "%"));
    frag.appendChild(createKvCell("估算充入电量", ah + " Ah", wh + " Wh (梯形积分)"));
    frag.appendChild(createKvCell("峰值功率 / 电流", valOr(kv.PEAK_W, "0.0") + " W · " + valOr(kv.PEAK_MA, "0") + " mA", "最低 " + valOr(kv.MIN_W, "0.0") + " W · " + valOr(kv.MIN_MA, "0") + " mA"));
    frag.appendChild(createKvCell("温区与电压区间", valOr(kv.MIN_T, "0.0") + "~" + valOr(kv.PEAK_T, "0.0") + " °C", minV + "~" + maxV + "V · VBUS≤" + peakVbus + "V"));
    frag.appendChild(createKvCell("等效容量与事件", fccVal, "保护 " + valOr(kv.PROTECT_HITS, 0) + " · TR " + valOr(kv.TIMER_DONE, 0) + " · CV " + cvText + (badRows > 0 ? " · 坏行 " + badRows + " 已跳过" : "")));
    grid.replaceChildren(frag);
  }

  function niceCeil(v, steps) {
    for (var i = 0; i < steps.length; i++) { if (v <= steps[i]) return steps[i]; }
    var m = steps[steps.length - 1];
    return Math.ceil(v / m) * m;
  }

  // 多量纲策略：左轴为整包功率(W，按 1S/2S 拓扑计算)；其余指标归一化显示（电流 0~峰值档、温度 20℃ 档、SOC 0~100%、单芯电压 2.8~5.0V）
  function buildScrubOverlay(svg) {
    var g = document.createElementNS("http://www.w3.org/2000/svg", "g");
    g.setAttribute("id", "csvScrubGroup");
    var line = document.createElementNS("http://www.w3.org/2000/svg", "line");
    line.setAttribute("stroke", "var(--coui-text-muted)");
    line.setAttribute("stroke-width", "1.2");
    line.setAttribute("stroke-dasharray", "3 2");
    line.style.display = "none";
    g.appendChild(line);
    var dots = {};
    for (var i = 0; i < CSV_SERIES_META.length; i++) {
      var k = CSV_SERIES_META[i].key;
      var cir = document.createElementNS("http://www.w3.org/2000/svg", "circle");
      cir.setAttribute("r", "3.6");
      cir.setAttribute("fill", CSV_SERIES_META[i].color);
      cir.setAttribute("stroke", "var(--coui-card)");
      cir.setAttribute("stroke-width", "1.5");
      cir.style.display = "none";
      g.appendChild(cir);
      dots[k] = cir;
    }
    svg.appendChild(g);
    csvScrubEls = { g: g, line: line, dots: dots };
  }

  function syncSeriesChipsUi() {
    var bar = $("csvSeriesBar");
    if (!bar) return;
    var btns = bar.querySelectorAll(".series-chip");
    for (var i = 0; i < btns.length; i++) {
      var k = btns[i].getAttribute("data-series");
      btns[i].classList.toggle("active", !!state.csvSeries[k]);
    }
  }

  function buildReadoutDom() {
    var box = $("csvDetailReadout");
    if (!box) return;
    var frag = document.createDocumentFragment();
    var top = document.createElement("div");
    top.className = "readout-top";
    var timeEl = document.createElement("span");
    var noteEl = document.createElement("span");
    noteEl.className = "readout-note";
    noteEl.hidden = true;
    top.appendChild(timeEl);
    top.appendChild(noteEl);
    var metrics = document.createElement("div");
    metrics.className = "readout-metrics";
    var vals = {};
    var spec = [["power", "功率(包)", "W"], ["ibat", "电流", "mA"], ["vbat", "单芯电压", "V"], ["temp", "温度", "°C"], ["vbus", "VBUS", "V"], ["target", "目标电流", "mA"]];
    for (var i = 0; i < spec.length; i++) {
      var wrap = document.createElement("span");
      var em = document.createElement("span");
      em.textContent = spec[i][1] + " ";
      var b = document.createElement("b");
      wrap.appendChild(em);
      wrap.appendChild(b);
      metrics.appendChild(wrap);
      vals[spec[i][0]] = b;
    }
    frag.appendChild(top);
    frag.appendChild(metrics);
    box.replaceChildren(frag);
    csvReadoutEls = { box: box, timeEl: timeEl, noteEl: noteEl, vals: vals };
  }

  // 温度轴按 20℃ 档位吸附，避免小幅温升被拉满整个高度
  function tempBucketDomain(points) {
    var lo = Infinity, hi = -Infinity;
    for (var i = 0; i < points.length; i++) {
      var v = points[i].temp;
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
    if (!isFinite(lo) || !isFinite(hi)) return { lo: 20, hi: 60 };
    var a2 = Math.floor(lo / 20) * 20, b2 = Math.ceil(hi / 20) * 20;
    if (b2 - a2 < 20) b2 = a2 + 20;
    return { lo: a2, hi: b2 };
  }

  function renderCsvDetailChart() {
    var svg = $("csvDetailSvg");
    if (!svg) return;
    var detail = state.csvDetail;
    var points = detail ? detail.points : [];
    var kv = detail ? detail.kv : {};
    if (!points.length) {
      csvDetailPlot = null;
      csvScrubEls = null;
      svg.innerHTML = '<text x="180" y="102" text-anchor="middle" fill="var(--coui-text-muted)" font-size="12">该会话暂无有效采样点</text>';
      updateCsvScrubVisual();
      return;
    }
    var active = [];
    for (var si = 0; si < CSV_SERIES_META.length; si++) {
      if (state.csvSeries[CSV_SERIES_META[si].key]) active.push(CSV_SERIES_META[si]);
    }
    if (!active.length) active.push(CSV_SERIES_META[0]);

    var W = 360, H = 198, padL = 21, padR = 10, padT = 27, padB = 20;
    var plotW = W - padL - padR, plotH = H - padT - padB;

    var maxP = 0, maxI = 0;
    for (var k = 0; k < points.length; k++) {
      if (points[k].power > maxP) maxP = points[k].power;
      if (points[k].ibat > maxI) maxI = points[k].ibat;
    }
    maxP = Math.max(maxP, num(kv.PEAK_W, 0));
    var axP = niceCeil(maxP * 1.06, [20, 30, 40, 60, 80, 100, 120, 140, 160, 200]);
    // SOC 固定 0~100%、单芯电压固定 2.8~5.0V、温度按 20℃ 档位、电流 0~niceCeil(峰值)
    var domains = {
      temp: tempBucketDomain(points),
      soc: { lo: 0, hi: 100 },
      vbat: { lo: 2.8, hi: 5.0 },
      current: { lo: 0, hi: niceCeil(Math.max(1000, maxI * 1.05), [2000, 4000, 6000, 8000, 10000, 12000, 14000]) }
    };

    var t0 = points[0].ts, t1 = points[points.length - 1].ts;
    var useTs = points.length > 1 && t1 > t0 && t0 > 0;
    var px = [], ysArr = {};
    for (var aj = 0; aj < active.length; aj++) ysArr[active[aj].key] = [];
    for (var p2 = 0; p2 < points.length; p2++) {
      var pt = points[p2];
      var rx = points.length === 1 ? 0.5 : (useTs ? ((pt.ts - t0) / (t1 - t0)) : (p2 / (points.length - 1)));
      rx = Math.max(0, Math.min(1, rx));
      var x = padL + rx * plotW;
      px.push(x);
      for (var aj2 = 0; aj2 < active.length; aj2++) {
        var mm = active[aj2], val, ry;
        if (mm.key === "power") { val = pt.power; ry = val / axP; }
        else { var d = domains[mm.key] || { lo: 0, hi: 1 }; val = getSeriesVal(pt, mm.key); ry = (val - d.lo) / (d.hi - d.lo || 1); }
        ry = Math.max(0, Math.min(1, ry));
        // 功率用整轴；其余系列在绘图区上方 92% 高度内展开（底部留 8% 缓冲）
        var yy2 = (mm.key === "power") ? (H - padB - ry * plotH) : (padT + (1 - ry) * plotH * 0.92);
        ysArr[mm.key].push(yy2);
      }
    }
    csvDetailPlot = { W: W, H: H, padL: padL, padR: padR, padT: padT, padB: padB, active: active, px: px, ys: ysArr, rect: null };

    var html = [];
    for (var g2 = 0; g2 <= 4; g2++) {
      var gy = padT + (g2 / 4) * plotH;
      html.push('<line x1="' + padL + '" y1="' + gy.toFixed(1) + '" x2="' + (W - padR) + '" y2="' + gy.toFixed(1) + '" stroke="var(--coui-divider)" stroke-width="1"/>');
    }
    if (state.csvSeries.power) {
      for (var gl = 0; gl <= 4; gl++) {
        var lv = axP * (4 - gl) / 4;
        html.push('<text x="' + (padL - 4) + '" y="' + (padT + (gl / 4) * plotH + 3).toFixed(1) + '" text-anchor="end" fill="var(--coui-text-muted)" font-size="9">' + Math.round(lv) + '</text>');
      }
      html.push('<text x="2" y="9" text-anchor="start" fill="var(--coui-text-muted)" font-size="9" font-weight="600">功率 W</text>');
    }

    // 后端已按极值+事件保真降采样（<=160 点），前端直接全量绘制
    for (var ci = 0; ci < active.length; ci++) {
      var m2 = active[ci];
      var buf = [];
      for (var ii = 0; ii < points.length; ii++) {
        buf.push(px[ii].toFixed(1) + "," + ysArr[m2.key][ii].toFixed(1));
      }
      html.push('<polyline fill="none" stroke="' + m2.color + '" stroke-width="' + (m2.key === "power" ? 1.6 : 1.1) + '" stroke-linejoin="round" stroke-linecap="round" points="' + buf.join(" ") + '"/>');
    }

    // 各系列最高/最低点标注（带简易碰撞检测顺移，避免文字重叠）
    var placed = [];
    for (var ti = 0; ti < active.length; ti++) {
      var mm2 = active[ti];
      var hiIdx = -1, loIdx = -1, hiV = -Infinity, loV = Infinity;
      for (var qi = 0; qi < points.length; qi++) {
        var qv = getSeriesVal(points[qi], mm2.key);
        if (qv > hiV) { hiV = qv; hiIdx = qi; }
        if (qv < loV) { loV = qv; loIdx = qi; }
      }
      var tagAt = function (idx2, isMax) {
        if (idx2 < 0 || ysArr[mm2.key][idx2] === undefined) return;
        var yy = ysArr[mm2.key][idx2];
        var v = getSeriesVal(points[idx2], mm2.key);
        var txt = mm2.key === "power" ? v.toFixed(1) + "W"
          : mm2.key === "current" ? Math.round(v) + "mA"
          : mm2.key === "temp" ? v.toFixed(1) + "℃"
          : mm2.key === "soc" ? Math.round(v) + "%"
          : v.toFixed(3) + "V";
        html.push('<circle cx="' + px[idx2].toFixed(1) + '" cy="' + yy.toFixed(1) + '" r="2.4" fill="' + mm2.color + '"/>');
        var tx = Math.max(padL + 20, Math.min(W - padR - 18, px[idx2]));
        var topL = padT + 4, botL = H - padB + 2;
        var ty = isMax ? (yy - 5) : (yy + 9);
        for (var attempt = 0; attempt < 4; attempt++) {
          var clash = false;
          for (var qq = 0; qq < placed.length; qq++) {
            if (Math.abs(placed[qq].y - ty) < 8 && Math.abs(placed[qq].x - tx) < 46) { clash = true; break; }
          }
          if (!clash) break;
          ty += isMax ? -9 : 9;
        }
        if (ty > botL) ty = yy - 5;
        if (ty < topL) ty = yy + 9;
        ty = Math.max(topL, Math.min(botL, ty));
        placed.push({ x: tx, y: ty });
        html.push('<text x="' + tx.toFixed(1) + '" y="' + ty.toFixed(1) + '" text-anchor="middle" fill="' + mm2.color + '" font-size="8" font-weight="700">' + txt + '</text>');
      };
      tagAt(hiIdx, true);
      if (loIdx !== hiIdx) tagAt(loIdx, false);
    }

    var xShort = (t1 - t0) < 120;
    var fmtX = function (ts) { var s = fmtClock(ts, false); return xShort ? s : s.slice(0, 5); };
    html.push('<text x="' + padL + '" y="' + (H - 5) + '" text-anchor="start" fill="var(--coui-text-muted)" font-size="9.5">' + fmtX(t0) + '</text>');
    if (points.length > 2) {
      var midTs = useTs ? (t0 + (t1 - t0) * 0.5) : points[Math.floor(points.length / 2)].ts;
      html.push('<text x="' + (padL + plotW / 2).toFixed(1) + '" y="' + (H - 5) + '" text-anchor="middle" fill="var(--coui-text-muted)" font-size="9.5">' + fmtX(midTs) + '</text>');
    }
    html.push('<text x="' + (W - padR) + '" y="' + (H - 5) + '" text-anchor="end" fill="var(--coui-text-muted)" font-size="9.5">' + fmtX(t1) + '</text>');

    if ($("csvAxisNote")) {
      var parts = [];
      if (state.csvSeries.power) parts.push("左轴 功率(包) 0–" + axP + "W");
      if (state.csvSeries.current) parts.push("电流 0–" + Math.round(domains.current.hi) + "mA");
      if (state.csvSeries.temp) parts.push("温度 " + domains.temp.lo + "–" + domains.temp.hi + "℃ 档");
      if (state.csvSeries.soc) parts.push("SOC 0–100%");
      if (state.csvSeries.vbat) parts.push("电压 2.8–5.0V(单芯)");
      $("csvAxisNote").textContent = "显示口径：" + parts.join("　·　");
    }

    svg.innerHTML = html.join("");
    buildScrubOverlay(svg);
  }

  function updateCsvScrubVisual() {
    var els = csvScrubEls;
    if (!els) { renderCsvDetailReadout(); return; }
    var plot = csvDetailPlot;
    var idx = state.csvScrubIdx;
    if (!plot || idx === null || idx < 0 || idx >= plot.px.length) {
      els.line.style.display = "none";
      for (var dk in els.dots) if (els.dots.hasOwnProperty(dk)) els.dots[dk].style.display = "none";
      renderCsvDetailReadout();
      return;
    }
    var xv = plot.px[idx];
    els.line.setAttribute("x1", xv.toFixed(1));
    els.line.setAttribute("x2", xv.toFixed(1));
    els.line.setAttribute("y1", plot.padT);
    els.line.setAttribute("y2", plot.H - plot.padB);
    els.line.style.display = "";
    var act = {};
    for (var i = 0; i < plot.active.length; i++) act[plot.active[i].key] = 1;
    for (var k2 in els.dots) {
      if (!els.dots.hasOwnProperty(k2)) continue;
      if (act[k2] && plot.ys[k2] && plot.ys[k2][idx] !== undefined) {
        els.dots[k2].setAttribute("cx", xv.toFixed(1));
        els.dots[k2].setAttribute("cy", plot.ys[k2][idx].toFixed(1));
        els.dots[k2].style.display = "";
      } else {
        els.dots[k2].style.display = "none";
      }
    }
    renderCsvDetailReadout();
  }

  function friendlyNote(note) {
    var raw = String(note || "").trim();
    if (!raw) return "";
    var out = [];
    if (NOTE_EVENT_MAP[raw]) {
      return NOTE_EVENT_MAP[raw];
    }
    for (var k in NOTE_EVENT_MAP) {
      if (NOTE_EVENT_MAP.hasOwnProperty(k) && raw.indexOf(k) === 0 && (raw.length === k.length || /[\s:(]/.test(raw.charAt(k.length)))) {
        out.push(NOTE_EVENT_MAP[k]);
        break;
      }
    }
    var mAdj = /adj=(-?\d+)/.exec(raw);
    var mErr = /err=(-?\d+)/.exec(raw);
    if (mAdj) out.push("每拍调整 " + (Number(mAdj[1]) > 0 ? "+" : "") + mAdj[1] + "%");
    if (mErr) out.push("电压误差 " + mErr[1] + " mV");
    if (out.length) return out.join(" · ");
    return raw;
  }

  function renderCsvDetailReadout() {
    if (!csvReadoutEls) buildReadoutDom();
    var R = csvReadoutEls;
    if (!R) return;
    var detail = state.csvDetail;
    var idx = state.csvScrubIdx;
    if (!detail || !detail.points.length || idx === null || idx < 0 || idx >= detail.points.length) {
      R.box.classList.remove("active");
      R.timeEl.textContent = "触摸图表查看详细数据";
      R.noteEl.hidden = true;
      for (var z in R.vals) if (R.vals.hasOwnProperty(z)) R.vals[z].textContent = "—";
      return;
    }
    var pt = detail.points[idx];
    R.box.classList.add("active");
    R.timeEl.textContent = fmtClock(pt.ts, false) + " · SOC " + pt.soc + "% · " + (PROTO_MAP[pt.chgtype] || (pt.chgtype || "—"));
    if (pt._nf === undefined) pt._nf = friendlyNote(pt.note);
    R.noteEl.textContent = pt._nf;
    R.noteEl.hidden = !pt._nf;
    R.vals.power.textContent = pt.power.toFixed(1);
    R.vals.ibat.textContent = pt.ibat;
    R.vals.vbat.textContent = (pt.vbat / 1000).toFixed(3);
    R.vals.temp.textContent = pt.temp.toFixed(1);
    R.vals.vbus.textContent = (pt.vbus / 1000).toFixed(2);
    R.vals.target.textContent = pt.target;
  }

  function openCsvModal() {
    var detail = state.csvDetail;
    if (!detail) {
      toast("暂无可分析的 CSV 会话");
      return;
    }
    var kv = detail.kv || {};
    var proto = PROTO_MAP[kv.PROTO] || (kv.PROTO || "—");
    var sClock = fmtClock(kv.START_TS, true);
    var eClock = fmtClock(kv.END_TS, false);
    $("csvModalKicker").textContent = "会话分析 · " + proto;
    $("csvModalTitle").textContent = (sClock !== "—" ? (sClock + " ~ " + eClock) : detail.file);
    $("csvModalSub").textContent = valOr(kv.ROWS, detail.points.length) + " 采样点 · 时长 " + fmtDuration(num(kv.DURATION_S, 0)) + " · " + detail.file;
    state.csvScrubIdx = null;
    syncSeriesChipsUi();
    renderCsvDetailKpis(kv, detail.points);
    try { renderCsvDetailChart(); } catch (e) { csvDetailPlot = null; }
    openSheetMask("csvModalBackdrop", "csvModalSheet");
  }

  function closeCsvModal() {
    csvScrubbing = false;
    scrubPending = false;
    if (csvDetailPlot) csvDetailPlot.rect = null;
    closeSheetMask("csvModalBackdrop", "csvModalSheet");
  }

  function scrubCsvAtClientX(clientX) {
    if (!csvDetailPlot || !csvDetailPlot.px || !csvDetailPlot.px.length) return;
    var svg = $("csvDetailSvg");
    if (!svg) return;
    var rect = csvDetailPlot.rect;
    if (!rect || !rect.width) { rect = dSvgRect(svg); csvDetailPlot.rect = rect; }
    if (!rect.width) return;
    var svgX = ((clientX - rect.left) / rect.width) * csvDetailPlot.W;
    var bestIdx = 0;
    var bestDist = Infinity;
    var pxs = csvDetailPlot.px;
    for (var i = 0; i < pxs.length; i++) {
      var d = Math.abs(pxs[i] - svgX);
      if (d < bestDist) {
        bestDist = d;
        bestIdx = i;
      }
    }
    if (state.csvScrubIdx !== bestIdx) {
      state.csvScrubIdx = bestIdx;
      updateCsvScrubVisual();
    }
  }

  async function loadCsvData(filename) {
    if (!filename) return false;
    if (!isValidCsvName(filename)) {
      toast("无效的记录文件名");
      return false;
    }
    var myGen = ++csvLoadGen;
    var res = await execAsync(sh("csv_read '" + filename + "'"));
    if (myGen !== csvLoadGen) return false;
    var kv = parseKV(res.out);
    if (!isCmdOk(res, kv)) {
      resetCsvUiEmpty("读取充电记录失败");
      toast(formatCmdError(res, kv, "读取充电记录失败"));
      return false;
    }

    var protoLabel = PROTO_MAP[kv.PROTO] || (kv.PROTO || "—");
    var statsHost = $("csvStats");
    if (statsHost) {
      var statsFrag = document.createDocumentFragment();
      var statItems = [
        "点数 " + (kv.ROWS || 0),
        "峰值功率 " + (kv.PEAK_W || 0) + "W",
        "峰值温度 " + (kv.PEAK_T || 0) + "°C",
        protoLabel + " · TR " + (kv.TIMER_DONE || 0)
      ];
      for (var sIdx = 0; sIdx < statItems.length; sIdx++) {
        var sp = document.createElement("span");
        sp.textContent = statItems[sIdx];
        statsFrag.appendChild(sp);
      }
      statsHost.replaceChildren(statsFrag);
    }

    var rows = String(kv._BODY || "").trim().split(/\r?\n/).filter(Boolean);
    var points = parseCsvPoints(rows, num(kv.CELL_SERIES, 0));
    state.csvDetail = { file: filename, kv: kv, points: points };
    state.csvPoints = points;
    renderCsvChart(points);
    if (isMaskOpen("csvModalBackdrop")) {
      openCsvModal();
    }
    return true;
  }

  function requestDeleteCsv(filename) {
    if (state.busy) return;
    if (!filename || !isValidCsvName(filename)) {
      toast("暂无可删除的 CSV 记录");
      return;
    }
    openModal("删除充电记录", "确认永久删除 " + filename + "？此操作不可撤销。", function () {
      enqueueMutation(async function () {
        setBusy(true);
        try {
          var res = await execAsync(sh("csv_delete '" + filename + "'"));
          var kv = parseKV(res.out);
          if (!isCmdOk(res, kv)) {
            toast(formatCmdError(res, kv, "删除记录失败"));
            return;
          }
          var curSelected = state.selectedCsv || (state.csvDetail ? state.csvDetail.file : "");
          var isCurrent = (filename === curSelected) || !!(state.csvDetail && state.csvDetail.file === filename);
          lastCsvListKey = null;
          if (isCurrent) {
            closeCsvModal();
            closeCsvSheet();
            state.selectedCsv = "";
            resetCsvUiEmpty();
            updateCsvActionButtons(false);
            setText("csvSelectValue", "—");
            setText("csvSelectSummary", "暂无充电会话记录");
            await loadDiag(true);
          } else {
            var ok = await loadDiag(false);
            if (ok) {
              var nowSel = state.selectedCsv;
              if (!nowSel) {
                closeCsvModal();
                closeCsvSheet();
              } else if (nowSel !== curSelected) {
                await loadCsvData(nowSel);
              }
            }
          }
          toast("已删除记录: " + filename);
        } finally {
          setBusy(false);
        }
      });
    }, true);
  }

  function renderCsvChart(points) {
    var svg = $("csvSvg");
    if (!svg) return;
    if (!points.length) {
      svg.setAttribute("preserveAspectRatio", "xMidYMid meet");
      svg.innerHTML = '<text x="170" y="78" text-anchor="middle" fill="var(--coui-text-muted)" font-size="12">该会话暂无有效采样点</text>';
      return;
    }
    svg.setAttribute("preserveAspectRatio", "none");
    var W = 340, H = 150, padL = 8, padR = 8, padT = 10, padB = 14;
    var pwrs = [], vbats = [], temps = [];
    var rawMaxP = 0;
    for (var i = 0; i < points.length; i++) {
      var p = points[i].power;
      if (p > rawMaxP) rawMaxP = p;
      pwrs.push(p);
      vbats.push(points[i].vbat / 1000);
      temps.push(points[i].temp);
    }
    var maxP = Math.max(10, rawMaxP * 1.1);
    var minV = 3.2, maxV = 4.65;
    var minT = 20, maxT = 60;

    function mkLine(arr, lo, hi, color) {
      var pts = [];
      for (var j = 0; j < arr.length; j++) {
        var x = padL + (arr.length === 1 ? 0.5 : j / (arr.length - 1)) * (W - padL - padR);
        var ratio = (arr[j] - lo) / (hi - lo || 1);
        ratio = Math.max(0, Math.min(1, ratio));
        var y = H - padB - ratio * (H - padT - padB);
        pts.push(x.toFixed(1) + "," + y.toFixed(1));
      }
      return '<polyline points="' + pts.join(" ") + '" fill="none" stroke="' + color + '" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>';
    }

    svg.innerHTML =
      '<line x1="' + padL + '" y1="' + (H - padB) + '" x2="' + (W - padR) + '" y2="' + (H - padB) + '" stroke="var(--coui-divider)" stroke-width="1"/>' +
      mkLine(vbats, minV, maxV, "var(--coui-green)") +
      mkLine(temps, minT, maxT, "var(--coui-amber)") +
      mkLine(pwrs, 0, maxP, "var(--coui-primary)");
  }

  var TAB_NAMES = ["overview", "tuning", "diag"];
  var TAB_IDS = ["tab-overview", "tab-tuning", "tab-diag"];
  var curIdx = 0;

  function applyTab(i) {
    i = Math.max(0, Math.min(TAB_NAMES.length - 1, i));
    curIdx = i;
    var tab = TAB_NAMES[i];
    for (var k = 0; k < TAB_IDS.length; k++) {
      var panel = $(TAB_IDS[k]);
      if (!panel) continue;
      var on = k === i;
      if (!on) blurIfInside(panel);
      panel.classList.toggle("active", on);
      if (on) { panel.removeAttribute("aria-hidden"); panel.removeAttribute("inert"); }
      else { panel.setAttribute("aria-hidden", "true"); panel.setAttribute("inert", ""); }
    }
    var navs = document.querySelectorAll(".dock-item");
    for (var j = 0; j < navs.length; j++) {
      var active = Number(navs[j].getAttribute("data-tab")) === i;
      navs[j].classList.toggle("active", active);
      navs[j].setAttribute("aria-selected", active ? "true" : "false");
    }
    state.tab = tab;
    if (tab === "overview") {
      if (!state.csvLoaded) {
        triggerLoadDiag(true);
      }
    } else if (tab === "diag") {
      setTimeout(function () {
        if (state.tab !== "diag") return;
        if (state.csvLoaded) {
          loadNodes();
          loadLogs();
        } else {
          triggerLoadDiag(true);
        }
      }, 120);
    }
  }

  /* OPCamera Pro 同款悬浮底栏：点击整条 dock 回弹 + 按住拖移切换 + 原地淡入淡出 */
  function initDockScrub() {
    var dock = $("couiDock");
    if (!dock) return;
    var activePointer = null;
    var startX = 0;
    var isDragging = false;
    var lastPointerTs = 0;

    function getMetrics(clientX) {
      var rect = dock.getBoundingClientRect();
      var pad = 5;
      var innerW = Math.max(1, rect.width - pad * 2);
      var slotW = innerW / 3;
      var relX = clientX - rect.left - pad;
      var clampedX = Math.max(0, Math.min(innerW - 1, relX));
      var targetIdx = Math.min(2, Math.floor(clampedX / slotW));
      return { targetIdx: targetIdx, rect: rect };
    }

    function updateFromClientX(clientX) {
      var m = getMetrics(clientX);
      if (m.targetIdx !== curIdx) {
        applyTab(m.targetIdx);
      }
    }

    function resetPointer() {
      activePointer = null;
      isDragging = false;
      dock.classList.remove("scrubbing");
      dock.classList.remove("is-pressed");
    }

    dock.addEventListener("pointerdown", function (e) {
      if (activePointer !== null) return;
      if (e.button !== 0 && e.pointerType === "mouse") return;
      activePointer = e.pointerId;
      startX = e.clientX;
      isDragging = false;
      dock.classList.add("is-pressed");
      try { dock.setPointerCapture(e.pointerId); } catch (_err) {}
    });

    dock.addEventListener("pointermove", function (e) {
      if (e.pointerId !== activePointer) return;
      if (!isDragging) {
        if (Math.abs(e.clientX - startX) < 6) return;
        isDragging = true;
        dock.classList.add("scrubbing");
      }
      updateFromClientX(e.clientX);
    });

    dock.addEventListener("pointerup", function (e) {
      if (e.pointerId !== activePointer) return;
      lastPointerTs = Date.now();
      if (isDragging) {
        updateFromClientX(e.clientX);
        resetPointer();
      } else {
        var m = getMetrics(e.clientX);
        var insideY = e.clientY >= m.rect.top - 16 && e.clientY <= m.rect.bottom + 16;
        resetPointer();
        if (insideY) applyTab(m.targetIdx);
      }
    });

    dock.addEventListener("pointercancel", function () {
      if (activePointer === null) return;
      resetPointer();
    });
    dock.addEventListener("lostpointercapture", function () {
      if (activePointer === null) return;
      resetPointer();
    });

    var items = document.querySelectorAll(".dock-item");
    for (var i = 0; i < items.length; i++) {
      items[i].addEventListener("click", function () {
        if (Date.now() - lastPointerTs < 350) return;
        applyTab(Number(this.getAttribute("data-tab")));
      });
    }
  }

  function tryFullscreen() {
    try {
      if (document.fullscreenElement) return;
      var el = document.documentElement;
      if (!el.requestFullscreen) return;
      var pr = el.requestFullscreen({ navigationUI: "hide" });
      if (pr && pr.catch) pr.catch(function () {});
    } catch (e) {}
  }

  function initTheme() {
    var root = document.documentElement;
    var mq = window.matchMedia ? window.matchMedia("(prefers-color-scheme: dark)") : null;
    try {
      var saved = window.localStorage && window.localStorage.getItem("cvchg_theme");
      if (saved === "light" || saved === "dark") {
        root.setAttribute("data-theme", saved);
      }
    } catch (e) {}

    function isCurrentlyDark() {
      var attr = root.getAttribute("data-theme");
      if (attr === "dark") return true;
      if (attr === "light") return false;
      return !!(mq && mq.matches);
    }

    // 点一次直接按当前视觉明暗反转，并临时禁用过渡保证所有按钮与卡片同帧换色
    onEl("themeBtn", "click", function () {
      var next = isCurrentlyDark() ? "light" : "dark";
      root.classList.add("theme-switching");
      root.setAttribute("data-theme", next);
      void root.offsetHeight;
      requestAnimationFrame(function () {
        requestAnimationFrame(function () {
          root.classList.remove("theme-switching");
        });
      });
      try { window.localStorage && window.localStorage.setItem("cvchg_theme", next); } catch (e) {}
    });
  }

  function bindEvents() {
    // Tab 2 表单输入级事件委托：实时与 formBaseline 比对更新 dirty 状态
    (function bindDirtyDelegation() {
      var panel = $("tab-tuning");
      if (!panel) return;
      function syncDirty() { setDirty(isFormDirty()); }
      panel.addEventListener("input", syncDirty, true);
      panel.addEventListener("change", syncDirty, true);
    })();

    onEl("refreshBtn", "click", async function () {
      if (state.busy || refreshing) return;
      refreshing = true;
      try {
        var includeChart = state.tab === "overview" || state.tab === "diag";
        await Promise.all([
          loadStatus(true),
          loadDiag(includeChart, true)
        ]);
        toast("已刷新");
      } finally {
        refreshing = false;
      }
    });

    // Tab 1 开关统一改为“待保存草稿”模式：切换即标记 dirty，随右上角“应用”保存
    function togglePendingSwitch(switchId) {
      if (!state.status) return;
      setSwitch(switchId, !isSwitchOn(switchId));
      setDirty(isFormDirty());
    }

    function handleProtoSwitchClick(switchId) {
      if (!state.status) return;
      var el = $(switchId);
      if (el && el.disabled) return;
      var nextOn = !isSwitchOn(switchId);
      if (!nextOn) {
        var uAfter = switchId === "ufcsSwitch" ? false : isSwitchOn("ufcsSwitch");
        var vAfter = switchId === "voocSwitch" ? false : isSwitchOn("voocSwitch");
        var pAfter = switchId === "ppsSwitch" ? false : isSwitchOn("ppsSwitch");
        if (!uAfter && !vAfter && !pAfter) {
          toast("至少保留一种快充协议，不能同时关闭 UFCS / VOOC / PPS");
          return;
        }
      }
      function syncSvoocCvWithVooc(voocNextOn) {
        if (!state.status) return;
        var svBtn = $("svoocCvSwitch");
        if (!svBtn) return;
        if (!voocNextOn) {
          if (isSwitchOn("svoocCvSwitch")) {
            setSwitch("svoocCvSwitch", false);
            toast("已同步关闭待保存的 SVOOC 充电加速");
          }
          svBtn.disabled = true;
        } else {
          svBtn.disabled = !canUseSvoocAccel(state.status);
        }
      }
      if (!nextOn && switchId === "voocSwitch") {
        var pol = getPolicy(state.status);
        if (pol.ufcsLtSvooc) {
          openModal(
            "低 UFCS 机型禁用 SVOOC 提示",
            "当前机型原厂私有 UFCS 上限约 " + pol.ufcsMaxW + "W（" + pol.capMax + "mA），明显低于 SVOOC 的 " + pol.svoocMaxW + "W。禁用 SVOOC 后使用原厂充电器会大幅降速；建议保持 SVOOC 开启或改用第三方 PPS。确定仍要禁用 SVOOC 吗？",
            function () {
              syncSvoocCvWithVooc(false);
              togglePendingSwitch("voocSwitch");
            },
            false
          );
          return;
        }
        syncSvoocCvWithVooc(false);
      } else if (nextOn && switchId === "voocSwitch") {
        syncSvoocCvWithVooc(true);
      }
      togglePendingSwitch(switchId);
    }

    onEl("ufcsSwitch", "click", function () { handleProtoSwitchClick("ufcsSwitch"); });
    onEl("voocSwitch", "click", function () { handleProtoSwitchClick("voocSwitch"); });
    onEl("ppsSwitch", "click", function () { handleProtoSwitchClick("ppsSwitch"); });
    onEl("svoocCvSwitch", "click", function () {
      var el = $("svoocCvSwitch");
      if (!state.status || (el && el.disabled) || !canUseSvoocAccel(state.status)) return;
      if (!isSwitchOn("voocSwitch")) {
        toast("启用 SVOOC 充电加速前，需先保持 SVOOC 协议开启");
        return;
      }
      togglePendingSwitch("svoocCvSwitch");
    });
    onEl("timerResetSwitch", "click", function () { togglePendingSwitch("timerResetSwitch"); });
    onEl("shellInjectSwitch", "click", function () {
      if (!state.status || state.status.CAPS_SHELL_INJECT === "0" || state.status.SHELL_INJECT_NODE_OK === "0") return;
      togglePendingSwitch("shellInjectSwitch");
    });
    onEl("bypassBuckSwitch", "click", function () {
      if (!state.status || state.status.CAPS_PLC_BUCK === "0" || state.status.PLC_FORCE_BUCK_NODE_OK === "0") return;
      togglePendingSwitch("bypassBuckSwitch");
    });
    onEl("cellSeriesGroup", "click", function (e) {
      if (!state.status) return;
      var btn = e.target && e.target.closest ? e.target.closest(".chip-btn[data-cell-series]") : null;
      if (!btn) return;
      var v = num(btn.getAttribute("data-cell-series"), 0);
      setSelectedCellSeries(v);
      setDirty(isFormDirty());
    });
    onEl("ladderSwitch", "click", function () {
      if (!state.status || state.status.HOOK_LOADED !== "1") return;
      var pol = getPolicy(state.status);
      var curOn = isSwitchOn("ladderSwitch");
      var curPpsSp = num($("inPpsSetpoint") ? $("inPpsSetpoint").value : "", num(state.status.CFG_PPS_SETPOINT, pol.fvDefault - 10));
      if (curOn && curPpsSp > pol.ppsValMax) {
        setSwitch("ladderSwitch", false);
        if (state.hvUnlocked && $("inPpsSetpoint")) {
          $("inPpsSetpoint").value = String(pol.ppsClamp);
          toast("已同步将待保存的 PPS_SETPOINT 降至 " + pol.ppsClamp + "mV，点击应用生效");
        } else {
          toast("关闭阶梯钩子时请同时解锁并将 PPS_SETPOINT 降至 ≤" + pol.ppsValMax + "mV 后点击应用");
        }
        setDirty(isFormDirty());
        return;
      }
      togglePendingSwitch("ladderSwitch");
    });
    onEl("fullHookSwitch", "click", function () {
      if (!state.status || state.status.HOOK_LOADED !== "1") return;
      togglePendingSwitch("fullHookSwitch");
    });

    onEl("ladderResetBtn", "click", function () {
      if (state.busy) return;
      enqueueMutation(async function () {
        setBusy(true);
        mutationGen++;
        try {
          var res = await execAsync(sh("set_hook reset 1"));
          var kv = parseKV(res.out);
          if (!isCmdOk(res, kv)) {
            toast(formatCmdError(res, kv, "重置阶梯钩子失败"));
            await loadStatus(true);
            return;
          }
          toast("已清除停止改写标记，重插充电器后生效");
          await loadStatus(true);
        } finally { setBusy(false); }
      });
    });

    // Tab 1 服务与安全运维按钮
    onEl("restartSvcBtn", "click", function () {
      if (state.busy) return;
      openModal("重启控制服务", "将停止当前控制器并清理全部强控节点与内核钩子后重新拉起后台守护进程（cvchg service，已启动系统将立即重连监听）。是否继续？", function () {
        enqueueMutation(async function () {
          setBusy(true);
          mutationGen++;
          try {
            var res = await execAsync(sh("restart_service"));
            var kv = parseKV(res.out);
            if (!isCmdOk(res, kv)) {
              toast(formatCmdError(res, kv, "重启控制服务失败"));
              return;
            }
            toast("服务已重启，正在重新接入监听");
            setTimeout(function () { loadStatus(true); }, 1500);
          } finally { setBusy(false); }
        });
      });
    });

    onEl("stopClearBtn", "click", function () {
      if (state.busy) return;
      openModal("停用并释放节点", "将停止所有后台服务、清零全部强控 votable 节点与内核钩子并恢复 mmi=1，立即退回原厂充电策略（不卸载模块）。", function () {
        enqueueMutation(async function () {
          setBusy(true);
          mutationGen++;
          try {
            var res = await execAsync(sh("stop_and_clear"));
            var kv = parseKV(res.out);
            if (!isCmdOk(res, kv)) {
              toast(formatCmdError(res, kv, "停用模块接管失败"));
              await loadStatus(true);
              return;
            }
            toast("已停用模块接管并释放全部强控节点");
            await loadStatus(true);
          } finally { setBusy(false); }
        });
      }, true);
    });

    onEl("clearNodesBtn", "click", function () {
      if (state.busy) return;
      if (state.status && num(state.status.ZW_PID, 0) > 0) {
        toast("充电中请先停止接管");
        return;
      }
      openModal("仅清强控节点 / MMI", "会清空 FV_MAX/CHG_DISABLE 等强制写入节点并释放控制（仅在非充电接管期可用），确定继续？", function () {
        enqueueMutation(async function () {
          setBusy(true);
          mutationGen++;
          try {
            var res = await execAsync(sh("clear_forces"));
            var kv = parseKV(res.out);
            toast(isCmdOk(res, kv) ? "已清空强控节点" : formatCmdError(res, kv, "清理失败"));
          } finally {
            setBusy(false);
            await loadStatus(true);
          }
        });
      });
    });

    onEl("resetConfBtn", "click", function () {
      if (state.busy) return;
      openModal("恢复默认配置", "将把 cvchg.conf 重置为默认参数（智能温控 45.0°C + UFCS/VOOC/PPS 全开）。确认重置？", function () {
        enqueueMutation(async function () {
          setBusy(true);
          mutationGen++;
          try {
            var res = await execAsync(sh("reset_conf"));
            var kv = parseKV(res.out);
            if (!isCmdOk(res, kv)) {
              toast(formatCmdError(res, kv, "恢复默认配置失败"));
              await loadStatus(true);
              return;
            }
            lastTuningCfgKey = null;
            setDirty(false);
            if (kv.DEFERRED_HIGH_TEMP === "1") {
              toast("已恢复默认配置；当前处于高温退回原厂状态，降温恢复后自动生效");
            } else if (kv.REPLUG_REQUIRED === "1") {
              toast("已恢复默认配置，请物理重新拔插充电器使其生效");
            } else {
              toast("已恢复默认配置");
            }
            await loadStatus(true);
          } finally { setBusy(false); }
        });
      }, true);
    });

    onEl("inWarnZone", "input", function () {
      var w = Number(String(this.value || "").trim());
      if (isFinite(w) && w >= 4200 && w <= 4580) {
        syncFsRecoverMax(Math.round(w));
      }
    });

    onEl("discardBtn", "click", function () {
      restoreAllFieldsFromBaseline();
      setDirty(false);
      loadStatus(true);
      toast("已撤销未保存修改");
    });

    // Tab 2 增量保存：先做完整前端范围与跨键预校验，再仅提交相对 formBaseline 变更的键
    onEl("saveConfBtn", "click", function () {
      if (!state.status || state.busy) return;
      var base = state.formBaseline || {};
      var vals = {};
      var pairs = [];

      for (var sIdx = 0; sIdx < FORM_FIELDS.length; sIdx++) {
        var f = FORM_FIELDS[sIdx];
        var key = f[0], inputId = f[1], label = f[2], scale = f[3], defVal = f[4], isHv = f[5];
        if (isHv && !state.hvUnlocked) {
          vals[key] = base[key] !== undefined ? base[key] : defVal;
          continue;
        }
        var val = readNumInput(inputId, label, scale);
        if (val === null) return;
        vals[key] = val;
        if (base[key] === undefined || val !== base[key]) {
          pairs.push(key + "=" + val);
        }
      }

      for (var wIdx = 0; wIdx < SWITCH_FIELDS.length; wIdx++) {
        var sf = SWITCH_FIELDS[wIdx];
        var sKey = sf[0], swId = sf[1], sDef = sf[2];
        var sVal = isSwitchOn(swId) ? 1 : 0;
        vals[sKey] = sVal;
        var baseSw = base[sKey] !== undefined ? base[sKey] : sDef;
        if (sVal !== baseSw) {
          pairs.push(sKey + "=" + sVal);
        }
      }

      var csCur = getSelectedCellSeries();
      vals.CELL_SERIES = csCur;
      var csBase = base.CELL_SERIES !== undefined ? base.CELL_SERIES : 0;
      if (csCur !== csBase) {
        pairs.push("CELL_SERIES=" + csCur);
      }

      if (vals.UFCS_ENABLE === 0 && vals.VOOC_ENABLE === 0 && vals.PPS_ENABLE === 0) {
        toast("至少保留一种快充协议，不能同时关闭 UFCS / VOOC / PPS");
        return;
      }

      var pol = getPolicy(state.status);
      // 完整跨键预校验（与 src/rust/config.rs Config::validate_for 一致）
      if (vals.ENGAGE_RESUME_TEMP >= vals.ENGAGE_MAX_TEMP) {
        toast("恢复阈值 RESUME_TEMP 必须小于退回阈值 MAX_TEMP");
        return;
      }
      if (vals.ENGAGE_MAX_TEMP > pol.engageMaxTemp) {
        toast("退回阈值 MAX_TEMP 不能大于当前机型上限 " + (pol.engageMaxTemp / 10).toFixed(1) + "°C");
        return;
      }
      if (vals.WARN_ZONE >= vals.STOP_ZONE) {
        toast("慢升区 WARN_ZONE (" + vals.WARN_ZONE + "mV) 必须小于停升区 STOP_ZONE (" + vals.STOP_ZONE + "mV)");
        return;
      }
      if (vals.STOP_ZONE >= vals.SETPOINT) {
        toast("停升区 STOP_ZONE (" + vals.STOP_ZONE + "mV) 必须小于目标 SETPOINT (" + vals.SETPOINT + "mV)");
        return;
      }
      if (vals.SETPOINT >= vals.HARD_RED) {
        toast("目标 SETPOINT (" + vals.SETPOINT + "mV) 必须小于硬红线 HARD_RED (" + vals.HARD_RED + "mV)");
        return;
      }
      if (vals.HARD_RED >= vals.FAILSAFE) {
        toast("硬红线 HARD_RED (" + vals.HARD_RED + "mV) 必须小于锁存线 FAILSAFE (" + vals.FAILSAFE + "mV)");
        return;
      }
      if (vals.VOLT_MAX < vals.SETPOINT) {
        toast("急降阈值 VOLT_MAX (" + vals.VOLT_MAX + "mV) 不能小于目标 SETPOINT (" + vals.SETPOINT + "mV)");
        return;
      }
      if (vals.FV_TARGET < vals.SETPOINT) {
        toast("FV 节点上限 FV_TARGET (" + vals.FV_TARGET + "mV) 不能小于目标 SETPOINT (" + vals.SETPOINT + "mV)");
        return;
      }
      if (vals.FAILSAFE_RECOVER_MV > vals.WARN_ZONE) {
        toast("解锁电压 FAILSAFE_RECOVER_MV (" + vals.FAILSAFE_RECOVER_MV + "mV) 不能大于慢升区 WARN_ZONE (" + vals.WARN_ZONE + "mV)");
        return;
      }
      if (vals.LADDER_HOOK_ENABLE === 0 && vals.PPS_SETPOINT > pol.ppsValMax) {
        toast("阶梯钩子关闭时 PPS_SETPOINT (" + vals.PPS_SETPOINT + "mV) 不能大于 " + pol.ppsValMax + "mV");
        return;
      }

      if (pairs.length === 0) {
        setDirty(false);
        toast("没有需要保存的改动");
        return;
      }

      enqueueMutation(function () { return applyConfPairs(pairs); });
    });

    // 高压区解锁开关：关锁时仅还原高压字段回 formBaseline，保留非高压未保存改动
    onEl("unlockHvSwitch", "click", function () {
      var hvBox = $("hvFields");
      if (state.hvUnlocked) {
        state.hvUnlocked = false;
        setSwitch("unlockHvSwitch", false);
        var hvInputs = hvBox ? hvBox.querySelectorAll("input") : [];
        for (var i = 0; i < hvInputs.length; i++) hvInputs[i].disabled = true;
        restoreHvFieldsFromBaseline();
        var stillDirty = isFormDirty();
        setDirty(stillDirty);
        toast(stillDirty ? "已锁定高压参数并放弃高压改动（其他未保存改动已保留）" : "已锁定高压参数，未保存的高压改动已放弃");
        return;
      }
      openModal("解锁高压保护参数", "修改 SETPOINT / PPS_SETPOINT / HARD_RED / FAILSAFE 直接影响电芯过压保护边界，建议保持默认基线。确认解锁编辑？", function () {
        state.hvUnlocked = true;
        setSwitch("unlockHvSwitch", true);
        var hvInputs = hvBox ? hvBox.querySelectorAll("input") : [];
        for (var i = 0; i < hvInputs.length; i++) hvInputs[i].disabled = false;
      }, true);
    });

    // Tab 1 CSV 选择、详情分析、导出与删除
    onEl("csvOptions", "click", function (e) {
      var delBtn = e.target && e.target.closest ? e.target.closest(".csv-opt__del") : null;
      if (delBtn) {
        e.stopPropagation();
        requestDeleteCsv(delBtn.getAttribute("data-del"));
        return;
      }
      var optBtn = e.target && e.target.closest ? e.target.closest(".csv-opt") : null;
      if (optBtn) {
        var v = optBtn.getAttribute("data-v");
        state.selectedCsv = v || "";
        markCsvSelected();
        closeCsvSheet();
        loadCsvData(v);
      }
    });
    onEl("csvSelectTrigger", "click", openCsvSheet);
    onEl("csvSelectTrigger", "keydown", function (e) {
      if (e.key === "Enter" || e.key === " ") { e.preventDefault(); openCsvSheet(); }
    });
    onEl("csvSheet", "click", function (e) {
      if (e.target === $("csvSheet")) closeCsvSheet();
    });
    onEl("csvSheetCloseBtn", "click", closeCsvSheet);

    onEl("csvFilterToggle", "click", function () {
      state.filterEmptyCsv = !state.filterEmptyCsv;
      try { window.localStorage && window.localStorage.setItem("cvchg_filter_empty_csv", state.filterEmptyCsv ? "1" : "0"); } catch (e) {}
      var prevSel = state.selectedCsv;
      lastCsvListKey = null;
      var nextSel = renderCsvSelectFromLines(state.csvRawLines);
      if (nextSel && nextSel !== prevSel) {
        loadCsvData(nextSel);
      }
    });

    onEl("pruneEmptyCsvBtn", "click", function () {
      if (state.busy) return;
      var parsed = parseCsvListEntries(state.csvRawLines);
      var emptyItems = parsed.empty;
      if (!emptyItems.length) { toast("暂无 1 行空会话"); return; }
      openModal(
        "清理 1 行空会话",
        "将永久删除 " + emptyItems.length + " 份仅含 1 行的未接管记录（正在运行的当前会话会自动保留）。确认清理？",
        function () {
          enqueueMutation(async function () {
            setBusy(true);
            try {
              var deleted = 0, skipped = 0;
              var res = await execAsync(sh("csv_prune_empty"));
              var kv = parseKV(res.out);
              if (isCmdOk(res, kv)) {
                deleted = num(kv.DELETED, 0);
                skipped = num(kv.SKIPPED, 0);
              } else if (kv && kv.CODE === "unknown_cmd") {
                for (var i = 0; i < emptyItems.length; i++) {
                  var fn = emptyItems[i].name;
                  if (!isValidCsvName(fn)) continue;
                  var r2 = await execAsync(sh("csv_delete '" + fn + "'"));
                  var k2 = parseKV(r2.out);
                  if (isCmdOk(r2, k2)) deleted++;
                  else if (k2 && k2.CODE === "csv_in_use") skipped++;
                }
              } else {
                toast(formatCmdError(res, kv, "清理空会话失败"));
                return;
              }
              lastCsvListKey = null;
              await loadDiag(true);
              if (deleted > 0) {
                toast("已清理 " + deleted + " 份空记录" + (skipped > 0 ? ("（跳过运行中 " + skipped + " 份）") : ""));
              } else if (skipped > 0) {
                toast("仅有的空记录正在使用中，已跳过");
              } else {
                toast("没有可清理的空记录");
              }
            } finally {
              setBusy(false);
            }
          });
        },
        true
      );
    });

    onEl("csvChartTrigger", "click", openCsvModal);
    onEl("csvChartTrigger", "keydown", function (e) {
      if (e.key === "Enter" || e.key === " ") {
        e.preventDefault();
        openCsvModal();
      }
    });
    onEl("csvModalClose", "click", closeCsvModal);
    onEl("csvModalDelete", "click", function () {
      var fn = state.csvDetail ? state.csvDetail.file : state.selectedCsv;
      requestDeleteCsv(fn);
    });
    onEl("deleteCsvBtn", "click", function () {
      requestDeleteCsv(state.selectedCsv);
    });
    onEl("csvModalBackdrop", "click", function (e) {
      if (e.target === $("csvModalBackdrop")) closeCsvModal();
    });

    var seriesBar = $("csvSeriesBar");
    var seriesBtns = seriesBar ? seriesBar.querySelectorAll(".series-chip") : [];
    for (var sbi = 0; sbi < seriesBtns.length; sbi++) {
      seriesBtns[sbi].addEventListener("click", function () {
        var sk = this.getAttribute("data-series");
        if (!sk) return;
        if (state.csvSeries[sk]) {
          var cnt = 0;
          for (var x = 0; x < CSV_SERIES_META.length; x++) {
            if (state.csvSeries[CSV_SERIES_META[x].key]) cnt++;
          }
          if (cnt <= 1) {
            toast("至少保留 1 条曲线");
            return;
          }
        }
        state.csvSeries[sk] = !state.csvSeries[sk];
        syncSeriesChipsUi();
        try { renderCsvDetailChart(); } catch (e2) { csvDetailPlot = null; }
        updateCsvScrubVisual();
      });
    }

    var dSvg = $("csvDetailSvg");
    function flushScrub() { scrubPending = false; scrubCsvAtClientX(scrubX); }
    if (dSvg) {
      dSvg.addEventListener("pointerdown", function (e) {
        csvScrubbing = true;
        if (csvDetailPlot) csvDetailPlot.rect = dSvgRect(dSvg);
        try { dSvg.setPointerCapture(e.pointerId); } catch (_err) {}
        scrubX = e.clientX;
        scrubPending = false;
        scrubCsvAtClientX(scrubX);
      });
      dSvg.addEventListener("pointermove", function (e) {
        if (!csvScrubbing) return;
        scrubX = e.clientX;
        if (scrubPending) return;
        scrubPending = true;
        requestAnimationFrame(flushScrub);
      });
      dSvg.addEventListener("pointerup", function () {
        csvScrubbing = false;
        if (scrubPending) flushScrub();
      });
      dSvg.addEventListener("pointercancel", function () { csvScrubbing = false; scrubPending = false; });
    }
    onEl("csvDetailReadout", "click", function () {
      if (state.csvScrubIdx !== null) {
        state.csvScrubIdx = null;
        updateCsvScrubVisual();
      }
    });

    document.addEventListener("keydown", function (e) {
      if (e.key === "Escape") {
        // 按 z-index 从顶到底依次关闭已打开弹层
        for (var i = 0; i < SHEET_LAYERS.length; i++) {
          if (isMaskOpen(SHEET_LAYERS[i].mask)) {
            SHEET_LAYERS[i].close();
            return;
          }
        }
      }
    });

    onEl("exportCsvBtn", "click", async function () {
      if (state.busy) return;
      var bn = state.selectedCsv;
      if (!bn) { toast("暂无可导出的 CSV"); return; }
      if (!isValidCsvName(bn)) { toast("无效的记录文件名"); return; }
      setBusy(true);
      try {
        var res = await execAsync(sh("export csv '" + bn + "'"));
        var kv = parseKV(res.out);
        toast(isCmdOk(res, kv) ? ("已导出: " + kv.PATH) : formatCmdError(res, kv, "导出失败"));
      } finally { setBusy(false); }
    });

    // Tab 3 诊断与日志事件（含硬件侦察 recon 与日志二级弹窗）
    onEl("reloadNodesBtn", "click", async function () {
      if (await loadNodes()) toast("节点已刷新");
    });

    onEl("exportBundleBtn", "click", function () {
      if (state.busy) return;
      openModal(
        "导出脱敏诊断包",
        "将打包硬件侦察、节点状态、当前配置、运行日志、最近 3 份有效充电曲线及充电驱动内核日志片段至 /sdcard/Download/cvchg/，不含个人隐私信息。",
        function () {
          if (state.busy) return;
          setBusy(true);
          var extra = (state.selectedCsv && isValidCsvName(state.selectedCsv))
            ? (" '" + state.selectedCsv + "'")
            : "";
          execAsync(sh("export bundle" + extra)).then(function (res) {
            var kv = parseKV(res.out);
            if (isCmdOk(res, kv) && kv.PATH) {
              var kb = Math.max(1, Math.round((Number(kv.BYTES || 0)) / 1024));
              var files = kv.FILES || "?";
              toast("已导出诊断包 (" + files + " 项 / " + kb + " KB): " + kv.PATH);
            } else {
              toast(formatCmdError(res, kv, "导出诊断包失败"));
            }
          }).finally(function () {
            setBusy(false);
          });
        },
        false
      );
    });

    onEl("openReconBtn", "click", openReconSheet);
    onEl("reconCloseBtn", "click", closeReconSheet);
    onEl("reconBackdrop", "click", function (e) {
      if (e.target === $("reconBackdrop")) closeReconSheet();
    });
    onEl("reloadReconBtn", "click", async function () {
      if (state.busy || reconLoading) return;
      setBusy(true);
      try {
        if (await loadRecon(true, false)) toast("硬件侦察已更新");
      } finally { setBusy(false); }
    });
    onEl("copyReconBtn", "click", async function () {
      if (!state.reconText) { toast("暂无可复制的报告"); return; }
      try {
        if (navigator.clipboard && navigator.clipboard.writeText) {
          await navigator.clipboard.writeText(state.reconText);
          toast("已复制脱敏侦察报告");
          return;
        }
      } catch (e) {}
      try {
        var ta = document.createElement("textarea");
        ta.value = state.reconText;
        ta.style.position = "fixed";
        ta.style.opacity = "0";
        document.body.appendChild(ta);
        ta.select();
        document.execCommand("copy");
        document.body.removeChild(ta);
        toast("已复制脱敏侦察报告");
      } catch (e2) {
        toast("复制失败，请长按文本选取");
      }
    });

    onEl("openLogBtn", "click", openLogSheet);
    onEl("logCloseBtn", "click", closeLogSheet);
    onEl("logBackdrop", "click", function (e) {
      if (e.target === $("logBackdrop")) closeLogSheet();
    });

    onEl("reloadLogBtn", "click", async function () {
      if (await loadLogs()) toast("日志已刷新");
    });

    onEl("exportLogBtn", "click", async function () {
      if (state.busy) return;
      setBusy(true);
      try {
        var res2 = await execAsync(sh("export log"));
        var kv2 = parseKV(res2.out);
        toast(isCmdOk(res2, kv2) ? ("已导出: " + kv2.PATH) : formatCmdError(res2, kv2, "导出失败"));
      } finally { setBusy(false); }
    });

    var logFilters = $("logFilters");
    var fBtns = logFilters ? logFilters.querySelectorAll(".chip-btn") : [];
    for (var fi = 0; fi < fBtns.length; fi++) {
      fBtns[fi].addEventListener("click", function () {
        for (var x = 0; x < fBtns.length; x++) fBtns[x].classList.remove("active");
        this.classList.add("active");
        state.logFilter = this.getAttribute("data-filter");
        renderLogs();
      });
    }

    // 确认弹窗事件（仅由 confirm 处理器调用一次 closeModal）
    onEl("modalCancel", "click", closeModal);
    onEl("modalBackdrop", "click", function (e) {
      if (e.target === $("modalBackdrop")) closeModal();
    });
    onEl("modalConfirm", "click", function () {
      var cb = modalCallback;
      closeModal();
      if (cb) {
        try { cb(); } catch (e) { console.error(e); }
      }
    });

    // COUI 底部弹窗下拉手势关闭
    bindSheetDragDismiss("modalDragZone", "modalSheet", "modalBackdrop", closeModal);
    bindSheetDragDismiss("csvSheetDragZone", "csvSheetPanel", "csvSheet", closeCsvSheet);
    bindSheetDragDismiss("csvModalDragZone", "csvModalSheet", "csvModalBackdrop", closeCsvModal);
    bindSheetDragDismiss("reconDragZone", "reconSheet", "reconBackdrop", closeReconSheet);
    bindSheetDragDismiss("logDragZone", "logSheet", "logBackdrop", closeLogSheet);
  }

  document.addEventListener("pointerdown", function once() {
    document.removeEventListener("pointerdown", once);
    tryFullscreen();
  }, { passive: true });

  initTheme();
  initDockScrub();
  bindEvents();
  loadStatus(true).catch(function () {});
  document.addEventListener("visibilitychange", function () {
    if (!document.hidden && !state.busy && !csvScrubbing) {
      loadStatus(false);
      if ((state.tab === "overview" || state.tab === "diag") && !isMaskOpen("csvModalBackdrop")) {
        triggerLoadDiag(true, true);
      }
    }
  });
  setInterval(function () {
    if (!document.hidden) loadStatus(false);
  }, POLL_MS);
})();
