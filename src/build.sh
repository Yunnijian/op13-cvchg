#!/usr/bin/env bash
# ============================================================================
# build.sh —— 编译 cvchg.ko（单机或多 KMI）与 Rust 静态主控 bin/cvchg、校验门禁并可选打包
#
#   用法：
#     ./src/build.sh                   # 编译 cvchg.ko 并同步到 产物/cvchg/bin/cvchg.ko (0644)
#     ./src/build.sh --rust            # 跑 cargo test/clippy + 交叉编译静态 bin/cvchg
#     ./src/build.sh --all             # 同时编译 cvchg.ko 与静态 Rust bin/cvchg
#     ./src/build.sh --pack            # 编译 cvchg.ko（并校验 bin/cvchg）后打包 zip
#     ./src/build.sh --all --pack      # 全量编译（Rust + ko）+ 全部门禁 + 打包 zip
#     ./src/build.sh --pack-only       # 仅校验产物门禁（bin/cvchg + ko + 脚本/JS）后打包
#     ./src/build.sh mymod.c [--pack]  # 编译同目录其它内核模块 .c（输出 产物/<mod>.ko）
#
#   环境变量：
#     KT=/path/to/kernel_tree          # 编译 cvchg.ko 时必填（或通过 KB 指定上级内核树目录）
#     KB=/path/to/kernel_build_root    # 可选：未设 KT 时默认拼出 $KB/android_kernel_common_...
#     KO_OUT_NAME=6.12-android16-6-4k  # 可选：多 KMI 模式下输出至 产物/cvchg/bin/ko/<name>.ko
#     EXPECTED_TM_SIZE=0x600           # 可选：期望 this_module 节大小（6.6=0x600, 6.12=0x640, 0=仅非零）
#     EXPECTED_INIT_OFF=0x188          # 可选：期望 init_module 在 this_module 中重定位偏移
#     EXPECTED_EXIT_OFF=0x5f8          # 可选：期望 cleanup_module 在 this_module 中重定位偏移
#     EXTRA_SYMVERS=./cvchg.symvers    # 默认自动匹配 <脚本目录>/<模块名>.symvers（若存在）
#     LLVM_BIN=/usr/lib/llvm-18/bin    # 可选覆盖 LLVM 工具链目录
#     PYTHON_ELF=python3               # 可选覆盖含 pyelftools 的 python3 路径
#     RUST_TARGET=aarch64-unknown-linux-musl
#     ZIP_NAME=cvchg-v2.1.0.zip        # 可选覆盖导出 zip 文件名
# ============================================================================
set -eo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$HERE/.." && pwd)"
# 允许通过未入库的 .local/build.env 提供本机内核树与 Python 路径
if [ -f "$REPO_ROOT/.local/build.env" ]; then
    # shellcheck disable=SC1091
    . "$REPO_ROOT/.local/build.env"
fi
: "${KB:=}"
if [ -z "${KT:-}" ] && [ -n "$KB" ]; then
    KT="$KB/android_kernel_common_oneplus_sm8750-oneplus-sm8750_b_16.0.0_oneplus_13"
fi
: "${KT:=}"
: "${OUT:=$REPO_ROOT/产物}"
: "${MODPKG:=$OUT/cvchg}"
: "${RUST_TARGET:=aarch64-unknown-linux-musl}"
: "${KO_OUT_NAME:=}"
: "${EXPECTED_TM_SIZE:=0x600}"
: "${EXPECTED_INIT_OFF:=}"
: "${EXPECTED_EXIT_OFF:=}"

if [ -z "${LLVM_BIN:-}" ]; then
    if [ -d /usr/lib/llvm-18/bin ]; then
        LLVM_BIN=/usr/lib/llvm-18/bin
    else
        LLVM_BIN=""
    fi
fi

: "${PYTHON_ELF:=python3}"

DO_BUILD_KO=1
DO_BUILD_RUST=0
DO_PACK=0
SRC_FILE=""
EXPLICIT_RUST_ONLY=0

for arg in "$@"; do
    case "$arg" in
        --pack) DO_PACK=1 ;;
        --pack-only) DO_BUILD_KO=0; DO_BUILD_RUST=0; DO_PACK=1 ;;
        --rust) DO_BUILD_RUST=1; EXPLICIT_RUST_ONLY=1 ;;
        --ko) DO_BUILD_KO=1; EXPLICIT_RUST_ONLY=0 ;;
        --all) DO_BUILD_KO=1; DO_BUILD_RUST=1; EXPLICIT_RUST_ONLY=0 ;;
        -h|--help)
            sed -n '2,27p' "$0"
            exit 0
            ;;
        *.c)
            SRC_FILE="$arg"
            EXPLICIT_RUST_ONLY=0
            ;;
        *)
            echo "未知参数: $arg" >&2
            exit 2
            ;;
    esac
done

if [ "$EXPLICIT_RUST_ONLY" = "1" ] && [ -z "$SRC_FILE" ]; then
    DO_BUILD_KO=0
fi

CARGO_BIN="${CARGO_HOME:-$HOME/.cargo}/bin"
if [ -n "$LLVM_BIN" ]; then
    export PATH="$CARGO_BIN:$LLVM_BIN:$PATH:/usr/sbin:/sbin"
else
    export PATH="$CARGO_BIN:$PATH:/usr/sbin:/sbin"
fi

if [ -n "$SRC_FILE" ]; then
    if [ -f "$SRC_FILE" ]; then
        SRC_PATH="$(cd "$(dirname "$SRC_FILE")" && pwd)/$(basename "$SRC_FILE")"
    elif [ -f "$HERE/$SRC_FILE" ]; then
        SRC_PATH="$HERE/$SRC_FILE"
    elif [ -f "$HERE/$(basename "$SRC_FILE")" ]; then
        SRC_PATH="$HERE/$(basename "$SRC_FILE")"
    else
        echo "找不到源码: $SRC_FILE（已查当前路径及 $HERE）" >&2
        exit 2
    fi
else
    SRC_PATH="$HERE/cvchg.c"
fi
SRC_BASE="$(basename "$SRC_PATH")"
MODNAME="$(basename "$SRC_PATH" .c)"
BUILD="$REPO_ROOT/build/_build_$MODNAME"

verify_ko_elf() {
    local ko_path="$1"
    local exp_tm="${2:-$EXPECTED_TM_SIZE}"
    local exp_init="${3:-$EXPECTED_INIT_OFF}"
    local exp_exit="${4:-$EXPECTED_EXIT_OFF}"
    [ -f "$ko_path" ] || { echo "错误: 找不到内核模块文件: $ko_path" >&2; exit 1; }
    command -v "$PYTHON_ELF" >/dev/null 2>&1 || [ -x "$PYTHON_ELF" ] || {
        echo "错误: 找不到 Python 解释器: $PYTHON_ELF（可通过 PYTHON_ELF 指定）" >&2
        exit 1
    }
    echo "-- 校验 ELF（MODVERSIONS CRC 与 this_module ABI）: $ko_path --"
    "$PYTHON_ELF" - "$ko_path" "$exp_tm" "$exp_init" "$exp_exit" <<'PY'
import struct, sys
from elftools.elf.elffile import ELFFile

ko_path = sys.argv[1]
exp_tm = int(sys.argv[2], 0) if sys.argv[2] else 0
exp_init = int(sys.argv[3], 0) if sys.argv[3] else None
exp_exit = int(sys.argv[4], 0) if sys.argv[4] else None

with open(ko_path, 'rb') as f:
    ef = ELFFile(f)

    syms = []
    ver_sec = ef.get_section_by_name('__versions')
    if ver_sec is not None:
        d = ver_sec.data()
        if len(d) % 64 != 0:
            sys.stderr.write('错误: __versions 节长度非法 (%d B，须为 64 字节整数倍)\n' % len(d))
            sys.exit(1)
        for i in range(len(d) // 64):
            crc = struct.unpack_from('<Q', d, i * 64)[0]
            name = d[i * 64 + 8:i * 64 + 64].split(b'\0')[0].decode('utf-8', errors='replace')
            if name:
                syms.append((name, crc))

    ext_crcs = ef.get_section_by_name('__version_ext_crcs')
    ext_names = ef.get_section_by_name('__version_ext_names')
    if ext_crcs is not None and ext_names is not None:
        cd = ext_crcs.data()
        nd = [x for x in ext_names.data().split(b'\0') if x]
        for idx, nb in enumerate(nd):
            if (idx + 1) * 4 <= len(cd):
                crc = struct.unpack_from('<I', cd, idx * 4)[0]
                syms.append((nb.decode('utf-8', errors='replace'), crc))

    if not syms:
        sys.stderr.write('错误: 缺少 __versions / __version_ext_crcs（MODVERSIONS 未生成）\n')
        sys.exit(1)

    zero_syms = []
    for name, crc in syms:
        print('   crc=%#010x  %s' % (crc, name))
        if crc == 0:
            zero_syms.append(name)
    if zero_syms:
        sys.stderr.write('错误: 存在 0 CRC 符号: %s\n' % ', '.join(zero_syms))
        sys.exit(1)

    tm_sec = ef.get_section_by_name('.gnu.linkonce.this_module')
    if tm_sec is None:
        sys.stderr.write('错误: 缺少 .gnu.linkonce.this_module 节\n')
        sys.exit(1)
    tm_size = tm_sec['sh_size']
    print('   this_module_size=%#x (%06x)' % (tm_size, tm_size))
    if tm_size == 0:
        sys.stderr.write('错误: this_module 大小为 0\n')
        sys.exit(1)
    if exp_tm != 0 and tm_size != exp_tm:
        sys.stderr.write('错误: this_module 大小为 %#x（期望 %#x），可能 insmod 失败\n' % (tm_size, exp_tm))
        sys.exit(1)

    if exp_init is not None or exp_exit is not None:
        rela = ef.get_section_by_name('.rela.gnu.linkonce.this_module')
        symtab = ef.get_section_by_name('.symtab')
        if rela is None or symtab is None:
            sys.stderr.write('错误: 无法校验 init/exit 偏移（缺少 .rela.gnu.linkonce.this_module 或 .symtab）\n')
            sys.exit(1)
        got = {}
        for r in rela.iter_relocations():
            sname = symtab.get_symbol(r['r_info_sym']).name
            if sname in ('init_module', 'cleanup_module'):
                got[sname] = r['r_offset']
        print('   reloc_offsets=%s' % {k: hex(v) for k, v in got.items()})
        if exp_init is not None and got.get('init_module') != exp_init:
            sys.stderr.write('错误: init_module 偏移=%s（期望 %#x）\n' % (got.get('init_module'), exp_init))
            sys.exit(1)
        if exp_exit is not None and got.get('cleanup_module') != exp_exit:
            sys.stderr.write('错误: cleanup_module 偏移=%s（期望 %#x）\n' % (got.get('cleanup_module'), exp_exit))
            sys.exit(1)
PY
}

infer_tm_size_for_kmi() {
    local bn="$1"
    case "$bn" in
        6.1-*.ko|6.1.*) echo "0x440" ;;
        6.6-*.ko|6.6.*) echo "0x600" ;;
        6.12-*.ko|6.12.*) echo "0x640" ;;
        6.18-*.ko|6.18.*) echo "0x680" ;;
        *) echo "0" ;;
    esac
}

infer_tm_size_from_ko() {
    local ko_path="$1"
    local vm=""
    if command -v modinfo >/dev/null 2>&1; then
        vm="$(modinfo -F vermagic "$ko_path" 2>/dev/null | awk '{print $1}')"
    fi
    if [ -z "$vm" ] && { command -v "$PYTHON_ELF" >/dev/null 2>&1 || [ -x "$PYTHON_ELF" ]; }; then
        vm="$("$PYTHON_ELF" - "$ko_path" <<'PY' 2>/dev/null || true
import sys
from elftools.elf.elffile import ELFFile
with open(sys.argv[1], 'rb') as f:
    sec = ELFFile(f).get_section_by_name('.modinfo')
    if sec is not None:
        for ent in sec.data().split(b'\0'):
            if ent.startswith(b'vermagic='):
                print(ent[9:].decode('utf-8', errors='replace').split()[0])
                break
PY
)"
    fi
    if [ -n "$vm" ]; then
        infer_tm_size_for_kmi "$vm"
    else
        echo "0"
    fi
}

verify_version_consistency() {
    local cargo_ver sys_ver prop_ver c_abi rust_abi
    cargo_ver="$(awk -F'"' '/^version[[:space:]]*=/{print "v"$2; exit}' "$REPO_ROOT/Cargo.toml" 2>/dev/null | tr -d '\r[:space:]')"
    sys_ver="$(awk -F'"' '/pub const MODULE_VERSION/{print $2; exit}' "$REPO_ROOT/src/rust/sys.rs" 2>/dev/null | tr -d '\r[:space:]')"
    prop_ver="$(awk -F= '$1=="version"{print $2; exit}' "$MODPKG/module.prop" 2>/dev/null | tr -d '\r[:space:]')"
    if [ -z "$cargo_ver" ] || [ -z "$sys_ver" ] || [ -z "$prop_ver" ]; then
        echo "错误: 版本号解析失败 (Cargo.toml=$cargo_ver sys.rs=$sys_ver module.prop=$prop_ver)" >&2
        exit 1
    fi
    if [ "$cargo_ver" != "$sys_ver" ] || [ "$cargo_ver" != "$prop_ver" ]; then
        echo "错误: 版本号不一致! Cargo.toml=$cargo_ver  src/rust/sys.rs=$sys_ver  module.prop=$prop_ver" >&2
        exit 1
    fi
    c_abi="$(awk '/^#define[[:space:]]+CVCHG_KO_ABI[[:space:]]+/{print $3; exit}' "$REPO_ROOT/src/cvchg.c" 2>/dev/null | tr -d '\r[:space:]')"
    rust_abi="$(awk '/pub const EXPECTED_KO_ABI/{gsub(/;/, "", $NF); print $NF; exit}' "$REPO_ROOT/src/rust/sys.rs" 2>/dev/null | tr -d '\r[:space:]')"
    if [ -z "$c_abi" ] || [ -z "$rust_abi" ] || [ "$c_abi" != "$rust_abi" ]; then
        echo "错误: 内核 ABI 版本不一致! src/cvchg.c CVCHG_KO_ABI=$c_abi  src/rust/sys.rs EXPECTED_KO_ABI=$rust_abi" >&2
        exit 1
    fi
    echo "-- 版本一致性校验 OK: $prop_ver (Cargo.toml == sys.rs == module.prop, KO_ABI=$c_abi) --"
}

verify_rust_bin() {
    local bin_path="$1"
    [ -x "$bin_path" ] || { echo "错误: 找不到可执行 Rust 二进制: $bin_path" >&2; exit 1; }
    echo "-- 校验 Rust 静态二进制 (AArch64 / 无 PT_INTERP): $bin_path --"
    readelf -h "$bin_path" | grep -q 'Machine:.*AArch64' || {
        echo "错误: $bin_path 不是 AArch64 ELF 可执行文件" >&2
        exit 1
    }
    if readelf -l "$bin_path" | grep -q 'INTERP'; then
        echo "错误: $bin_path 包含 PT_INTERP（非纯静态链接）" >&2
        exit 1
    fi
    echo "   AArch64 static OK ($(stat -c%s "$bin_path") B)"
}

build_rust_bin() {
    command -v cargo >/dev/null 2>&1 || {
        echo "错误: 未找到 cargo，请先安装 Rust 工具链" >&2
        exit 1
    }
    verify_version_consistency
    echo "== 构建与测试 Rust 统一主控 (cvchg) =="
    cd "$REPO_ROOT"
    cargo test --locked
    if cargo clippy --version >/dev/null 2>&1; then
        cargo clippy --all-targets -- -D warnings
    fi
    cargo build --release --locked --target "$RUST_TARGET"
    local built="$REPO_ROOT/target/$RUST_TARGET/release/cvchg"
    verify_rust_bin "$built"
    mkdir -p "$MODPKG/bin"
    cp -f "$built" "$MODPKG/bin/cvchg"
    chmod 0755 "$MODPKG/bin/cvchg"
    echo "   产物   : $MODPKG/bin/cvchg ($(stat -c%s "$MODPKG/bin/cvchg") B)"
    md5sum "$MODPKG/bin/cvchg"
}

if [ "$DO_BUILD_RUST" = "1" ]; then
    build_rust_bin
fi

if [ "$DO_BUILD_KO" = "1" ]; then
    [ -n "$KT" ] || { echo "错误: 未指定内核树，请设置环境变量 KT（或 KB）" >&2; exit 2; }
    [ -d "$KT" ] || { echo "找不到内核树: $KT" >&2; exit 2; }
    [ -f "$SRC_PATH" ] || { echo "找不到源码: $SRC_PATH" >&2; exit 2; }
    [ -f "$KT/Module.symvers" ] || { echo "内核树缺 Module.symvers（请先通过 tools/gen_symvers.py 生成）" >&2; exit 2; }
    [ -x "$KT/scripts/mod/modpost" ] || echo "警告: scripts/mod/modpost 未预编译"

    if [ -n "${EXTRA_SYMVERS:-}" ]; then
        if [ "${EXTRA_SYMVERS#/}" = "$EXTRA_SYMVERS" ]; then
            EXTRA_SYMVERS="$(cd "$(dirname "$EXTRA_SYMVERS")" && pwd)/$(basename "$EXTRA_SYMVERS")"
        fi
        [ -f "$EXTRA_SYMVERS" ] || { echo "找不到 EXTRA_SYMVERS: $EXTRA_SYMVERS" >&2; exit 2; }
    elif [ -z "$KO_OUT_NAME" ] && [ -f "$HERE/$MODNAME.symvers" ] && ! grep -q $'\talt_cb_patch_nops\t' "$KT/Module.symvers"; then
        EXTRA_SYMVERS="$HERE/$MODNAME.symvers"
    else
        EXTRA_SYMVERS=""
    fi

    rm -rf "$BUILD"
    mkdir -p "$BUILD" "$OUT"
    cp -f "$SRC_PATH" "$BUILD/$SRC_BASE"
    printf 'obj-m := %s.o\n' "$MODNAME" > "$BUILD/Makefile"

    echo "== 构建 $MODNAME =="
    echo "   内核树 : $KT"
    echo "   输出   : $OUT"
    echo "   源码   : $SRC_PATH -> $BUILD/$SRC_BASE  ($(stat -c%s "$BUILD/$SRC_BASE") B)"

    cd "$KT"
    if [ -n "$EXTRA_SYMVERS" ]; then
        echo "   额外CRC: $EXTRA_SYMVERS"
        LOCALVERSION="" make ARCH=arm64 LLVM=1 M="$BUILD" KBUILD_EXTRA_SYMBOLS="$EXTRA_SYMVERS" modules 2>&1
    else
        LOCALVERSION="" make ARCH=arm64 LLVM=1 M="$BUILD" modules 2>&1
    fi

    KO="$BUILD/$MODNAME.ko"
    [ -f "$KO" ] || { echo "编译未产出 .ko" >&2; exit 1; }

    echo ""
    echo "== 自检 =="
    echo "-- 未定义符号（必须全部在 Module.symvers / EXTRA_SYMVERS 里）--"
    llvm-nm -u "$KO" | sed 's/^/   /'

    verify_ko_elf "$KO" "$EXPECTED_TM_SIZE" "$EXPECTED_INIT_OFF" "$EXPECTED_EXIT_OFF"

    VM="$(modinfo -F vermagic "$KO" 2>/dev/null || modinfo "$KO" | awk '/^vermagic/{print $2}')"
    echo "   vermagic=$VM"

    llvm-strip --strip-debug "$KO"

    if [ -n "$KO_OUT_NAME" ]; then
        mkdir -p "$MODPKG/bin/ko"
        DST_KO="$MODPKG/bin/ko/${KO_OUT_NAME}.ko"
        cp -f "$KO" "$DST_KO"
        chmod 0644 "$DST_KO"
        echo ""
        echo "== 多 KMI 产物 =="
        echo "   $DST_KO  ($(stat -c%s "$DST_KO") B)"
        md5sum "$DST_KO"
    else
        cp -f "$KO" "$OUT/$MODNAME.ko"
        chmod 0644 "$OUT/$MODNAME.ko"
        echo ""
        echo "== 产物 =="
        echo "   $OUT/$MODNAME.ko  ($(stat -c%s "$OUT/$MODNAME.ko") B)"
        md5sum "$OUT/$MODNAME.ko"

        if [ "$MODNAME" = "cvchg" ] && [ -d "$MODPKG/bin" ]; then
            cp -f "$OUT/$MODNAME.ko" "$MODPKG/bin/cvchg.ko"
            chmod 0644 "$MODPKG/bin/cvchg.ko"
            echo "   已同步 -> $MODPKG/bin/cvchg.ko (0644)"
            cmp -s "$OUT/$MODNAME.ko" "$MODPKG/bin/cvchg.ko" || { echo "同步校验失败" >&2; exit 1; }
        fi
    fi
fi

if [ "$DO_PACK" = "1" ]; then
    [ -d "$MODPKG" ] || { echo "找不到模块目录: $MODPKG" >&2; exit 2; }
    [ -x /usr/bin/zip ] || { echo "找不到 /usr/bin/zip" >&2; exit 2; }
    verify_version_consistency
    verify_rust_bin "$MODPKG/bin/cvchg"

    KO_VERIFIED=0
    if [ -d "$MODPKG/bin/ko" ]; then
        for kof in "$MODPKG/bin/ko"/*.ko; do
            [ -f "$kof" ] || continue
            bn="$(basename "$kof")"
            exp_tm="$(infer_tm_size_for_kmi "$bn")"
            verify_ko_elf "$kof" "$exp_tm" "" ""
            KO_VERIFIED=$((KO_VERIFIED + 1))
        done
    fi
    if [ -f "$MODPKG/bin/cvchg.ko" ]; then
        exp_tm="$(infer_tm_size_from_ko "$MODPKG/bin/cvchg.ko")"
        verify_ko_elf "$MODPKG/bin/cvchg.ko" "$exp_tm" "" ""
        if [ -f "$OUT/cvchg.ko" ]; then
            cmp -s "$OUT/cvchg.ko" "$MODPKG/bin/cvchg.ko" || { echo "错误: 产物/cvchg.ko 与 产物/cvchg/bin/cvchg.ko 不一致，拒绝打包" >&2; exit 1; }
        fi
        KO_VERIFIED=$((KO_VERIFIED + 1))
    fi
    if [ "$KO_VERIFIED" -eq 0 ]; then
        echo "门禁缺失: 既无 产物/cvchg/bin/ko/*.ko 也无 产物/cvchg/bin/cvchg.ko，拒绝打包" >&2
        exit 1
    fi

    if command -v mksh >/dev/null 2>&1; then
        SH_CHECK=mksh
    else
        SH_CHECK=sh
        echo "[WARN] 宿主机未安装 mksh，回退使用 sh -n 进行语法检查；请在实机 Android mksh (/system/bin/sh -n) 复核兼容性！" >&2
    fi
    for shf in \
        "$MODPKG/service.sh" \
        "$MODPKG/post-fs-data.sh" \
        "$MODPKG/uninstall.sh" \
        "$MODPKG/customize.sh" \
        "$MODPKG/bin/webui.sh"; do
        [ -f "$shf" ] || { echo "门禁缺失: $shf 不存在，拒绝打包" >&2; exit 1; }
        "$SH_CHECK" -n "$shf"
    done
    if [ -f "$MODPKG/webroot/app.js" ] && command -v node >/dev/null 2>&1; then
        node -c "$MODPKG/webroot/app.js"
    fi
    VER="$(awk -F= '$1=="version"{print $2; exit}' "$MODPKG/module.prop" 2>/dev/null | tr -d '\r[:space:]')"
    [ -n "$VER" ] || { echo "错误: 无法从 module.prop 解析 version" >&2; exit 1; }
    [ -n "${ZIP_NAME:-}" ] || ZIP_NAME="cvchg-${VER}.zip"
    echo ""
    echo "== 打包模块 $ZIP_NAME (ko_count=$KO_VERIFIED) =="
    cd "$MODPKG"
    rm -f "$OUT/$ZIP_NAME"
    /usr/bin/zip -r "$OUT/$ZIP_NAME" . -x 'logs' 'logs/*' '*.bak' '*.swp' >/dev/null
    echo "   $OUT/$ZIP_NAME  ($(stat -c%s "$OUT/$ZIP_NAME") B)"
    md5sum "$OUT/$ZIP_NAME"
fi
