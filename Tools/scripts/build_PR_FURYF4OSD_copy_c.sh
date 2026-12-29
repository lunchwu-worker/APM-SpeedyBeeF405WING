#!/usr/bin/env bash
# Build ArduCopter for PR_FURYF4OSD and copy artifacts to Windows C:\firmware (WSL: /mnt/c/firmware).
#
# 产出说明（FLASH_RESERVE_START_KB=64 时）:
# - arducopter_with_bl.hex ：Bootloader + 主固件 合一 Intel HEX，从芯片首地址一次烧录（需 waf 检测到 intelhex）
# - arducopter.bin / arducopter.apj ：仅应用区（由 BL 引导）
# - 另复制 Tools/bootloaders/PR_FURYF4OSD_bl.{bin,hex}：仅 Bootloader，单独维护 BL 时用
set -euo pipefail
APM_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$APM_ROOT"

BOARD=PR_FURYF4OSD
DEST="${DEST:-/mnt/c/firmware}"

command -v arm-none-eabi-gcc >/dev/null 2>&1 || {
  echo "缺少 arm-none-eabi-gcc。请安装（例如: sudo apt install gcc-arm-none-eabi）。" >&2
  exit 1
}

command -v make >/dev/null 2>&1 || {
  echo "缺少 make。ArduPilot 配置仍需要系统里的 make。请安装: sudo apt install build-essential" >&2
  exit 1
}

python3 -c "import intelhex" >/dev/null 2>&1 || {
  echo "缺少 Python 模块 intelhex，无法生成 arducopter_with_bl.hex（BL+主固件合一 HEX）。" >&2
  echo "请执行: python3 -m pip install --user intelhex" >&2
  echo "（或: sudo apt install python3-intelhex，视发行版而定）" >&2
  exit 1
}

if [[ ! -d /mnt/c ]]; then
  echo "未找到 /mnt/c（WSL 未挂载 C:？）。可设置 DEST=/你的/目标目录" >&2
  exit 1
fi

BL_BIN="Tools/bootloaders/${BOARD}_bl.bin"
if [[ ! -f "$BL_BIN" ]]; then
  echo "未找到 ${BL_BIN}，正在编译并生成 AP_Bootloader（只需成功一次即可）..."
  python3 Tools/scripts/build_bootloaders.py "$BOARD"
fi

mkdir -p "$DEST"
./waf configure --board "$BOARD"
./waf copter

OUT="build/${BOARD}/bin"
MERGED_HEX="${OUT}/arducopter_with_bl.hex"

echo "输出目录: $OUT"
ls -la "$OUT"

if [[ ! -f "$MERGED_HEX" ]]; then
  echo "" >&2
  echo "警告: 未生成 ${MERGED_HEX}（合一 HEX）。常见原因：" >&2
  echo "  1) 未安装 intelhex（本应已在脚本开头检查）" >&2
  echo "  2) ${BL_BIN} 缺失或未重新 ./waf configure --board ${BOARD}" >&2
  echo "修好依赖后请先执行 ./waf configure --board ${BOARD}，再 ./waf copter。" >&2
  exit 1
fi

shopt -s nullglob

# 主目标：合一 HEX（ST-Link/STM32 Cube Programmer 可从 0x08000000 整片写入）
cp -fv "$MERGED_HEX" "$DEST/"
# 同时带板名副本，免得 C 盘里和别的板混淆
cp -fv "$MERGED_HEX" "$DEST/${BOARD}_arducopter_with_bl.hex"

# 常规应用镜像与打包
for f in "${OUT}/arducopter.bin" "${OUT}/arducopter.apj"; do
  [[ -f "$f" ]] && cp -fv "$f" "$DEST/"
done

# 仅 Bootloader（单独刷 BL 或排查用）
[[ -f "$BL_BIN" ]] && cp -fv "$BL_BIN" "$DEST/${BOARD}_bl.bin"
BL_HEX="Tools/bootloaders/${BOARD}_bl.hex"
[[ -f "$BL_HEX" ]] && cp -fv "$BL_HEX" "$DEST/${BOARD}_bl.hex"

shopt -u nullglob

echo ""
echo "已复制到 ${DEST}（Windows: C:\\firmware）"
echo "需要「BL+主固件合一」烧录时请使用: ${BOARD}_arducopter_with_bl.hex（或目录内 arducopter_with_bl.hex）"
