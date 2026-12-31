#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${OUT_DIR:-${ROOT_DIR}/out}"
JOBS="${JOBS:-$(nproc)}"
DTB_REL="qcom/sm8250-xiaomi-pipa.dtb"
RAMDISK="${RAMDISK:-${OUT_DIR}/ramdisks/boot/ramdisk}"
BOOT_IMG="${OUT_DIR}/boot.img"

CMDLINE="console=ttynull loglevel=4 no_console_suspend vt.global_cursor_default=0 firmware_class.path=/vendor/firmware,/vendor/firmware_mnt/image androidboot.boot_devices=soc/1d84000.ufshc androidboot.init_fatal_panic=1 cnss2.disable_nv_mac=1 androidboot.hardware=qcom androidboot.console=ttyMSM0 androidboot.memcg=1 androidboot.usbcontroller=a600000.dwc3 swiotlb=2048 loop.max_part=7 cgroup.memory=nokmem,nosocket reboot=panic_warm androidboot.fstab_suffix=qcom androidboot.init_fatal_reboot_target=recovery buildvariant=user androidboot.selinux=enforcing"

MAKE_ARGS=(
	"O=${OUT_DIR}"
	"ARCH=arm64"
	"LLVM=1"
	"HOSTCC=clang -Wno-error=unused-but-set-global"
)

# Legacy QCOM vendor drivers (qseecom, kgsl, spectra) trigger warnings under GKI CONFIG_WERROR=y
BUILD_FLAGS=(
	"KCFLAGS=-Wno-error"
	"KRUSTFLAGS=-Aunreachable_code"
)

DO_DEFCONFIG=0
DO_CLEAN=0
DO_PACK=1
EXTRA_TARGETS=()

usage() {
	cat <<EOF
Usage: $(basename "$0") [options] [make targets...]

Options:
  -d, --defconfig   Regenerate .config from gki_defconfig + pipa_gki.config
  -c, --clean       Clean out/ before building
  -j, --jobs N      Parallel build jobs (default: $(nproc))
      --no-pack     Skip gzip / DTB append / mkbootimg packaging
  -h, --help        Show this help

Examples:
  $(basename "$0")                # Incremental build + pack boot.img
  $(basename "$0") -d             # Regenerate config, build, pack boot.img
  $(basename "$0") drivers/media/platform/qcom/iris/iris_core.o
EOF
}

while [[ $# -gt 0 ]]; do
	case "$1" in
		-d|--defconfig) DO_DEFCONFIG=1; shift ;;
		-c|--clean) DO_CLEAN=1; shift ;;
		-j|--jobs)
			if [[ $# -lt 2 ]]; then
				echo "error: $1 requires a numeric argument" >&2
				exit 1
			fi
			JOBS="$2"; shift 2 ;;
		--no-pack) DO_PACK=0; shift ;;
		-h|--help) usage; exit 0 ;;
		*) EXTRA_TARGETS+=("$1"); shift ;;
	esac
done

mkdir -p "${OUT_DIR}"

if [[ "${DO_CLEAN}" -eq 1 ]]; then
	echo "==> Cleaning ${OUT_DIR}"
	make "${MAKE_ARGS[@]}" mrproper
	DO_DEFCONFIG=1
fi

if [[ "${DO_DEFCONFIG}" -eq 1 || ! -f "${OUT_DIR}/.config" ]]; then
	echo "==> Generating .config (gki_defconfig + pipa_gki.config)"
	make "${MAKE_ARGS[@]}" gki_defconfig pipa_gki.config
	make "${MAKE_ARGS[@]}" olddefconfig
fi

if [[ "${#EXTRA_TARGETS[@]}" -gt 0 ]]; then
	echo "==> Building targets: ${EXTRA_TARGETS[*]}"
	make "${MAKE_ARGS[@]}" "${BUILD_FLAGS[@]}" -j"${JOBS}" "${EXTRA_TARGETS[@]}"
	exit 0
fi

echo "==> Building Image and ${DTB_REL} (-j${JOBS})"
make "${MAKE_ARGS[@]}" "${BUILD_FLAGS[@]}" -j"${JOBS}" Image "${DTB_REL}"

if [[ "${DO_PACK}" -eq 0 ]]; then
	echo "==> Done (packaging skipped)"
	ls -lh "${OUT_DIR}/arch/arm64/boot/Image" "${OUT_DIR}/arch/arm64/boot/dts/${DTB_REL}"
	exit 0
fi

if ! command -v mkbootimg >/dev/null 2>&1; then
	echo "error: mkbootimg not found in PATH" >&2
	exit 1
fi

if [[ ! -f "${RAMDISK}" ]]; then
	echo "error: ramdisk not found at ${RAMDISK}" >&2
	exit 1
fi

echo "==> Packing ${BOOT_IMG}"
gzip -9 -c "${OUT_DIR}/arch/arm64/boot/Image" > "${OUT_DIR}/Image.gz"
cat "${OUT_DIR}/Image.gz" "${OUT_DIR}/arch/arm64/boot/dts/${DTB_REL}" > "${OUT_DIR}/Image.gz-dtb"

mkbootimg \
	--header_version 0 \
	--kernel "${OUT_DIR}/Image.gz-dtb" \
	--ramdisk "${RAMDISK}" \
	--pagesize 0x00001000 \
	--base 0x00000000 \
	--kernel_offset 0x00008000 \
	--ramdisk_offset 0x01000000 \
	--second_offset 0x00000000 \
	--tags_offset 0x01000000 \
	--board '' \
	--cmdline "${CMDLINE}" \
	-o "${BOOT_IMG}"

ls -lh "${BOOT_IMG}"
