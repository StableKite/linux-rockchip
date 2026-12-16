#!/usr/bin/env bash
set -euo pipefail
umask 022
export LANG=C.UTF-8 LC_ALL=C.UTF-8
export KBUILD_BUILD_USER=stablekite KBUILD_BUILD_HOST=ci KBUILD_BUILD_VERSION=1
src=$1
out=$2
expected=$3
cd "$src"
head=$(git rev-parse HEAD)
[[ $expected =~ ^[a-f0-9]{40}$ && $head == "$expected" ]]
git rev-parse HEAD 'HEAD^{tree}' | tee "$out/git-identity.txt"
export KBUILD_BUILD_TIMESTAMP=$(git show -s --format=%cI HEAD)
dpkg-query -W | sort > "$out/toolchain-packages.tsv"
aarch64-linux-gnu-gcc --version > "$out/gcc-version.txt"
aarch64-linux-gnu-ld --version > "$out/ld-version.txt"

flags=(ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- "O=$out" W=1 KCFLAGS=-Werror)
invoke() {
    local phase=$1
    shift
    printf '%q ' make "${flags[@]}" "$@" > "$out/$phase.command"
    printf '\n' >> "$out/$phase.command"
    set +e
    make "${flags[@]}" "$@" 2>&1 | tee "$out/$phase.log"
    local -a status=("${PIPESTATUS[@]}")
    set -e
    printf '%s\n' "${status[0]}" > "$out/$phase.rc"
    [[ ${status[1]} -eq 0 ]] || return "${status[1]}"
    return "${status[0]}"
}

invoke config stablekite_rk3588_rt_defconfig
cp "$out/.config" "$out/config.before"
invoke olddefconfig olddefconfig
cmp "$out/.config" "$out/config.before"
locks=(
  CONFIG_PREEMPT_RT=y CONFIG_UDMABUF=y CONFIG_WERROR=y CONFIG_VIDEO_IMX415=y CONFIG_VIDEO_RS300=y
  CONFIG_MALI_BIFROST=y CONFIG_MALI_CSF_SUPPORT=y CONFIG_MALI_CSF_INCLUDE_FW=y
  CONFIG_ROCKCHIP_RKNPU_SRAM=y CONFIG_ARM_ROCKCHIP_DMC_DEVFREQ=y CONFIG_PM_DEVFREQ=y
  '# CONFIG_DRM_LIMA is not set' '# CONFIG_DRM_PANFROST is not set' '# CONFIG_MALI_MIDGARD is not set'
)
for item in "${locks[@]}"; do grep -Fx -- "$item" "$out/.config"; done
sha256sum "$out/.config" > "$out/config.sha256"
rc=0
invoke full "-j$(nproc)" Image modules dtbs || rc=$?
(( rc == 0 )) || exit "$rc"
for phase in config olddefconfig full; do
    if grep -Ein '(^|[^[:alnum:]_])(warning|error)([[:space:]:(!]|$)|[[:digit:]]+[[:space:]]+warnings? as Errors' \
           "$out/$phase.log" > "$out/$phase.diagnostics"; then
        echo "Diagnostics in $phase" >&2
        exit 1
    else
        rc=$?
        (( rc == 1 )) || exit "$rc"
    fi
done
sha256sum "$out"/{arch/arm64/boot/Image,Module.symvers,System.map,modules.order,include/config/kernel.release} \
    > "$out/artifact.sha256"
