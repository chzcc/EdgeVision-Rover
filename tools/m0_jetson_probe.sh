#!/usr/bin/env bash
# Read-only M0 inventory. Only the report directory and report are written.
set -euo pipefail
umask 077

out=/tmp/rover_m0_probe
if (( $# )); then
    if [[ $# != 2 || $1 != --out || -z ${2:-} ]]; then
        printf 'Usage: %s [--out <dir>]\n' "$0" >&2
        exit 2
    fi
    out=$2
fi
mkdir -p -- "$out"
report="$out/m0_probe_report.md"
missing='未安装/未检测'

# Never include diagnostic stderr, environment dumps, device serials or DDS GIDs.
probe() {
    local result
    if command -v "$1" >/dev/null && result=$("$@" 2>/dev/null) && [[ -n $result ]]; then
        printf '%s\n' "$result"
    else
        printf '%s\n' "$missing"
    fi
}

section() {
    printf '\n## %s\n\n~~~text\n%s\n~~~\n' "$1" "${2:-$missing}"
}

redact() {
    sed -E \
        -e '/(serial|token|password|secret|credential|private.key|GID:|\/home\/|\/Users\/)/Id' \
        -e 's/[[:xdigit:]]{12,}/[redacted]/g'
}

if [[ -L $report || ( -e $report && ! -f $report ) ]]; then
    printf 'Invalid report target\n' >&2
    exit 1
fi
if ! command -v sed >/dev/null; then
    printf '# M0 Jetson 只读核验\n\nsed 未安装/未检测，无法脱敏。实机未验证。\n' > "$report"
    exit 0
fi

{
    printf '# M0 Jetson 只读核验\n\n实机验收状态：未验证\n'
    section '架构' "$(probe uname -m)"
    section 'OS' "$(probe grep '^PRETTY_NAME=' /etc/os-release)"
    model=''
    if [[ -r /proc/device-tree/model ]]; then
        IFS= read -r -d '' model < /proc/device-tree/model || :
    fi
    section 'Jetson' "$model"
    section 'L4T' "$(probe head -n 1 /etc/nv_tegra_release)"
    section 'JetPack' "$(probe dpkg-query -W nvidia-jetpack)"
    section 'CUDA' "$(probe nvcc --version)"
    section 'TensorRT' "$(probe dpkg-query -W 'libnvinfer[0-9]*')"

    distro=${ROS_DISTRO:-}
    if [[ ! $distro =~ ^[a-z][a-z0-9_]*$ ]]; then
        distro=$missing
    fi
    section 'ROS 2' "$distro"
    section 'USB' "$(probe lsusb)"
    section 'ros2 node list' "$(probe ros2 node list)"
    topics=$(probe ros2 topic list -t)
    section 'ros2 topic list -t' "$topics"
    found=false
    while read -r topic types; do
        [[ $topic =~ ^/[A-Za-z0-9_/]+$ ]] || continue
        if [[ ${topic,,} =~ (rgb|color|depth|camera_info) || $types =~ (CameraInfo|Image) ]]; then
            section "ros2 topic info -v $topic" "$(probe ros2 topic info -v "$topic")"
            found=true
        fi
    done <<< "$topics"
    if [[ $found == false ]]; then
        section 'RGB / Depth / CameraInfo' "$missing"
    fi
} | redact > "$report"
