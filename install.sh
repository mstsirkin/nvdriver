#!/bin/bash
# Build, sign (when Secure Boot needs it), install and reload nvdriver
# (standalone nvidia_rs.ko + nvidia_rs_modeset.ko + nvidia_rs_drm.ko, plus
# optional UVM/modeset bridge modules).
#
# Order matters: build first, so a build failure leaves the running driver
# untouched; unload only once there is something to install; never report
# success while the old modules are still loaded.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

RUNNING_KREL=$(uname -r)
KREL=${KREL:-$RUNNING_KREL}
if [[ "$KREL" != "$RUNNING_KREL" ]]; then
  printf 'KREL=%s does not match running kernel %s. Use make modules_install with KERNEL_UNAME and INSTALL_MOD_PATH to stage for another kernel.\n' "$KREL" "$RUNNING_KREL" >&2
  exit 2
fi
SIGN_FILE=/lib/modules/$KREL/build/scripts/sign-file
MOK_PRIV=${MOK_PRIV:-/var/lib/shim-signed/mok/MOK.priv}
MOK_DER=${MOK_DER:-/var/lib/shim-signed/mok/MOK.der}
INSTALL_DIR=/lib/modules/$KREL/updates/nvdriver
STANDALONE_DESKTOP=${STANDALONE_DESKTOP:-1}
# On hosts where every NVIDIA GPU is a headless 3D controller (PCI class 0x030200,
# e.g. Tesla V100 SXM2/PCIe) with no VGA/display controller (0x030000), default
# LOAD_DESKTOP_KMS=0 unless explicitly overridden so Wayland compositors running
# on an iGPU do not bind libEGL_nvidia to a headless compute card (#994).
if [ -z "${LOAD_DESKTOP_KMS+x}" ]; then
  LOAD_DESKTOP_KMS="$STANDALONE_DESKTOP"
  if [ "$LOAD_DESKTOP_KMS" = "1" ]; then
    nv_gpu_count=0
    nv_vga_count=0
    for d in /sys/bus/pci/devices/*; do
      [ -r "$d/vendor" ] && [ -r "$d/class" ] || continue
      if [ "$(cat "$d/vendor" 2>/dev/null)" = "0x10de" ]; then
        cls="$(cat "$d/class" 2>/dev/null)"
        case "$cls" in
          0x0300*) nv_gpu_count=$((nv_gpu_count + 1)); nv_vga_count=$((nv_vga_count + 1)) ;;
          0x0302*) nv_gpu_count=$((nv_gpu_count + 1)) ;;
        esac
      fi
    done
    if [ "$nv_gpu_count" -gt 0 ] && [ "$nv_vga_count" -eq 0 ]; then
      LOAD_DESKTOP_KMS=0
      echo "note: detected $nv_gpu_count headless NVIDIA 3D controller(s) and no NVIDIA display controller; defaulting LOAD_DESKTOP_KMS=0 (pass LOAD_DESKTOP_KMS=1 to override)"
    fi
  fi
fi
BUILD_BRIDGES=${BUILD_BRIDGES:-1}
BIND_DEV_NODES=${BIND_DEV_NODES:-1}
CONFIGURE_MODPROBE=${CONFIGURE_MODPROBE:-1}
CONFIGURE_UDEV=${CONFIGURE_UDEV:-1}
# Keep stock NVIDIA modules loaded by default when the user opted into side-by-side mode
# (BIND_DEV_NODES=0 CONFIGURE_MODPROBE=0) so another GPU retains its stock driver.
if [ -z "${UNLOAD_STOCK+x}" ]; then
  if [ "$BIND_DEV_NODES" = "0" ] && [ "$CONFIGURE_MODPROBE" = "0" ]; then
    UNLOAD_STOCK=0
  else
    UNLOAD_STOCK=1
  fi
fi
EXTRACT_FIRMWARE=${EXTRACT_FIRMWARE:-1}
MODPROBE_ARGS=${MODPROBE_ARGS:-"runtime_engines=1 pci_target=*"}
# Only standalone installs reserve the stock UVM sysfs name. A supplied
# uvm_sysfs_compat option in MODPROBE_ARGS can override the default.
if [ "$CONFIGURE_MODPROBE" = "1" ] && [ "$BIND_DEV_NODES" = "1" ] && [ "$UNLOAD_STOCK" = "1" ]; then
  MODPROBE_ARGS="uvm_sysfs_compat=1 $MODPROBE_ARGS"
fi
INSTALL_VOLTA_FOREVER=${INSTALL_VOLTA_FOREVER:-auto}
SKIP_VOLTA_FOREVER=${SKIP_VOLTA_FOREVER:-0}
VOLTA_FOREVER_VERSION=${VOLTA_FOREVER_VERSION:-0.1.6}
VOLTA_FOREVER_DEFAULT_VERSION=0.1.6
VOLTA_FOREVER_DEFAULT_INSTALLER_SHA256=c71507aada55892087bce2df05621533ba9edf60cd805ac12bc0e6f55c5b52e1

sb_enabled() { mokutil --sb-state 2>/dev/null | grep -q 'SecureBoot enabled'; }
# mokutil exits non-zero when the key IS enrolled; under pipefail a plain pipeline would read as "not enrolled"
mok_enrolled() { local out; out=$(mokutil --test-key "$MOK_DER" 2>/dev/null || true); grep -q 'is already enrolled' <<<"$out"; }

has_volta_gpu() {
  local dev vendor id
  for dev in /sys/bus/pci/devices/*; do
    [ -r "$dev/vendor" ] && [ -r "$dev/device" ] || continue
    vendor=$(<"$dev/vendor")
    [ "$vendor" = "0x10de" ] || continue
    id=$(<"$dev/device")
    case "${id,,}" in
      0x1d81|0x1db1|0x1db2|0x1db3|0x1db4|0x1db5|0x1db6|0x1db7|0x1db8|0x1dba|0x1df0|0x1df2|0x1df5|0x1df6)
        return 0
        ;;
    esac
  done
  return 1
}

install_volta_forever() {
  if [ "$SKIP_VOLTA_FOREVER" = "1" ] || [ "$INSTALL_VOLTA_FOREVER" = "0" ]; then
    return 0
  fi
  if [ "$INSTALL_VOLTA_FOREVER" = "auto" ]; then
    if ! has_volta_gpu; then
      return 0
    fi
  elif [ "$INSTALL_VOLTA_FOREVER" != "1" ]; then
    echo "WARN: unknown INSTALL_VOLTA_FOREVER=$INSTALL_VOLTA_FOREVER (expected auto, 1, or 0); skipping volta-forever." >&2
    return 0
  fi

  local vf_prefix vf_bin vf_url vf_script expected_sha got_sha
  if [ "$(id -u)" = "0" ]; then
    vf_prefix=${VF_PREFIX:-/opt/volta-forever}
    vf_bin=${VF_BIN:-/usr/local/bin}
  else
    vf_prefix=${VF_PREFIX:-${XDG_DATA_HOME:-$HOME/.local/share}/volta-forever}
    vf_bin=${VF_BIN:-$HOME/.local/bin}
  fi

  if [ -x "$vf_bin/vf" ] && [ -f "$vf_prefix/volta-forever-$VOLTA_FOREVER_VERSION-linux-x86_64/VERSION" ]; then
    echo "== volta-forever =="
    echo "volta-forever v$VOLTA_FOREVER_VERSION already installed at $vf_bin/vf (set SKIP_VOLTA_FOREVER=1 to skip)."
    return 0
  fi

  echo "== volta-forever (CUDA 13 compatibility for Volta / V100) =="
  echo "Volta GPU detected; installing pinned volta-forever v$VOLTA_FOREVER_VERSION (set SKIP_VOLTA_FOREVER=1 to opt out)."
  vf_url="https://raw.githubusercontent.com/nbald/volta-forever/v${VOLTA_FOREVER_VERSION}/install.sh"
  vf_script=$(mktemp "${TMPDIR:-/tmp}/nvdriver-vf-install.XXXXXX")

  if command -v curl >/dev/null 2>&1; then
    if ! curl -fsSL --proto '=https' --proto-redir '=https' --retry 3 -o "$vf_script" "$vf_url"; then
      rm -f "$vf_script"
      echo "WARN: failed to download volta-forever installer ($vf_url); skipping (nvdriver itself is installed)." >&2
      return 0
    fi
  elif command -v wget >/dev/null 2>&1; then
    if ! wget -q --https-only -O "$vf_script" "$vf_url"; then
      rm -f "$vf_script"
      echo "WARN: failed to download volta-forever installer ($vf_url); skipping (nvdriver itself is installed)." >&2
      return 0
    fi
  else
    rm -f "$vf_script"
    echo "WARN: neither curl nor wget found; skipping volta-forever install." >&2
    return 0
  fi

  expected_sha=${VOLTA_FOREVER_INSTALLER_SHA256:-}
  if [ -z "$expected_sha" ] && [ "$VOLTA_FOREVER_VERSION" = "$VOLTA_FOREVER_DEFAULT_VERSION" ]; then
    expected_sha=$VOLTA_FOREVER_DEFAULT_INSTALLER_SHA256
  fi
  if [ -n "$expected_sha" ]; then
    got_sha=$(sha256sum "$vf_script" | awk '{print $1}')
    if [ "$got_sha" != "$expected_sha" ]; then
      rm -f "$vf_script"
      echo "WARN: volta-forever installer SHA-256 mismatch (got $got_sha, expected $expected_sha); refusing to run it." >&2
      return 0
    fi
  fi

  if ! VF_VERSION="$VOLTA_FOREVER_VERSION" sh "$vf_script"; then
    echo "WARN: volta-forever install did not complete; nvdriver itself is installed and verified." >&2
  fi
  rm -f "$vf_script"
}

echo "== build =="
make modules
KO_FILES=(kernel-open/nvidia_rs.ko)
HAS_MODESET_KO=0
HAS_DRM_KO=0
for opt_ko in kernel-open/nvidia_rs_modeset.ko kernel-open/nvidia_rs_drm.ko kernel-open/nvidia_rs_peermem.ko; do
  if [ -f "$opt_ko" ]; then
    KO_FILES+=("$opt_ko")
  fi
done
if [ -f kernel-open/nvidia_rs_modeset.ko ]; then HAS_MODESET_KO=1; fi
if [ -f kernel-open/nvidia_rs_drm.ko ]; then HAS_DRM_KO=1; fi
if [ "$BUILD_BRIDGES" = "1" ]; then
  make uvm-bridge
  make modeset-bridge
  KO_FILES+=(
    kernel-open/uvm_bridge/nvidia_rs_uvm_bridge.ko
    kernel-open/modeset_bridge/nvidia_rs_modeset_bridge.ko
  )
fi

if sb_enabled; then
  echo "== Secure Boot is enabled: signing =="
  if [ ! -r "$MOK_PRIV" ] && ! sudo test -r "$MOK_PRIV"; then
    echo "ABORT: Secure Boot is on and no MOK private key at $MOK_PRIV." >&2
    echo "       Unsigned modules will not load; the box would come up GPU-less." >&2
    echo "       Create one (e.g. 'sudo update-secureboot-policy --new-key') or set MOK_PRIV/MOK_DER." >&2
    exit 1
  fi
  if ! mok_enrolled; then
    echo "ABORT: $MOK_DER is not enrolled in the firmware; signed modules would still be rejected." >&2
    echo "       Run: sudo mokutil --import $MOK_DER ; reboot ; 'Enroll MOK' in MokManager. Then rerun." >&2
    exit 1
  fi
  for ko in "${KO_FILES[@]}"; do
    sudo "$SIGN_FILE" sha256 "$MOK_PRIV" "$MOK_DER" "$ko"
    modinfo -F signer "$ko" | grep -q . || { echo "ABORT: signing $ko failed" >&2; exit 1; }
  done
fi

echo "== unload =="
rollback_dir=$(mktemp -d) || exit 1
clear_rollback_images() {
  rm -rf -- "$rollback_dir"
}
trap clear_rollback_images EXIT
PERSISTENCED_WAS_ACTIVE=0
if systemctl is-active --quiet nvidia-persistenced 2>/dev/null; then
  PERSISTENCED_WAS_ACTIVE=1
fi
sudo systemctl stop nvidia-persistenced 2>/dev/null || true
# A live GP107 runtime holds a module reference until its verified teardown.
bound=(/sys/bus/pci/drivers/nvidia_rs/[0-9a-f][0-9a-f][0-9a-f][0-9a-f]:*)
prepared=()
legacy_unbind_attempts=()
module_unload_attempts=()
stock_unload_attempts=()
stock_unload_images=()
alias_unmount_attempts=()
declare -A alias_bdfs=()
declare -A native_bdfs=()
declare -A saved_minors=()
declare -A saved_enabled_vfs=()
declare -A stock_images=()
declare -A replacement_images=()
declare -A saved_module_args=()
preparing=
core_removal_pending=0
registered_minor() {
  local bdf=${1##*/} minor
  if grep -Fq '(nvdriver clean-room Rust)' /proc/driver/nvidia/version 2>/dev/null &&
     minor=$(awk '/^Device Minor:[[:space:]]/ { print $3 }' "/proc/driver/nvidia/gpus/$bdf/information" 2>/dev/null) &&
     [[ "$minor" =~ ^(0|[1-9][0-9]*)$ ]]; then
    printf '%s\n' "$minor"
    return
  fi
  if [ -r /dev/nvidia-rs-rmapi-ctl ] && [ -w /dev/nvidia-rs-rmapi-ctl ]; then
    timeout -k 1 5 python3 tools/nvdriver_gpu_minor.py "$bdf"
  else
    timeout -k 1 5 sudo -- /usr/bin/python3 -I -B "$PWD/tools/nvdriver_gpu_minor.py" "$bdf"
  fi
}
next_gpu_minor() {
  local dev minor
  local -A occupied=()
  for dev in /sys/bus/pci/drivers/nvidia_rs/[0-9a-f][0-9a-f][0-9a-f][0-9a-f]:*; do
    [ -e "$dev" ] || continue
    minor=$(registered_minor "$dev" 2>/dev/null) || return 1
    [[ "$minor" =~ ^(0|[1-9][0-9]*)$ ]] || return 1
    occupied[$minor]=1
  done
  minor=0
  while [ -n "${occupied[$minor]:-}" ]; do
    minor=$((minor + 1))
  done
  printf '%s\n' "$minor"
}
is_native_gpu_node() {
  local name=$1 node=/dev/$1 hex_minor
  hex_minor=$(printf '%x' "${name#nvidia}")
  [ -c "$node" ] && [ "$(stat -Lc '%t:%T' "$node" 2>/dev/null)" = "c3:$hex_minor" ]
}
snapshot_module_args() {
  local module=$1 param value
  for param in "/sys/module/$module/parameters/"*; do
    [ -e "$param" ] || continue
    if ! value=$(sudo cat "$param") || [[ "$value" == *$'\n'* ]]; then
      echo "ABORT: could not save $module parameter ${param##*/} for rollback." >&2
      return 1
    fi
    saved_module_args[$module]+="${param##*/}=$value"$'\n'
  done
}
module_build_id_matches() (
  local image=$1 loaded_note=$2 scratch
  scratch=$(mktemp -d) || return 1
  trap 'rm -rf -- "$scratch"' EXIT
  case "$image" in
    *.gz) gzip -dc -- "$image" ;;
    *.xz)
      if ! command -v xz >/dev/null; then
        echo "Cannot verify rollback image $image: the xz executable is missing." >&2
        return 1
      fi
      xz -dc -- "$image" ;;
    *.zst) zstd -dc -- "$image" ;;
    *) cat -- "$image" ;;
  esac > "$scratch/module" || return 1
  objcopy --dump-section ".note.gnu.build-id=$scratch/build-id" \
    "$scratch/module" /dev/null 2>/dev/null &&
    [ -s "$scratch/build-id" ] && cmp -s "$loaded_note" "$scratch/build-id"
)
matching_module_image() {
  local module=$1 image saved loaded_version loaded_note
  image=$(modinfo -n "$module" 2>/dev/null) || return 1
  [ -f "$image" ] && [ -r "$image" ] || return 1
  case "$image" in
    *.ko.gz|*.ko.xz|*.ko.zst) saved="$rollback_dir/$module.ko.${image##*.}" ;;
    *) saved="$rollback_dir/$module.ko" ;;
  esac
  cp -- "$image" "$saved" || return 1
  loaded_note="/sys/module/$module/notes/.note.gnu.build-id"
  if [ -r "$loaded_note" ]; then
    module_build_id_matches "$saved" "$loaded_note" || return 1
  else
    loaded_version=$(cat "/sys/module/$module/srcversion" 2>/dev/null) || loaded_version=
    if [ -z "$loaded_version" ]; then
      echo "Cannot verify loaded $module: no build ID or srcversion is available for rollback." >&2
      return 1
    fi
    [ "$(modinfo -F srcversion "$saved" 2>/dev/null)" = "$loaded_version" ] || return 1
  fi
  printf '%s\n' "$saved"
}
reload_module() {
  local module=$1 command=$2 image=$3
  local args=()
  if [ -n "${saved_module_args[$module]:-}" ]; then
    mapfile -t args < <(printf '%s' "${saved_module_args[$module]}")
  fi
  sudo "$command" "$image" "${args[@]}"
}
restore_gpu_binding() {
  local dev=$1 minor=$2 bdf=${1##*/} driver=${1%/*}
  local attempt attempts=1 next_minor actual_minor
  # A PF with enabled VFs may reject probe while deferred teardown drains.
  if [ -n "${saved_enabled_vfs[$dev]:-}" ]; then
    attempts=5
  fi
  for ((attempt=1; attempt<=attempts; attempt++)); do
    if ! next_minor=$(next_gpu_minor) || [ "$next_minor" != "$minor" ]; then
      echo "Leaving $bdf unbound: its original GPU minor $minor is not the next free minor." >&2
      return 1
    fi
    if printf '%s\n' "$bdf" | sudo tee "$driver/bind" >/dev/null || [ -e "$dev" ]; then
      if [ ! -e "$dev" ]; then
        echo "Could not restore $bdf: PCI bind returned success but the device is no longer bound." >&2
        return 1
      fi
      if ! actual_minor=$(registered_minor "$bdf" 2>/dev/null); then
        echo "PCI bind completed for $bdf, but its RMAPI GPU minor could not be verified." >&2
        echo "Check the kernel log for the registration error before retrying installation." >&2
        echo "After correcting the error, close GPU clients, then unbind and rebind $bdf on nvidia_rs." >&2
        echo "For GP107, write 1 to $dev/prepare_remove and proceed with unbind only if that write succeeds." >&2
        return 1
      fi
      if [ "$actual_minor" != "$minor" ]; then
        echo "PCI bind assigned GPU minor $actual_minor to $bdf, expected $minor. Check the bindings before restarting workloads." >&2
        return 1
      fi
      echo "Rebound device $bdf." >&2
      return 0
    fi
    if ((attempt < attempts)); then
      sleep 1
    fi
  done
  echo "Could not restore $bdf. Check its driver binding before restarting workloads." >&2
  return 1
}
restore_prepared_devices() {
  local i dev bdf driver alias name loaded minor
  local nodes_ok=1 restore_drm=0 have_registered_gpu=0
  local aliases_to_restore=() devices_to_restore=("${prepared[@]}")
  local -A restore_by_minor=()
  if ! loaded=$(lsmod); then
    echo "Could not check which modules remain loaded. Verify driver state before restarting workloads." >&2
    return
  fi
  # The core may already be gone if a signal arrived just after rmmod.
  if [ "$core_removal_pending" = "1" ] && ! grep -q '^nvidia_rs ' <<<"$loaded"; then
    return
  fi
  if [ -n "$preparing" ]; then
    echo "Could not confirm removal preparation for $preparing. It may be draining; retry installation." >&2
    nodes_ok=0
  fi
  # The previous core driver is still registered. Reload removed companion
  # modules in dependency order before restoring the prepared devices.
  for ((i=${#module_unload_attempts[@]}-1; i>=0; i--)); do
    name=${module_unload_attempts[i]}
    grep -q "^$name " <<<"$loaded" && continue
    if [ "$name" = nvidia_rs_drm ]; then
      restore_drm=1
    elif ! reload_module "$name" insmod "${replacement_images[$name]}"; then
      echo "Could not reload $name while restoring the old driver." >&2
      nodes_ok=0
    fi
  done
  for dev in "${legacy_unbind_attempts[@]}"; do
    if [ ! -e "$dev" ]; then
      devices_to_restore+=("$dev")
    fi
  done
  for dev in "${devices_to_restore[@]}"; do
    minor=${saved_minors[$dev]:-}
    if [ -z "$minor" ]; then
      echo "Could not restore ${dev##*/}: its original GPU minor is unknown." >&2
      nodes_ok=0
      continue
    fi
    if [ -n "${restore_by_minor[$minor]:-}" ]; then
      echo "Could not establish a unique original GPU for minor $minor. Leaving rollback incomplete." >&2
      restore_by_minor=()
      nodes_ok=0
      break
    fi
    restore_by_minor[$minor]=$dev
  done
  # The old driver assigns the lowest free minor on each bind. Restore that
  # order and avoid assigning a missing or failed GPU's minor to another GPU.
  while IFS= read -r minor; do
    [ -n "$minor" ] || continue
    dev=${restore_by_minor[$minor]}
    bdf=${dev##*/}
    driver=${dev%/*}
    if [ -e "$dev" ] &&
       ! printf '%s\n' "$bdf" | sudo tee "$driver/unbind" >/dev/null; then
      echo "Could not detach prepared device $bdf before restoring it." >&2
      nodes_ok=0
      continue
    fi
    if ! restore_gpu_binding "$dev" "$minor"; then
      nodes_ok=0
      break
    fi
  done < <(printf '%s\n' "${!restore_by_minor[@]}" | sort -n)
  # Initializing DRM with an empty hardware inventory can publish a fallback
  # device with the same GPU ID the PCI probe will use.
  if [ "$restore_drm" = "1" ]; then
    for dev in "${bound[@]}"; do
      [ -e "$dev" ] || continue
      minor=$(registered_minor "$dev" 2>/dev/null) || continue
      if [[ "$minor" =~ ^(0|[1-9][0-9]*)$ ]]; then
        have_registered_gpu=1
        break
      fi
    done
    if [ "${#saved_minors[@]}" -gt 0 ] && [ "$have_registered_gpu" = "0" ]; then
      echo "Leaving nvidia_rs_drm unloaded until a GPU binding is restored." >&2
      nodes_ok=0
    elif ! reload_module nvidia_rs_drm insmod "${replacement_images[nvidia_rs_drm]}"; then
      echo "Could not reload nvidia_rs_drm while restoring the old driver." >&2
      nodes_ok=0
    fi
  fi
  # Direct insertion restores the saved module without pulling in another
  # PCI driver through modprobe dependency resolution.
  for ((i=${#stock_unload_attempts[@]}-1; i>=0; i--)); do
    grep -q "^${stock_unload_attempts[i]} " <<<"$loaded" && continue
    if [ -z "${stock_unload_images[i]}" ] ||
       ! reload_module "${stock_unload_attempts[i]}" insmod "${stock_unload_images[i]}"; then
      echo "Could not reload ${stock_unload_attempts[i]} while restoring the old driver." >&2
      nodes_ok=0
    fi
  done
  for alias in "${alias_unmount_attempts[@]}"; do
    bdf=${alias_bdfs[$alias]:-}
    if [ -n "$bdf" ] && [ "$(registered_minor "$bdf" 2>/dev/null)" != "${alias#nvidia}" ]; then
      echo "Could not restore /dev/$alias: $bdf no longer has its original GPU minor." >&2
      nodes_ok=0
      continue
    fi
    if ! mountpoint -q -- "/dev/$alias"; then
      aliases_to_restore+=("$alias")
    fi
  done
  if [ "${#aliases_to_restore[@]}" -ne 0 ] &&
     ! sudo bash tools/bind_dev_nodes.sh --bind --only "${aliases_to_restore[@]}"; then
    echo "Could not restore the previous /dev/nvidia device aliases." >&2
    nodes_ok=0
  fi
  for name in "${!native_bdfs[@]}"; do
    bdf=${native_bdfs[$name]}
    if ! is_native_gpu_node "$name" || [ "$(registered_minor "$bdf" 2>/dev/null)" != "${name#nvidia}" ]; then
      echo "Could not verify /dev/$name: $bdf no longer has its original GPU minor or device node." >&2
      nodes_ok=0
    fi
  done
  if [ "$PERSISTENCED_WAS_ACTIVE" = "1" ] && [ "$nodes_ok" = "1" ]; then
    sudo systemctl start nvidia-persistenced || true
  elif [ "$PERSISTENCED_WAS_ACTIVE" = "1" ]; then
    echo "Leaving nvidia-persistenced stopped until the device nodes are restored." >&2
  fi
}
# An interrupted GP107 preparation can still own live DMA. Leave its binding
# intact for a subsequent retry.
trap 'restore_prepared_devices; clear_rollback_images' EXIT
if ! alias_list=$(sudo bash tools/bind_dev_nodes.sh --list-bound); then
  echo "ABORT: could not snapshot the /dev/nvidia device aliases." >&2
  exit 1
fi
aliases=()
if [ -n "$alias_list" ]; then
  mapfile -t aliases <<<"$alias_list"
fi
declare -A minor_devices=()
for dev in "${bound[@]}"; do
  [ -e "$dev" ] || continue
  if ! minor=$(registered_minor "$dev" 2>/dev/null) || ! [[ "$minor" =~ ^(0|[1-9][0-9]*)$ ]]; then
    echo "ABORT: could not save the original GPU minor for ${dev##*/}." >&2
    exit 1
  fi
  if [ -n "${minor_devices[$minor]:-}" ]; then
    echo "ABORT: multiple bound GPUs claim minor $minor." >&2
    exit 1
  fi
  minor_devices[$minor]=$dev
  saved_minors[$dev]=$minor
  if [ -r "$dev/sriov_numvfs" ] && read -r num_vfs < "$dev/sriov_numvfs" &&
     [[ "$num_vfs" =~ ^[1-9][0-9]*$ ]]; then
    saved_enabled_vfs[$dev]=1
  fi
  name=nvidia$minor
  if is_native_gpu_node "$name"; then
    native_bdfs[$name]=${dev##*/}
  fi
done
# All bound devices may be detached, leaving a first-free allocator at minor 0.
for ((minor=0; minor<${#saved_minors[@]}; minor++)); do
  if [ -z "${minor_devices[$minor]:-}" ]; then
    echo "ABORT: GPU minor $minor is vacant, so rollback cannot restore the original minor assignments." >&2
    exit 1
  fi
done
for alias in "${aliases[@]}"; do
  case "$alias" in
    nvidia[0-9]*)
      dev=${minor_devices[${alias#nvidia}]:-}
      if [ -z "$dev" ]; then
        echo "ABORT: could not verify the PCI device behind /dev/$alias." >&2
        exit 1
      fi
      alias_bdfs[$alias]=${dev##*/} ;;
  esac
done
stock_companions=(nvidia_drm nvidia_modeset nvidia_uvm)
if [ "$UNLOAD_STOCK" = "1" ]; then
  module_list=$(lsmod)
  for m in "${stock_companions[@]}"; do
    grep -q "^$m " <<<"$module_list" || continue
    if ! image=$(matching_module_image "$m"); then
      echo "ABORT: no matching rollback image for loaded $m. Restore its module file or use UNLOAD_STOCK=0." >&2
      exit 1
    fi
    snapshot_module_args "$m" || exit 1
    stock_images[$m]=$image
  done
fi
replacement_companions=(nvidia_rs_drm nvidia_rs_modeset nvidia_rs_peermem nvidia_rs_modeset_bridge nvidia_rs_uvm_bridge)
module_list=$(lsmod)
for m in "${replacement_companions[@]}"; do
  if grep -q "^$m " <<<"$module_list"; then
    if ! image=$(matching_module_image "$m"); then
      echo "ABORT: no matching rollback image for loaded $m. Restore its indexed module file or unload it before retrying." >&2
      exit 1
    fi
    replacement_images[$m]=$image
    snapshot_module_args "$m" || exit 1
  fi
done
# Drop the aliases before preparing any GPU. Rollback may rebind a prepared
# device, and a surviving bind mount would still pin its old misc node.
for alias in "${aliases[@]}"; do
  alias_unmount_attempts+=("$alias")
  if ! sudo umount "/dev/$alias"; then
    echo "ABORT: could not unmount /dev/$alias." >&2
    exit 1
  fi
done
for dev in "${bound[@]}"; do
  prepare=$dev/prepare_remove
  [ -e "$prepare" ] || continue
  preparing=$dev
  printf '1\n' | sudo tee "$prepare" >/dev/null || exit 1
  prepared+=("$preparing")
  preparing=
done
for dev in "${prepared[@]}"; do
  bdf=${dev##*/}
  driver=${dev%/*}
  if ! printf '%s\n' "$bdf" | sudo tee "$driver/unbind" >/dev/null || [ -e "$dev" ]; then
    echo "Could not unbind prepared device $bdf. Rolling back removal preparation." >&2
    exit 1
  fi
done
for dev in "${bound[@]}"; do
  [ -e "$dev" ] || continue
  [ ! -e "$dev/prepare_remove" ] || continue
  legacy_unbind_attempts+=("$dev")
  printf '%s\n' "${dev##*/}" | sudo tee "${dev%/*}/unbind" >/dev/null 2>&1 || true
done
for dev in /sys/bus/pci/drivers/nvidia_rs/[0-9a-f][0-9a-f][0-9a-f][0-9a-f]:*; do
  [ -e "$dev" ] || continue
  [ -e "$dev/prepare_remove" ] || continue
  echo "A device requiring removal preparation is still bound at $dev. Retry installation." >&2
  exit 1
done
unload_stock_module() {
  local module=$1
  if sudo rmmod "$module" 2>/dev/null; then
    return 0
  fi
  if [ "$CONFIGURE_MODPROBE" = "1" ]; then
    echo "WARN: stock $module is still pinned; modprobe blacklist will keep it out after reboot." >&2
  else
    echo "WARN: stock $module is still pinned; CONFIGURE_MODPROBE=0, so configure a modprobe blacklist separately to keep it out after reboot." >&2
  fi
  return 1
}
if [ "$UNLOAD_STOCK" = "1" ]; then
  # These consumers can hold the nvdriver bridge modules even when stock
  # nvidia is absent. Keep their previous unload order.
  for m in "${stock_companions[@]}"; do
    [ -n "${stock_images[$m]:-}" ] || continue
    stock_unload_attempts+=("$m")
    stock_unload_images+=("${stock_images[$m]}")
    unload_stock_module "$m" || true
  done
else
  echo "Keeping stock NVIDIA modules loaded (UNLOAD_STOCK=0 / side-by-side mode)."
fi
for m in "${replacement_companions[@]}" nvidia_rs; do
  # A short-circuiting grep can give lsmod SIGPIPE under pipefail.
  module_list=$(lsmod)
  if grep -q "^$m " <<<"$module_list"; then
    if [ "$m" = nvidia_rs ]; then
      core_removal_pending=1
      sudo rmmod "$m"
      trap clear_rollback_images EXIT
    else
      if [ -z "${replacement_images[$m]:-}" ]; then
        echo "ABORT: $m loaded after rollback preparation. Retry installation." >&2
        exit 1
      fi
      module_unload_attempts+=("$m")
      sudo rmmod "$m"
    fi
  fi
done
module_list=$(lsmod)
if grep -q '^nvidia_rs ' <<<"$module_list"; then
  echo "ABORT: nvidia_rs is still loaded (something holds /dev/nvidia*). Stop GPU users and rerun." >&2
  echo "       sudo fuser -v /dev/nvidia*" >&2
  exit 1
fi
clear_rollback_images
trap - EXIT

# Leave the stock PCI driver loaded until the replacement driver is gone.
if [ "$UNLOAD_STOCK" = "1" ]; then
  module_list=$(lsmod)
  if grep -q '^nvidia ' <<<"$module_list"; then
    unload_stock_module nvidia || true
  fi
fi

echo "== install =="
# Auto-extract packed pre-GSP firmware (GV100 / Maxwell / Pascal) from the local
# 580.178.04 nv-kernel.o_binary when present, so first-open bring-up works out of the box.
if [ "$EXTRACT_FIRMWARE" = "1" ] && [ -f tools/extract_gv100_firmware.py ]; then
  pre_gsp_dir=target/firmware/nvidia-rs/580.178.04
  pre_gsp_families=(gv100 gm20x gp100 gp10x gp107-acr gp107-pmu gp107-nvenc)
  declare -A tried_objects=()
  for cand in \
    /usr/src/nvidia-srv-580.178.04/nvidia/nv-kernel.o_binary \
    /usr/src/nvidia-580.178.04/nvidia/nv-kernel.o_binary \
    /usr/src/nvidia*/nvidia/nv-kernel.o_binary; do
    [ -r "$cand" ] && [ -z "${tried_objects[$cand]:-}" ] || continue
    tried_objects[$cand]=1
    staged=0
    for family in "${pre_gsp_families[@]}"; do
      if [ -f "$pre_gsp_dir/$family.fw" ] && [ -s "$pre_gsp_dir/$family.fw" ]; then
        staged=$((staged + 1))
      fi
    done
    [ "$staged" -lt "${#pre_gsp_families[@]}" ] || break
    if [ "$staged" -eq 0 ]; then
      echo "Extracting pre-GSP firmware (all) from $cand ..."
      if python3 tools/extract_gv100_firmware.py --rm-object "$cand" --family all; then
        continue
      elif [ "$?" = 3 ]; then
        # The extractor could not read or authenticate the source object.
        continue
      fi
      echo "WARN: bulk pre-GSP firmware extraction from $cand failed; retrying the missing packs." >&2
    fi
    for family in "${pre_gsp_families[@]}"; do
      [ -f "$pre_gsp_dir/$family.fw" ] && [ -s "$pre_gsp_dir/$family.fw" ] && continue
      case "$family" in
        gp107-*) selection=("--$family") ;;
        *) selection=(--family "$family") ;;
      esac
      echo "Extracting pre-GSP firmware ($family) from $cand ..."
      if python3 tools/extract_gv100_firmware.py --rm-object "$cand" "${selection[@]}"; then
        continue
      elif [ "$?" = 3 ]; then
        break
      fi
      echo "WARN: pre-GSP firmware extraction ($family) from $cand failed; continuing." >&2
    done
  done
fi
# Install any extracted ROM/firmware packs (tools/extract_gv100_firmware.py writes
# under target/firmware) so first-open PMU/SEC2 bring-up finds them.
if [ -d target/firmware/nvidia-rs ]; then
  for fw in target/firmware/nvidia-rs/*/*.fw; do
    [ -f "$fw" ] && [ -s "$fw" ] || continue
    rel=${fw#target/firmware/}
    sudo install -d -m 0755 "/lib/firmware/$(dirname "$rel")"
    sudo install -m 0644 "$fw" "/lib/firmware/$rel"
  done
fi
# Copy GSP firmware blobs into /lib/firmware/nvidia/<ver>/ if found under /usr/src/nvidia*
# and not already installed.
for fwdir in /usr/src/nvidia*/firmware; do
  [ -d "$fwdir" ] || continue
  for gsp in "$fwdir"/gsp_*.bin; do
    [ -r "$gsp" ] || continue
    ver=$(basename "$(dirname "$fwdir")" | sed -E 's/^nvidia(-srv)?-//')
    if [ -n "$ver" ] && [ ! -f "/lib/firmware/nvidia/$ver/$(basename "$gsp")" ]; then
      sudo install -d -m 0755 "/lib/firmware/nvidia/$ver"
      sudo install -m 0644 "$gsp" "/lib/firmware/nvidia/$ver/$(basename "$gsp")"
    fi
  done
done
# Warn early when a host has non-580 stock GSP firmware (e.g. 595/620) but lacks the
# 580.178.04 / 580.196.07 GSP-RM blobs required by default ga10x_gsp=1 (#501).
if [ ! -f /lib/firmware/nvidia/580.178.04/gsp_ga10x.bin ] && \
   [ ! -f /lib/firmware/nvidia/580.196.07/gsp_ga10x.bin ]; then
  other_gsp=$(ls /lib/firmware/nvidia/*/gsp_ga10x.bin 2>/dev/null | head -n 1 || true)
  if [ -n "$other_gsp" ]; then
    echo "WARN: /lib/firmware/nvidia/580.178.04/gsp_ga10x.bin not found (only found $other_gsp)." >&2
    echo "      Do NOT copy a 595/620 blob into 580.178.04/; extract genuine 580.178.04 gsp_ga10x.bin" >&2
    echo "      (or gsp_tu10x.bin for Turing/GA100) from NVIDIA-Linux-x86_64-580.178.04.run." >&2
  fi
fi

# The Linux firmware package supplies GP107's graphics initialization lists.
firmware_config=
for config in "/boot/config-$KREL" "/lib/modules/$KREL/build/.config" /proc/config.gz; do
  if [[ "$config" == /proc/config.gz && "$KREL" != "$RUNNING_KREL" ]]; then
    continue
  fi
  [ -r "$config" ] || continue
  if [[ "$config" == *.gz ]]; then
    firmware_config=$(gzip -dc -- "$config") || continue
  else
    firmware_config=$(<"$config") || continue
  fi
  break
done
firmware_roots=()
firmware_path_param=/sys/module/firmware_class/parameters/path
if [[ "$KREL" == "$RUNNING_KREL" && -r "$firmware_path_param" ]]; then
  firmware_path=$(<"$firmware_path_param")
  if [[ -n "$firmware_path" ]]; then
    firmware_roots+=("$firmware_path")
  fi
fi
firmware_roots+=("/lib/firmware/updates/$KREL" /lib/firmware/updates "/lib/firmware/$KREL" /lib/firmware)
usable_firmware_file() {
  [ -f "$1" ] && [ -s "$1" ] && [ -r "$1" ]
}
for dev in /sys/bus/pci/devices/*; do
  [ -r "$dev/vendor" ] && [ -r "$dev/device" ] || continue
  [ "$(<"$dev/vendor")" = "0x10de" ] || continue
  case "$(<"$dev/device")" in
    0x1c[89a-f][0-9a-f]) ;;
    *) continue ;;
  esac
  for asset in sw_nonctx.bin sw_ctx.bin sw_bundle_init.bin sw_method_init.bin; do
    found=0
    for fwroot in "${firmware_roots[@]}"; do
      base="$fwroot/nvidia/gp107/gr/$asset"
      if usable_firmware_file "$base" ||
         { usable_firmware_file "$base.zst" && grep -qx 'CONFIG_FW_LOADER_COMPRESS_ZSTD=y' <<<"$firmware_config"; } ||
         { usable_firmware_file "$base.xz" && grep -Eqx 'CONFIG_FW_LOADER_COMPRESS(_XZ)?=y' <<<"$firmware_config" &&
           ! grep -q '^# CONFIG_FW_LOADER_COMPRESS_XZ is not set$' <<<"$firmware_config"; }; then
        found=1
        break
      fi
    done
    if [ "$found" -eq 0 ]; then
      echo "WARN: GP107 CUDA needs nvidia/gp107/gr/$asset in a format supported by the target kernel." >&2
      if [ -z "$firmware_config" ]; then
        echo "WARN: could not verify compressed firmware support for $KREL." >&2
      fi
    fi
  done
  break
done
sudo install -d -m 0755 "$INSTALL_DIR"
for ko in "${KO_FILES[@]}"; do
  sudo install -m 0644 "$ko" "$INSTALL_DIR/"
done
sudo depmod -a "$KREL"

if [ "$CONFIGURE_MODPROBE" = "1" ]; then
  echo "== configure modprobe & autoload =="
  {
    cat <<'EOF'
# Managed by nvdriver ./install.sh (set CONFIGURE_MODPROBE=0 to opt out)
blacklist nouveau
blacklist nvidia
blacklist nvidia_drm
blacklist nvidia_modeset
blacklist nvidia_uvm
install nvidia /bin/false
install nvidia_drm /bin/false
install nvidia_modeset /bin/false
install nvidia_uvm /bin/false
alias char-major-195-* nvidia_rs
EOF
    printf 'options nvidia_rs %s\n' "$MODPROBE_ARGS"
    if [ "$LOAD_DESKTOP_KMS" = "1" ] && [ "$HAS_DRM_KO" = "1" ]; then
      echo "options nvidia_rs_drm modeset=1"
    fi
  } | sudo tee /etc/modprobe.d/nvdriver.conf >/dev/null
  {
    echo "nvidia_rs"
    if [ "$LOAD_DESKTOP_KMS" = "1" ]; then
      if [ "$HAS_MODESET_KO" = "1" ]; then
        echo "nvidia_rs_modeset"
      fi
      if [ "$HAS_DRM_KO" = "1" ]; then
        echo "nvidia_rs_drm"
      fi
    fi
    if [ "$BUILD_BRIDGES" = "1" ]; then
      echo "nvidia_rs_uvm_bridge"
      echo "nvidia_rs_modeset_bridge"
    fi
  } | sudo tee /etc/modules-load.d/nvdriver.conf >/dev/null
fi

if [ "$CONFIGURE_UDEV" = "1" ]; then
  echo "== configure udev permissions (real bind-mounted /dev/nvidia* nodes via systemd) =="
  sudo tee /etc/udev/rules.d/70-nvdriver.rules >/dev/null <<'EOF'
# Managed by nvdriver ./install.sh (set CONFIGURE_UDEV=0 to opt out)
# Note: /dev/nvidia* symlinks are intentionally omitted because nvidia-ctk cdi generate skips
# symlinks (#158); nvdriver-devnodes.service creates real bind mounts at boot.
# /dev/char/195:* symlinks are published so NVML char-major-195 lookups succeed (#178).
KERNEL=="nvidia-rs-rmapi-ctl", MODE="0666", SYMLINK+="char/195:255"
KERNEL=="nvidia-rs-uvm", MODE="0666", SYMLINK+="char/504:0"
KERNEL=="nvidia-rs-modeset", MODE="0666", SYMLINK+="char/195:254"
KERNEL=="nvidia-rs-rmapi-gpu[0-9]*", MODE="0666", SYMLINK+="char/195:%n"
# Standalone DRM KMS/render nodes exposed by nvidia_rs_drm
SUBSYSTEM=="drm", KERNEL=="card[0-9]*", DRIVERS=="nvidia_rs", MODE="0660"
SUBSYSTEM=="drm", KERNEL=="renderD[0-9]*", DRIVERS=="nvidia_rs", MODE="0666"
SUBSYSTEM=="drm", KERNEL=="card[0-9]*|renderD[0-9]*", DRIVERS=="nvidia_rs", TEST!="/etc/udev/rules.d/62-nvdriver-dev.rules", TEST!="/run/udev/rules.d/62-nvdriver-dev.rules", TAG+="uaccess"
EOF
  sudo udevadm control --reload-rules 2>/dev/null || true
fi

if [ "$BIND_DEV_NODES" = "1" ] && command -v systemctl >/dev/null 2>&1; then
  echo "== install boot-time /dev/nvidia* bind-mount service (Docker/CDI compatible) =="
  sudo install -m 0755 tools/bind_dev_nodes.sh /usr/local/sbin/nvdriver-bind-dev-nodes
  sudo tee /etc/systemd/system/nvdriver-devnodes.service >/dev/null <<'EOF'
[Unit]
Description=Bind-mount nvidia_rs character devices onto /dev/nvidia*
After=systemd-modules-load.service systemd-udev-trigger.service
Before=docker.service containerd.service nvidia-cdi-refresh.service nvidia-persistenced.service

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStartPre=/bin/sh -c 'for i in $(seq 1 60); do [ -c /dev/nvidia-rs-rmapi-ctl ] && exit 0; sleep 1; done; exit 1'
ExecStart=/usr/local/sbin/nvdriver-bind-dev-nodes --bind
ExecStop=/usr/local/sbin/nvdriver-bind-dev-nodes --unbind

[Install]
WantedBy=multi-user.target
EOF
  sudo systemctl daemon-reload 2>/dev/null || true
  sudo systemctl enable nvdriver-devnodes.service 2>/dev/null || true

  # If NVIDIA Container Toolkit's nvidia-cdi-refresh.service is present, ensure the
  # generated CDI spec includes a read-only /dev/char bind mount so NVML inside
  # containers can resolve misc-major nvidia_rs nodes (#159).
  if systemctl list-unit-files nvidia-cdi-refresh.service 2>/dev/null | grep -q nvidia-cdi-refresh; then
    if ! python3 -c 'import yaml' >/dev/null 2>&1; then
      echo "WARN: NVIDIA CDI integration requires PyYAML for python3. Install it and restart nvidia-cdi-refresh.service." >&2
    fi
    sudo install -m 0755 tools/patch_cdi.py /usr/local/sbin/nvdriver-cdi-patch
    sudo install -d -m 0755 /etc/systemd/system/nvidia-cdi-refresh.service.d
    sudo tee /etc/systemd/system/nvidia-cdi-refresh.service.d/10-nvdriver-dev-char.conf >/dev/null <<'EOF'
[Unit]
After=nvdriver-devnodes.service
[Service]
ExecStartPost=-/usr/local/sbin/nvdriver-cdi-patch /var/run/cdi/nvidia.yaml
EOF
    sudo systemctl daemon-reload 2>/dev/null || true
  fi
fi

echo "== reload =="
# shellcheck disable=SC2086
sudo modprobe nvidia_rs $MODPROBE_ARGS
if [ "$LOAD_DESKTOP_KMS" = "1" ]; then
  if [ "$HAS_MODESET_KO" = "1" ]; then
    sudo modprobe nvidia_rs_modeset
  fi
  if [ "$HAS_DRM_KO" = "1" ]; then
    sudo modprobe nvidia_rs_drm modeset=1
  fi
fi
if [ "$BUILD_BRIDGES" = "1" ]; then
  sudo modprobe nvidia_rs_uvm_bridge || true
  sudo modprobe nvidia_rs_modeset_bridge || true
fi
if [ "$BIND_DEV_NODES" = "1" ]; then
  if [ -d /sys/module/nvidia ] && [ ! -L /sys/module/nvidia ]; then
    # bind_dev_nodes.sh refuses to cover the stock driver's nodes; failing here under set -e would skip
    # the verify step after the host configuration above has already been written.
    echo "WARN: stock nvidia is still loaded; /dev/nvidia* not bound now; nvdriver-devnodes.service binds them on the next boot, once the blacklist keeps stock nvidia out." >&2
    echo "      On a host that keeps stock nvidia for another GPU, run ./uninstall.sh (or remove /etc/modprobe.d/nvdriver.conf and disable nvdriver-devnodes.service) before rerunning with BIND_DEV_NODES=0 CONFIGURE_MODPROBE=0." >&2
  else
    sudo bash tools/bind_dev_nodes.sh --bind
  fi
fi

echo "== verify =="
loaded=$(modinfo -n nvidia_rs)
built_src=$(modinfo -F srcversion kernel-open/nvidia_rs.ko)
loaded_src=$(cat /sys/module/nvidia_rs/srcversion 2>/dev/null || true)
echo "module file: $loaded"
echo "built srcversion: $built_src, loaded: $loaded_src"
[ -n "$loaded_src" ] && [ "$built_src" = "$loaded_src" ] || {
  echo "ABORT: loaded nvidia_rs srcversion differs from freshly built module" >&2
  exit 1
}
echo "nvdriver installed and verified."
if [ "$PERSISTENCED_WAS_ACTIVE" = "1" ]; then
  sudo systemctl start nvidia-persistenced 2>/dev/null || echo "WARN: nvidia-persistenced did not restart; check 'systemctl status nvidia-persistenced'." >&2
fi

install_volta_forever
