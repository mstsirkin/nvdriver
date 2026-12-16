"""Exercise installer configuration and pre-GSP firmware staging in a private namespace."""
import lzma
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
SANDBOX_PATH = "/usr/bin:/bin"
ZSTD = shutil.which("zstd", path=SANDBOX_PATH)
PACKS = ("gv100.fw", "gm20x.fw", "gp100.fw", "gp10x.fw", "gp107-acr.fw", "gp107-pmu.fw", "gp107-nvenc.fw")
FIRMWARE = Path("nvidia-rs/580.178.04")
STAGED = Path("target/firmware") / FIRMWARE
RM_OBJECT = Path("nvidia-580.178.04/nvidia/nv-kernel.o_binary")
def pack_contents(name, phase):
    return f"{phase}:{name}".encode() if name.startswith("gp107-") else phase.encode()


HOOKS = r"""
make() { :; }
cat() {
    if [ "${FIRMWARE_PATH_READ_FAILS:-0}" = 1 ] &&
       [ "$*" = "-- /sys/module/firmware_class/parameters/path" ]; then
        return 1
    fi
    command cat "$@"
}
timeout() {
    if [ "${XZ_DECODE_TIMEOUT:-0}" = 1 ] && [ "$*" = "5s xz -dc --single-stream --memlimit-decompress=64MiB" ]; then
        local input
        input=$(readlink /proc/self/fd/0)
        printf '%s\n' "$input" >> /work/xz-decode-attempts
        case "$input" in */updates/nvidia/gp107/gr/sw_ctx.bin.xz) return 124 ;; esac
    fi
    command timeout "$@"
}
lsmod() { :; }
mokutil() { return 1; }
mountpoint() { return 1; }
systemctl() {
    if [ "${PERSISTENCE_QUERY_FAILS:-0}" = 1 ]; then return 1; fi
    case "$*" in
        'show -p ActiveState --value nvidia-persistenced') echo inactive ;;
        *) return 1 ;;
    esac
}
modinfo() { echo fixture; }
sha256sum() {
    # GPU firmware is unavailable in CI. Give the staged/extracted fixture the
    # matching canonical digest and reject other contents, including truncation.
    local digest file pack
    [ "$*" = '--check --status -' ] && read -r digest file || return 1
    case "$digest" in
        c2384e47382b3cd0ea79abdc48c555c1d737574057c04ab0cb317c98057aa5d8) pack=gp107-acr.fw ;;
        a5c3d2106e2391b9ba83e73968d5c8a11792b73313927d07658142893ea4de4a) pack=gp107-pmu.fw ;;
        c51e497a669a31e97a96d69b0901418d6c9a3771f623a5af4281cbf69805eed8) pack=gp107-nvenc.fw ;;
        *) return 1 ;;
    esac
    case "$(cat -- "$file")" in
        "staged:$pack"|"extracted:$pack") return 0 ;;
    esac
    return 1
}
sudo() {
    if [ -n "${LIMIT_PACKS:-}" ] && [ "$1" = install ] && [ "$2" = -m ]; then
        local count
        count=$(find /lib/firmware -type f \( -name '*.fw' -o -name 'gsp_*.bin' \) -printf x | wc -c)
        if [ "${LIMIT_PACKS}" = 6 ]; then
            case "${!#}" in
                /lib/firmware/*|/lib/modules/*)
                    if [ -f /work/module-writes ]; then
                        count=$((count + $(wc -l < /work/module-writes)))
                    fi ;;
                *) count=0 ;;
            esac
        elif [[ "${!#}" != /lib/firmware/* ]]; then
            count=0
        fi
        if [ "$count" -ge "$LIMIT_PACKS" ]; then
            echo 'fixture: No space left on device' >&2
            return 1
        fi
    fi
    case "$1:${!#}" in
        install:/lib/firmware/*)
            if [[ "${4:-}" = */gp107-nvenc.fw ]]; then
                case "${OPTIONAL_COPY:-normal}" in
                    failed) printf 'partial' > "${!#}"; return 1 ;;
                    corrupt) printf 'partial' > "${!#}"; return 0 ;;
                    interrupted) "$@" && kill -TERM "$$"; return 1 ;;
                    interrupted_cleanup) printf 'partial' > "${!#}"; return 1 ;;
                esac
            fi
            "$@" ;;
        mktemp:/lib/firmware/*|mkdir:/lib/firmware/*)
            if [[ "${!#}" == */gp107-nvenc.fw.* ]]; then
                case "${OPTIONAL_COPY:-}" in
                    interrupted_create) "$@" >/dev/null && kill -TERM "$$"; return 1 ;;
                    child_interrupted_create) "$@" >/dev/null || return; return 143 ;;
                esac
            fi
            "$@" ;;
        /usr/bin/python3:.owner.*)
            if [[ "${@: -2:1}" == */gp107-nvenc.fw.* && "${3:-}" != remove ]]; then
                case "${OPTIONAL_COPY:-}" in
                    interrupted_create) "$@" && kill -TERM "$$"; return 1 ;;
                    child_interrupted_create) "$@" || return; return 143 ;;
                    collision) mkdir "${@: -2:1}" && printf 'foreign' > "${@: -2:1}/pack" ;;
                    marker_create_fails)
                        { cat /work/staging-failure.py; cat; } | "$@"
                        return ;;
                    signal_child)
                        { cat /work/staging-signal.py; cat; } | "$@"
                        return ;;
                esac
            elif [[ "${@: -2:1}" == */gp107-nvenc.fw.* && "${OPTIONAL_COPY:-}" = cleanup_fails && ! -e /work/cleanup-failed ]]; then
                touch /work/cleanup-failed
                return 1
            elif [[ "${@: -2:1}" == */gp107-nvenc.fw.* && "${OPTIONAL_COPY:-}" = marker_recovery ]]; then
                { cat /work/staging-failure.py; cat; } | "$@"
                return
            elif [[ "${@: -2:1}" == */gp107-nvenc.fw.* && "${OPTIONAL_COPY:-}" = interrupted_cleanup ]]; then
                { cat /work/staging-signal.py; cat; } | "$@"
                return
            fi
            "$@" ;;
        rm:/lib/firmware/*.owner.*)
            if [[ "${!#}" == */gp107-nvenc.fw.*/* && "${OPTIONAL_COPY:-}" = interrupted_cleanup ]]; then
                "$@" && kill -TERM "$$"
                return
            fi
            "$@" ;;
        mv:/lib/firmware/*|rm:/lib/firmware/*|rmdir:/lib/firmware/*) "$@" ;;
        modprobe:*)
            if [ "$2" = nvidia_rs ]; then
                shift 2
                printf '%s\n' "$@" > /work/modprobe-args
            fi ;;
        tee:/etc/modprobe.d/nvdriver.conf) cat > /work/modprobe.conf ;;
        tee:/etc/modules-load.d/nvdriver.conf|tee:/etc/systemd/system/nvdriver-devnodes.service)
            cat >/dev/null ;;
        bash:--list-bound)
            [ "$#" = 3 ] && [ "$2" = tools/bind_dev_nodes.sh ] || return 1
            if [ "${STOCK_WITH_ALIAS:-0}" = 1 ]; then printf 'nvidia-uvm\n'; fi ;;
        bash:nvidia-uvm) NV_RS_BIND_ALLOW_NONHOST_NS=1 "$@" ;;
        umount:*) touch /work/alias-unmounted ;;

        install:/lib/modules/*)
            if [ "$2" = -m ]; then printf '%s\n' "$4" >> /work/module-writes; fi ;;
        install:*|systemctl:*|depmod:*|bash:--bind) return 0 ;;
        *) echo "unexpected sudo command: $*" >&2; return 98 ;;
    esac
}
"""


STAGING_SIGNAL = """
import os
from pathlib import Path
import signal

if os.environ["OPTIONAL_COPY"] == "signal_child":
    mkdir = Path.mkdir
    def mkdir_then_signal(path, *args, **kwargs):
        mkdir(path, *args, **kwargs)
        os.kill(os.getpid(), signal.SIGTERM)
    Path.mkdir = mkdir_then_signal
else:
    unlink = Path.unlink
    def unlink_then_signal(path, *args, **kwargs):
        unlink(path, *args, **kwargs)
        if path.name.startswith(".owner."):
            os.kill(os.getpid(), signal.SIGTERM)
            os.kill(int(os.environ["INSTALLER_PID"]), signal.SIGTERM)
    Path.unlink = unlink_then_signal
"""


STAGING_FAILURE = """
import os
import errno
from pathlib import Path

rmdir = Path.rmdir
symlink_to = Path.symlink_to
failed = Path("/work/cleanup-failed")

def fail_once(path):
    if not failed.exists():
        failed.touch()
        if any(marker.is_symlink() for marker in path.parent.glob(".owner.*")):
            Path("/work/marker-preserved-at-rmdir").touch()
        raise OSError(errno.EROFS, "fixture staging rmdir")
    return rmdir(path)

def refuse_marker_recreation(path, *args, **kwargs):
    if path.name.startswith(".owner.") and failed.exists():
        raise OSError(errno.EROFS, "fixture owner recreation")
    return symlink_to(path, *args, **kwargs)

def refuse_marker_creation(path, *args, **kwargs):
    raise OSError(errno.EROFS, "fixture marker creation")

if os.environ["OPTIONAL_COPY"] == "marker_create_fails":
    Path.symlink_to = refuse_marker_creation
else:
    Path.symlink_to = refuse_marker_recreation
Path.rmdir = fail_once
"""


class InstallPreGspFirmware(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        bwrap = shutil.which("bwrap")
        if not bwrap:
            raise unittest.SkipTest("requires bubblewrap")
        cls.sandbox = [
            bwrap, "--unshare-all", "--die-with-parent", "--cap-drop", "ALL",
            "--ro-bind", "/usr", "/usr", "--symlink", "usr/bin", "/bin",
            "--symlink", "usr/lib", "/lib", "--symlink", "usr/lib64", "/lib64",
            # On Debian, /usr/bin/awk goes through /etc/alternatives/awk.
            "--ro-bind-try", "/etc/alternatives/awk", "/etc/alternatives/awk",
        ]
        probe = subprocess.run([*cls.sandbox, "/usr/bin/true"], capture_output=True, timeout=15)
        if probe.returncode:
            raise unittest.SkipTest("requires unprivileged user namespaces")

    def exercise(self, staged, extract="1", *, bulk_fails=False, existing_encoder=False, truncated=(), nonctx=None, nonctx_warning=False, gr_asset="sw_nonctx.bin", compressed_xz=False, xz_checks=None, xz_filters=None, firmware_diagnostic=None, zstd_fixtures=None, plain_fixtures=None, size_check_notice=False,
                 corrupt_xz_check=False, xz_decode_failed=None, unreadable_firmware=None, non_directory=None, firmware_path=None, xz_trailing=b"", oversized_compressed=None, truncated_xz_root=None, **settings):
        with tempfile.TemporaryDirectory() as td:
            work = Path(td)
            shutil.copyfile(ROOT / "install.sh", work / "install.sh")
            (work / "hooks.sh").write_text(HOOKS + '\nexport INSTALLER_PID=$$\n')
            (work / "staging-signal.py").write_text(STAGING_SIGNAL)
            (work / "staging-failure.py").write_text(STAGING_FAILURE)
            (work / "boot").mkdir()
            (work / "run").mkdir()
            if settings.get("SYSTEMD_BOOTED", "1") == "1":
                (work / "run/systemd/system").mkdir(parents=True)
            if compressed_xz or zstd_fixtures:
                release = subprocess.check_output(["uname", "-r"], text=True).strip()
                config = work / "boot" / f"config-{release}"
                flags = ""
                if compressed_xz:
                    flags += "CONFIG_FW_LOADER_COMPRESS_XZ=y\nCONFIG_XZ_DEC_X86=y\n"
                if zstd_fixtures:
                    flags += "CONFIG_FW_LOADER_COMPRESS_ZSTD=y\n"
                config.write_text(flags)
            stock_with_alias = settings.get("STOCK_WITH_ALIAS") == "1"
            device_options = []
            if stock_with_alias:
                (work / "sys/module/nvidia_uvm").mkdir(parents=True)
                device_options = ["--dev-bind", "/dev/null", "/dev/nvidia-rs-uvm"]
            if firmware_path is not None:
                param = work / "sys/module/firmware_class/parameters/path"
                param.parent.mkdir(parents=True)
                param.write_text(firmware_path + "\n")
            if nonctx is not None:
                device = work / "sys/bus/pci/devices/0000:01:00.0"
                device.mkdir(parents=True)
                (device / "vendor").write_text("0x10de\n")
                (device / "device").write_text("0x1cba\n")
                for directory, size in nonctx:
                    gr = work / "firmware" / directory / "nvidia/gp107/gr"
                    gr.mkdir(parents=True)
                    if plain_fixtures and directory in plain_fixtures:
                        (gr / gr_asset).write_bytes(plain_fixtures[directory])
                    if compressed_xz:
                        check = (xz_checks or {}).get(directory, lzma.CHECK_CRC32)
                        payload = bytearray(lzma.compress(b"x" * size, check=check, filters=xz_filters))
                        if corrupt_xz_check is True or corrupt_xz_check == directory:
                            # The block CRC32 immediately precedes the index.
                            index_size = (int.from_bytes(payload[-8:-4], "little") + 1) * 4
                            payload[-12 - index_size - 4] ^= 1
                        if directory == truncated_xz_root:
                            del payload[-1:]
                        (gr / (gr_asset + ".xz")).write_bytes(payload + xz_trailing)
                    if zstd_fixtures and directory in zstd_fixtures:
                        (gr / (gr_asset + ".zst")).write_bytes(zstd_fixtures[directory])
                    elif not compressed_xz and not (plain_fixtures and directory in plain_fixtures):
                        with (gr / gr_asset).open("wb") as asset:
                            asset.truncate(size)
            if oversized_compressed is not None:
                directory, suffix = oversized_compressed
                path = work / "firmware" / directory / "nvidia/gp107/gr" / (gr_asset + suffix)
                path.parent.mkdir(parents=True, exist_ok=True)
                with path.open("ab") as asset:
                    asset.truncate(1 << 31)
            if non_directory is not None:
                blocker = work / "firmware" / non_directory
                blocker.parent.mkdir(parents=True, exist_ok=True)
                blocker.touch()
            (work / "sys/module/nvidia_rs").mkdir(parents=True)
            (work / "sys/module/nvidia_rs/srcversion").write_text("fixture\n")
            (work / "firmware" / FIRMWARE).mkdir(parents=True)
            if existing_encoder:
                (work / "firmware" / FIRMWARE / "gp107-nvenc.fw").write_bytes(b"installed")
            object_path = Path("nvidia-local/nvidia/nv-kernel.o_binary") if bulk_fails else RM_OBJECT
            obj = work / "src" / object_path
            obj.parent.mkdir(parents=True)
            obj.touch()
            if settings.get("LIMIT_PACKS") in {"5", "6"}:
                gsp = obj.parent.parent / "firmware/gsp_fixture.bin"
                gsp.parent.mkdir()
                gsp.write_bytes(b"required gsp")
            if staged:
                (work / STAGED).mkdir(parents=True, exist_ok=True)
            for name in staged:
                (work / STAGED / name).write_bytes(b"x" if name in truncated else pack_contents(name, "staged"))
            (work / "tools").mkdir()
            shutil.copyfile(ROOT / "tools/bind_dev_nodes.sh", work / "tools/bind_dev_nodes.sh")
            (work / "tools/extract_gv100_firmware.py").write_text(f"""
from pathlib import Path
import sys

with Path("extract-args").open("a") as log:
    print(*sys.argv[1:], file=log)
family = sys.argv[-1].removeprefix("--")
stage = Path({str(STAGED)!r})
stage.mkdir(parents=True, exist_ok=True)
if family == "all" and {bulk_fails!r}:
    (stage / "gv100.fw").write_bytes(b"extracted")
    raise PermissionError("reports directory is read-only")
for name in {PACKS!r} if family == "all" else (f"{{family}}.fw",):
    contents = f"extracted:{{name}}" if name.startswith("gp107-") else "extracted"
    (stage / name).write_bytes(contents.encode())
""")
            options = []
            for name, value in {"BIND_DEV_NODES": "0", "CONFIGURE_MODPROBE": "0", **settings}.items():
                if value is not None:
                    options.extend(["--setenv", name, value])
            unreadable = None
            if unreadable_firmware is not None:
                unreadable = work / "firmware" / unreadable_firmware
                unreadable.chmod(0)
            try:
                proc = subprocess.run([
                    *self.sandbox, "--proc", "/proc", "--dev", "/dev", *device_options, "--tmpfs", "/tmp",
                    "--ro-bind", str(work / "sys"), "/sys",
                    "--ro-bind", str(work / "boot"), "/boot",
                    "--ro-bind", str(work / "run"), "/run",
                    "--ro-bind", str(work / "src"), "/usr/src",
                    "--bind", str(work / "firmware"), "/usr/lib/firmware",
                    "--bind", str(work), "/work", "--chdir", "/work", "--clearenv",
                    "--setenv", "PATH", SANDBOX_PATH, "--setenv", "BASH_ENV", "/work/hooks.sh",
                    "--setenv", "BUILD_BRIDGES", "0", "--setenv", "CONFIGURE_UDEV", "0",
                    "--setenv", "SKIP_VOLTA_FOREVER", "1", "--setenv", "EXTRACT_FIRMWARE", extract,
                    *options,
                    "/bin/bash", "/work/install.sh",
                ], capture_output=True, text=True, timeout=15)
            finally:
                if unreadable is not None:
                    unreadable.chmod(0o700)
            if stock_with_alias:
                self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
                self.assertIn("stock NVIDIA kernel module (nvidia/nvidia_uvm/nvidia_drm) is loaded", proc.stderr)
                self.assertIn("could not verify rollback restoration", proc.stderr)
                self.assertFalse((work / "alias-unmounted").exists())
                self.assertFalse((work / "modprobe-args").exists())
                return
            if settings.get("PERSISTENCE_QUERY_FAILS") == "1" and settings.get("SYSTEMD_BOOTED", "1") == "1":
                self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
                self.assertIn("cannot read the nvidia-persistenced state", proc.stderr)
                self.assertFalse((work / "module-writes").exists())
                return
            if nonctx is not None:
                self.assertEqual(f"GP107 CUDA needs nvidia/gp107/gr/{gr_asset}" in proc.stderr,
                                 nonctx_warning, proc.stderr)
            if size_check_notice:
                self.assertIn("record contents are validated by the driver", proc.stdout)
            if firmware_diagnostic is not None:
                self.assertIn(firmware_diagnostic, proc.stderr)
            if xz_decode_failed is not None:
                self.assertEqual("could not check the decoded contents" in proc.stderr,
                                 xz_decode_failed, proc.stderr)
            if settings.get("XZ_DECODE_TIMEOUT") == "1":
                attempts = (work / "xz-decode-attempts").read_text().splitlines()
                self.assertEqual(len(attempts), 1, attempts)
                self.assertTrue(attempts[0].endswith("/updates/nvidia/gp107/gr/sw_ctx.bin.xz"), attempts)
            interrupted = settings.get("OPTIONAL_COPY") in {
                "interrupted", "interrupted_create", "interrupted_cleanup",
            }
            if interrupted:
                self.assertIn(proc.returncode, {-15, 143}, proc.stdout + proc.stderr)
                self.assertFalse((work / "modprobe-args").exists())
                self.assertEqual(list((work / "firmware" / FIRMWARE).glob("*.fw.*")), [])
            else:
                self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            if settings.get("OPTIONAL_COPY") in {"failed", "corrupt", "child_interrupted_create", "signal_child", "marker_create_fails"} or "LIMIT_PACKS" in settings:
                self.assertIn("could not install optional firmware", proc.stderr)
                self.assertEqual(list((work / "firmware" / FIRMWARE).glob("*.fw.*")), [])
            if settings.get("OPTIONAL_COPY") in {"cleanup_fails", "marker_recovery"}:
                self.assertTrue((work / "cleanup-failed").exists())
                self.assertIn("could not clean up firmware staging directory", proc.stderr)
                self.assertEqual(list((work / "firmware" / FIRMWARE).glob("*.fw.*")), [])
            if settings.get("OPTIONAL_COPY") == "marker_recovery":
                self.assertTrue((work / "marker-preserved-at-rmdir").exists())
            self.assertEqual(list((work / "firmware" / FIRMWARE).glob(".owner.*")), [])
            args = work / "extract-args"
            installed = {pack.name: pack.read_bytes()
                         for pack in (work / "firmware" / FIRMWARE).glob("*.fw")}
            if settings.get("LIMIT_PACKS") in {"5", "6"}:
                self.assertEqual((work / "firmware/nvidia/580.178.04/gsp_fixture.bin").read_bytes(), b"required gsp")
            if settings.get("LIMIT_PACKS") == "6":
                self.assertEqual((work / "module-writes").read_text().splitlines(), ["kernel-open/nvidia_rs.ko"])
            if settings.get("OPTIONAL_COPY") == "collision":
                self.assertIn("could not install optional firmware", proc.stderr)
                contents = [entry.read_bytes() for entry in (work / "firmware" / FIRMWARE).glob("gp107-nvenc.fw.*/pack")]
                self.assertEqual(contents, [b"foreign"])
            config = work / "modprobe.conf"
            return (args.read_text().splitlines() if args.exists() else [], installed,
                    (work / "modprobe-args").read_text().splitlines() if not interrupted else [],
                    config.read_text() if config.exists() else None)

    def assert_extracts_missing_packs(self, staged, families):
        args, installed, _, _ = self.exercise(staged)
        self.assertEqual(args, [
            f"--rm-object /usr/src/{RM_OBJECT} " +
            (f"--{family}" if family.startswith("gp107-") else f"--family {family}")
            for family in families
        ])
        self.assertEqual(installed, {
            name: pack_contents(name, "staged" if name in staged else "extracted") for name in PACKS
        })

    def test_extracts_when_any_pack_is_missing(self):
        for missing in PACKS:
            with self.subTest(missing=missing):
                self.assert_extracts_missing_packs(
                    [name for name in PACKS if name != missing], [Path(missing).stem]
                )

    def test_extracts_maxwell_and_pascal_when_only_volta_is_staged(self):
        self.assert_extracts_missing_packs(["gv100.fw"], ["gm20x", "gp100", "gp10x", "gp107-acr", "gp107-pmu", "gp107-nvenc"])

    def test_extracts_with_no_staging_directory(self):
        self.assert_extracts_missing_packs([], ["all"])

    def test_retries_missing_packs_against_same_object_after_partial_bulk_failure(self):
        args, installed, _, _ = self.exercise([], bulk_fails=True)
        prefix = "--rm-object /usr/src/nvidia-local/nvidia/nv-kernel.o_binary "
        self.assertEqual(args, [prefix + selection for selection in (
            "--family all", "--family gm20x", "--family gp100", "--family gp10x",
            "--gp107-acr", "--gp107-pmu", "--gp107-nvenc",
        )])
        self.assertEqual(installed, {name: pack_contents(name, "extracted") for name in PACKS})

    def test_skips_extraction_when_all_packs_are_staged(self):
        args, installed, _, _ = self.exercise(PACKS)
        self.assertEqual(args, [])
        self.assertEqual(installed, {name: pack_contents(name, "staged") for name in PACKS})

    def test_extraction_opt_out_still_installs_staged_packs(self):
        args, installed, _, _ = self.exercise(["gv100.fw"], extract="0")
        self.assertEqual(args, [])
        self.assertEqual(installed, {"gv100.fw": b"staged"})

    def test_failed_optional_copy_still_loads_driver(self):
        for existing in (False, True):
            with self.subTest(existing=existing):
                _, installed, _, _ = self.exercise(
                    ["gp107-nvenc.fw", "gp10x.fw"], extract="0",
                    existing_encoder=existing, OPTIONAL_COPY="failed",
                )
                expected = {"gp10x.fw": b"staged"}
                if existing:
                    expected["gp107-nvenc.fw"] = b"installed"
                self.assertEqual(installed, expected)

    def test_successful_copy_with_invalid_bytes_preserves_installed_pack(self):
        _, installed, _, _ = self.exercise(
            PACKS, extract="0", existing_encoder=True, OPTIONAL_COPY="corrupt",
        )
        expected = {name: pack_contents(name, "staged") for name in PACKS}
        expected["gp107-nvenc.fw"] = b"installed"
        self.assertEqual(installed, expected)

    def test_interrupted_copy_cleans_up_temporary_pack(self):
        _, installed, _, _ = self.exercise(
            PACKS, extract="0", existing_encoder=True, OPTIONAL_COPY="interrupted",
        )
        self.assertEqual(installed["gp107-nvenc.fw"], b"installed")

    def test_required_packs_fit_before_optional_packs(self):
        _, installed, _, _ = self.exercise(PACKS, extract="0", LIMIT_PACKS="4")
        self.assertEqual(installed, dict.fromkeys(
            ("gv100.fw", "gm20x.fw", "gp100.fw", "gp10x.fw"), b"staged",
        ))

    def test_required_module_fits_before_optional_packs(self):
        _, installed, _, _ = self.exercise(PACKS, extract="0", LIMIT_PACKS="6")
        self.assertEqual(set(installed), set(PACKS[:4]))

    def test_preexisting_staging_directory_is_preserved(self):
        _, installed, _, _ = self.exercise(
            PACKS, extract="0", existing_encoder=True, OPTIONAL_COPY="collision",
        )
        self.assertEqual(installed["gp107-nvenc.fw"], b"installed")

    def test_required_gsp_blob_fits_before_optional_packs(self):
        _, installed, _, _ = self.exercise(PACKS, extract="0", LIMIT_PACKS="5")
        self.assertEqual(set(installed), set(PACKS[:4]))

    def test_child_interruption_after_creation_cleans_up_pack(self):
        _, installed, _, _ = self.exercise(
            PACKS, extract="0", existing_encoder=True, OPTIONAL_COPY="child_interrupted_create",
        )
        self.assertEqual(installed["gp107-nvenc.fw"], b"installed")

    def test_interrupted_temporary_creation_cleans_up_pack(self):
        _, installed, _, _ = self.exercise(
            PACKS, extract="0", existing_encoder=True, OPTIONAL_COPY="interrupted_create",
        )
        self.assertEqual(installed["gp107-nvenc.fw"], b"installed")

    def test_signal_during_temporary_creation_preserves_encoder(self):
        _, installed, _, _ = self.exercise(
            PACKS, extract="0", existing_encoder=True, OPTIONAL_COPY="signal_child",
        )
        self.assertEqual(installed["gp107-nvenc.fw"], b"installed")

    def test_signal_during_temporary_cleanup_leaves_no_directory(self):
        _, installed, _, _ = self.exercise(
            PACKS, extract="0", existing_encoder=True, OPTIONAL_COPY="interrupted_cleanup",
        )
        self.assertEqual(installed["gp107-nvenc.fw"], b"installed")

    def test_stock_uvm_with_mounted_alias_aborts_before_detachment(self):
        for unload in ("0", "1"):
            with self.subTest(unload=unload):
                self.exercise(PACKS, STOCK_WITH_ALIAS="1", UNLOAD_STOCK=unload)

    def test_plain_nonctx_requires_complete_rows_within_the_loader_limit(self):
        for size in (0, 1, 9, 32776):
            with self.subTest(size=size):
                self.exercise(PACKS, nonctx=[("", size)], nonctx_warning=True)
        for size in (8, 32768):
            with self.subTest(size=size):
                self.exercise(PACKS, nonctx=[("", size)])

    def test_invalid_nonctx_shadows_a_valid_lower_priority_copy(self):
        self.exercise(PACKS, nonctx=[("updates", 1), ("", 8)], nonctx_warning=True)

    def test_cannot_verify_unreadable_higher_priority_firmware(self):
        gr_root = "updates/nvidia/gp107/gr"
        for blocked in (gr_root, gr_root + "/sw_nonctx.bin"):
            with self.subTest(blocked=blocked):
                self.exercise(
                    PACKS, nonctx=[("updates", 1), ("", 8)], nonctx_warning=True,
                    unreadable_firmware=blocked, firmware_diagnostic="Could not verify firmware selection",
                )

    def test_custom_firmware_path_stops_at_first_newline(self):
        for path in ("/lib/firmware/custom", "/lib/firmware/custom\nignored",
                     "lib/firmware/custom", "lib/firmware/custom\nignored"):
            with self.subTest(path=path):
                self.exercise(PACKS, nonctx=[("custom", 12), ("", 13)],
                              gr_asset="sw_ctx.bin", firmware_path=path)

    def test_custom_firmware_path_read_failure_uses_default_roots(self):
        self.exercise(PACKS, nonctx=[("custom", 13), ("", 12)], gr_asset="sw_ctx.bin",
                      firmware_path="/lib/firmware/custom", FIRMWARE_PATH_READ_FAILS="1",
                      firmware_diagnostic="could not read the custom firmware path")

    def test_plain_firmware_read_limit_preserves_lookup_order(self):
        for size, warning in ((2**31, False), (2**31 - 1, True), (13, True)):
            with self.subTest(size=size):
                self.exercise(PACKS, nonctx=[("updates", size), ("", 12)],
                              gr_asset="sw_ctx.bin", nonctx_warning=warning)

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_xz_firmware_uses_first_stream(self):
        for first_size, second_size, second_check, warning in (
            (12, 12, lzma.CHECK_CRC32, False),
            (12, 1, lzma.CHECK_CRC64, False),
            (13, 11, lzma.CHECK_CRC32, True),
        ):
            with self.subTest(first_size=first_size, second_check=second_check):
                trailing = lzma.compress(bytes(second_size), check=second_check)
                self.exercise(
                    PACKS, nonctx=[("", first_size)], gr_asset="sw_ctx.bin",
                    compressed_xz=True, xz_trailing=trailing, nonctx_warning=warning,
                    firmware_diagnostic="invalid payload size" if warning else None,
                )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_xz_firmware_ignores_invalid_trailing_bytes(self):
        for size, check, diagnostic in (
            (12, lzma.CHECK_CRC32, None),
            (13, lzma.CHECK_CRC32, "invalid payload size"),
            (12, lzma.CHECK_CRC64, "unsupported XZ integrity check"),
        ):
            with self.subTest(size=size, check=check):
                self.exercise(
                    PACKS, nonctx=[("", size)], gr_asset="sw_ctx.bin",
                    compressed_xz=True, xz_checks={"": check},
                    xz_trailing=b"ignored trailing bytes",
                    nonctx_warning=diagnostic is not None, firmware_diagnostic=diagnostic,
                )

    def test_plain_firmware_checks_later_root_after_enotdir(self):
        self.exercise(PACKS, nonctx=[("", 8)], non_directory="updates/nvidia")

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_cannot_verify_unreadable_higher_priority_xz_firmware(self):
        self.exercise(
            PACKS, nonctx=[("updates", 12), ("", 12)], gr_asset="sw_ctx.bin",
            compressed_xz=True, nonctx_warning=True,
            unreadable_firmware="updates/nvidia/gp107/gr/sw_ctx.bin.xz",
            firmware_diagnostic="Could not verify firmware selection",
        )
        self.exercise(
            PACKS, nonctx=[("", 12)], gr_asset="sw_ctx.bin", compressed_xz=True,
        )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_final_plain_enotdir_blocks_compressed_firmware(self):
        self.exercise(
            PACKS, nonctx=[("updates", 12)], gr_asset="sw_ctx.bin", compressed_xz=True,
            non_directory="nvidia/gp107/gr", nonctx_warning=True,
            firmware_diagnostic="The final uncompressed copy is unusable",
        )

    def test_valid_nonctx_shadows_an_invalid_lower_priority_copy(self):
        self.exercise(PACKS, nonctx=[("updates", 8), ("", 1)])

    def test_plain_golden_assets_require_complete_rows_within_loader_limit(self):
        for asset, row in (("sw_ctx.bin", 12), ("sw_bundle_init.bin", 8), ("sw_method_init.bin", 8)):
            for size in (1, row + 1, 4097 * row):
                with self.subTest(asset=asset, size=size):
                    self.exercise(PACKS, nonctx=[("", size)], gr_asset=asset, nonctx_warning=True)
            for size in (row, 4096 * row):
                with self.subTest(asset=asset, size=size):
                    self.exercise(PACKS, nonctx=[("", size)], gr_asset=asset)

    def test_marker_creation_and_initial_cleanup_failure_are_retried(self):
        _, installed, _, _ = self.exercise(
            PACKS, extract="0", existing_encoder=True, OPTIONAL_COPY="marker_create_fails",
        )
        self.assertEqual(installed["gp107-nvenc.fw"], b"installed")

    def test_failed_temporary_cleanup_is_reported_and_retried(self):
        _, installed, _, _ = self.exercise(PACKS, extract="0", existing_encoder=True, OPTIONAL_COPY="cleanup_fails")
        self.assertEqual(installed["gp107-nvenc.fw"], pack_contents("gp107-nvenc.fw", "staged"))
        self.assertEqual(installed["gp107-pmu.fw"], pack_contents("gp107-pmu.fw", "staged"))

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_oversized_xz_allows_a_later_firmware_root(self):
        self.exercise(
            PACKS, nonctx=[("", 12)], gr_asset="sw_ctx.bin", compressed_xz=True,
            oversized_compressed=("updates", ".xz"),
            firmware_diagnostic="exceeds the kernel firmware read limit",
        )

    @unittest.skipUnless(ZSTD and shutil.which("xz", path=SANDBOX_PATH), "requires zstd and xz in sandbox")
    def test_oversized_zstd_preserves_the_final_root_fallback_rule(self):
        zstd = subprocess.check_output([ZSTD, "-cq", "--stream-size=12"], input=bytes(12))
        for root, usable_zstd in (("updates", True), ("updates", False), ("", False)):
            with self.subTest(root=root, usable_zstd=usable_zstd):
                self.exercise(
                    PACKS, nonctx=[("", 13 if usable_zstd else 12)],
                    gr_asset="sw_ctx.bin", compressed_xz=True, oversized_compressed=(root, ".zst"),
                    zstd_fixtures={root: zstd, **({"": zstd} if usable_zstd else {})},
                    firmware_diagnostic="exceeds the kernel firmware read limit",
                    nonctx_warning=root == "",
                )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_compressed_ctx_requires_complete_decoded_rows(self):
        for size in (1, 12, 4096 * 12, 4097 * 12):
            with self.subTest(size=size):
                self.exercise(
                    PACKS, nonctx=[("", size)], gr_asset="sw_ctx.bin",
                    compressed_xz=True, nonctx_warning=size in (1, 4097 * 12),
                )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_xz_payload_checks_crc_despite_environment(self):
        for variable in ("XZ_DEFAULTS", "XZ_OPT"):
            for corrupt in (False, True):
                with self.subTest(variable=variable, corrupt=corrupt):
                    self.exercise(
                        PACKS, nonctx=[("", 12)], gr_asset="sw_ctx.bin",
                        compressed_xz=True, corrupt_xz_check=corrupt,
                        nonctx_warning=corrupt,
                        firmware_diagnostic="corrupt XZ payload" if corrupt else None,
                        **{variable: "--ignore-check"},
                    )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_compressed_ctx_warns_for_unsupported_xz_check(self):
        self.exercise(
            PACKS, nonctx=[("", 12)], gr_asset="sw_ctx.bin",
            compressed_xz=True, xz_checks={"": lzma.CHECK_CRC64},
            firmware_diagnostic="unsupported XZ integrity check", nonctx_warning=True,
        )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_compressed_ctx_with_supported_bcj_filter(self):
        self.exercise(
            PACKS, nonctx=[("", 12)], gr_asset="sw_ctx.bin", compressed_xz=True,
            xz_filters=[{"id": lzma.FILTER_X86}, {"id": lzma.FILTER_LZMA2}],
        )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_compressed_ctx_rejects_delta(self):
        self.exercise(
            PACKS, nonctx=[("", 12)], gr_asset="sw_ctx.bin", compressed_xz=True,
            xz_filters=[{"id": lzma.FILTER_DELTA}, {"id": lzma.FILTER_LZMA2}],
            firmware_diagnostic="unsupported XZ filter", nonctx_warning=True,
        )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_compressed_ctx_retries_after_decoder_rejection(self):
        self.exercise(
            PACKS, nonctx=[("updates", 12), ("", 12)], gr_asset="sw_ctx.bin",
            compressed_xz=True, xz_checks={"updates": lzma.CHECK_CRC64},
            firmware_diagnostic="unsupported XZ integrity check",
        )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_xz_ctx_checks_later_root_after_corrupt_crc(self):
        self.exercise(
            PACKS, nonctx=[("updates", 12), ("", 12)], gr_asset="sw_ctx.bin",
            compressed_xz=True, corrupt_xz_check="updates", xz_decode_failed=False,
            firmware_diagnostic="corrupt XZ payload", XZ_OPT="--ignore-check",
        )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_xz_ctx_checks_later_root_after_large_corrupt_crc(self):
        for corrupt in (False, True):
            with self.subTest(corrupt=corrupt):
                self.exercise(
                    PACKS, nonctx=[("updates", 262144), ("", 12)], gr_asset="sw_ctx.bin",
                    compressed_xz=True, corrupt_xz_check="updates" if corrupt else False,
                    nonctx_warning=not corrupt,
                    firmware_diagnostic="corrupt XZ payload" if corrupt else "invalid payload size",
                )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_xz_ctx_checks_later_root_after_truncated_stream(self):
        self.exercise(
            PACKS, nonctx=[("updates", 12), ("", 12)], gr_asset="sw_ctx.bin",
            compressed_xz=True, truncated_xz_root="updates",
            firmware_diagnostic="truncated XZ stream",
        )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_xz_ctx_timeout_leaves_selection_unverified(self):
        self.exercise(
            PACKS, nonctx=[("updates", 12), ("", 12)], gr_asset="sw_ctx.bin",
            compressed_xz=True, xz_decode_failed=True, nonctx_warning=True,
            firmware_diagnostic="could not check the decoded contents of /lib/firmware/updates/",
            XZ_DECODE_TIMEOUT="1",
        )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_compressed_ctx_does_not_retry_after_parser_rejection(self):
        self.exercise(
            PACKS, nonctx=[("updates", 1), ("", 12)], gr_asset="sw_ctx.bin",
            compressed_xz=True, nonctx_warning=True,
        )

    @unittest.skipUnless(shutil.which("xz", path=SANDBOX_PATH), "requires xz in sandbox")
    def test_xz_ctx_fallback_requires_missing_final_plain_file(self):
        for name, plain, xz_size, warning in (
            ("empty_final_file", {"": b""}, 12, True),
            ("empty_earlier_file", {"updates": b""}, 12, False),
            ("later_plain_file", {"updates": b"", "": bytes(12)}, 13, False),
            ("plain_file_with_incomplete_record", {"updates": bytes(13)}, 12, True),
        ):
            with self.subTest(name=name):
                self.exercise(
                    PACKS, nonctx=[("updates", xz_size), ("", xz_size)],
                    gr_asset="sw_ctx.bin", compressed_xz=True,
                    plain_fixtures=plain, nonctx_warning=warning,
                )

    def test_ctx_size_check_does_not_claim_record_validation(self):
        self.exercise(
            PACKS, nonctx=[("", 12)], gr_asset="sw_ctx.bin",
            plain_fixtures={"": bytes(12)}, size_check_notice=True,
        )

    @unittest.skipUnless(ZSTD, "requires zstd in sandbox")
    def test_zstd_ctx_fits_in_first_frame_capacity(self):
        with tempfile.TemporaryDirectory() as td:
            source = Path(td) / "raw"
            frames = {}
            for size in (0, 6, 12, 24 * 12):
                source.write_bytes(bytes(size))
                frames[size] = subprocess.check_output([ZSTD, "-cq", str(source)])

        for name, files, warning in (
            ("two_nonempty_frames", {"": frames[6] * 2}, True),
            ("single_frame", {"": frames[12]}, False),
            ("two_byte_size", {"": frames[24 * 12]}, False),
            ("trailing_empty_frame", {"": frames[12] + frames[0]}, False),
            ("later_usable_copy", {"updates": frames[6] * 2, "": frames[12]}, False),
        ):
            with self.subTest(name=name):
                self.exercise(
                    PACKS, nonctx=[(directory, 0) for directory in files],
                    gr_asset="sw_ctx.bin", zstd_fixtures=files, nonctx_warning=warning,
                )

    @unittest.skipUnless(ZSTD, "requires zstd in sandbox")
    def test_zstd_ctx_checks_later_root_after_decode_failure(self):
        with tempfile.TemporaryDirectory() as td:
            source = Path(td) / "raw"
            source.write_bytes(bytes(13))
            invalid_rows = subprocess.check_output([ZSTD, "-cq", str(source)])
            source.write_bytes(bytes(12))
            valid = subprocess.check_output([ZSTD, "-cq", str(source)])

        # The earlier frame has a content size, but its checksum is truncated.
        # The row-size diagnostic must come from the later, decodable copy.
        for later, warning in ((invalid_rows, True), (valid, False)):
            with self.subTest(invalid_rows=warning):
                self.exercise(
                    PACKS, nonctx=[("updates", 0), ("", 0)], gr_asset="sw_ctx.bin",
                    zstd_fixtures={"updates": valid[:-1], "": later},
                    nonctx_warning=warning,
                )

    @unittest.skipUnless(ZSTD, "requires zstd in sandbox")
    def test_zstd_ctx_checks_later_root_when_decode_fails_at_limit(self):
        limit = 4096 * 12 + 1
        capped = subprocess.check_output([ZSTD, "-cq", f"--stream-size={limit}"], input=bytes(limit))
        valid = subprocess.check_output([ZSTD, "-cq", "--stream-size=12"], input=bytes(12))
        large = subprocess.check_output([ZSTD, "-cq", "--stream-size=262144"], input=bytes(262144))
        for case, leading, warning in (("at cap", capped, True), ("truncated", capped[:-1], False),
                                       ("oversized", large, True), ("oversized truncated", large[:-1], False),
                                       ("oversized with trailing frame", large + valid, False)):
            with self.subTest(case=case):
                self.exercise(PACKS, nonctx=[("updates", 0), ("", 0)], gr_asset="sw_ctx.bin",
                              zstd_fixtures={"updates": leading, "": valid}, nonctx_warning=warning)

    def test_persistence_query_requires_systemd_to_be_booted(self):
        for booted in ("0", "1"):
            with self.subTest(booted=booted):
                self.exercise(PACKS, SYSTEMD_BOOTED=booted, PERSISTENCE_QUERY_FAILS="1")

    @unittest.skipUnless(
        ZSTD and shutil.which("xz", path=SANDBOX_PATH),
        "requires zstd and xz in sandbox",
    )
    def test_xz_ctx_fallback_requires_missing_final_zstd(self):
        no_size = subprocess.check_output([ZSTD, "-cq"], input=bytes(12))
        truncated = subprocess.check_output([ZSTD, "-cq", "--stream-size=12"], input=bytes(12))[:-1]
        for directory in ("updates", ""):
            for name, contents in (("no_size", no_size), ("empty", b""), ("truncated", truncated)):
                with self.subTest(directory=directory, frame=name):
                    self.exercise(
                        PACKS, nonctx=[("updates", 12), ("", 12)],
                        gr_asset="sw_ctx.bin", compressed_xz=True,
                        zstd_fixtures={directory: contents},
                        nonctx_warning=directory == "",
                        firmware_diagnostic=(
                            ("Could not verify the final Zstd copy" if name == "truncated"
                             else "The final Zstd copy was rejected")
                            if not directory else None
                        ),
                    )

    def test_cleanup_retry_preserves_ownership_when_rmdir_fails(self):
        _, installed, _, _ = self.exercise(
            PACKS, extract="0", existing_encoder=True, OPTIONAL_COPY="marker_recovery",
        )
        self.assertEqual(installed["gp107-nvenc.fw"], pack_contents("gp107-nvenc.fw", "staged"))

    def test_truncated_gp107_pack_is_reextracted(self):
        pack = "gp107-nvenc.fw"
        args, installed, _, _ = self.exercise(PACKS, truncated=(pack,))
        self.assertEqual(args, [f"--rm-object /usr/src/{RM_OBJECT} --gp107-nvenc"])
        self.assertEqual(installed[pack], pack_contents(pack, "extracted"))

    def test_truncated_gp107_pack_preserves_installed_copy(self):
        pack = "gp107-nvenc.fw"
        args, installed, _, _ = self.exercise(
            [pack, "gp10x.fw"], extract="0", existing_encoder=True, truncated=(pack,),
        )
        self.assertEqual(args, [])
        self.assertEqual(installed, {pack: b"installed", "gp10x.fw": b"staged"})

    def test_uvm_sysfs_compat_install_options(self):
        cases = (
            ("standalone defaults", None, None, {}, ["uvm_sysfs_compat=1"]),
            ("side by side", "0", "0", {}, []),
            ("without node binding", "0", "1", {}, []),
            ("without modprobe configuration", "1", "0", {}, []),
            ("keep stock loaded", "1", "1", {"UNLOAD_STOCK": "0"}, []),
            ("explicit override", "1", "1", {"MODPROBE_ARGS": "runtime_engines=1 uvm_sysfs_compat=0"},
             ["uvm_sysfs_compat=1", "uvm_sysfs_compat=0"]),
        )
        for name, bind_nodes, configure_modprobe, settings, expected in cases:
            with self.subTest(name=name):
                _, _, loaded, config = self.exercise(
                    PACKS, BIND_DEV_NODES=bind_nodes, CONFIGURE_MODPROBE=configure_modprobe, **settings,
                )
                self.assertEqual([arg for arg in loaded if arg.startswith("uvm_sysfs_compat=")], expected)
                if configure_modprobe == "0":
                    self.assertIsNone(config)
                else:
                    self.assertIsNotNone(config)
                    directives = [line.split() for line in config.splitlines()]
                    saved = [words[2:] for words in directives if words[:2] == ["options", "nvidia_rs"]]
                    self.assertEqual(saved, [loaded])


if __name__ == "__main__":
    unittest.main()
