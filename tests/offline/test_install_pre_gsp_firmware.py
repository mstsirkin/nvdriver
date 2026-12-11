"""Exercise installer configuration and pre-GSP firmware staging in a private namespace."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
PACKS = ("gv100.fw", "gm20x.fw", "gp100.fw", "gp10x.fw", "gp107-acr.fw", "gp107-pmu.fw", "gp107-nvenc.fw")
FIRMWARE = Path("nvidia-rs/580.178.04")
STAGED = Path("target/firmware") / FIRMWARE
RM_OBJECT = Path("nvidia-580.178.04/nvidia/nv-kernel.o_binary")
HOOKS = r"""
make() { :; }
lsmod() { :; }
mokutil() { return 1; }
mountpoint() { return 1; }
systemctl() { return 1; }
modinfo() { echo fixture; }
sudo() {
    case "$1:${!#}" in
        install:/lib/firmware/*) "$@" ;;
        modprobe:*)
            if [ "$2" = nvidia_rs ]; then
                shift 2
                printf '%s\n' "$@" > /work/modprobe-args
            fi ;;
        tee:/etc/modprobe.d/nvdriver.conf) cat > /work/modprobe.conf ;;
        tee:/etc/modules-load.d/nvdriver.conf|tee:/etc/systemd/system/nvdriver-devnodes.service)
            cat >/dev/null ;;
        bash:--list-bound)
            [ "$#" = 3 ] && [ "$2" = tools/bind_dev_nodes.sh ] ;;
        install:*|systemctl:*|depmod:*|bash:--bind) return 0 ;;
        *) echo "unexpected sudo command: $*" >&2; return 98 ;;
    esac
}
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
        ]
        probe = subprocess.run([*cls.sandbox, "/usr/bin/true"], capture_output=True, timeout=15)
        if probe.returncode:
            raise unittest.SkipTest("requires unprivileged user namespaces")

    def exercise(self, staged, extract="1", *, bulk_fails=False, **settings):
        with tempfile.TemporaryDirectory() as td:
            work = Path(td)
            shutil.copyfile(ROOT / "install.sh", work / "install.sh")
            (work / "hooks.sh").write_text(HOOKS)
            (work / "sys/module/nvidia_rs").mkdir(parents=True)
            (work / "sys/module/nvidia_rs/srcversion").write_text("fixture\n")
            (work / "firmware").mkdir()
            object_path = Path("nvidia-local/nvidia/nv-kernel.o_binary") if bulk_fails else RM_OBJECT
            obj = work / "src" / object_path
            obj.parent.mkdir(parents=True)
            obj.touch()
            if staged:
                (work / STAGED).mkdir(parents=True, exist_ok=True)
            for name in staged:
                (work / STAGED / name).write_bytes(b"staged")
            (work / "tools").mkdir()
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
    (stage / name).write_bytes(b"extracted")
""")
            options = []
            for name, value in {"BIND_DEV_NODES": "0", "CONFIGURE_MODPROBE": "0", **settings}.items():
                if value is not None:
                    options.extend(["--setenv", name, value])
            proc = subprocess.run([
                *self.sandbox, "--dev", "/dev", "--ro-bind", str(work / "sys"), "/sys",
                "--ro-bind", str(work / "src"), "/usr/src",
                "--bind", str(work / "firmware"), "/usr/lib/firmware",
                "--bind", str(work), "/work", "--chdir", "/work", "--clearenv",
                "--setenv", "PATH", "/usr/bin:/bin", "--setenv", "BASH_ENV", "/work/hooks.sh",
                "--setenv", "BUILD_BRIDGES", "0", "--setenv", "CONFIGURE_UDEV", "0",
                "--setenv", "SKIP_VOLTA_FOREVER", "1", "--setenv", "EXTRACT_FIRMWARE", extract,
                *options,
                "/bin/bash", "/work/install.sh",
            ], capture_output=True, text=True, timeout=15)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            args = work / "extract-args"
            installed = {pack.name: pack.read_bytes()
                         for pack in (work / "firmware" / FIRMWARE).glob("*.fw")}
            config = work / "modprobe.conf"
            return (args.read_text().splitlines() if args.exists() else [], installed,
                    (work / "modprobe-args").read_text().splitlines(),
                    config.read_text() if config.exists() else None)

    def assert_extracts_missing_packs(self, staged, families):
        args, installed, _, _ = self.exercise(staged)
        self.assertEqual(args, [
            f"--rm-object /usr/src/{RM_OBJECT} " +
            (f"--{family}" if family.startswith("gp107-") else f"--family {family}")
            for family in families
        ])
        self.assertEqual(installed, {
            name: b"staged" if name in staged else b"extracted" for name in PACKS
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
        self.assertEqual(installed, dict.fromkeys(PACKS, b"extracted"))

    def test_skips_extraction_when_all_packs_are_staged(self):
        args, installed, _, _ = self.exercise(PACKS)
        self.assertEqual(args, [])
        self.assertEqual(installed, dict.fromkeys(PACKS, b"staged"))

    def test_extraction_opt_out_still_installs_staged_packs(self):
        args, installed, _, _ = self.exercise(["gv100.fw"], extract="0")
        self.assertEqual(args, [])
        self.assertEqual(installed, {"gv100.fw": b"staged"})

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
