extern crate std;

use std::{
    env,
    path::{Path, PathBuf},
    process::Command,
    vec::Vec,
};

pub fn read(relative: &Path) -> Vec<u8> {
    let root = env::var_os("NV_RS_FIRMWARE_ROOT")
        .map_or_else(|| PathBuf::from("/lib/firmware"), PathBuf::from);
    for directory in [root.join("updates"), root.clone()] {
        if let Some(bytes) = try_read(&directory.join(relative)) {
            return bytes;
        }
    }
    panic!(
        "missing firmware {} under {} and its updates directory (.zst and .xz also accepted)",
        relative.display(),
        root.display()
    );
}

fn try_read(path: &Path) -> Option<Vec<u8>> {
    if path.is_file() {
        return Some(
            std::fs::read(path).unwrap_or_else(|error| panic!("read {}: {error}", path.display())),
        );
    }
    for (extension, command) in [("bin.zst", "zstd"), ("bin.xz", "xz")] {
        let compressed = path.with_extension(extension);
        if compressed.is_file() {
            let resolved = compressed
                .canonicalize()
                .unwrap_or_else(|error| panic!("resolve {}: {error}", compressed.display()));
            let output = Command::new(command)
                .args(["-dc", "--"])
                .arg(resolved)
                .output()
                .unwrap_or_else(|error| panic!("decode {}: {error}", compressed.display()));
            assert!(output.status.success(), "decode {}", compressed.display());
            return Some(output.stdout);
        }
    }
    None
}
