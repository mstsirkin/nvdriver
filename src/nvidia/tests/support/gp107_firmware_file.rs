extern crate std;

use std::{path::Path, process::Command, vec::Vec};

pub fn read(path: &Path) -> Vec<u8> {
    if path.is_file() {
        return std::fs::read(path)
            .unwrap_or_else(|error| panic!("read {}: {error}", path.display()));
    }
    for (extension, command) in [("bin.zst", "zstd"), ("bin.xz", "xz")] {
        let compressed = path.with_extension(extension);
        if compressed.is_file() {
            let output = Command::new(command)
                .args(["-dc", "--"])
                .arg(&compressed)
                .output()
                .unwrap_or_else(|error| panic!("decode {}: {error}", compressed.display()));
            assert!(output.status.success(), "decode {}", compressed.display());
            return output.stdout;
        }
    }
    panic!(
        "missing firmware {} (.zst and .xz also accepted)",
        path.display()
    );
}
