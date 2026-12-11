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
    let release = Command::new("uname")
        .arg("-r")
        .output()
        .expect("read running kernel release");
    assert!(release.status.success(), "uname -r failed");
    let release = std::str::from_utf8(&release.stdout)
        .expect("kernel release is not UTF-8")
        .trim();
    read_from(&root, release, relative)
}

fn read_from(root: &Path, release: &str, relative: &Path) -> Vec<u8> {
    let directories = [
        root.join("updates").join(release),
        root.join("updates"),
        root.join(release),
        root.to_path_buf(),
    ];
    // Linux searches all firmware directories for the raw name before
    // retrying the search with compressed-name suffixes.
    for (extension, decoder) in [
        (None, None),
        (Some("bin.zst"), Some("zstd")),
        (Some("bin.xz"), Some("xz")),
    ] {
        for directory in &directories {
            let path = directory.join(relative);
            let path = match extension {
                Some(extension) => path.with_extension(extension),
                None => path,
            };
            if let Some(bytes) = try_read(&path, decoder) {
                return bytes;
            }
        }
    }
    panic!(
        "missing firmware {} under {} (including kernel-release and updates directories) (.zst and .xz also accepted)",
        relative.display(),
        root.display()
    );
}

fn try_read(path: &Path, decoder: Option<&str>) -> Option<Vec<u8>> {
    if !path.is_file() {
        return None;
    }
    let Some(command) = decoder else {
        return Some(
            std::fs::read(path).unwrap_or_else(|error| panic!("read {}: {error}", path.display())),
        );
    };
    let resolved = path
        .canonicalize()
        .unwrap_or_else(|error| panic!("resolve {}: {error}", path.display()));
    let output = Command::new(command)
        .args(["-dc", "--"])
        .arg(resolved)
        .output()
        .unwrap_or_else(|error| panic!("decode {}: {error}", path.display()));
    assert!(output.status.success(), "decode {}", path.display());
    Some(output.stdout)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_firmware_precedes_compressed_overrides() {
        let root = env::temp_dir().join(std::format!(
            "gp107-firmware-search-{}-{:?}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
        ));
        struct Cleanup(PathBuf);
        impl Drop for Cleanup {
            fn drop(&mut self) {
                let _ = std::fs::remove_dir_all(&self.0);
            }
        }
        let _cleanup = Cleanup(root.clone());
        let relative = Path::new("gr/fecs_bl.bin");
        let override_dir = root.join("updates/test-release/gr");
        std::fs::create_dir_all(&override_dir).unwrap();
        std::fs::create_dir_all(root.join("gr")).unwrap();
        // No decoder should be invoked while a raw firmware file exists.
        std::fs::write(override_dir.join("fecs_bl.bin.zst"), b"not selected").unwrap();
        std::fs::write(root.join(relative), b"raw").unwrap();
        assert_eq!(read_from(&root, "test-release", relative), b"raw");
        std::fs::write(override_dir.join("fecs_bl.bin"), b"override").unwrap();
        assert_eq!(read_from(&root, "test-release", relative), b"override");
    }
}
