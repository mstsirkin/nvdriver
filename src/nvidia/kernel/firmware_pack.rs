//! Owner of the packed firmware container loaded through the Linux firmware
//! loader. The container replaces the read-only data the original driver
//! carries: tools/extract_gv100_firmware.py copies the stored descriptor bytes
//! out of the user's own 580.178.04 driver. Loading proves only that the file
//! is present and well formed; the payloads remain packed and untrusted.
use core::{ffi::c_void, ptr::NonNull};
use nv_rs_core::gpu::firmware_pack::{self, Pack};

/// Path below the firmware search directories, NUL terminated.
const GV100: &[u8] = b"nvidia-rs/580.178.04/gv100.fw\0";
const GM20X: &[u8] = b"nvidia-rs/580.178.04/gm20x.fw\0";
const GP100: &[u8] = b"nvidia-rs/580.178.04/gp100.fw\0";
const GP10X: &[u8] = b"nvidia-rs/580.178.04/gp10x.fw\0";
const GP107_PMU: &[u8] = b"nvidia-rs/580.178.04/gp107-pmu.fw\0";
const GP107_ACR: &[u8] = b"nvidia-rs/580.178.04/gp107-acr.fw\0";

unsafe extern "C" {
    fn nv_rs_firmware_request(
        pci: *mut c_void,
        name: *const u8,
        data: *mut *const u8,
        size: *mut usize,
        handle: *mut *mut c_void,
    ) -> i32;
    fn nv_rs_firmware_release(handle: *mut c_void);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The Linux firmware loader's errno; -2 when the file is not installed.
    Request(i32),
    Format(firmware_pack::Error),
}

pub(crate) struct FirmwareBytes {
    handle: NonNull<c_void>,
    data: NonNull<u8>,
    size: usize,
}

impl FirmwareBytes {
    /// Request one NUL-terminated firmware file through Linux.
    /// # Safety
    /// `pci` is the live adapter token of the calling owner and the caller is
    /// in sleepable process context without spinlocks held.
    pub(crate) unsafe fn request(pci: *mut c_void, name: &[u8]) -> Result<Self, i32> {
        unsafe {
            if name.last() != Some(&0) {
                return Err(-22);
            }
            let mut data = core::ptr::null();
            let mut size = 0;
            let mut handle = core::ptr::null_mut();
            let error =
                nv_rs_firmware_request(pci, name.as_ptr(), &mut data, &mut size, &mut handle);
            if error != 0 {
                return Err(error);
            }
            let (Some(handle), Some(data)) = (NonNull::new(handle), NonNull::new(data.cast_mut()))
            else {
                if !handle.is_null() {
                    nv_rs_firmware_release(handle);
                }
                return Err(-5);
            };
            Ok(Self { handle, data, size })
        }
    }

    pub(crate) fn bytes(&self) -> &[u8] {
        // The loader keeps the buffer alive and unchanged until release.
        unsafe { core::slice::from_raw_parts(self.data.as_ptr(), self.size) }
    }

}

impl Drop for FirmwareBytes {
    fn drop(&mut self) {
        unsafe { nv_rs_firmware_release(self.handle.as_ptr()) };
    }
}

pub struct LoadedPack(FirmwareBytes);

impl LoadedPack {
    /// Load and validate a named packed firmware container for this PCI function.
    /// # Safety
    /// Same requirements as [`FirmwareBytes::request`].
    pub unsafe fn request_named(pci: *mut c_void, path_cstr: &[u8]) -> Result<Self, Error> {
        let loaded = Self(unsafe { FirmwareBytes::request(pci, path_cstr) }.map_err(Error::Request)?);
        loaded.pack()?;
        Ok(loaded)
    }

    /// Load and validate the GV100 container for this PCI function.
    /// # Safety
    /// Same requirements as [`FirmwareBytes::request`].
    pub unsafe fn request_gv100(pci: *mut c_void) -> Result<Self, Error> {
        unsafe { Self::request_named(pci, GV100) }
    }

    /// Load and validate the Maxwell/Pascal pre-GSP container for `chip_id`.
    /// # Safety
    /// Same requirements as [`Self::request_gv100`].
    pub unsafe fn request_legacy(
        pci: *mut c_void,
        chip_id: nv_rs_core::gpu::legacy_hal::chip::ChipId,
    ) -> Result<Self, Error> {
        use nv_rs_core::gpu::legacy_hal::chip::ChipId;
        let path = match chip_id {
            ChipId::Gm107 | ChipId::Gm108 | ChipId::Gm200 | ChipId::Gm204 | ChipId::Gm206 => GM20X,
            ChipId::Gp100 => GP100,
            ChipId::Gp102 | ChipId::Gp104 | ChipId::Gp106 | ChipId::Gp107 | ChipId::Gp108 => GP10X,
        };
        unsafe { Self::request_named(pci, path) }
    }

    /// Load the GP107 signed PMU firmware pack for this PCI function.
    pub unsafe fn request_gp107_pmu(pci: *mut c_void) -> Result<Self, Error> {
        unsafe { Self::request_named(pci, GP107_PMU) }
    }

    /// Load the GP107 signed ACR firmware pack for this PCI function.
    pub unsafe fn request_gp107_acr(pci: *mut c_void) -> Result<Self, Error> {
        unsafe { Self::request_named(pci, GP107_ACR) }
    }

    pub fn size(&self) -> usize {
        self.0.size
    }

    pub fn pack(&self) -> Result<Pack<'_>, Error> {
        Pack::parse(self.0.bytes()).map_err(Error::Format)
    }
}
