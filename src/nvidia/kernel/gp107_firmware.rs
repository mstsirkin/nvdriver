//! Linux firmware ownership and image preparation for the GP107 ACR loader.
use core::{ffi::c_void, ptr::NonNull};
use nv_rs_core::gpu::{
    gp107_acr::AcrFirmware,
    gp107_sec2::GP107_SEC2 as SEC2,
    gp107_wpr::{self, GraphicsFirmware, Sec2Firmware},
};

use crate::{firmware_pack::FirmwareBytes, gpu::LockedGpuRegisters};

const REGION_BYTES: u32 = 0x40000;

extern "C" {
    fn nv_rs_bringup_note(pci: *mut c_void, stage: u32, value: u32);
    fn nv_rs_os_busy_us(microseconds: u32);
    fn nv_rs_rom_buffer_alloc(bytes: usize) -> *mut c_void;
    fn nv_rs_rom_buffer_free(buffer: *mut c_void);
}

struct ImageBuffer {
    ptr: NonNull<u8>,
    size: usize,
}

impl ImageBuffer {
    fn allocate(size: usize) -> Result<Self, i32> {
        let ptr = unsafe { nv_rs_rom_buffer_alloc(size) };
        Ok(Self { ptr: NonNull::new(ptr.cast()).ok_or(-12)?, size })
    }

    fn bytes(&self) -> &[u8] {
        unsafe { core::slice::from_raw_parts(self.ptr.as_ptr(), self.size) }
    }

    fn bytes_mut(&mut self) -> &mut [u8] {
        unsafe { core::slice::from_raw_parts_mut(self.ptr.as_ptr(), self.size) }
    }
}

impl Drop for ImageBuffer {
    fn drop(&mut self) {
        unsafe { nv_rs_rom_buffer_free(self.ptr.as_ptr().cast()) };
    }
}

macro_rules! gp107_file {
    ($name:literal) => { concat!("nvidia/gp107/", $name, ".bin\0").as_bytes() };
}

struct Graphics {
    boot: FirmwareBytes,
    instructions: FirmwareBytes,
    data: FirmwareBytes,
    signature: FirmwareBytes,
}

impl Graphics {
    unsafe fn request(pci: *mut c_void, paths: [&[u8]; 4]) -> Result<Self, i32> {
        Ok(Self {
            boot: FirmwareBytes::request(pci, paths[0])?,
            instructions: FirmwareBytes::request(pci, paths[1])?,
            data: FirmwareBytes::request(pci, paths[2])?,
            signature: FirmwareBytes::request(pci, paths[3])?,
        })
    }

    fn borrow(&self) -> GraphicsFirmware<'_> {
        GraphicsFirmware {
            bootloader: self.boot.bytes(),
            instructions: self.instructions.bytes(),
            data: self.data.bytes(),
            signature: self.signature.bytes(),
        }
    }
}

pub(crate) struct PreparedFirmware {
    shadow: ImageBuffer,
    load: ImageBuffer,
    unload: FirmwareBytes,
    unload_boot: FirmwareBytes,
}

impl PreparedFirmware {
    pub(crate) fn sizes(&self) -> Result<(u32, u32, u32), i32> {
        let unload =
            AcrFirmware::parse(self.unload.bytes(), self.unload_boot.bytes()).map_err(|_| -22)?;
        Ok((self.shadow.size as u32, self.load.size as u32, unload.image_size() as u32))
    }
}

/// The addresses describe reserved, adjacent framebuffer ranges supplied by the caller.
/// This stage only writes CPU buffers. The hardware owner must establish GPU residency
/// and an address space before starting SEC2 and must retain the prepared unload image.
#[inline(never)]
pub(crate) unsafe fn prepare(
    pci: *mut c_void,
    shadow_address: u64,
    protected_address: u64,
    debug_device: bool,
) -> Result<PreparedFirmware, i32> {
    let fecs = Graphics::request(pci, [
        gp107_file!("gr/fecs_bl"), gp107_file!("gr/fecs_inst"),
        gp107_file!("gr/fecs_data"), gp107_file!("gr/fecs_sig"),
    ])?;
    let gpccs = Graphics::request(pci, [
        gp107_file!("gr/gpccs_bl"), gp107_file!("gr/gpccs_inst"),
        gp107_file!("gr/gpccs_data"), gp107_file!("gr/gpccs_sig"),
    ])?;
    let descriptor = FirmwareBytes::request(pci, gp107_file!("sec2/desc-1"))?;
    let image = FirmwareBytes::request(pci, gp107_file!("sec2/image-1"))?;
    let signature = FirmwareBytes::request(pci, gp107_file!("sec2/sig-1"))?;

    let mut shadow = ImageBuffer::allocate(REGION_BYTES as usize)?;
    let used = gp107_wpr::compose(
        fecs.borrow(), gpccs.borrow(),
        Sec2Firmware { descriptor: descriptor.bytes(), image: image.bytes(), signature: signature.bytes() },
        protected_address, shadow.bytes_mut(),
    ).map_err(|_| -22)?;
    if used != REGION_BYTES {
        return Err(-22);
    }
    let boot = FirmwareBytes::request(pci, gp107_file!("acr/bl"))?;
    let ucode = FirmwareBytes::request(pci, gp107_file!("acr/ucode_load"))?;
    let acr = AcrFirmware::parse(ucode.bytes(), boot.bytes()).map_err(|_| -22)?;
    let mut load = ImageBuffer::allocate(acr.image_size())?;
    acr.prepare_load(shadow_address, protected_address, used, debug_device, load.bytes_mut())
        .map_err(|_| -22)?;

    let unload = FirmwareBytes::request(pci, gp107_file!("acr/ucode_unload"))?;
    let unload_boot = FirmwareBytes::request(pci, gp107_file!("acr/unload_bl"))?;
    AcrFirmware::parse(unload.bytes(), unload_boot.bytes()).map_err(|_| -22)?;
    Ok(PreparedFirmware { shadow, load, unload, unload_boot })
}

const PRAMIN_WINDOW: u32 = 0x1700;
const PRAMIN: u32 = 0x70_0000;
const WPR_INDEX: u32 = 0x10_0cd4;
const PAGE: u64 = 0x1000;
const CODE_VA: u64 = 0x10000;
const INSTANCE_BYTES: usize = 6 * PAGE as usize;

struct Aperture<'a> {
    guard: &'a mut LockedGpuRegisters,
    original: u32,
    window: Option<u32>,
}

impl<'a> Aperture<'a> {
    fn open(guard: &'a mut LockedGpuRegisters) -> Result<Self, i32> {
        let original = guard.read(PRAMIN_WINDOW)?;
        Ok(Self { guard, original, window: None })
    }

    fn register(&mut self, address: u64) -> Result<u32, i32> {
        let window = u32::try_from(address >> 16).map_err(|_| -22)?;
        if self.window != Some(window) {
            self.guard.write(PRAMIN_WINDOW, window)?;
            self.window = Some(window);
        }
        Ok(PRAMIN + (address as u32 & 0xffff))
    }

    fn read(&mut self, address: u64) -> Result<u32, i32> {
        let register = self.register(address)?;
        self.guard.read(register)
    }

    fn write(&mut self, address: u64, value: u32) -> Result<(), i32> {
        let register = self.register(address)?;
        self.guard.write(register, value)
    }

    fn close(self) -> Result<(), i32> {
        self.guard.write(PRAMIN_WINDOW, self.original)
    }
}

fn get_word(bytes: &[u8]) -> u32 {
    u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
}

fn read_snapshot(aperture: &mut Aperture<'_>, address: u64, bytes: &mut [u8]) -> Result<(), i32> {
    for (index, word) in bytes.chunks_exact_mut(4).enumerate() {
        word.copy_from_slice(&aperture.read(address + index as u64 * 4)?.to_le_bytes());
    }
    Ok(())
}

fn write_image(aperture: &mut Aperture<'_>, address: u64, bytes: &[u8]) -> Result<(), i32> {
    for (index, word) in bytes.chunks_exact(4).enumerate() {
        aperture.write(address + index as u64 * 4, get_word(word))?;
    }
    Ok(())
}

fn check_image(aperture: &mut Aperture<'_>, address: u64, bytes: &[u8]) -> Result<(), i32> {
    for (index, word) in bytes.chunks_exact(4).enumerate() {
        if aperture.read(address + index as u64 * 4)? != get_word(word) {
            return Err(-5);
        }
    }
    Ok(())
}

#[inline(never)]
fn verify_image(
    guard: &mut LockedGpuRegisters, address: u64, data: &[u8], bind_sec2: bool,
) -> Result<(), i32> {
    if (address | data.len() as u64) & 3 != 0 {
        return Err(-22);
    }
    let mut original = ImageBuffer::allocate(data.len())?;
    let mut aperture = Aperture::open(guard)?;
    let saved = read_snapshot(&mut aperture, address, original.bytes_mut());
    let result = match saved {
        Err(error) => Err(error),
        Ok(()) => {
            let tested = write_image(&mut aperture, address, data)
                .and_then(|()| check_image(&mut aperture, address, data))
                .and_then(|()| {
                    if bind_sec2 {
                        verify_sec2_bind(aperture.guard, address)
                    } else {
                        Ok(())
                    }
                });
            let restored = write_image(&mut aperture, address, original.bytes())
                .and_then(|()| check_image(&mut aperture, address, original.bytes()));
            restored.and(tested)
        }
    };
    aperture.close().and(result)
}

const PMC_ENABLE: u32 = 0x200;

fn masked_write(guard: &mut LockedGpuRegisters, reg: u32, mask: u32, value: u32) -> Result<(), i32> {
    let previous = guard.read(reg)?;
    guard.write(reg, (previous & !mask) | (value & mask))
}

// Reset bit from the device's TOP table, as decoded by Linux v6.8 Nouveau
// nvkm/subdev/top/gk104.c. SEC2 register sequence: nvkm/falcon/{gm200,gp102}.c.
fn sec2_pmc_mask(guard: &mut LockedGpuRegisters) -> Result<u32, i32> {
    let mut reset = None;
    let mut kind = None;
    for index in 0..64 {
        let entry = guard.read(0x22700 + index * 4)?;
        match entry & 3 {
            0 => continue,
            2 if entry & 4 != 0 => reset = Some((entry >> 9) & 31),
            3 => kind = Some((entry & 0x7fff_fffc) >> 2),
            _ => {}
        }
        if entry & (1 << 31) == 0 {
            if kind == Some(0x0d) {
                return reset.map(|bit| 1 << bit).ok_or(-19);
            }
            reset = None;
            kind = None;
        }
    }
    Err(-19)
}

fn reset_sec2(guard: &mut LockedGpuRegisters) -> Result<(), i32> {
    masked_write(guard, SEC2 + 0x3c0, 1, 1)?;
    unsafe { nv_rs_os_busy_us(10) };
    masked_write(guard, SEC2 + 0x3c0, 1, 0)?;
    for _ in 0..1000 {
        if guard.read(SEC2 + 0x10c)? & 6 == 0 {
            return Ok(());
        }
        unsafe { nv_rs_os_busy_us(10) };
    }
    Err(-110)
}

fn bind_falcon_instance(guard: &mut LockedGpuRegisters, instance: u64) -> Result<(), i32> {
    masked_write(guard, SEC2 + 0x048, 1, 1)?;
    masked_write(guard, SEC2 + 0x604, 7, 0)?;
    guard.write(SEC2 + 0x054, (1 << 30) | (instance >> 12) as u32)?;
    masked_write(guard, SEC2 + 0x090, 1 << 16, 1 << 16)?;
    masked_write(guard, SEC2 + 0x0a4, 8, 8)?;
    wait_bind(guard, 5, true)?;
    guard.write(SEC2 + 0x004, 8)?;
    masked_write(guard, SEC2 + 0x058, 2, 2)?;
    wait_bind(guard, 0, false)
}

fn wait_bind(guard: &mut LockedGpuRegisters, state: u32, interrupt: bool) -> Result<(), i32> {
    for _ in 0..1000 {
        if (!interrupt || guard.read(SEC2 + 0x008)? & 8 != 0)
            && (guard.read(SEC2 + 0x0dc)? >> 12) & 7 == state
        {
            return Ok(());
        }
        unsafe { nv_rs_os_busy_us(10) };
    }
    Err(-110)
}

#[inline(never)]
fn verify_sec2_bind(guard: &mut LockedGpuRegisters, instance: u64) -> Result<(), i32> {
    let pmc_mask = sec2_pmc_mask(guard)?;
    let original_pmc = guard.read(PMC_ENABLE)?;
    if guard.read(SEC2 + 0x100)? & 2 != 0 && original_pmc & pmc_mask != 0 {
        return Err(-16);
    }
    let pci = guard.pci_token();
    let note = |step, value| unsafe { nv_rs_bringup_note(pci, step, value) };
    note(0x4c47_0020, pmc_mask);
    note(0x4c47_0021, original_pmc);
    let tested = (|| {
        masked_write(guard, SEC2 + 0x048, 3, 0)?;
        guard.write(SEC2 + 0x014, u32::MAX)?;
        // On this board, keep PMC enabled while explicitly resetting SEC2
        // so the final completion check can read its scrub register.
        masked_write(guard, PMC_ENABLE, pmc_mask, pmc_mask)?;
        let _ = guard.read(PMC_ENABLE)?;
        reset_sec2(guard)?;
        note(0x4c47_0022, guard.read(SEC2 + 0x10c)?);
        let bound = bind_falcon_instance(guard, instance);
        note(0x4c47_0023, guard.read(SEC2 + 0x008)?);
        note(0x4c47_0024, guard.read(SEC2 + 0x0dc)?);
        bound
    })();
    let reset = reset_sec2(guard);
    note(0x4c47_0025, reset.as_ref().err().copied().unwrap_or(0) as u32);
    let restore = masked_write(guard, PMC_ENABLE, pmc_mask, original_pmc);
    reset.and(restore).and(tested)
}

/// GP107 uses the GP100 small-page layout. The instance block, root, three
/// intermediate directories and 4 KiB PTE table occupy six contiguous pages.
fn instance_image(instance: u64, code: u64, bytes: usize, image: &mut [u8]) -> Result<(), i32> {
    if image.len() != INSTANCE_BYTES || (instance | code) & (PAGE - 1) != 0
        || bytes == 0 || bytes > 0x10000
    {
        return Err(-22);
    }
    let store = |image: &mut [u8], offset: usize, value: u64| {
        image[offset..offset + 8].copy_from_slice(&value.to_le_bytes());
    };
    let root = instance + PAGE;
    store(image, 0x200, root | (1 << 10) | (1 << 11));
    store(image, 0x208, (1u64 << 49) - 1);
    for page in 1..=4 {
        let entry = if page == 4 { 8 } else { 0 };
        let next = instance + (page + 1) * PAGE;
        store(image, (page * PAGE) as usize + entry, (next >> 4) | 2);
    }
    for page in 0..bytes.div_ceil(PAGE as usize) {
        let address = code + page as u64 * PAGE;
        let index = (CODE_VA / PAGE) as usize + page;
        store(image, (5 * PAGE) as usize + index * 8, (address >> 4) | 1);
    }
    Ok(())
}

fn avoid_protected(
    guard: &mut LockedGpuRegisters,
    start: u64,
    end: u64,
) -> Result<(), i32> {
    let selector = guard.read(WPR_INDEX)? & 0xf;
    let result = (|| {
        for index in [2, 4] {
            guard.write(WPR_INDEX, index)?;
            let lo = u64::from(guard.read(WPR_INDEX)? & 0xffff_ff00) << 8;
            guard.write(WPR_INDEX, index + 1)?;
            let hi = u64::from(guard.read(WPR_INDEX)? & 0xffff_ff00) << 8;
            if hi >= lo && start < hi + 0x20000 && lo < end {
                return Err(-16);
            }
        }
        Ok(())
    })();
    guard.write(WPR_INDEX, selector).and(result)
}

impl PreparedFirmware {
    /// Round-trip the GPU payloads and validate the SEC2 instance handshake.
    /// SEC2 is reset before restoring the instance. No executable is launched.
    #[inline(never)]
    pub(crate) fn verify_staging(
        &self, guard: &mut LockedGpuRegisters, shadow: u64, fb_bytes: u64,
    ) -> Result<u32, i32> {
        let code = shadow.checked_add(2 * u64::from(REGION_BYTES)).ok_or(-22)?;
        let instance = code.checked_add(0x10000).ok_or(-22)?;
        let end = instance.checked_add(INSTANCE_BYTES as u64).ok_or(-22)?;
        if shadow & u64::from(REGION_BYTES - 1) != 0 || end > fb_bytes {
            return Err(-22);
        }
        avoid_protected(guard, shadow, end)?;
        let mut page_tables = ImageBuffer::allocate(INSTANCE_BYTES)?;
        instance_image(instance, code, self.load.size, page_tables.bytes_mut())?;
        verify_image(guard, shadow, self.shadow.bytes(), false)?;
        verify_image(guard, code, self.load.bytes(), false)?;
        verify_image(guard, instance, page_tables.bytes(), true)?;
        Ok((self.shadow.size + self.load.size + INSTANCE_BYTES) as u32)
    }
}
