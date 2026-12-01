//! Linux firmware ownership and image preparation for the GP107 ACR loader.
use core::{ffi::c_void, ptr::NonNull};
use nv_rs_core::gpu::{
    gp107_acr::{self, AcrFirmware},
    gp107_sec2::{self, GP107_SEC2 as SEC2},
    gp107_wpr::{self, GraphicsFirmware, Sec2Firmware},
};

use crate::{firmware_pack::FirmwareBytes, gp107_gr::NonContextInit, gpu::LockedGpuRegisters};

const REGION_BYTES: u32 = 0x40000;

extern "C" {
    fn nv_rs_bringup_note(pci: *mut c_void, stage: u32, value: u32);
    fn nv_rs_os_busy_us(microseconds: u32);
    fn nv_rs_os_schedule_tick();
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
    load_ucode: FirmwareBytes,
    load_boot: FirmwareBytes,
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
    Ok(PreparedFirmware { load_ucode: ucode, load_boot: boot, shadow, load, unload, unload_boot })
}

const PRAMIN_WINDOW: u32 = 0x1700;
const PRAMIN: u32 = 0x70_0000;
const WPR_INDEX: u32 = 0x10_0cd4;
const PAGE: u64 = 0x1000;
const CODE_VA: u64 = 0x10000;
const CONTEXT_PREFIX: usize = 0x80000;
const CONTEXT_LIMIT: usize = 0x100000;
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
    guard: &mut LockedGpuRegisters, address: u64, data: &[u8], binding: Option<&AcrFirmware<'_>>,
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
                    if let Some(acr) = binding {
                        verify_sec2_bind(aperture.guard, address, acr)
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

const PMU: u32 = 0x10_a000;
const PMC_ENABLE: u32 = 0x200;
const FECS: u32 = 0x40_9000;
const GPCCS: u32 = 0x41_a000;

fn masked_write(guard: &mut LockedGpuRegisters, reg: u32, mask: u32, value: u32) -> Result<(), i32> {
    let previous = guard.read(reg)?;
    guard.write(reg, (previous & !mask) | (value & mask))
}

// Reset bit from the device's TOP table, as decoded by Linux v6.8 Nouveau
// nvkm/subdev/top/gk104.c. SEC2 register sequence: nvkm/falcon/{gm200,gp102}.c.
fn engine_pmc_mask(guard: &mut LockedGpuRegisters, engine: u32) -> Result<u32, i32> {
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
            if kind == Some(engine) {
                return reset.map(|bit| 1 << bit).ok_or(-19);
            }
            reset = None;
            kind = None;
        }
    }
    Err(-19)
}

fn reset_falcon(guard: &mut LockedGpuRegisters, base: u32) -> Result<(), i32> {
    masked_write(guard, base + 0x3c0, 1, 1)?;
    unsafe { nv_rs_os_busy_us(10) };
    masked_write(guard, base + 0x3c0, 1, 0)?;
    for _ in 0..1000 {
        if guard.read(base + 0x10c)? & 6 == 0 {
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
    wait_bind(guard, SEC2, 5, true)?;
    guard.write(SEC2 + 0x004, 8)?;
    masked_write(guard, SEC2 + 0x058, 2, 2)?;
    wait_bind(guard, SEC2, 0, false)
}

fn wait_bind(guard: &mut LockedGpuRegisters, base: u32, state: u32, interrupt: bool) -> Result<(), i32> {
    for _ in 0..1000 {
        if (!interrupt || guard.read(base + 0x008)? & 8 != 0)
            && (guard.read(base + 0x0dc)? >> 12) & 7 == state
        {
            return Ok(());
        }
        unsafe { nv_rs_os_busy_us(10) };
    }
    Err(-110)
}

#[inline(never)]
fn verify_sec2_bind(
    guard: &mut LockedGpuRegisters, instance: u64, acr: &AcrFirmware<'_>,
) -> Result<(), i32> {
    let pmc_mask = engine_pmc_mask(guard, 0x0d)?;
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
        reset_falcon(guard, SEC2)?;
        note(0x4c47_0022, guard.read(SEC2 + 0x10c)?);
        let bound = bind_falcon_instance(guard, instance);
        note(0x4c47_0023, guard.read(SEC2 + 0x008)?);
        note(0x4c47_0024, guard.read(SEC2 + 0x0dc)?);
        bound?;
        stage_falcon_bootloader(guard, SEC2, acr)?;
        note(0x4c47_0026, acr.boot_address);
        Ok(())
    })();
    let reset = reset_falcon(guard, SEC2);
    note(0x4c47_0025, reset.as_ref().err().copied().unwrap_or(0) as u32);
    let restore = masked_write(guard, PMC_ENABLE, pmc_mask, original_pmc);
    reset.and(restore).and(tested)
}

// Falcon v1 PIO ports; Linux v6.8 Nouveau nvkm/falcon/gm200.c.
#[inline(never)]
fn stage_falcon_bootloader(
    guard: &mut LockedGpuRegisters, base: u32, acr: &AcrFirmware<'_>,
) -> Result<(), i32> {
    let code_capacity = (guard.read(base + 0x108)? & 0x1ff) << 8;
    let boot_len = u32::try_from(acr.bootloader.len()).map_err(|_| -22)?;
    if boot_len == 0 || boot_len & 0xff != 0 {
        return Err(-22);
    }
    let boot_offset = code_capacity.checked_sub(boot_len).ok_or(-22)?;
    guard.write(base + 0x180, (1 << 24) | boot_offset)?;
    for (index, block) in acr.bootloader.chunks_exact(0x100).enumerate() {
        guard.write(base + 0x188, (acr.boot_address >> 8) + index as u32)?;
        for word in block.chunks_exact(4) {
            guard.write(base + 0x184, get_word(word))?;
        }
    }

    let mut descriptor = [0; 76];
    acr.boot_descriptor(CODE_VA, &mut descriptor).map_err(|_| -22)?;
    guard.write(base + 0x1c0, 1 << 24)?;
    for word in descriptor.chunks_exact(4) {
        guard.write(base + 0x1c4, get_word(word))?;
    }
    guard.write(base + 0x1c0, 1 << 25)?;
    for word in descriptor.chunks_exact(4) {
        if guard.read(base + 0x1c4)? != get_word(word) {
            return Err(-5);
        }
    }
    Ok(())
}

/// GP107 uses the GP100 small-page layout. The instance block, root, three
/// intermediate directories and 4 KiB PTE table occupy six contiguous pages.
/// The firmware and temporary context each get their own low-VA address space.
fn instance_image(
    instance: u64, data: u64, bytes: usize, engine_pointer: u64, image: &mut [u8],
) -> Result<(), i32> {
    const LAST_MAPPED_BYTE: usize = 0x200000 - CODE_VA as usize;
    if image.len() != INSTANCE_BYTES || (instance | data) & (PAGE - 1) != 0
        || bytes == 0 || bytes > LAST_MAPPED_BYTE
    {
        return Err(-22);
    }
    let store = |image: &mut [u8], offset: usize, value: u64| {
        image[offset..offset + 8].copy_from_slice(&value.to_le_bytes());
    };
    let root = instance + PAGE;
    store(image, 0x200, root | (1 << 10) | (1 << 11));
    store(image, 0x208, (1u64 << 49) - 1);
    store(image, 0x210, engine_pointer);
    for page in 1..=4 {
        let entry = if page == 4 { 8 } else { 0 };
        let next = instance + (page + 1) * PAGE;
        store(image, (page * PAGE) as usize + entry, (next >> 4) | 2);
    }
    for page in 0..bytes.div_ceil(PAGE as usize) {
        let address = data + page as u64 * PAGE;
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
        instance_image(instance, code, self.load.size, 0, page_tables.bytes_mut())?;
        verify_image(guard, shadow, self.shadow.bytes(), None)?;
        verify_image(guard, code, self.load.bytes(), None)?;
        let acr = AcrFirmware::parse(self.load_ucode.bytes(), self.load_boot.bytes())
            .map_err(|_| -22)?;
        verify_image(guard, instance, page_tables.bytes(), Some(&acr))?;
        Ok((self.shadow.size + self.load.size + INSTANCE_BYTES) as u32)
    }
}


// Linux v6.8 Nouveau subdev/pmu/{gm200,gp102}.c uses the PMU-specific
// context trigger and the common Falcon state register without an IRQ gate.
fn bind_pmu_instance(guard: &mut LockedGpuRegisters, instance: u64) -> Result<(), i32> {
    masked_write(guard, PMU + 0x048, 1, 1)?;
    for (offset, value) in [(0xe00, 4), (0xe04, 0), (0xe08, 4), (0xe0c, 5), (0xe10, 6)] {
        guard.write(PMU + offset, value)?;
    }
    masked_write(guard, PMU + 0x090, 1 << 16, 1 << 16)?;
    guard.write(PMU + 0x480, (1 << 30) | (instance >> 12) as u32)?;
    wait_bind(guard, PMU, 5, false)?;
    guard.write(PMU + 0x004, 8)?;
    masked_write(guard, PMU + 0x058, 2, 2)?;
    wait_bind(guard, PMU, 0, false)
}

#[inline(never)]
fn run_falcon_bootloader(
    guard: &mut LockedGpuRegisters, base: u32, boot: u32, expected: u32,
) -> Result<(), i32> {
    let pci = guard.pci_token();
    guard.write(base + 0x040, 0xcafe_beef)?;
    guard.write(base + 0x104, boot)?;
    guard.write(base + 0x100, 2)?;
    let mut clock = crate::clock::LinuxClock;
    let start = clock.monotonic_ns();
    while clock.monotonic_ns().wrapping_sub(start) < 2_000_000_000 {
        if guard.read(base + 0x100)? & 0x10 != 0 {
            let mailbox = guard.read(base + 0x040)?;
            unsafe { nv_rs_bringup_note(pci, 0x4c47_0032 + u32::from(base == PMU), mailbox) };
            guard.write(base + 0x004, 0x10)?;
            return if mailbox == expected { Ok(()) } else { Err(-5) };
        }
        unsafe { nv_rs_os_schedule_tick() };
    }
    Err(-110)
}

fn wpr_bounds(guard: &mut LockedGpuRegisters) -> Result<[(u64, u64); 2], i32> {
    let original = guard.read(WPR_INDEX)? & 0xf;
    let result = (|| {
        let mut bounds = [(0, 0); 2];
        for (offset, (lo, hi)) in bounds.iter_mut().enumerate() {
            let selector = 2 + 2 * offset as u32;
            guard.write(WPR_INDEX, selector)?;
            *lo = u64::from(guard.read(WPR_INDEX)? & 0xffff_ff00) << 8;
            guard.write(WPR_INDEX, selector + 1)?;
            *hi = u64::from(guard.read(WPR_INDEX)? & 0xffff_ff00) << 8;
        }
        Ok(bounds)
    })();
    guard.write(WPR_INDEX, original)?;
    result
}

#[inline(never)]
fn unload_protection(
    aperture: &mut Aperture<'_>, code: u64, instance: u64, unload: &AcrFirmware<'_>,
    image: &[u8],
) -> Result<(), i32> {
    let status = (|| {
        write_image(aperture, code, image)?;
        check_image(aperture, code, image)?;
        reset_falcon(aperture.guard, PMU)?;
        bind_pmu_instance(aperture.guard, instance)?;
        stage_falcon_bootloader(aperture.guard, PMU, unload)?;
        run_falcon_bootloader(aperture.guard, PMU, unload.boot_address, 0x1d)
    })();
    reset_falcon(aperture.guard, PMU).and(status)
}

fn start_falcon(guard: &mut LockedGpuRegisters, base: u32) -> Result<(), i32> {
    // The staged secure Falcon advertises that it requires the alternate start
    // doorbell via CPUCTL bit 6. Nouveau nvkm_falcon_v1_start uses this test.
    let doorbell = if guard.read(base + 0x100)? & 0x40 != 0 { 0x130 } else { 0x100 };
    guard.write(base + doorbell, 2)
}

#[inline(never)]
fn verify_graphics_falcons(guard: &mut LockedGpuRegisters) -> Result<usize, i32> {
    let pci = guard.pci_token();
    let note = |step, value| unsafe { nv_rs_bringup_note(pci, step, value) };
    guard.write(SEC2 + 0x014, u32::MAX)?;
    start_falcon(guard, SEC2)?;
    let seq = gp107_sec2::bootstrap_graphics(guard, 250, || unsafe { nv_rs_os_schedule_tick() });
    if let Err(error) = seq {
        let (stage, reason) = match error {
            gp107_sec2::Error::Io(status) => (1, status.0),
            gp107_sec2::Error::Malformed => (2, 0),
            gp107_sec2::Error::Timeout => (3, 0),
            gp107_sec2::Error::Rejected(gp107_acr::BootstrapReplyError::UnexpectedReply) => (4, 0),
            gp107_sec2::Error::Rejected(gp107_acr::BootstrapReplyError::Firmware(code)) => (5, code),
        };
        note(0x4c47_0040, stage);
        note(0x4c47_0041, reason);
        note(0x4c47_0042, guard.read(SEC2 + 0x100)?);
        note(0x4c47_0043, guard.read(SEC2 + 0xa30)?);
        note(0x4c47_0044, guard.read(SEC2 + 0xa34)?);
        return Err(if stage == 3 { -110 } else { -5 });
    }
    note(0x4c47_0045, 2);

    let mailbox = FECS + 0x800;
    guard.write(mailbox, 0)?;
    guard.write(GPCCS + 0x10c, 0)?;
    guard.write(FECS + 0x10c, 0)?;
    start_falcon(guard, GPCCS)?;
    start_falcon(guard, FECS)?;
    let mut clock = crate::clock::LinuxClock;
    let start = clock.monotonic_ns();
    while clock.monotonic_ns().wrapping_sub(start) < 2_000_000_000 {
        let value = guard.read(mailbox)?;
        if value & 1 != 0 {
            note(0x4c47_0046, value);
            return verify_context_sizes(guard);
        }
        unsafe { nv_rs_os_schedule_tick() };
    }
    note(0x4c47_0047, guard.read(mailbox)?);
    note(0x4c47_0048, guard.read(FECS + 0x100)?);
    note(0x4c47_0049, guard.read(GPCCS + 0x100)?);
    Err(-110)
}

// After the ready message, query the firmware instead of assuming the
// context sizes from a later GPU. Nouveau v6.8 nvkm/engine/gr/gf100.c.
#[inline(never)]
fn verify_context_sizes(guard: &mut LockedGpuRegisters) -> Result<usize, i32> {
    use nv_rs_core::gpu::gr_golden::{FECS_MAILBOX0, FECS_METHOD_DATA, FECS_METHOD_PUSH};
    guard.write(FECS_MAILBOX0, 0)?;
    guard.write(FECS_METHOD_DATA, 0x7fff_ffff)?;
    guard.write(FECS_METHOD_PUSH, 0x21)?;
    let pci = guard.pci_token();
    let mut main_bytes = 0;
    for (method, note) in [(0x10, 0x4c47_004a), (0x16, 0x4c47_004b), (0x25, 0x4c47_004c)] {
        guard.write(FECS_MAILBOX0, 0)?;
        guard.write(FECS_METHOD_DATA, 0)?;
        guard.write(FECS_METHOD_PUSH, method)?;
        let mut clock = crate::clock::LinuxClock;
        let start = clock.monotonic_ns();
        let size = loop {
            let reply = guard.read(FECS_MAILBOX0)?;
            if reply != 0 {
                break reply;
            }
            if clock.monotonic_ns().wrapping_sub(start) >= 2_000_000_000 {
                return Err(-110);
            }
            unsafe { nv_rs_os_schedule_tick() };
        };
        unsafe { nv_rs_bringup_note(pci, note, size) };
        if method == 0x10 {
            main_bytes = size as usize;
        }
    }
    Ok(main_bytes)
}

// Submit a FECS method against an isolated instance and require a method-specific
// acknowledgement. The GP107 firmware reports bind and save with different masks.
fn context_method(
    guard: &mut LockedGpuRegisters, method: u32, instance_word: u32, done: u32, failed: u32,
) -> Result<(), i32> {
    use nv_rs_core::gpu::gr_golden::{FECS_MAILBOX0, FECS_METHOD_DATA, FECS_METHOD_PUSH};

    masked_write(guard, FECS_MAILBOX0, done | failed, 0)?;
    guard.write(FECS_METHOD_DATA, instance_word)?;
    guard.write(FECS_METHOD_PUSH, method)?;
    let mut clock = crate::clock::LinuxClock;
    let start = clock.monotonic_ns();
    loop {
        let reply = guard.read(FECS_MAILBOX0)?;
        if reply & (done | failed) != 0 || clock.monotonic_ns().wrapping_sub(start) >= 2_000_000_000 {
            unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_0050 | method, reply) };
            if reply & failed != 0 {
                return Err(-5);
            }
            return if reply & done != 0 { Ok(()) } else { Err(-110) };
        }
        unsafe { nv_rs_os_schedule_tick() };
    }
}

fn wait_register(
    guard: &mut LockedGpuRegisters, register: u32, accept: impl Fn(u32) -> bool,
) -> Result<(), i32> {
    let mut clock = crate::clock::LinuxClock;
    let start = clock.monotonic_ns();
    while clock.monotonic_ns().wrapping_sub(start) < 2_000_000_000 {
        if accept(guard.read(register)?) {
            return Ok(());
        }
        unsafe { nv_rs_os_schedule_tick() };
    }
    Err(-110)
}

// Serialize the Pascal PDB invalidate with the same GPU register lease used
// for page-table setup. The address is packed in units of 256 bytes.
#[inline(never)]
fn invalidate_context_table(guard: &mut LockedGpuRegisters, root: u64) -> Result<(), i32> {
    wait_register(guard, 0x100c80, |value| value & 0x00ff_0000 != 0)?;
    let pdb = root >> 8;
    guard.write(0x100cb8, pdb as u32)?;
    guard.write(0x100cec, (pdb >> 32) as u32)?;
    guard.write(0x100cbc, 0x8000_0001)?;
    wait_register(guard, 0x100c80, |value| value & 0x8000 != 0)
}

#[inline(never)]
fn prepare_context_controller(guard: &mut LockedGpuRegisters) -> Result<(), i32> {
    // Nouveau v6.8 ctxgf100.c and gf100_gr_fecs_reset: force FE clocks
    // during the context-switch controller reset, then return to auto.
    let prepared = (|| {
        guard.write(0x404170, 0x12)?;
        wait_register(guard, 0x404170, |value| value & 0x10 == 0)?;
        guard.write(FECS + 0x614, 0x70)?;
        unsafe { nv_rs_os_busy_us(10) };
        masked_write(guard, FECS + 0x614, 0x700, 0x700)?;
        unsafe { nv_rs_os_busy_us(10) };
        let _ = guard.read(FECS + 0x614)?;
        Ok(())
    })();
    let auto = guard.write(0x404170, 0x10)
        .and_then(|()| wait_register(guard, 0x404170, |value| value & 0x10 == 0));
    auto.and(prepared)?;
    guard.write(0x40802c, 1)
}

/// Bind and save an inactive context to establish GPU DMA in both directions.
/// The caller stops GR before restoring this instance and its backing pages.
#[inline(never)]
fn verify_context_transfer(
    aperture: &mut Aperture<'_>, instance: u64, main_bytes: usize,
) -> Result<(), i32> {
    use nv_rs_core::gpu::gr_golden::{inst_block_word_vidmem, FECS_METHOD_BIND, FECS_METHOD_GOLDEN_SAVE};

    if !(0x1000..=CONTEXT_LIMIT).contains(&main_bytes) || main_bytes & 3 != 0 {
        return Err(-22);
    }
    let bytes = (CONTEXT_PREFIX + main_bytes).next_multiple_of(PAGE as usize);
    let data = instance + INSTANCE_BYTES as u64;
    let mut tables = ImageBuffer::allocate(INSTANCE_BYTES)?;
    let context_pointer = (CODE_VA + CONTEXT_PREFIX as u64) | 4;
    instance_image(instance, data, bytes, context_pointer, tables.bytes_mut())?;

    let mut contents = ImageBuffer::allocate(bytes)?;
    contents.bytes_mut()[0x1c] = 1;
    write_image(aperture, data, contents.bytes())?;
    write_image(aperture, instance, tables.bytes())?;
    check_image(aperture, instance, tables.bytes())?;
    let _ = aperture.read(data + bytes as u64 - 4)?;

    let pci = aperture.guard.pci_token();
    unsafe { nv_rs_bringup_note(pci, 0x4c47_0051, bytes as u32) };
    invalidate_context_table(aperture.guard, instance + PAGE)?;
    prepare_context_controller(aperture.guard)?;
    unsafe { nv_rs_bringup_note(pci, 0x4c47_0052, 1) };
    let instance_word = inst_block_word_vidmem(instance);
    context_method(aperture.guard, FECS_METHOD_BIND, instance_word, 0x10, 0x20)?;
    context_method(aperture.guard, FECS_METHOD_GOLDEN_SAVE, instance_word, 1, 2)?;
    masked_write(aperture.guard, FECS + 0xb00, 0x8000_0000, 0)?;

    let image = data + CONTEXT_PREFIX as u64;
    let mut changed = 0;
    for offset in (0..main_bytes).step_by(4) {
        if aperture.read(image + offset as u64)? != 0 {
            changed += 1;
        }
    }
    unsafe { nv_rs_bringup_note(aperture.guard.pci_token(), 0x4c47_005a, changed) };
    if changed == 0 {
        return Err(-5);
    }
    Ok(())
}

impl PreparedFirmware {
    /// Owns the experimental ACR transaction from the first byte written
    /// through signed unload and readback of the restored framebuffer.
    #[inline(never)]
    pub(crate) fn verify_acr_cycle(
        &self, guard: &mut LockedGpuRegisters, shadow: u64, fb_bytes: u64, graphics: Option<&NonContextInit>, probe_context: bool,
    ) -> Result<(), i32> {
        let protected = shadow.checked_add(u64::from(REGION_BYTES)).ok_or(-22)?;
        let code = protected.checked_add(u64::from(REGION_BYTES)).ok_or(-22)?;
        let instance = code.checked_add(0x10000).ok_or(-22)?;
        let firmware_end = instance.checked_add(INSTANCE_BYTES as u64).ok_or(-22)?;
        let scratch = if probe_context && graphics.is_some() {
            Some(firmware_end)
        } else {
            None
        };
        let end = if let Some(context_instance) = scratch {
            context_instance.checked_add((INSTANCE_BYTES + CONTEXT_PREFIX + CONTEXT_LIMIT) as u64)
                .ok_or(-22)?
        } else {
            firmware_end
        };
        if shadow & u64::from(REGION_BYTES - 1) != 0 || end > fb_bytes {
            return Err(-22);
        }

        let before = wpr_bounds(guard)?;
        let pci = guard.pci_token();
        for (index, (lo, hi)) in before.iter().enumerate() {
            unsafe {
                nv_rs_bringup_note(pci, 0x4c47_0038 + (2 * index) as u32, (lo >> 16) as u32);
                nv_rs_bringup_note(pci, 0x4c47_0039 + (2 * index) as u32, (hi >> 16) as u32);
            }
            if hi >= lo && (*hi != 0 || *lo != 0) {
                return Err(-16);
            }
        }
        avoid_protected(guard, shadow, end)?;

        let sec2_mask = engine_pmc_mask(guard, 0x0d)?;
        let sec2_pmc = guard.read(PMC_ENABLE)?;
        // The firmware's own fuse chooses the unload signature independently
        // of which SEC2 signature was selected for ACR load.
        let pmu_debug = guard.read(PMU + 0xc08)? & (1 << 20) != 0;
        let unload = AcrFirmware::parse(self.unload.bytes(), self.unload_boot.bytes()).map_err(|_| -22)?;
        let acr = AcrFirmware::parse(self.load_ucode.bytes(), self.load_boot.bytes()).map_err(|_| -22)?;
        let mut unload_image = ImageBuffer::allocate(unload.image_size())?;
        unload.prepare_unload(pmu_debug, unload_image.bytes_mut()).map_err(|_| -22)?;
        let mut page_tables = ImageBuffer::allocate(INSTANCE_BYTES)?;
        instance_image(instance, code, self.load.size, 0, page_tables.bytes_mut())?;
        let mut original = ImageBuffer::allocate((end - shadow) as usize)?;
        let mut aperture = Aperture::open(guard)?;
        let saved = read_snapshot(&mut aperture, shadow, original.bytes_mut());
        let result = match saved {
            Ok(()) => run_acr_transaction(
                &mut aperture, shadow, code, instance, &self.shadow, &self.load,
                &page_tables, &acr, &unload, &unload_image, &original,
                before, sec2_mask, sec2_pmc, graphics, scratch,
            ),
            Err(error) => Err(error),
        };
        aperture.close().and(result)
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn run_acr_transaction(
    aperture: &mut Aperture<'_>, shadow: u64, code: u64, instance: u64,
    wpr_image: &ImageBuffer, firmware: &ImageBuffer, page_tables: &ImageBuffer,
    acr: &AcrFirmware<'_>, unload: &AcrFirmware<'_>, unload_image: &ImageBuffer,
    original: &ImageBuffer, before: [(u64, u64); 2], sec2_mask: u32, sec2_pmc: u32, graphics: Option<&NonContextInit>, scratch: Option<u64>,
) -> Result<(), i32> {
    let pci = aperture.guard.pci_token();
    let mut started = false;
    let mut touched_sec2 = false;
    let mut graphics_state = None;
    let tested = (|| {
        for (address, image) in [
            (shadow, wpr_image.bytes()), (code, firmware.bytes()), (instance, page_tables.bytes()),
        ] {
            write_image(aperture, address, image)?;
            check_image(aperture, address, image)?;
        }

        // Establish that the signed recovery path can bind and stage before
        // allowing SEC2 to change protection state.
        let pmu = (|| {
            reset_falcon(aperture.guard, PMU)?;
            bind_pmu_instance(aperture.guard, instance)?;
            stage_falcon_bootloader(aperture.guard, PMU, unload)
        })();
        reset_falcon(aperture.guard, PMU).and(pmu)?;
        unsafe { nv_rs_bringup_note(pci, 0x4c47_0031, 1) };

        touched_sec2 = true;
        masked_write(aperture.guard, PMC_ENABLE, sec2_mask, sec2_mask)?;
        let _ = aperture.guard.read(PMC_ENABLE)?;
        reset_falcon(aperture.guard, SEC2)?;
        bind_falcon_instance(aperture.guard, instance)?;
        stage_falcon_bootloader(aperture.guard, SEC2, acr)?;
        started = true;
        run_falcon_bootloader(aperture.guard, SEC2, acr.boot_address, 0)?;

        let [(lo, hi), _] = wpr_bounds(aperture.guard)?;
        let expected = shadow + u64::from(REGION_BYTES);
        if lo != expected || hi + 0x20000 != code {
            return Err(-5);
        }
        unsafe { nv_rs_bringup_note(pci, 0x4c47_0034, (lo >> 16) as u32) };
        if let Some(non_context) = graphics {
            let mask = engine_pmc_mask(aperture.guard, 0)?;
            graphics_state = Some((mask, aperture.guard.read(PMC_ENABLE)?));
            masked_write(aperture.guard, PMC_ENABLE, mask, 0)?;
            let _ = aperture.guard.read(PMC_ENABLE)?;
            masked_write(aperture.guard, PMC_ENABLE, mask, mask)?;
            let _ = aperture.guard.read(PMC_ENABLE)?;
            non_context.initialize(aperture.guard)?;
            let main_bytes = verify_graphics_falcons(aperture.guard)?;
            if let Some(context_instance) = scratch {
                let result = verify_context_transfer(aperture, context_instance, main_bytes);
                if let Err(error) = result {
                    unsafe { nv_rs_bringup_note(pci, 0x4c47_005b, error as u32) };
                }
                result?;
            }
        }
        Ok(())
    })();

    let sec2_reset = if touched_sec2 {
        let reset = reset_falcon(aperture.guard, SEC2);
        let clocks = masked_write(aperture.guard, PMC_ENABLE, sec2_mask, sec2_pmc);
        reset.and(clocks)
    } else {
        Ok(())
    };
    let stop_graphics = if let Some((mask, _)) = graphics_state {
        let stop = masked_write(aperture.guard, PMC_ENABLE, mask, 0);
        let flush = aperture.guard.read(PMC_ENABLE).map(|_| ());
        stop.and(flush)
    } else {
        Ok(())
    };
    let unload_result = if started {
        unload_protection(aperture, code, instance, unload, unload_image.bytes())
    } else {
        Ok(())
    };

    let restored = (|| {
        // The saved bytes include the FECS instance and its PTEs. Keep GR in
        // reset until those bytes have been restored and read back.
        if wpr_bounds(aperture.guard)? != before {
            unsafe { nv_rs_bringup_note(pci, 0x4c47_003f, 1) };
            return Err(-5);
        }
        sec2_reset?;
        stop_graphics?;
        unload_result?;
        write_image(aperture, shadow, original.bytes())?;
        check_image(aperture, shadow, original.bytes())
    })();
    let graphics_clocks = if let Some((mask, saved)) = graphics_state {
        masked_write(aperture.guard, PMC_ENABLE, mask, saved)
    } else {
        Ok(())
    };
    restored.and(graphics_clocks).and(tested)
}
