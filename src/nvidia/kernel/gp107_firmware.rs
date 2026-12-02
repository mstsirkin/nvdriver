//! Linux firmware ownership and image preparation for the GP107 ACR loader.
use core::{ffi::c_void, num::NonZeroUsize, ptr::NonNull};
use nv_rs_core::dma::{Backend, Backing, DeviceMapping};
use nv_rs_core::gpu::{
    acr_inputs::{FLUSH_ADDRESS_REGISTER, FLUSH_ADDRESS_SHIFT, FLUSH_BYTES},
    gp107_acr::{self, AcrFirmware, StockLoad},
    gp107_pmu_init::Framebuffer,
    gp107_sec2::{self, GP107_SEC2 as SEC2},
    firmware_pack::Pack,
    firmware_unpack::{Limits, Role},
    gp107_wpr::{self, AuxiliaryWprClients, GraphicsFirmware, PmuFirmware, PmuWprClients, Sec2Firmware},
};

use crate::firmware::Firmware;
use crate::firmware_pack::{self, LoadedPack};
use crate::{dma::LinuxDma, firmware_pack::FirmwareBytes, gp107_gr::{NonContextInit, BUNDLE_BYTES, PAGEPOOL_BYTES, GOLDEN_BUFFER_BYTES}, gpu::{GpuLease, LockedGpuRegisters}};

#[path = "gp107_pmu_probe.rs"]
mod pmu_probe;

const WPR_ALIGNMENT: u64 = 0x40000;
const GRAPHICS_REGION_BYTES: u32 = WPR_ALIGNMENT as u32;
const PMU_REGION_BYTES: u32 = 0xc0000;
const FULL_PMU_REGION_BYTES: u32 = 0x100000;

unsafe extern "C" {
    fn nv_rs_bringup_note(pci: *mut c_void, stage: u32, value: u32);
    fn nv_rs_pci_bus_master(pci: *mut c_void, enabled: bool) -> i32;
    fn nv_rs_pci_bar1_bytes(pci: *mut c_void, bytes: *mut u64) -> i32;
    fn nv_rs_pci_bar1_map(pci: *mut c_void, offset: u64, bytes: u64) -> i32;
    fn nv_rs_pci_bar1_read32(pci: *mut c_void, offset: u64, value: *mut u32) -> i32;
    fn nv_rs_pci_bar1_write32(pci: *mut c_void, offset: u64, value: u32) -> i32;
    fn nv_rs_pci_bar1_unmap(pci: *mut c_void);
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
        unsafe {
            Ok(Self {
                boot: FirmwareBytes::request(pci, paths[0])?,
                instructions: FirmwareBytes::request(pci, paths[1])?,
                data: FirmwareBytes::request(pci, paths[2])?,
                signature: FirmwareBytes::request(pci, paths[3])?,
            })
        }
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
    load_ucode: LoadUcode,
    load_boot: FirmwareBytes,
    shadow: ImageBuffer,
    load: ImageBuffer,
    unload: FirmwareBytes,
    unload_boot: FirmwareBytes,
}

const STOCK_ACR_RECORDS: [(u32, usize); 6] = [
    (0x114fcb0, 0x4300),
    (0x114fcc8, 0x24),
    (0x114fce0, 0x10),
    (0x114fcf8, 0x10),
    (0x114fd10, 0x04),
    (0x114fd28, 0x04),
];

enum LoadUcode {
    Linux(FirmwareBytes),
    Stock(ImageBuffer),
}

impl LoadUcode {
    #[inline(never)]
    fn parse<'a>(&'a self, boot: &'a FirmwareBytes) -> Result<AcrFirmware<'a>, i32> {
        let acr = match self {
            Self::Linux(image) => AcrFirmware::parse(image.bytes(), boot.bytes()),
            Self::Stock(records) => {
                let mut rest = records.bytes();
                let [image, layout, production, debug, patch_location, patch_index] =
                    STOCK_ACR_RECORDS.map(|(_, size)| {
                        let (record, tail) = rest.split_at(size);
                        rest = tail;
                        record
                    });
                AcrFirmware::parse_stock_load(
                    &StockLoad { image, layout, production, debug, patch_location, patch_index },
                    boot.bytes(),
                )
            }
        };
        acr.map_err(|_| -22)
    }
}

#[derive(Clone, Copy)]
pub(crate) struct PmuProbeRegisters {
    pub pmu_hwcfg: u32,
    pub sec2_hwcfg: u32,
    pub dpu_hwcfg: u32,
}

impl PreparedFirmware {
    #[inline(never)]
    fn prepare_board(lease: &GpuLease, pmu_clock: bool) -> Result<pmu_probe::BoardGroups, i32> {
        let mut guard = unsafe { lease.lock_register_io()? };
        let pci = guard.pci_token();
        let fuses = pmu_clock.then(|| pmu_probe::read_vin_fuses(&mut guard)).transpose()?;
        drop(guard);
        unsafe { pmu_probe::BoardGroups::from_acpi(pci, fuses.as_ref()) }
    }

    pub(crate) fn sizes(&self) -> Result<(u32, u32, u32), i32> {
        let unload =
            AcrFirmware::parse(self.unload.bytes(), self.unload_boot.bytes()).map_err(|_| -22)?;
        Ok((self.shadow.size as u32, self.load.size as u32, unload.image_size() as u32))
    }
}

/// The shadow and protected regions are adjacent framebuffer ranges.
/// This stage only writes CPU buffers. The hardware owner must establish GPU residency
/// and an address space before starting SEC2 and must retain the prepared unload image.
#[inline(never)]
pub(crate) unsafe fn prepare(
    pci: *mut c_void,
    shadow_address: u64,
    debug_device: bool,
    pmu_probe: Option<PmuProbeRegisters>,
    pmu_init: bool,
) -> Result<PreparedFirmware, i32> {
    unsafe {
        let fecs = Graphics::request(pci, [
            gp107_file!("gr/fecs_bl"), gp107_file!("gr/fecs_inst"),
            gp107_file!("gr/fecs_data"), gp107_file!("gr/fecs_sig"),
        ])?;
        let gpccs = Graphics::request(pci, [
            gp107_file!("gr/gpccs_bl"), gp107_file!("gr/gpccs_inst"),
            gp107_file!("gr/gpccs_data"), gp107_file!("gr/gpccs_sig"),
        ])?;
        let (shadow, protected_address) = if let Some(registers) = pmu_probe {
            compose_pmu_probe(pci, fecs.borrow(), gpccs.borrow(), registers, shadow_address)?
        } else {
            let protected = shadow_address.checked_add(u64::from(GRAPHICS_REGION_BYTES)).ok_or(-22)?;
            let mut shadow = ImageBuffer::allocate(GRAPHICS_REGION_BYTES as usize)?;
            let descriptor = FirmwareBytes::request(pci, gp107_file!("sec2/desc-1"))?;
            let image = FirmwareBytes::request(pci, gp107_file!("sec2/image-1"))?;
            let signature = FirmwareBytes::request(pci, gp107_file!("sec2/sig-1"))?;
            let used = gp107_wpr::compose(
                fecs.borrow(), gpccs.borrow(),
                Sec2Firmware { descriptor: descriptor.bytes(), image: image.bytes(), signature: signature.bytes() },
                protected, shadow.bytes_mut(),
            ).map_err(|_| -22)?;
            if used != GRAPHICS_REGION_BYTES {
                return Err(-22);
            }
            (shadow, protected)
        };
        let boot = FirmwareBytes::request(pci, gp107_file!("acr/bl"))?;
        let ucode = if pmu_init {
            request_stock_acr(pci)?
        } else {
            LoadUcode::Linux(FirmwareBytes::request(pci, gp107_file!("acr/ucode_load"))?)
        };
        let acr = ucode.parse(&boot)?;
        let mut load = ImageBuffer::allocate(acr.image_size())?;
        acr.prepare_load(shadow_address, protected_address, shadow.size as u32, debug_device, load.bytes_mut())
            .map_err(|_| -22)?;

        let unload = FirmwareBytes::request(pci, gp107_file!("acr/ucode_unload"))?;
        let unload_boot = FirmwareBytes::request(pci, gp107_file!("acr/unload_bl"))?;
        AcrFirmware::parse(unload.bytes(), unload_boot.bytes()).map_err(|_| -22)?;
        Ok(PreparedFirmware { load_ucode: ucode, load_boot: boot, shadow, load, unload, unload_boot })
    }
}

#[inline(never)]
unsafe fn request_stock_acr(pci: *mut c_void) -> Result<LoadUcode, i32> {
    unsafe {
        let loaded = LoadedPack::request_gp107_acr(pci).map_err(|error| match error {
            firmware_pack::Error::Request(errno) => errno,
            firmware_pack::Error::Format(_) => -22,
        })?;
        let pack = loaded.pack().map_err(|_| -22)?;
        let mut records = ImageBuffer::allocate(STOCK_ACR_RECORDS.iter().map(|entry| entry.1).sum())?;
        let mut output = records.bytes_mut();
        for (key, size) in STOCK_ACR_RECORDS {
            let record = decode_probe_asset(&pack, key)?;
            let record = record.bytes().filter(|bytes| bytes.len() == size).ok_or(-22)?;
            let (target, tail) = output.split_at_mut(size);
            for (byte, source) in target.iter_mut().zip(record) {
                *byte = core::hint::black_box(*source);
            }
            output = tail;
        }
        Ok(LoadUcode::Stock(records))
    }
}

#[inline(never)]
fn decode_probe_asset(pack: &Pack<'_>, descriptor: u32) -> Result<Firmware, i32> {
    let record = pack.descriptor(descriptor).ok_or(-22)?;
    Firmware::unpack(
        record.header,
        Role::Primary,
        record.stored,
        Limits { max_output: 0x49500, max_blocks: 2048, max_symbols: 1_000_000 },
        NonZeroUsize::new(0x49500).unwrap(),
    ).map_err(|failure| match failure.error {
        crate::firmware::Error::Allocation => -12,
        _ => -22,
    })
}

#[inline(never)]
unsafe fn compose_pmu_probe(
    pci: *mut c_void,
    fecs: GraphicsFirmware<'_>,
    gpccs: GraphicsFirmware<'_>,
    registers: PmuProbeRegisters,
    shadow_address: u64,
) -> Result<(ImageBuffer, u64), i32> {
    unsafe {
        let loaded = LoadedPack::request_gp107_pmu(pci).map_err(|error| match error {
            firmware_pack::Error::Request(errno) => errno,
            firmware_pack::Error::Format(_) => -22,
        })?;
        let pack = loaded.pack().map_err(|_| -22)?;
        let region = match pack.len() {
            6 => PMU_REGION_BYTES,
            12 => FULL_PMU_REGION_BYTES,
            _ => return Err(-22),
        };
        let protected = shadow_address.checked_add(u64::from(region)).ok_or(-22)?;
        let mut shadow = ImageBuffer::allocate(region as usize)?;
        let pmu_layout = decode_probe_asset(&pack, 0x114f680)?;
        let pmu_image = decode_probe_asset(&pack, 0x114f698)?;
        let pmu_signature = decode_probe_asset(&pack, 0x114b120)?;
        let sec2_layout = decode_probe_asset(&pack, 0x1153b08)?;
        let sec2_image = decode_probe_asset(&pack, 0x1153af0)?;
        let sec2_signature = decode_probe_asset(&pack, 0x1153b20)?;
        let controllers = PmuWprClients {
            pmu: PmuFirmware {
                layout: pmu_layout.bytes().ok_or(-22)?,
                image: pmu_image.bytes().ok_or(-22)?,
                signature: pmu_signature.bytes().ok_or(-22)?,
            },
            sec2: Sec2Firmware {
                descriptor: sec2_layout.bytes().ok_or(-22)?,
                image: sec2_image.bytes().ok_or(-22)?,
                signature: sec2_signature.bytes().ok_or(-22)?,
            },
            pmu_hwcfg: registers.pmu_hwcfg,
            sec2_hwcfg: registers.sec2_hwcfg,
        };
        let used = if region == FULL_PMU_REGION_BYTES {
            compose_full_pmu(
                &pack, fecs, gpccs, controllers, registers.dpu_hwcfg, protected, shadow.bytes_mut(),
            )?
        } else {
            gp107_wpr::compose_with_pmu(fecs, gpccs, controllers, protected, shadow.bytes_mut())
                .map_err(|_| -22)?
        };
        if used != region {
            return Err(-22);
        }
        Ok((shadow, protected))
    }
}

#[inline(never)]
fn compose_full_pmu(
    pack: &Pack<'_>, fecs: GraphicsFirmware<'_>, gpccs: GraphicsFirmware<'_>,
    controllers: PmuWprClients<'_>, dpu_hwcfg: u32, protected: u64, shadow: &mut [u8],
) -> Result<u32, i32> {
    let dpu_layout = decode_probe_asset(pack, 0x114c290)?;
    let dpu_image = decode_probe_asset(pack, 0x114c278)?;
    let dpu_signature = decode_probe_asset(pack, 0x1147a60)?;
    let nvdec_segments = decode_probe_asset(pack, 0x1147190)?;
    let nvdec_image = decode_probe_asset(pack, 0x11471c0)?;
    let nvdec_signature = decode_probe_asset(pack, 0x11475f8)?;
    let auxiliary = AuxiliaryWprClients {
        dpu: PmuFirmware {
            layout: dpu_layout.bytes().ok_or(-22)?,
            image: dpu_image.bytes().ok_or(-22)?,
            signature: dpu_signature.bytes().ok_or(-22)?,
        },
        nvdec_segments: nvdec_segments.bytes().ok_or(-22)?,
        nvdec_image: nvdec_image.bytes().ok_or(-22)?,
        nvdec_signature: nvdec_signature.bytes().ok_or(-22)?,
        dpu_hwcfg,
    };
    gp107_wpr::compose_pmu_clients(fecs, gpccs, controllers, Some(&auxiliary), protected, shadow)
        .map_err(|_| -22)
}

const PRAMIN_WINDOW: u32 = 0x1700;
const PRAMIN: u32 = 0x70_0000;
const WPR_INDEX: u32 = 0x10_0cd4;
const PAGE: u64 = 0x1000;
const CODE_VA: u64 = 0x10000;
const GRAPHICS_VA: u64 = 0x400000;
const CONTEXT_PREFIX: usize = 0x80000;
/// Header fields for a GP107 FECS clone that keeps the golden global buffer VAs.
/// Matches the context used by the inline GR DMA verification.
pub(crate) const CLONED_CONTEXT_HEADER: [(usize, u32); 9] = [
    (0x10, 0), (0x14, 0), (0x18, 0), (0x1c, 1), (0x20, 0),
    (0x28, 0), (0x2c, 0), (0xf4, 0), (0xf8, 0),
];
const CONTEXT_LIMIT: usize = 0x100000;
const GPFIFO_BYTES: usize = 2 * PAGE as usize;
const GOLDEN_BUFFER_OFFSET: usize = CONTEXT_PREFIX + CONTEXT_LIMIT + GPFIFO_BYTES;
const SCRATCH_MAPPED_BYTES: usize = GOLDEN_BUFFER_OFFSET + GOLDEN_BUFFER_BYTES;
const INSTANCE_BYTES: usize = 6 * PAGE as usize;
const GRAPHICS_INSTANCE_BYTES: usize = INSTANCE_BYTES + PAGE as usize;
const MMU_BUFFER_BYTES: usize = 0x20000;
const USERD_CHANNELS: u32 = 4096;
const USERD_POOL_BYTES: usize = USERD_CHANNELS as usize * USERD_STRIDE as usize;
const USERD_INSTANCE_BYTES: usize = INSTANCE_BYTES + PAGE as usize;
const SCRATCH_BYTES: usize =
    GRAPHICS_INSTANCE_BYTES + SCRATCH_MAPPED_BYTES + PAGE as usize + USERD_INSTANCE_BYTES
        + 2 * MMU_BUFFER_BYTES + USERD_POOL_BYTES;
const BAR1_BLOCK: u32 = 0x1704;
const BAR_BIND_STATUS: u32 = 0x1710;
const FIFO_USERD_BAR: u32 = 0x2254;
const USERD_STRIDE: u64 = 0x200;
const FB_MMU_CTRL: u32 = 0x100c80;
const FB_MMU_BUFFER_SIZE: u32 = 0x100cc4;
const FB_MMU_WRITE: u32 = 0x100cc8;
const FB_MMU_READ: u32 = 0x100ccc;

const PCI_COMMAND: u32 = 0x88004;
const PCI_BUS_MASTER: u32 = 0x4;

/// The framebuffer's SYS_MEMBAR target must remain mapped through PMU,
/// GR, and FIFO teardown. NVIDIA's driver uses a zeroed, 32-bit-addressable page.
struct ContextFlushPage {
    dma: LinuxDma,
    backing: Backing,
    mapping: DeviceMapping,
    previous_address: u32,
    mastering_was_enabled: bool,
}

impl ContextFlushPage {
    #[inline(never)]
    fn install(guard: &mut LockedGpuRegisters) -> Result<Self, i32> {
        let pci = guard.pci_token();
        let previous_address = guard.read(FLUSH_ADDRESS_REGISTER)?;
        let mastering_was_enabled = guard.read(PCI_COMMAND)? & PCI_BUS_MASTER != 0;
        let mut dma = unsafe { LinuxDma::from_owned_pci(pci, 32) }.map_err(|error| error.0)?;
        let backing = match dma.allocate(FLUSH_BYTES, PAGE) {
            Ok(backing) => backing,
            Err(error) => return dma.close_in_place().map_err(|error| error.0).and(Err(error.0)),
        };
        let mapping = match dma.map(&backing) {
            Ok(mapping) => mapping,
            Err(error) => {
                dma.release(&backing).map_err(|error| error.0)?;
                dma.close_in_place().map_err(|error| error.0)?;
                return Err(error.0);
            }
        };
        let page = Self { dma, backing, mapping, previous_address, mastering_was_enabled };
        let address = (page.mapping.address >> FLUSH_ADDRESS_SHIFT) as u32;
        let configured = (|| {
            guard.write(FLUSH_ADDRESS_REGISTER, address)?;
            if guard.read(FLUSH_ADDRESS_REGISTER)? != address {
                return Err(-5);
            }
            if !mastering_was_enabled {
                let error = unsafe { nv_rs_pci_bus_master(pci, true) };
                if error != 0 {
                    return Err(error);
                }
            }
            if guard.read(PCI_COMMAND)? & PCI_BUS_MASTER == 0 {
                return Err(-5);
            }
            unsafe {
                nv_rs_bringup_note(pci, 0x4c47_00b7, address);
                nv_rs_bringup_note(pci, 0x4c47_00b8, u32::from(mastering_was_enabled));
            }
            Ok(())
        })();
        if let Err(error) = configured {
            return page.restore(guard).and(Err(error));
        }
        Ok(page)
    }

    #[inline(never)]
    fn restore(mut self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let pci = guard.pci_token();
        if !self.mastering_was_enabled {
            let error = unsafe { nv_rs_pci_bus_master(pci, false) };
            if error != 0 {
                return Err(error);
            }
        }
        guard.write(FLUSH_ADDRESS_REGISTER, self.previous_address)?;
        if guard.read(FLUSH_ADDRESS_REGISTER)? != self.previous_address
            || (guard.read(PCI_COMMAND)? & PCI_BUS_MASTER != 0) != self.mastering_was_enabled
        {
            // LinuxDma retains the mapping when the device can still reach it.
            return Err(-5);
        }
        self.dma.unmap(&self.backing, &self.mapping).map_err(|error| error.0)?;
        self.dma.release(&self.backing).map_err(|error| error.0)?;
        self.dma.close_in_place().map_err(|error| error.0)?;
        unsafe { nv_rs_bringup_note(pci, 0x4c47_00b9, 1) };
        Ok(())
    }
}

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
const PMC_ENABLE_FIFO: u32 = 1 << 8;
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

    let mut descriptor = [0; 84];
    let descriptor = &mut descriptor[..acr.boot_descriptor_bytes()];
    acr.boot_descriptor(CODE_VA, descriptor).map_err(|_| -22)?;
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
    instance: u64, data: u64, virtual_base: u64, bytes: usize, engine_pointer: u64,
    image: &mut [u8],
) -> Result<(), i32> {
    const REGION: u64 = 0x200000;
    let offset = virtual_base % REGION;
    let leaves = (offset + bytes as u64).div_ceil(REGION);
    if (instance | data | virtual_base) & (PAGE - 1) != 0
        || virtual_base >= 0x20000000 || bytes == 0 || leaves > 2
        || virtual_base / REGION + leaves > 256
        || image.len() != (5 + leaves as usize) * PAGE as usize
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
    for page in 1..=3 {
        let next = instance + (page + 1) * PAGE;
        store(image, (page * PAGE) as usize, (next >> 4) | 2);
    }
    for leaf in 0..leaves {
        let entry = (virtual_base / REGION + leaf) * 16 + 8;
        let next = instance + (5 + leaf) * PAGE;
        store(image, (4 * PAGE + entry) as usize, (next >> 4) | 2);
    }
    for page in 0..bytes.div_ceil(PAGE as usize) {
        let address = data + page as u64 * PAGE;
        let index = (offset / PAGE) as usize + page;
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
        let code = shadow.checked_add(2 * self.shadow.size as u64).ok_or(-22)?;
        let instance = code.checked_add(0x10000).ok_or(-22)?;
        let end = instance.checked_add(INSTANCE_BYTES as u64).ok_or(-22)?;
        if shadow & (WPR_ALIGNMENT - 1) != 0 || end > fb_bytes {
            return Err(-22);
        }
        avoid_protected(guard, shadow, end)?;
        let mut page_tables = ImageBuffer::allocate(INSTANCE_BYTES)?;
        instance_image(instance, code, CODE_VA, self.load.size, 0, page_tables.bytes_mut())?;
        verify_image(guard, shadow, self.shadow.bytes(), None)?;
        verify_image(guard, code, self.load.bytes(), None)?;
        let acr = self.load_ucode.parse(&self.load_boot)?;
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
    start_graphics_falcons(guard)
}

#[inline(never)]
fn start_graphics_falcons(guard: &mut LockedGpuRegisters) -> Result<usize, i32> {
    let pci = guard.pci_token();
    let note = |step, value| unsafe { nv_rs_bringup_note(pci, step, value) };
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
    loop {
        let value = guard.read(register)?;
        if accept(value) {
            return Ok(());
        }
        if clock.monotonic_ns().wrapping_sub(start) >= 2_000_000_000 {
            let pci = guard.pci_token();
            unsafe {
                nv_rs_bringup_note(pci, 0x4c47_0150, register);
                nv_rs_bringup_note(pci, 0x4c47_0151, value);
            }
            return Err(-110);
        }
        unsafe { nv_rs_os_schedule_tick() };
    }
}

// Serialize the Pascal PDB invalidate with the same GPU register lease used
// for page-table setup. The address is packed in units of 256 bytes.
#[inline(never)]
fn invalidate_context_table(
    guard: &mut LockedGpuRegisters, root: u64, hub_only: bool,
) -> Result<(), i32> {
    wait_register(guard, 0x100c80, |value| value & 0x00ff_0000 != 0)?;
    let pdb = root >> 8;
    guard.write(0x100cb8, pdb as u32)?;
    guard.write(0x100cec, (pdb >> 32) as u32)?;
    guard.write(0x100cbc, 0x8000_0001 | (u32::from(hub_only) << 2))?;
    wait_register(guard, 0x100c80, |value| value & 0x8000 != 0)
}

/// An empty RAMFC and runlist entry owned by this diagnostic. Every address
/// lies in the framebuffer area already backed up by the ACR transaction.
struct ScratchChannel {
    instance: u64,
    data: u64,
    chid: u32,
    userd_bar_va: u64,
    runlist: u32,
    copy_runlists: [u8; 4],
    runlist_address: u64,
    previous_runlist_base: u32,
    previous_runlist_block: u32,
    previous_bar1: u32,
    previous_userd_bar: u32,
    previous_mmu: [u32; 4],
}

impl ScratchChannel {
    fn locate(guard: &mut LockedGpuRegisters, instance: u64) -> Result<Self, i32> {
        let (runlist, runlists, copy_runlists) = gr_runlists(guard)?;
        let mut aperture_bytes = 0;
        let status = unsafe { nv_rs_pci_bar1_bytes(guard.pci_token(), &mut aperture_bytes) };
        if status != 0 {
            return Err(status);
        }
        // NVIDIA's FIFO post-load routine places the USERD array downwards at 64 KiB
        // alignment below the reserved final page of the BAR1 aperture.
        // The current BAR1 table builder owns one 512 MiB directory.
        if !aperture_bytes.is_power_of_two() || !(0x400000..=0x20000000).contains(&aperture_bytes) {
            return Err(-95);
        }
        let userd_bar_va = (aperture_bytes - PAGE - USERD_POOL_BYTES as u64) & !0xffff;
        // CCSR instances with any value set belong to existing hardware state;
        // the probe borrows only an unused slot. No existing queue is reused.
        let mut chid = None;
        for candidate in 1..128 {
            let control = 0x800000 + candidate * 8;
            if guard.read(control)? == 0 && guard.read(control + 4)? & 1 == 0 {
                chid = Some(candidate);
                break;
            }
        }
        let data = instance + GRAPHICS_INSTANCE_BYTES as u64;
        let runlist_address = data + SCRATCH_MAPPED_BYTES as u64;
        let previous_runlist_base = guard.read(0x2270)?;
        let previous_runlist_block = guard.read(0x2630)?;
        let previous_bar1 = guard.read(BAR1_BLOCK)?;
        let previous_userd_bar = guard.read(FIFO_USERD_BAR)?;
        let previous_mmu = [
            guard.read(FB_MMU_CTRL)?,
            guard.read(FB_MMU_BUFFER_SIZE)?,
            guard.read(FB_MMU_WRITE)?,
            guard.read(FB_MMU_READ)?,
        ];
        unsafe {
            nv_rs_bringup_note(guard.pci_token(), 0x4c47_0064, previous_runlist_block);
            nv_rs_bringup_note(guard.pci_token(), 0x4c47_0065, guard.read(0x204)?);
            nv_rs_bringup_note(guard.pci_token(), 0x4c47_0066, guard.read(PMC_ENABLE)?);
        }
        // USERD snooping uses one FIFO-wide BAR1 base. Borrow it only when
        // every runlist described by TOP is idle.
        for id in 0..16 {
            if runlists & (1 << id) != 0 {
                let status = guard.read(0x2284 + id * 8)?;
                if id == runlist || status & 0x0010_ffff != 0 {
                    unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_0061, status) };
                }
                if status & 0x0010_ffff != 0 {
                    return Err(-16);
                }
            }
        }
        Ok(Self {
            instance, data, chid: chid.ok_or(-16)?, userd_bar_va, runlist, copy_runlists,
            runlist_address,
            previous_runlist_base, previous_runlist_block, previous_bar1, previous_userd_bar,
            previous_mmu,
        })
    }

    fn userd_offset(&self) -> u64 {
        u64::from(self.chid) * USERD_STRIDE
    }

    fn userd_pool(&self) -> u64 {
        self.mmu_buffers().1 + MMU_BUFFER_BYTES as u64
    }

    #[inline(never)]
    fn stage(&self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        let mut memory = ImageBuffer::allocate(SCRATCH_MAPPED_BYTES + PAGE as usize)?;
        let mut tables = ImageBuffer::allocate(GRAPHICS_INSTANCE_BYTES)?;
        let context_pointer = (GRAPHICS_VA + CONTEXT_PREFIX as u64) | 4;
        instance_image(
            self.instance, self.data, GRAPHICS_VA, SCRATCH_MAPPED_BYTES, context_pointer,
            tables.bytes_mut(),
        )?;

        // The GPFIFO precedes the graphics buffers. The runlist and the
        // FIFO-wide USERD pool use separate physical allocations.
        let gpfifo_va = GRAPHICS_VA + (GOLDEN_BUFFER_OFFSET - GPFIFO_BYTES) as u64;
        let userd = self.userd_pool() + self.userd_offset();
        let ramfc = tables.bytes_mut();
        // The working GP107 Nouveau channel uses this RAMFC variant with
        // the same signed graphics firmware as the probe.
        for (offset, value) in [
            (0x08, userd as u32), (0x0c, (userd >> 32) as u32), (0x10, 0xface),
            (0x30, 0xffff_f902), (0x48, gpfifo_va as u32),
            (0x4c, ((gpfifo_va >> 32) as u32) | (10 << 16)),
            (0x84, 0x2040_0000), (0x94, 0x3000_0001), (0x9c, 0x100),
            (0xac, 0x1f), (0xb8, 0xf800_0000), (0xe8, self.chid),
            (0xf8, 0x1000_3080), (0xfc, 0x1000_0010),
        ] {
            ramfc[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }

        let list = &mut memory.bytes_mut()[SCRATCH_MAPPED_BYTES..];
        use nv_rs_core::gpu::legacy_hal::fifo::{
            encode_gp107_runlist_channel, encode_gp107_runlist_group,
        };
        let group = encode_gp107_runlist_group(self.chid, 1, 3, 128).ok_or(-22)?;
        let entry = encode_gp107_runlist_channel(self.chid, 0, self.instance).ok_or(-22)?;
        for (slot, value) in list[..16].chunks_exact_mut(4).zip(group.into_iter().chain(entry)) {
            slot.copy_from_slice(&value.to_le_bytes());
        }
        write_image(aperture, self.data, memory.bytes())?;
        write_image(aperture, self.instance, tables.bytes())?;
        check_image(aperture, self.instance, tables.bytes())?;
        check_image(aperture, self.runlist_address, &memory.bytes()[SCRATCH_MAPPED_BYTES..][..16])?;

        drop(tables);
        let bar_instance = self.runlist_address + PAGE;
        let mut bar_tables = ImageBuffer::allocate(USERD_INSTANCE_BYTES)?;
        instance_image(
            bar_instance, self.userd_pool(), self.userd_bar_va, USERD_POOL_BYTES, 0, bar_tables.bytes_mut(),
        )?;
        write_image(aperture, bar_instance, bar_tables.bytes())?;
        check_image(aperture, bar_instance, bar_tables.bytes())?;

        let zero = ImageBuffer::allocate(MMU_BUFFER_BYTES)?;
        let (write, read) = self.mmu_buffers();
        write_image(aperture, write, zero.bytes())?;
        write_image(aperture, read, zero.bytes())?;
        check_image(aperture, write, zero.bytes())?;
        check_image(aperture, read, zero.bytes())?;
        for offset in (0..USERD_POOL_BYTES).step_by(MMU_BUFFER_BYTES) {
            let address = self.userd_pool() + offset as u64;
            write_image(aperture, address, zero.bytes())?;
            check_image(aperture, address, zero.bytes())?;
        }
        Ok(())
    }

    fn mmu_buffers(&self) -> (u64, u64) {
        let write = self.runlist_address + PAGE + USERD_INSTANCE_BYTES as u64;
        (write, write + MMU_BUFFER_BYTES as u64)
    }

    /// GP107's gm200 framebuffer initializes a read buffer and a write
    /// buffer before GR copies their addresses. The two 128 KiB buffers and
    /// per-instance big-page policy are the working Nouveau defaults for
    /// this firmware. Do not direct GPU transactions to the prior owner's
    /// buffers.
    #[inline(never)]
    fn configure_mmu(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let (write, read) = self.mmu_buffers();
        masked_write(guard, FB_MMU_CTRL, 0x1800, 0x1800)?;
        guard.write(FB_MMU_WRITE, (write >> 8) as u32)?;
        guard.write(FB_MMU_READ, (read >> 8) as u32)?;
        let size = ((MMU_BUFFER_BYTES >> 16) as u32) << 17;
        masked_write(guard, FB_MMU_BUFFER_SIZE, 0x60000, size)?;
        if guard.read(FB_MMU_CTRL)? & 0x1800 != 0x1800
            || guard.read(FB_MMU_WRITE)? != (write >> 8) as u32
            || guard.read(FB_MMU_READ)? != (read >> 8) as u32
            || guard.read(FB_MMU_BUFFER_SIZE)? & 0x60000 != size
        {
            return Err(-5);
        }
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_00b4, size) };
        invalidate_context_table(guard, self.instance + PAGE, false)
    }

    #[inline(never)]
    fn restore_mmu(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let [control, size, write, read] = self.previous_mmu;
        let write_back = guard.write(FB_MMU_WRITE, write);
        let read_back = guard.write(FB_MMU_READ, read);
        let size_back = masked_write(guard, FB_MMU_BUFFER_SIZE, 0x60000, size);
        let control_back = masked_write(guard, FB_MMU_CTRL, 0x1800, control);
        write_back.and(read_back).and(size_back).and(control_back)?;
        if guard.read(FB_MMU_CTRL)? & 0x1800 != control & 0x1800
            || guard.read(FB_MMU_WRITE)? != write
            || guard.read(FB_MMU_READ)? != read
            || guard.read(FB_MMU_BUFFER_SIZE)? & 0x60000 != size & 0x60000
        {
            return Err(-5);
        }
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_00b5, 1) };
        Ok(())
    }

    fn activate_bar1(aperture: &mut Aperture<'_>, instance: u64) -> Result<(), i32> {
        let block = 0x8000_0000 | (instance >> 12) as u32;
        aperture.guard.write(BAR1_BLOCK, block)?;
        wait_register(aperture.guard, BAR_BIND_STATUS, |value| value & 3 == 0)?;
        if aperture.guard.read(BAR1_BLOCK)? != block {
            return Err(-5);
        }
        invalidate_context_table(aperture.guard, instance + PAGE, true)
    }

    #[inline(never)]
    fn verify_bar1_word(
        aperture: &mut Aperture<'_>, page: u64, offset: u64, physical: u64, note: u32,
    ) -> Result<(), i32> {
        const MARKER: u32 = 0x719a_53ef;
        let pci = aperture.guard.pci_token();
        aperture.write(physical, MARKER)?;
        if aperture.read(physical)? != MARKER {
            return Err(-5);
        }
        let error = unsafe { nv_rs_pci_bar1_map(pci, page, PAGE) };
        if error != 0 {
            return Err(error);
        }
        let mut observed = 0;
        let error = unsafe { nv_rs_pci_bar1_read32(pci, offset, &mut observed) };
        unsafe {
            nv_rs_pci_bar1_unmap(pci);
            nv_rs_bringup_note(pci, note, observed);
        }
        aperture.write(physical, 0)?;
        if error != 0 {
            return Err(error);
        }
        if aperture.read(physical)? != 0 || observed != MARKER {
            return Err(-5);
        }
        Ok(())
    }

    #[inline(never)]
    fn bind_userd_bar(&self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        // Prove that the hub can walk the actual graphics PDB and read the
        // context page before asking FECS to access the same mapping.
        Self::activate_bar1(aperture, self.instance)?;
        let context_va = GRAPHICS_VA + CONTEXT_PREFIX as u64;
        let context = self.data + CONTEXT_PREFIX as u64;
        Self::verify_bar1_word(aperture, context_va, 0, context, 0x4c47_00b6)?;
        let last_page = SCRATCH_MAPPED_BYTES as u64 - PAGE;
        Self::verify_bar1_word(aperture, GRAPHICS_VA + last_page, 0, self.data + last_page, 0x4c47_00ba)?;

        Self::activate_bar1(aperture, self.runlist_address + PAGE)?;
        let userd_bar = 0x1000_0000 | (self.userd_bar_va >> 12) as u32;
        aperture.guard.write(FIFO_USERD_BAR, userd_bar)?;
        if aperture.guard.read(FIFO_USERD_BAR)? != userd_bar {
            return Err(-5);
        }
        // Verify the active channel and the first and last slot of the pool.
        for (offset, note) in [
            (self.userd_offset(), 0x4c47_0069),
            (0, 0x4c47_00c1),
            (u64::from(USERD_CHANNELS - 1) * USERD_STRIDE, 0x4c47_00c2),
        ] {
            let marker = offset + USERD_STRIDE - 4;
            Self::verify_bar1_word(
                aperture, self.userd_bar_va + (marker & !(PAGE - 1)), marker % PAGE,
                self.userd_pool() + marker, note,
            )?;
        }
        Ok(())
    }

    fn publish(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        self.publish_instance(guard, self.instance)
    }

    fn publish_instance(&self, guard: &mut LockedGpuRegisters, instance: u64) -> Result<(), i32> {
        use nv_rs_core::gpu::gr_golden::inst_block_word_vidmem;

        let control = 0x800000 + self.chid * 8;
        // The outgoing driver may leave the graphics runlist blocked. Enable
        // only this runlist while the probe owns it (Nouveau gk104_runl_allow).
        masked_write(guard, 0x2630, 1 << self.runlist, 0)?;
        let _ = guard.read(0x2630)?;
        self.note_fifo_state(guard, 0x4c47_0070)?;
        guard.write(control, inst_block_word_vidmem(instance))?;
        self.note_fifo_state(guard, 0x4c47_0080)?;
        if guard.read(control)? & 0x8000_0000 == 0 {
            return Err(-5);
        }
        masked_write(guard, control + 4, 0x400, 0x400)?;
        let submitted = self.submit(guard, 2);
        if submitted.is_err() {
            self.note_fifo_state(guard, 0x4c47_0090)?;
            unsafe {
                nv_rs_bringup_note(
                    guard.pci_token(), 0x4c47_0067, guard.read(0x2284 + self.runlist * 8)?,
                );
                nv_rs_bringup_note(guard.pci_token(), 0x4c47_0068, guard.read(0x2100)?);
            }
        }
        submitted?;
        let status = guard.read(0x2284 + self.runlist * 8)?;
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_0063, status) };
        if status & 0xffff != 2 || guard.read(control)? & 0x8000_0000 == 0 {
            return Err(-5);
        }
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_0060, self.runlist << 16 | self.chid) };
        Ok(())
    }

    fn note_fifo_state(&self, guard: &mut LockedGpuRegisters, code: u32) -> Result<(), i32> {
        let control = 0x800000 + self.chid * 8;
        for (index, register) in [
            0x2100, 0x252c, control, control + 4, 0x2a04, 0x2270,
            0x2280 + self.runlist * 8, 0x2284 + self.runlist * 8,
        ].into_iter().enumerate() {
            let value = guard.read(register)?;
            unsafe { nv_rs_bringup_note(guard.pci_token(), code + index as u32, value) };
        }
        Ok(())
    }

    fn submit(&self, guard: &mut LockedGpuRegisters, entries: u32) -> Result<(), i32> {
        let pending = 0x2284 + self.runlist * 8;
        wait_register(guard, pending, |value| value & 0x0010_0000 == 0)?;
        guard.write(0x2270, (self.runlist_address >> 12) as u32)?;
        guard.write(0x2274, (self.runlist << 20) | entries)?;
        wait_register(guard, pending, |value| value & 0x0010_0000 == 0)
    }

    #[inline(never)]
    fn stop(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let stopped = self.preempt_and_detach(guard);
        let runlist = masked_write(guard, 0x2630, 1 << self.runlist, self.previous_runlist_block);
        let userd = guard.write(FIFO_USERD_BAR, self.previous_userd_bar);
        let bar = guard.write(BAR1_BLOCK, self.previous_bar1)
            .and_then(|()| wait_register(guard, BAR_BIND_STATUS, |value| value & 3 == 0))
            .and_then(|()| {
                if guard.read(FIFO_USERD_BAR)? != self.previous_userd_bar
                    || guard.read(BAR1_BLOCK)? != self.previous_bar1
                {
                    return Err(-5);
                }
                unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_006a, 1) };
                Ok(())
            });
        stopped.and(runlist).and(userd).and(bar)
    }

    fn preempt_and_detach(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let control = 0x800000 + self.chid * 8;
        if guard.read(control)? & 0x8000_0000 == 0
            && guard.read(0x2284 + self.runlist * 8)? & 0x0010_ffff == 0
        {
            guard.write(control, 0)?;
            return if guard.read(control)? == 0 { Ok(()) } else { Err(-5) };
        }
        masked_write(guard, control + 4, 0x800, 0x800)?;
        // GP100 uses hardware channel groups. Preempt this TSG and wait for
        // Host to drain it before removing the runlist and clearing CCSR.
        let preempt = guard.write(0x2634, 0x0100_0000 | self.chid)
            .and_then(|()| wait_register(guard, 0x2634, |value| value & 0x0010_0000 == 0));
        self.submit(guard, 0)?;
        preempt?;
        guard.write(control, 0)?;
        let detached = guard.read(control)? & 0x8000_0000 == 0;
        let empty = guard.read(0x2284 + self.runlist * 8)? & 0x0010_ffff == 0;
        guard.write(0x2270, self.previous_runlist_base)?;
        if !detached || !empty {
            return Err(-5);
        }
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_0062, self.chid) };
        Ok(())
    }
}

/// Parse the GP107 TOP engine records the same way as Nouveau's gk104 TOP
/// reader. The copy engine's DATA instance selects its logical index.
fn gr_runlists(guard: &mut LockedGpuRegisters) -> Result<(u32, u32, [u8; 4]), i32> {
    let mut runlist = None;
    let mut engine = None;
    let mut instance = 0;
    let mut graphics = None;
    let mut runlists = 0;
    let mut copies = [u8::MAX; 4];
    for index in 0..64 {
        let entry = guard.read(0x22700 + index * 4)?;
        match entry & 3 {
            0 => continue,
            1 => instance = ((entry >> 26) & 15) as usize,
            2 if entry & 0x10 != 0 => runlist = Some((entry >> 21) & 15),
            3 => engine = Some((entry >> 2) & 0x1fff_ffff),
            _ => (),
        }
        if entry & 0x8000_0000 == 0 {
            if let Some(id) = runlist {
                runlists |= 1 << id;
                if engine == Some(0) {
                    graphics = Some(id);
                } else if engine == Some(0x13) && instance < copies.len() {
                    copies[instance] = id as u8;
                }
            }
            runlist = None;
            engine = None;
            instance = 0;
        }
    }
    Ok((graphics.ok_or(-19)?, runlists, copies))
}

/// GP107 uses the gf100 FECS reset sequence under the GR front-end power
/// override, as observed during Nouveau context generation on this device.
#[inline(never)]
fn reset_context_switch(guard: &mut LockedGpuRegisters) -> Result<(), i32> {
    const FRONT_END_POWER: u32 = 0x404170;
    const CONTEXT_RESET: u32 = FECS + 0x614;
    guard.write(FRONT_END_POWER, 0x12)?;
    let reset = (|| {
        wait_register(guard, FRONT_END_POWER, |value| value & 0x10 == 0)?;
        guard.write(CONTEXT_RESET, 0x70)?;
        unsafe { nv_rs_os_busy_us(10) };
        masked_write(guard, CONTEXT_RESET, 0x700, 0x700)?;
        unsafe { nv_rs_os_busy_us(10) };
        let readback = guard.read(CONTEXT_RESET)?;
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_006c, readback) };
        if readback & 0x770 != 0x770 {
            return Err(-5);
        }
        Ok(())
    })();
    let automatic = guard.write(FRONT_END_POWER, 0x10)
        .and_then(|()| wait_register(guard, FRONT_END_POWER, |value| value & 0x10 == 0));
    reset.and(automatic)
}

/// Bind and save the inactive context. The caller owns the empty channel and
/// stops both FIFO and GR before restoring this instance and backing pages.
#[inline(never)]
fn verify_context_transfer(
    aperture: &mut Aperture<'_>, channel: &ScratchChannel, main_bytes: usize, graphics: &NonContextInit,
) -> Result<(), i32> {
    use nv_rs_core::gpu::gr_golden::{
        inst_block_word_vidmem, FECS_METHOD_BIND, FECS_METHOD_GOLDEN_SAVE,
    };
    use nv_rs_core::gpu::gr_fecs_start::FECS_HOST_INTERRUPT_ENABLE;
    if !(0x1000..=CONTEXT_LIMIT).contains(&main_bytes) || main_bytes & 3 != 0 {
        return Err(-22);
    }

    let pci = aperture.guard.pci_token();
    unsafe { nv_rs_bringup_note(pci, 0x4c47_0051, main_bytes as u32) };
    aperture.guard.write(0x70000, 1)?;
    wait_register(aperture.guard, 0x70000, |value| value & 2 == 0)?;
    unsafe { nv_rs_bringup_note(pci, 0x4c47_006f, (GRAPHICS_VA + CONTEXT_PREFIX as u64) as u32) };
    reset_context_switch(aperture.guard)?;
    aperture.guard.write(0x40802c, 1)?;
    unsafe { nv_rs_bringup_note(pci, 0x4c47_0052, 1) };
    let interrupt = aperture.guard.read(FECS_HOST_INTERRUPT_ENABLE)?;
    unsafe { nv_rs_bringup_note(pci, 0x4c47_006e, interrupt) };
    let instance_word = inst_block_word_vidmem(channel.instance);
    context_method(aperture.guard, FECS_METHOD_BIND, instance_word, 0x10, 0x20)?;
    aperture.write(channel.data + 0x1c, 1)?;
    if aperture.read(channel.data + 0x1c)? != 1 {
        return Err(-5);
    }
    graphics.initialize_context(aperture.guard, GRAPHICS_VA + GOLDEN_BUFFER_OFFSET as u64)?;
    context_method(aperture.guard, FECS_METHOD_GOLDEN_SAVE, instance_word, 1, 2)?;
    masked_write(aperture.guard, FECS + 0xb00, 0x8000_0000, 0)?;

    let mut changed = 0;
    let image = channel.data + CONTEXT_PREFIX as u64;
    for offset in (0..main_bytes).step_by(4) {
        if aperture.read(image + offset as u64)? != 0 {
            changed += 1;
        }
    }
    unsafe { nv_rs_bringup_note(pci, 0x4c47_005a, changed) };
    if changed == 0 {
        return Err(-5);
    }
    verify_context_reuse(aperture, channel, main_bytes)
}

/// Exercise a real GR operation using a private copy of the saved MAIN image.
/// The second instance reuses the scratch VMM, keeping its global buffer VAs
/// unchanged. The transaction owns both instances and preempts their shared
/// channel slot before restoring the framebuffer.
#[inline(never)]
fn verify_context_reuse(
    aperture: &mut Aperture<'_>, channel: &ScratchChannel, main_bytes: usize,
) -> Result<(), i32> {
    const REUSE_INSTANCE_OFFSET: u64 = 0x20000;
    const PUSH_OFFSET: u64 = 0x40000;
    const OUTPUT_OFFSET: u64 = 0x41000;
    const MARKER: u32 = 0x51c0_da42;
    let image = channel.data + CONTEXT_PREFIX as u64;
    let clone_offset = CONTEXT_PREFIX as u64 + (main_bytes as u64).div_ceil(PAGE) * PAGE;
    let ring_offset = (GOLDEN_BUFFER_OFFSET - GPFIFO_BYTES) as u64;
    if clone_offset + main_bytes as u64 > ring_offset {
        return Err(-22);
    }

    channel.preempt_and_detach(aperture.guard)?;
    let mut original = ImageBuffer::allocate(main_bytes)?;
    read_snapshot(aperture, image, original.bytes_mut())?;
    let mut clone = ImageBuffer::allocate(main_bytes)?;
    read_snapshot(aperture, image, clone.bytes_mut())?;
    // Signed-firmware header fields from Nouveau gf100_gr_chan_bind. This
    // scratch VMM retains the original global buffer addresses, so the
    // graphics context needs no per-channel register patches.
    for &(field, value) in &CLONED_CONTEXT_HEADER {
        clone.bytes_mut()[field..field + 4].copy_from_slice(&value.to_le_bytes());
    }
    write_image(aperture, channel.data + clone_offset, clone.bytes())?;
    check_image(aperture, channel.data + clone_offset, clone.bytes())?;

    let instance = channel.data + REUSE_INSTANCE_OFFSET;
    let mut ramin = ImageBuffer::allocate(PAGE as usize)?;
    read_snapshot(aperture, channel.instance, ramin.bytes_mut())?;
    let context = (GRAPHICS_VA + clone_offset) | 4;
    ramin.bytes_mut()[0x210..0x218].copy_from_slice(&context.to_le_bytes());
    write_image(aperture, instance, ramin.bytes())?;
    check_image(aperture, instance, ramin.bytes())?;
    let [id, pointer] = nv_rs_core::gpu::legacy_hal::fifo::encode_gp107_runlist_channel(
        channel.chid, 0, instance,
    ).ok_or(-22)?;
    aperture.write(channel.runlist_address + 8, id)?;
    aperture.write(channel.runlist_address + 12, pointer)?;
    if aperture.read(channel.runlist_address + 8)? != id
        || aperture.read(channel.runlist_address + 12)? != pointer
    {
        return Err(-5);
    }

    let output = channel.data + OUTPUT_OFFSET;
    if aperture.read(output)? != 0 {
        return Err(-5);
    }
    // C1C0 on compute subchannel 1. Set the object, write one pitched DMA
    // line from inline data, then wait for the engine to go idle.
    let push = [
        0x2001_2000, 0xc1c0, 0x2001_2040, 0,
        0x2005_2060, 4, 1, 0, (GRAPHICS_VA + OUTPUT_OFFSET) as u32, 4,
        0x2002_206c, 0x11, MARKER, 0x2001_2044, 0,
    ];
    for (index, word) in push.iter().enumerate() {
        aperture.write(channel.data + PUSH_OFFSET + index as u64 * 4, *word)?;
    }
    let ring = channel.data + ring_offset;
    aperture.write(ring, (GRAPHICS_VA + PUSH_OFFSET) as u32)?;
    aperture.write(ring + 4, (push.len() as u32) << 10)?;
    aperture.guard.write(0x70000, 1)?;
    wait_register(aperture.guard, 0x70000, |value| value & 2 == 0)?;
    channel.publish_instance(aperture.guard, instance)?;
    submit_context_probe(aperture, channel, instance, output, MARKER)?;
    check_image(aperture, image, original.bytes())?;
    unsafe { nv_rs_bringup_note(aperture.guard.pci_token(), 0x4c47_00bf, MARKER) };
    Ok(())
}

#[inline(never)]
fn submit_context_probe(
    aperture: &mut Aperture<'_>, channel: &ScratchChannel, instance: u64, output: u64, marker: u32,
) -> Result<(), i32> {
    use nv_rs_core::gpu::gr_golden::inst_block_word_vidmem;
    let pci = aperture.guard.pci_token();
    let userd = channel.userd_offset();
    let page = channel.userd_bar_va + (userd & !(PAGE - 1));
    let status = unsafe { nv_rs_pci_bar1_map(pci, page, PAGE) };
    if status != 0 {
        return Err(status);
    }
    let result = (|| {
        let get_offset = userd % PAGE + 0x88;
        let put_offset = userd % PAGE + 0x8c;
        let read_userd = |offset| {
            let mut value = 0;
            let error = unsafe { nv_rs_pci_bar1_read32(pci, offset, &mut value) };
            if error == 0 { Ok(value) } else { Err(error) }
        };
        if read_userd(get_offset)? != 0 || read_userd(put_offset)? != 0 {
            return Err(-5);
        }
        let status = unsafe { nv_rs_pci_bar1_write32(pci, put_offset, 1) };
        if status != 0 {
            return Err(status);
        }
        let mut clock = crate::clock::LinuxClock;
        let start = clock.monotonic_ns();
        loop {
            if aperture.guard.read(0x400100)? != 0 || aperture.guard.read(0x25a0)? != 0
                || aperture.guard.read(0x259c)? != 0
            {
                return Err(-5);
            }
            if aperture.read(output)? == marker && read_userd(get_offset)? == 1 {
                break;
            }
            if clock.monotonic_ns().wrapping_sub(start) >= 750_000_000 {
                return Err(-110);
            }
            unsafe { nv_rs_os_schedule_tick() };
        }
        if aperture.guard.read(FECS + 0xb00)? != inst_block_word_vidmem(instance) {
            return Err(-5);
        }
        Ok(())
    })();
    unsafe { nv_rs_pci_bar1_unmap(pci) };
    result
}

impl PreparedFirmware {
    /// Owns the experimental ACR transaction from the first byte written
    /// through signed unload and readback of the restored framebuffer.
    #[inline(never)]
    pub(crate) fn verify_acr_cycle(
        &self, lease: &GpuLease, shadow: u64, fb_bytes: u64, graphics: Option<&NonContextInit>, probe_context: bool,
        pmu_init: bool, pmu_voltage: bool, pmu_clock: bool,
    ) -> Result<(), i32> {
        let board = pmu_voltage.then(|| Self::prepare_board(lease, pmu_clock)).transpose()?;
        self.with_acr_cycle(lease, shadow, fb_bytes, graphics, probe_context, pmu_init, board.as_ref(), false, |_, _| Ok(()))
    }

    #[inline(never)]
    pub(crate) fn run_runtime(
        &self, lease: &GpuLease, shadow: u64, fb_bytes: u64, graphics: &NonContextInit,
        pmu_init: bool, clock_board: bool, automatic_board: Option<&RuntimeBoostBoard>,
        run: impl FnOnce(&Gp107RuntimeResources, Option<RuntimeClockControl<'_, '_>>) -> Result<(), i32>,
    ) -> Result<(), i32> {
        let clocks = pmu_init && clock_board && pmu_probe::runtime_clock_probe_enabled();
        let explicit_board = (clocks && automatic_board.is_none())
            .then(|| Self::prepare_board(lease, true)).transpose()?;
        let board = automatic_board.map(|board| &board.0).or(explicit_board.as_ref());
        self.with_acr_cycle(lease, shadow, fb_bytes, Some(graphics), true, pmu_init, board, automatic_board.is_some(), |cycle, clock| {
            let channel = cycle.state.channel.as_ref().ok_or(-5)?;
            if cycle.state.context_bytes == 0 {
                return Err(-5);
            }
            run(&Gp107RuntimeResources {
                vram_limit: shadow,
                template: channel.data + CONTEXT_PREFIX as u64,
                template_bytes: cycle.state.context_bytes as u64,
                globals: channel.data + GOLDEN_BUFFER_OFFSET as u64,
                userd_pool: channel.userd_pool(),
                userd_bar_va: channel.userd_bar_va,
                graphics_runlist: channel.runlist,
                copy_runlists: channel.copy_runlists,
                floorsweeping: cycle.state.floorsweeping.ok_or(-5)?,
            }, clock)
        })
    }

    /// Runs an operation with the signed firmware, graphics buffers and DMA
    /// mapping owned by this scope. The operation runs outside the register
    /// lock and rollback runs after reacquiring it.
    #[inline(never)]
    fn with_acr_cycle(
        &self, lease: &GpuLease, shadow: u64, fb_bytes: u64,
        graphics: Option<&NonContextInit>, probe_context: bool, pmu_init: bool,
        board: Option<&pmu_probe::BoardGroups>, automatic_boost: bool,
        operation: impl FnOnce(&mut ActiveAcrCycle<'_>, Option<RuntimeClockControl<'_, '_>>) -> Result<(), i32>,
    ) -> Result<(), i32> {
        let mut guard = unsafe { lease.lock_register_io()? };
        let region = self.shadow.size as u64;
        let protected = shadow.checked_add(region).ok_or(-22)?;
        let code = protected.checked_add(region).ok_or(-22)?;
        let instance = code.checked_add(0x10000).ok_or(-22)?;
        let firmware_end = instance.checked_add(INSTANCE_BYTES as u64).ok_or(-22)?;
        let pmu_end = if pmu_init {
            if !matches!(self.shadow.size as u32, PMU_REGION_BYTES | FULL_PMU_REGION_BYTES)
                || graphics.is_some() && region != u64::from(FULL_PMU_REGION_BYTES)
            {
                return Err(-22);
            }
            Framebuffer::place(firmware_end, fb_bytes).map_err(|_| -28)?.end
        } else {
            firmware_end
        };
        let scratch = (probe_context && graphics.is_some()).then_some(pmu_end);
        let end = if let Some(start) = scratch {
            start.checked_add(SCRATCH_BYTES as u64).ok_or(-22)?
        } else {
            pmu_end
        };
        if shadow & (WPR_ALIGNMENT - 1) != 0 || end > fb_bytes {
            return Err(-22);
        }

        let before = wpr_bounds(&mut guard)?;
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
        avoid_protected(&mut guard, shadow, end)?;

        let sec2_mask = engine_pmc_mask(&mut guard, 0x0d)?;
        let sec2_pmc = guard.read(PMC_ENABLE)?;
        // The firmware's own fuse chooses the unload signature independently
        // of which SEC2 signature was selected for ACR load.
        let pmu_debug = guard.read(PMU + 0xc08)? & (1 << 20) != 0;
        let unload = AcrFirmware::parse(self.unload.bytes(), self.unload_boot.bytes()).map_err(|_| -22)?;
        let mut unload_image = ImageBuffer::allocate(unload.image_size())?;
        unload.prepare_unload(pmu_debug, unload_image.bytes_mut()).map_err(|_| -22)?;
        let mut original = ImageBuffer::allocate((end - shadow) as usize)?;
        let mut aperture = Aperture::open(&mut guard)?;
        let staging = read_snapshot(&mut aperture, shadow, original.bytes_mut()).and_then(|()| {
            scratch.map(|_| ContextFlushPage::install(aperture.guard)).transpose()
        });
        let flush = match staging {
            Ok(flush) => flush,
            Err(error) => return aperture.close().and(Err(error)),
        };
        let mut cycle = ActiveAcrCycle {
            shadow, code, instance, unload: &unload, unload_image, original, before,
            sec2_mask, sec2_pmc, scratch: scratch.is_some(),
            state: AcrState::default(),
            flush,
        };
        let started = self.load_acr(&mut aperture, &mut cycle);
        if let Err(error) = started {
            let restore = cycle.restore(&mut aperture);
            return aperture.close().and(restore).and(Err(error));
        }
        if pmu_init {
            if let Some(non_context) = graphics {
                let framebuffer = Framebuffer::place(firmware_end, pmu_end).map_err(|_| -22)?;
                unsafe { nv_rs_bringup_note(pci, 0x4c47_00cb, 1) };
                if let Err(error) = aperture.close() {
                    return cycle.stop(&mut guard).and(Err(error));
                }
                drop(guard);
                let live_board = board.filter(|_| pmu_probe::runtime_clock_probe_enabled());
                return cycle.run_pmu(lease, framebuffer, non_context, scratch, live_board, automatic_boost, operation);
            }
            return cycle.verify_pmu(aperture, firmware_end, pmu_end, board);
        }
        if let Some(non_context) = graphics {
            let started = start_graphics(&mut aperture, non_context, scratch, &mut cycle.state, None);
            if let Err(error) = started {
                let restore = cycle.restore(&mut aperture);
                return aperture.close().and(restore).and(Err(error));
            }
        }
        if let Err(error) = aperture.close() {
            return cycle.stop(&mut guard).and(Err(error));
        }
        drop(guard);
        let result = operation(&mut cycle, None);
        let mut guard = unsafe { lease.lock_register_io()? };
        cycle.stop(&mut guard).and(result)
    }

    #[inline(never)]
    fn load_acr(
        &self, aperture: &mut Aperture<'_>, cycle: &mut ActiveAcrCycle<'_>,
    ) -> Result<(), i32> {
        let acr = self.load_ucode.parse(&self.load_boot)?;
        let mut page_tables = ImageBuffer::allocate(INSTANCE_BYTES)?;
        instance_image(cycle.instance, cycle.code, CODE_VA, self.load.size, 0, page_tables.bytes_mut())?;
        start_acr_transaction(
            aperture, cycle.shadow, cycle.code, cycle.instance, &self.shadow, &self.load,
            &page_tables, &acr, cycle.unload, cycle.sec2_mask, &mut cycle.state,
        )
    }
}

struct ActiveAcrCycle<'firmware> {
    shadow: u64,
    code: u64,
    instance: u64,
    unload: &'firmware AcrFirmware<'firmware>,
    unload_image: ImageBuffer,
    original: ImageBuffer,
    before: [(u64, u64); 2],
    sec2_mask: u32,
    sec2_pmc: u32,
    scratch: bool,
    state: AcrState,
    flush: Option<ContextFlushPage>,
}

impl ActiveAcrCycle<'_> {
    #[inline(never)]
    fn run_pmu(
        &mut self, lease: &GpuLease, framebuffer: Framebuffer, graphics: &NonContextInit,
        scratch: Option<u64>, board: Option<&pmu_probe::BoardGroups>, automatic_boost: bool,
        operation: impl FnOnce(&mut Self, Option<RuntimeClockControl<'_, '_>>) -> Result<(), i32>,
    ) -> Result<(), i32> {
        let mut session = pmu_probe::Session::new(framebuffer);
        let mut guard = unsafe { lease.lock_register_io()? };
        let mut aperture = Aperture::open(&mut guard)?;
        let pci = aperture.guard.pci_token();
        let started = self.state.enable_controller_engines(aperture.guard)
            .map_err(pmu_probe::ProbeError::Init)
            .and_then(|()| session.start(&mut aperture));
        match started {
            Ok(()) => {}
            Err(pmu_probe::ProbeError::Init(error)) => {
                let restored = self.restore(&mut aperture);
                aperture.close().and(restored)?;
                unsafe { nv_rs_bringup_note(pci, 0x4c47_00ca, 1) };
                return Err(error);
            }
            Err(pmu_probe::ProbeError::Stop(error)) => {
                unsafe { nv_rs_bringup_note(pci, 0x4c47_00c8, error as u32) };
                return aperture.close().and(Err(error));
            }
        }
        let clock = match board {
            Some(board) => session.start_runtime_clock(&mut aperture, board, automatic_boost),
            None => Ok(None),
        };
        let (mut clock, graphics) = match clock {
            Ok(clock) => (clock, start_graphics(&mut aperture, graphics, scratch, &mut self.state, Some(&mut session))),
            Err(error) => (None, Err(error)),
        };
        let result = graphics.and(aperture.close());
        drop(guard);
        let result = result.and_then(|()| {
            let control = clock.as_mut().filter(|clock| clock.on_demand()).map(|clock| {
                RuntimeClockControl { lease, session: &mut session, clock }
            });
            operation(self, control)
        });
        let mut guard = unsafe { lease.lock_register_io()? };
        let mut aperture = Aperture::open(&mut guard)?;
        let clock_restored = clock.as_mut().map(|clock| session.stop_runtime_clock(&mut aperture, clock)).transpose();
        if let Err(error) = session.stop(&mut aperture) {
            unsafe { nv_rs_bringup_note(pci, 0x4c47_00c8, error as u32) };
            return aperture.close().and(Err(error));
        }
        let restored = self.restore(&mut aperture);
        aperture.close().and(restored)?;
        unsafe { nv_rs_bringup_note(pci, 0x4c47_00ca, 1) };
        clock_restored.and(result)
    }

    #[inline(never)]
    fn verify_pmu(
        &mut self, mut aperture: Aperture<'_>, start: u64, end: u64, board: Option<&pmu_probe::BoardGroups>,
    ) -> Result<(), i32> {
        let pci = aperture.guard.pci_token();
        unsafe { nv_rs_bringup_note(pci, 0x4c47_00cb, 1) };
        let result = (|| {
            let framebuffer = Framebuffer::place(start, end)
                .map_err(|_| pmu_probe::ProbeError::Init(-28))?;
            self.flush = Some(ContextFlushPage::install(aperture.guard)
                .map_err(pmu_probe::ProbeError::Init)?);
            // NVIDIA's GP107 driver starts the PMU with the same MC engine enables as
            // graphics startup. A cold device only has a subset enabled.
            self.state.enable_controller_engines(aperture.guard)
                .map_err(pmu_probe::ProbeError::Init)?;
            // Code follows the equal-sized shadow and protected allocations.
            let has_complete_wpr = self.code - self.shadow == 2 * u64::from(FULL_PMU_REGION_BYTES);
            pmu_probe::verify(&mut aperture, framebuffer, has_complete_wpr, board)
        })();
        match result {
            Ok(()) => {
                let restored = self.restore(&mut aperture);
                aperture.close().and(restored)
            }
            Err(pmu_probe::ProbeError::Init(error)) => {
                unsafe { nv_rs_bringup_note(pci, 0x4c47_00c9, error as u32) };
                let restored = self.restore(&mut aperture);
                aperture.close().and(restored)?;
                unsafe { nv_rs_bringup_note(pci, 0x4c47_00ca, 1) };
                Err(error)
            }
            Err(pmu_probe::ProbeError::Stop(error)) => {
                // Keep the GPU mappings and framebuffer contents in place
                // until the Falcon is confirmed to have stopped DMA.
                unsafe { nv_rs_bringup_note(pci, 0x4c47_00c8, error as u32) };
                aperture.close().and(Err(error))
            }
        }
    }

    #[inline(never)]
    fn stop(&mut self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let mut aperture = Aperture::open(guard)?;
        let restored = self.restore(&mut aperture);
        aperture.close().and(restored)
    }

    #[inline(never)]
    fn restore(&mut self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        let restored = restore_acr_transaction(
            aperture, self.shadow, self.code, self.instance, self.unload,
            &self.unload_image, &self.original, self.before, self.sec2_mask,
            self.sec2_pmc, self.scratch, &self.state,
        );
        let flushed = self.flush.take().map(|page| page.restore(aperture.guard)).transpose();
        flushed.and(restored)
    }
}

#[derive(Default)]
struct AcrState {
    started: bool,
    touched_sec2: bool,
    enabled_controller_engines: bool,
    graphics_state: Option<(u32, u32)>,
    channel: Option<ScratchChannel>,
    context_bytes: usize,
    floorsweeping: Option<nv_rs_core::rmapi::gpu::GrFloorsweeping>,
}

impl AcrState {
    fn enable_controller_engines(&mut self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        self.enabled_controller_engines = true;
        guard.write(PMC_ENABLE, u32::MAX)?;
        let enabled = guard.read(PMC_ENABLE)?;
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_0152, enabled) };
        Ok(())
    }
}

pub(crate) struct RuntimeClockControl<'a, 'board> {
    lease: &'a GpuLease,
    session: &'a mut pmu_probe::Session,
    clock: &'a mut pmu_probe::RuntimeClock<'board>,
}

impl RuntimeClockControl<'_, '_> {
    pub(crate) unsafe fn park(&mut self, pci: *mut c_void) {
        unsafe {
            unsafe extern "C" {
                fn nv_rs_runtime_set_clock_available(pci: *mut c_void, available: bool);
                fn nv_rs_runtime_park_wait(pci: *mut c_void) -> i32;
                fn nv_rs_runtime_get_clock_request(pci: *mut c_void, args: *mut u32);
                fn nv_rs_runtime_complete_clock_request(pci: *mut c_void, status: u32);
                fn nv_rs_runtime_gr_reset_complete(pci: *mut c_void, rc: i32);
                fn nv_rs_runtime_hshub_complete(pci: *mut c_void, rc: i32);
            }
            nv_rs_runtime_set_clock_available(pci, true);
            loop {
                match nv_rs_runtime_park_wait(pci) {
                    0 => break,
                    1 => nv_rs_runtime_gr_reset_complete(pci, -38),
                    3 => nv_rs_runtime_hshub_complete(pci, -38),
                    4 => {
                        let mut args = [0; 5];
                        nv_rs_runtime_get_clock_request(pci, args.as_mut_ptr());
                        let status = self.service(Some(args));
                        nv_rs_runtime_complete_clock_request(pci, status);
                    }
                    _ => {
                        let status = self.service(None);
                        if status != 0 {
                            nv_rs_bringup_note(pci, 0x4c47_01b4, status);
                        }
                    }
                }
            }
            nv_rs_runtime_set_clock_available(pci, false);
        }
    }

    fn service(&mut self, request: Option<[u32; 5]>) -> u32 {
        let Ok(mut guard) = (unsafe { self.lease.lock_register_io() }) else {
            return 0x40;
        };
        let Ok(mut aperture) = Aperture::open(&mut guard) else {
            return 0xffff;
        };
        let result = self.session.service_runtime_clock(&mut aperture, self.clock, request);
        if aperture.close().is_err() {
            return 0xffff;
        }
        result.err().map_or(0, |status| status.0)
    }
}

pub(crate) fn runtime_clock_enabled() -> bool {
    pmu_probe::runtime_clock_probe_enabled()
}

pub(crate) struct RuntimeBoostBoard(pmu_probe::BoardGroups);

/// Check the board and prepare the optional firmware before touching GPU state.
#[inline(never)]
pub(crate) fn prepare_runtime_boost(
    lease: &GpuLease, shadow: u64,
) -> Result<Option<(PreparedFirmware, RuntimeBoostBoard)>, i32> {
    if !pmu_probe::automatic_runtime_boost() {
        return Ok(None);
    }
    let board = PreparedFirmware::prepare_board(lease, true)?;
    let mut guard = unsafe { lease.lock_register_io()? };
    let pci = guard.pci_token();
    let debug = guard.read(PMU + 0xc08)? & (1 << 20) != 0;
    let registers = PmuProbeRegisters {
        pmu_hwcfg: guard.read(0x10_a108)?,
        sec2_hwcfg: guard.read(0x8_7108)?,
        dpu_hwcfg: guard.read(0x62_7108)?,
    };
    drop(guard);
    let firmware = unsafe { prepare(pci, shadow, debug, Some(registers), true)? };
    Ok(Some((firmware, RuntimeBoostBoard(board))))
}

/// GPU allocations borrowed from the active firmware transaction. The RM
/// engine must be unpublished and drained before the transaction restores VRAM.
#[derive(Clone, Copy)]
pub(crate) struct Gp107RuntimeResources {
    pub(crate) vram_limit: u64,
    pub(crate) template: u64,
    pub(crate) template_bytes: u64,
    globals: u64,
    userd_pool: u64,
    userd_bar_va: u64,
    pub(crate) graphics_runlist: u32,
    copy_runlists: [u8; 4],
    pub(crate) floorsweeping: nv_rs_core::rmapi::gpu::GrFloorsweeping,
}

impl Gp107RuntimeResources {
    pub(crate) fn copy_runlist(&self, engine: u32) -> Option<u32> {
        let index = engine.checked_sub(nv_rs_core::rmapi::channel::ENGINE_COPY0)?;
        let runlist = *self.copy_runlists.get(index as usize)?;
        (runlist < 16).then_some(u32::from(runlist))
    }

    pub(crate) fn userd_slot(&self, chid: u32) -> Option<u64> {
        (chid < USERD_CHANNELS).then(|| self.userd_pool + u64::from(chid) * USERD_STRIDE)
    }

    pub(crate) fn userd_bar1_slot(&self, chid: u32) -> Option<u64> {
        (chid < USERD_CHANNELS).then(|| self.userd_bar_va + u64::from(chid) * USERD_STRIDE)
    }

    pub(crate) fn global_mappings(&self) -> [(u64, u64, u64); 3] {
        let va = GRAPHICS_VA + GOLDEN_BUFFER_OFFSET as u64;
        let bundle = u64::from(BUNDLE_BYTES);
        let pagepool = u64::from(PAGEPOOL_BYTES);
        [
            (va, self.globals, bundle),
            (va + bundle, self.globals + bundle, pagepool),
            (va + bundle + pagepool, self.globals + bundle + pagepool,
                GOLDEN_BUFFER_BYTES as u64 - bundle - pagepool),
        ]
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn start_acr_transaction(
    aperture: &mut Aperture<'_>, shadow: u64, code: u64, instance: u64,
    wpr_image: &ImageBuffer, firmware: &ImageBuffer, page_tables: &ImageBuffer,
    acr: &AcrFirmware<'_>, unload: &AcrFirmware<'_>, sec2_mask: u32, state: &mut AcrState,
) -> Result<(), i32> {
    let pci = aperture.guard.pci_token();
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

    state.touched_sec2 = true;
    masked_write(aperture.guard, PMC_ENABLE, sec2_mask, sec2_mask)?;
    let _ = aperture.guard.read(PMC_ENABLE)?;
    reset_falcon(aperture.guard, SEC2)?;
    bind_falcon_instance(aperture.guard, instance)?;
    stage_falcon_bootloader(aperture.guard, SEC2, acr)?;
    state.started = true;
    run_falcon_bootloader(aperture.guard, SEC2, acr.boot_address, 0)?;

    let [(lo, hi), _] = wpr_bounds(aperture.guard)?;
    let expected = shadow + wpr_image.size as u64;
    if lo != expected || hi + 0x20000 != code {
        return Err(-5);
    }
    unsafe { nv_rs_bringup_note(pci, 0x4c47_0034, (lo >> 16) as u32) };
    Ok(())
}

#[inline(never)]
fn start_graphics(
    aperture: &mut Aperture<'_>, non_context: &NonContextInit, scratch: Option<u64>,
    state: &mut AcrState, pmu: Option<&mut pmu_probe::Session>,
) -> Result<(), i32> {
    let pci = aperture.guard.pci_token();
    let channel = scratch.map(|instance| ScratchChannel::locate(aperture.guard, instance))
        .transpose()?;
    let graphics_mask = engine_pmc_mask(aperture.guard, 0)?;
    // NVIDIA's Pascal routine _nv043609rm pulses GR and FIFO together before using
    // a runlist. The idle check in locate precedes the FIFO reset.
    let mask = if channel.is_some() { graphics_mask | PMC_ENABLE_FIFO } else { graphics_mask };
    state.graphics_state = Some((mask, aperture.guard.read(PMC_ENABLE)?));
    masked_write(aperture.guard, PMC_ENABLE, mask, 0)?;
    let _ = aperture.guard.read(PMC_ENABLE)?;
    unsafe { nv_rs_os_busy_us(2) };
    masked_write(aperture.guard, PMC_ENABLE, mask, mask)?;
    let _ = aperture.guard.read(PMC_ENABLE)?;
    unsafe { nv_rs_os_busy_us(2) };
    if let Some(prepared) = channel {
        // On GP107, NVIDIA's _nv043609rm enables the MC engines after the
        // FIFO/GR reset, before publishing graphics runlists.
        state.enable_controller_engines(aperture.guard)?;
        prepared.stage(aperture)?;
        state.channel = Some(prepared);
        let prepared = state.channel.as_ref().ok_or(-5)?;
        prepared.configure_mmu(aperture.guard)?;
        prepared.bind_userd_bar(aperture)?;
        prepared.publish(aperture.guard)?;
    }
    state.floorsweeping = Some(non_context.initialize(aperture.guard)?);
    let main_bytes = if let Some(pmu) = pmu {
        pmu.start_graphics(aperture)?;
        start_graphics_falcons(aperture.guard)?
    } else {
        verify_graphics_falcons(aperture.guard)?
    };
    if let Some(prepared) = state.channel.as_ref() {
        let result = verify_context_transfer(aperture, prepared, main_bytes, non_context);
        if let Err(error) = result {
            unsafe { nv_rs_bringup_note(pci, 0x4c47_005b, error as u32) };
            for (code, register) in [
                (0x4c47_005c, FECS + 0x100),
                (0x4c47_005d, FECS + 0xb00),
                (0x4c47_005e, 0x40060c),
                (0x4c47_00a0, 0x100e60),
                (0x4c47_00a1, 0x259c),
                (0x4c47_00a2, 0x400100),
                (0x4c47_00a3, 0x400108),
                (0x4c47_00a4, 0x400138),
                (0x4c47_00a5, GPCCS + 0x800),
                (0x4c47_00a6, 0x2640),
                (0x4c47_00a7, FECS + 0xa04),
                (0x4c47_00a8, FECS + 0xa0c),
                (0x4c47_00a9, FECS + 0xa10),
                (0x4c47_00aa, FECS + 0xa1c),
            ] {
                if let Ok(value) = aperture.guard.read(register) {
                    unsafe { nv_rs_bringup_note(pci, code, value) };
                }
            }
        }
        result?;
        state.context_bytes = main_bytes;
        // Retire the boot queue before the caller takes over FIFO. Its VRAM,
        // BAR1 pool and MMU buffers live until rollback.
        prepared.preempt_and_detach(aperture.guard)?;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn restore_acr_transaction(
    aperture: &mut Aperture<'_>, shadow: u64, code: u64, instance: u64,
    unload: &AcrFirmware<'_>, unload_image: &ImageBuffer, original: &ImageBuffer,
    before: [(u64, u64); 2], sec2_mask: u32, sec2_pmc: u32, scratch: bool, state: &AcrState,
) -> Result<(), i32> {
    let pci = aperture.guard.pci_token();
    let sec2_reset = if state.touched_sec2 {
        let reset = reset_falcon(aperture.guard, SEC2);
        let clocks = masked_write(aperture.guard, PMC_ENABLE, sec2_mask, sec2_pmc);
        reset.and(clocks)
    } else {
        Ok(())
    };
    let stop_channel = if let Some(prepared) = state.channel.as_ref() {
        prepared.stop(aperture.guard)
    } else {
        Ok(())
    };
    let stop_graphics = if let Some((mask, _)) = state.graphics_state {
        let stop = masked_write(aperture.guard, PMC_ENABLE, mask, 0);
        let flush = aperture.guard.read(PMC_ENABLE).map(|_| ());
        stop.and(flush)
    } else {
        Ok(())
    };
    let restore_mmu = stop_graphics.and_then(|()| {
        if let Some(prepared) = state.channel.as_ref() {
            prepared.restore_mmu(aperture.guard)?;
        }
        Ok(())
    });
    let unload_result = if state.started {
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
        stop_channel?;
        restore_mmu?;
        unload_result?;
        write_image(aperture, shadow, original.bytes())?;
        check_image(aperture, shadow, original.bytes())?;
        if scratch {
            unsafe { nv_rs_bringup_note(pci, 0x4c47_006b, 1) };
        }
        Ok(())
    })();
    let controller_clocks = if state.enabled_controller_engines {
        aperture.guard.write(PMC_ENABLE, sec2_pmc).and_then(|()| {
            let restored = aperture.guard.read(PMC_ENABLE)?;
            unsafe { nv_rs_bringup_note(pci, 0x4c47_0153, restored) };
            if restored == sec2_pmc { Ok(()) } else { Err(-5) }
        })
    } else if let Some((mask, saved)) = state.graphics_state {
        masked_write(aperture.guard, PMC_ENABLE, mask, saved)
    } else {
        Ok(())
    };
    restored.and(controller_clocks)
}
