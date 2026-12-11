//! GP107 PMU startup and shutdown on the authenticated firmware image.
//!
//! The caller owns the saved framebuffer range, the exclusive register lease,
//! and the ACR rollback. The transport lives until the caller closes it.

use crate::kernel_vec::KernelVec;
use core::{
    ffi::c_void,
    sync::atomic::{fence, Ordering},
};
use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::gp107_boost;
use nv_rs_core::gpu::gp107_clock_transition::{
    FllClocks, LogicRail, OperatingPoint, VoltageAction, GPC2CLK, SYS2CLK, XBAR2CLK,
};
use nv_rs_core::gpu::gp107_pmu_init::Framebuffer;
use nv_rs_core::gpu::{
    gp107_clock_control, gp107_clock_domains, gp107_clock_fll, gp107_clock_points,
    gp107_clock_programs, gp107_clock_pstate, gp107_clock_thermal, gp107_clock_transition,
    gp107_clock_vfe, gp107_clock_vin, gp107_pmu_init, gp107_voltage, gr_level, pmu_bar2,
    pmu_events, pmu_fbq, pmu_irq_service, pmu_level, pmu_ls_start, pmu_unload, pmu_volt,
};

use super::{
    instance_image, nv_rs_bringup_note, nv_rs_os_schedule_tick, reset_falcon, write_image,
    Aperture, ImageBuffer, PAGE, PMU, SEC2,
};
use crate::{clock::LinuxClock, gpu::LockedGpuRegisters};

const DEADLINE_NS: u64 = 2_000_000_000;
const INVALID_STATE: NvStatus = NvStatus(0x40);
const IO_ERROR: NvStatus = NvStatus(0xffff);
const BOOT_VECTOR: u32 = 0x5e00;
const OS_WORD: u32 = 0x0249_8436;
const BUILD_MAGIC_OFFSET: u64 = 0x1_0610;
const BUS_FLUSH: u32 = 0x7_0000;
const LTC_FLUSH: u32 = 0x7_0010;
// Controller IDs 3 and 4 (GPC), 2 (XBAR), and 0 (SYS).
const FLL_BASES: [u32; 4] = [0x1e0200, 0x1e0600, 0x136400, 0x136e00];
const FLL_READBACK: [(u32, u8); 4] = [(GPC2CLK, 3), (GPC2CLK, 4), (XBAR2CLK, 2), (SYS2CLK, 0)];
const FLL_LOCK_ENABLED: u32 = 0x0001_0001;
const LIVE_ROLLBACK_RETRIES: u8 = 2;

/// Snapshot the voltage command and the clock controllers before loading the
/// optional firmware policy. Keep the raw requests for comparison even when a
/// controller has not been initialized by the PMU yet.
#[inline(never)]
pub(super) fn read_clock_state(guard: &mut LockedGpuRegisters) -> Result<[u32; 10], NvStatus> {
    let read = |guard: &mut LockedGpuRegisters, register| {
        let value = guard.read(register).map_err(|_| IO_ERROR)?;
        if value == u32::MAX || value & 0xfff0_0000 == 0xbad0_0000 {
            return Err(IO_ERROR);
        }
        Ok(value)
    };
    let mut state = [0; 10];
    state[0] = read(guard, gp107_voltage::VID_PERIOD_REGISTER)?;
    state[1] = read(guard, gp107_voltage::VID_DUTY_REGISTER)?;
    for (pair, base) in state[2..].chunks_exact_mut(2).zip(FLL_BASES) {
        pair[0] = read(guard, base)? & FLL_LOCK_ENABLED;
        pair[1] = read(guard, base + 0x58)?;
    }
    Ok(state)
}

#[inline(never)]
pub(super) fn verify_clock_state(
    guard: &mut LockedGpuRegisters,
    state: &[u32; 10],
) -> Result<(), NvStatus> {
    let observed = read_clock_state(guard)?;
    for (actual, expected) in observed.iter().zip(state) {
        // Compare individual words so LLVM does not emit a kernel GOT memcmp.
        if unsafe { core::ptr::read_volatile(actual) } != *expected {
            return Err(INVALID_STATE);
        }
    }
    Ok(())
}

const GATING_REGISTERS: [u32; 4] = [
    pmu_ls_start::GATING_FIRST[0].0,
    pmu_ls_start::GATING_FIRST[1].0,
    pmu_ls_start::GATING_FIRST[2].0,
    pmu_ls_start::GATING_SECOND.0,
];

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum StartError {
    Init(i32),
    Stop(i32),
}

pub(super) fn errno(status: NvStatus) -> i32 {
    match status {
        pmu_ls_start::TIMEOUT => -110,
        NvStatus::NOT_SUPPORTED => -95,
        NvStatus::INVALID_ARGUMENT => -22,
        NvStatus::INSUFFICIENT_RESOURCES => -12,
        _ => -5,
    }
}

fn prepare(
    aperture: &mut Aperture<'_>,
    framebuffer: Framebuffer,
    saved_gating: &mut [u32; GATING_REGISTERS.len()],
) -> Result<ImageBuffer, StartError> {
    if Framebuffer::place(framebuffer.instance, framebuffer.end) != Ok(framebuffer) {
        return Err(StartError::Init(-22));
    }

    let mut tables =
        ImageBuffer::allocate(gp107_pmu_init::INSTANCE_BYTES as usize).map_err(StartError::Init)?;
    instance_image(
        framebuffer.instance,
        framebuffer.surface,
        gp107_pmu_init::SURFACE_VA,
        gp107_pmu_init::SURFACE_BYTES as usize,
        0,
        tables.bytes_mut(),
    )
    .map_err(StartError::Init)?;
    // NVIDIA's _nv052304rm programs an inclusive 0x23ff_ffff limit on GP107
    // for the PMU instance. The shared image builder uses the GR VA limit.
    tables.bytes_mut()[0x208..0x210].copy_from_slice(&pmu_bar2::VA_LIMIT.to_le_bytes());

    // Remove any previous framebuffer contents, including the INIT slot, before
    // a Falcon can use this instance. The caller already saved these pages.
    for address in (framebuffer.instance..framebuffer.end).step_by(4) {
        aperture.write(address, 0).map_err(StartError::Init)?;
    }
    for (register, value) in GATING_REGISTERS.into_iter().zip(saved_gating) {
        *value = super::read_pri_status(aperture.guard, register).map_err(StartError::Init)?;
    }
    Ok(tables)
}

fn inputs(framebuffer: Framebuffer) -> pmu_ls_start::Inputs {
    pmu_ls_start::Inputs {
        instance_address: framebuffer.instance,
        surface_address: framebuffer.surface,
        surface_bytes: gp107_pmu_init::SURFACE_BYTES,
        buffer: false,
        boot_vector: BOOT_VECTOR,
        os_version: OS_WORD,
        gpu_90c: false,
        gpu_916: false,
        gpu_6d59: false,
        argument_cb0: 0,
        // GP107's PMU+2f8 returns immediately and the GCX child with
        // GPU+998 clear has no access. The GV100 prefix reads scratch here.
        gcx: false,
        // NVIDIA's GP107 driver reapplies both PMU gating tables after the CPU start.
        lpwr_gating: true,
        second_surface: false,
    }
}

pub(super) fn read_vin_fuses(
    guard: &mut LockedGpuRegisters,
) -> Result<gp107_clock_vin::Fuses, i32> {
    Ok(gp107_clock_vin::Fuses {
        revision: guard.read(0x2164c)?,
        gpc0: guard.read(0x21650)?,
        gpc1: guard.read(0x21654)?,
        shared: guard.read(0x21668)?,
        sram: guard.read(0x2166c)?,
    })
}

pub(super) struct BoardGroups {
    voltage: ImageBuffer,
    clock: ClockBoard,
}

struct ClockBoard {
    groups: ImageBuffer,
    rom: ImageBuffer,
}

struct ClockTables<'a> {
    fll: &'a [u8],
    points: &'a [u8],
    rom: &'a [u8],
}

pub(super) struct RuntimeClock {
    storage: ImageBuffer,
}

struct RuntimeClockData {
    hardware: ClockHardware,
    boost: gp107_boost::State,
    owners: KernelVec<Option<BoostOwner>>,
}

struct BoostOwner {
    client: u32,
    handle: u32,
    state: gp107_boost::Owner,
}

struct ClockHardware {
    fll: ImageBuffer,
    vid: gp107_voltage::ThermalVid,
    baseline: OperatingPoint,
    peak: OperatingPoint,
    highest_target: u32,
    voltage_changed: bool,
    clock_changed: bool,
    raised: bool,
    fll_restore_accepted: bool,
    voltage_restore_accepted: bool,
    rollback_retries: u8,
    packet: ImageBuffer,
}

struct ClockGroup {
    class: u8,
    offset: u32,
    bytes: usize,
    scratch: usize,
}

const CLOCK_GROUPS: [ClockGroup; 6] = [
    ClockGroup {
        class: 1,
        offset: 0x079d30,
        bytes: gp107_clock_domains::GROUP_BYTES,
        scratch: 0x190,
    },
    ClockGroup {
        class: 2,
        offset: 0x07f3f0,
        bytes: gp107_clock_programs::GROUP_BYTES,
        scratch: 0xb0,
    },
    ClockGroup {
        class: 3,
        offset: 0x079500,
        bytes: gp107_clock_vin::GROUP_BYTES,
        scratch: 0x40,
    },
    ClockGroup {
        class: 4,
        offset: 0x07ebc0,
        bytes: gp107_clock_fll::GROUP_BYTES,
        scratch: 0x40,
    },
    ClockGroup {
        class: 5,
        offset: 0x08a370,
        bytes: gp107_clock_points::GROUP_BYTES,
        scratch: 0x110,
    },
    ClockGroup {
        class: 6,
        offset: 0x07cfa0,
        bytes: gp107_clock_control::GROUP_BYTES,
        scratch: 0xe0,
    },
];

const VFE_GROUPS: [ClockGroup; 2] = [
    ClockGroup {
        class: 0x19,
        offset: 0x1a23b0,
        bytes: gp107_clock_vfe::VARIABLE_GROUP_BYTES,
        scratch: 0x1e0,
    },
    ClockGroup {
        class: 0x1a,
        offset: 0x15a2a0,
        bytes: gp107_clock_vfe::EQUATION_GROUP_BYTES,
        scratch: 0x110,
    },
];

const THERMAL_GROUPS: [ClockGroup; 2] = [
    ClockGroup {
        class: 0x22,
        offset: 0x03c4b0,
        bytes: gp107_clock_thermal::DEVICE_GROUP_BYTES,
        scratch: 0x20,
    },
    ClockGroup {
        class: 0x23,
        offset: 0x0394b0,
        bytes: gp107_clock_thermal::CHANNEL_GROUP_BYTES,
        scratch: 0x30,
    },
];

impl BoardGroups {
    /// Read the board's own legacy image from ACPI before locking its BAR.
    #[inline(never)]
    pub(super) unsafe fn from_board_rom(
        pci: *mut c_void,
        fuses: &gp107_clock_vin::Fuses,
    ) -> Result<Self, i32> {
        unsafe {
            let image = Self::acquire_board_rom(pci)?;
            let mut voltage = ImageBuffer::allocate(gp107_voltage::GROUP_BYTES)?;
            gp107_voltage::serialize_groups(image.bytes(), voltage.bytes_mut()).map_err(errno)?;
            gp107_voltage::ThermalVid::from_groups(voltage.bytes()).map_err(errno)?;
            let clock = ClockBoard {
                groups: Self::make_clock_groups(image.bytes(), fuses)?,
                rom: image,
            };
            Ok(Self { voltage, clock })
        }
    }

    unsafe fn acquire_board_rom(pci: *mut c_void) -> Result<ImageBuffer, i32> {
        unsafe {
            unsafe extern "C" {
                fn nv_rs_board_rom_source(
                    pci: *mut c_void,
                    device: *mut u16,
                    acpi: *mut bool,
                ) -> i32;
                fn nv_rs_board_pci_rom(
                    pci: *mut c_void,
                    dst: *mut u8,
                    capacity: usize,
                    copied: *mut usize,
                ) -> i32;
            }
            let mut device = 0;
            let mut acpi = false;
            let rc = nv_rs_board_rom_source(pci, &mut device, &mut acpi);
            if rc != 0 {
                return Err(rc);
            }
            if acpi {
                let mut header = ImageBuffer::allocate(PAGE as usize)?;
                Self::read_rom(pci, 0, header.bytes_mut())?;
                let size = Self::board_rom_size(header.bytes(), device)?;
                let mut image = ImageBuffer::allocate(size)?;
                for (index, page) in image.bytes_mut().chunks_mut(PAGE as usize).enumerate() {
                    Self::read_rom(pci, index as u32 * PAGE as u32, page)?;
                }
                if Self::board_rom_size(image.bytes(), device)? != size {
                    return Err(-22);
                }
                Ok(image)
            } else {
                let capacity = nv_rs_core::gpu::rom_acpi::CAPACITY;
                let mut image = ImageBuffer::allocate(capacity)?;
                let mut copied = 0;
                let rc =
                    nv_rs_board_pci_rom(pci, image.bytes_mut().as_mut_ptr(), capacity, &mut copied);
                if rc != 0 {
                    return Err(rc);
                }
                let bytes = image.bytes().get(..copied).ok_or(-22)?;
                let size = Self::board_rom_size(bytes, device)?;
                if size > copied {
                    return Err(-22);
                }
                image.size = size;
                Ok(image)
            }
        }
    }

    fn board_rom_size(header: &[u8], device: u16) -> Result<usize, i32> {
        if header.get(..2) != Some(&[0x55, 0xaa]) {
            return Err(-22);
        }
        let offset = header.get(0x18..0x1a).ok_or(-22)?;
        let offset = usize::from(u16::from_le_bytes([offset[0], offset[1]]));
        let pcir = header.get(offset..offset + 0x18).ok_or(-22)?;
        if pcir[..6] != *b"PCIR\xde\x10"
            || u16::from_le_bytes([pcir[6], pcir[7]]) != device
            || pcir[0x14] != 0
        {
            return Err(-95);
        }
        let size = usize::from(u16::from_le_bytes([pcir[0x10], pcir[0x11]])) * 512;
        if !(PAGE as usize..=nv_rs_core::gpu::rom_acpi::CAPACITY).contains(&size)
            || offset + 0x18 > size
        {
            return Err(-22);
        }
        Ok(size)
    }

    #[inline(never)]
    fn make_clock_groups(rom: &[u8], fuses: &gp107_clock_vin::Fuses) -> Result<ImageBuffer, i32> {
        let domains = gp107_clock_domains::ClockDomains::from_rom(rom).map_err(errno)?;
        let programs = gp107_clock_programs::ClockPrograms::from_rom(rom).map_err(errno)?;
        let vfe_bytes = VFE_GROUPS.iter().map(|group| group.bytes).sum();
        let thermal_bytes = THERMAL_GROUPS.iter().map(|group| group.bytes).sum();
        let clock_bytes: usize = CLOCK_GROUPS.iter().map(|group| group.bytes).sum();
        let mut groups = ImageBuffer::allocate(vfe_bytes + thermal_bytes + clock_bytes)?;
        let (vfe, rest) = groups.bytes_mut().split_at_mut(vfe_bytes);
        let (thermal, mut rest) = rest.split_at_mut(thermal_bytes);
        Self::make_vfe_groups(rom, &programs, vfe)?;
        Self::make_thermal_groups(rom, thermal)?;
        for group in &CLOCK_GROUPS {
            let (payload, tail) = rest.split_at_mut(group.bytes);
            rest = tail;
            match group.class {
                1 => domains.serialize_group(payload),
                2 => programs.serialize_group(&domains, gp107_clock_fll::LUT_POINTS, payload),
                3 => gp107_clock_vin::serialize_group(rom, fuses, payload),
                4 => {
                    gp107_clock_fll::serialize_group(rom, &domains, payload).map_err(errno)?;
                    for (domain, id) in FLL_READBACK {
                        gp107_clock_fll::frequency_scale(payload, domain, Some(id)).map_err(errno)?;
                    }
                    Ok(())
                }
                5 => gp107_clock_points::serialize_group(&programs, &domains, payload),
                6 => gp107_clock_control::serialize_group(rom, &domains, payload),
                _ => Err(INVALID_STATE),
            }
            .map_err(errno)?;
        }
        Ok(groups)
    }

    #[inline(never)]
    fn make_vfe_groups(
        rom: &[u8],
        programs: &gp107_clock_programs::ClockPrograms<'_>,
        groups: &mut [u8],
    ) -> Result<(), i32> {
        let vfe = gp107_clock_vfe::ClockVfe::from_rom(rom).map_err(errno)?;
        programs.validate_vfe(&vfe).map_err(errno)?;
        let (variables, equations) = groups.split_at_mut(gp107_clock_vfe::VARIABLE_GROUP_BYTES);
        // Variable dependencies walk the complete equation graph, rejecting
        // missing or unsupported branch targets before any group is submitted.
        vfe.serialize_variables(variables).map_err(errno)?;
        vfe.serialize_equations(equations).map_err(errno)
    }

    #[inline(never)]
    fn make_thermal_groups(rom: &[u8], groups: &mut [u8]) -> Result<(), i32> {
        let thermal = gp107_clock_thermal::ClockThermal::from_rom(rom).map_err(errno)?;
        let (devices, channels) = groups.split_at_mut(gp107_clock_thermal::DEVICE_GROUP_BYTES);
        thermal.serialize_devices(devices).map_err(errno)?;
        thermal.serialize_channels(channels).map_err(errno)
    }

    unsafe fn read_rom(pci: *mut c_void, offset: u32, bytes: &mut [u8]) -> Result<(), i32> {
        unsafe {
            unsafe extern "C" {
                fn nv_rs_rom_acpi_read(
                    pci: *mut c_void,
                    offset: u32,
                    bytes: u32,
                    destination: *mut c_void,
                    status: *mut u32,
                ) -> i32;
            }
            let mut result = IO_ERROR.0;
            let error = nv_rs_rom_acpi_read(
                pci,
                offset,
                bytes.len() as u32,
                bytes.as_mut_ptr().cast(),
                &mut result,
            );
            if error != 0 {
                return Err(error);
            }
            if result == NvStatus::OK.0 {
                Ok(())
            } else {
                Err(errno(NvStatus(result)))
            }
        }
    }

    #[inline(never)]
    fn load_tables(
        &self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<ClockTables<'_>, NvStatus> {
        let clock = &self.clock;
        let mut rest = clock.groups.bytes();
        for (index, group) in VFE_GROUPS.iter().enumerate() {
            let (payload, tail) = rest.split_at(group.bytes);
            rest = tail;
            Self::upload_group(
                io,
                transport,
                0x13,
                group.class,
                group.offset,
                group.scratch,
                payload,
                0x4c47_0197 + index as u32,
            )?;
        }
        self.load_voltage(io, transport)?;
        for (index, group) in THERMAL_GROUPS.iter().enumerate() {
            let (payload, tail) = rest.split_at(group.bytes);
            rest = tail;
            Self::upload_group(
                io,
                transport,
                0x14,
                group.class,
                group.offset,
                group.scratch,
                payload,
                0x4c47_019f + index as u32,
            )?;
        }
        let mut fll = None;
        let mut vf_points = None;
        for group in &CLOCK_GROUPS {
            let (payload, tail) = rest.split_at(group.bytes);
            rest = tail;
            Self::upload_group(
                io,
                transport,
                0x0d,
                group.class,
                group.offset,
                group.scratch,
                payload,
                0x4c47_0190 + u32::from(group.class),
            )?;
            if group.class == 5 {
                Self::load_vin(io, transport)?;
            }
            match group.class {
                4 => fll = Some(payload),
                5 => vf_points = Some(payload),
                _ => {}
            }
        }
        Ok(ClockTables {
            fll: fll.ok_or(INVALID_STATE)?,
            points: vf_points.ok_or(INVALID_STATE)?,
            rom: clock.rom.bytes(),
        })
    }

    #[inline(never)]
    fn note_operating_point(
        io: &PmuIo<'_, '_>,
        rom: &[u8],
        fll: &[u8],
        status: &[u8],
    ) -> Result<OperatingPoint, NvStatus> {
        let point = gp107_clock_transition::boost_operating_point(rom, fll, status)?;
        io.note(0x4c47_01a1, point.clocks.gpc_khz);
        io.note(0x4c47_01a2, point.clocks.xbar_khz);
        io.note(0x4c47_01a3, point.clocks.sys_khz);
        io.note(0x4c47_01a4, point.rail.target_uv);
        io.note(0x4c47_01a5, point.rail.minimum_uv);
        Ok(point)
    }

    fn load_vin(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        // GP107's observed CLK_LOAD subtype 2 turns on its VIN devices
        // before PERF starts evaluating the voltage-frequency curve.
        let mut request = [0u8; 0x20];
        request[1] = 0x0d;
        request[2] = 0x0a;
        request[0x10] = 2;
        request[0x14] = 0x18;
        let status = transport.execute(io, &mut request)?;
        io.note(0x4c47_01a9, status.0);
        if status == NvStatus::OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline(never)]
    fn request_fll(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        point: OperatingPoint,
        ascending: bool,
        packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES],
    ) -> Result<(), NvStatus> {
        point
            .clocks
            .clock_request(point.rail, ascending, packet)
            .inspect_err(|status| io.note(0x4c47_01c6, status.0))?;
        let status = transport
            .execute(io, packet)
            .inspect_err(|status| io.note(0x4c47_01b8, status.0))?;
        if !ascending && status != NvStatus::OK {
            io.note(0x4c47_01c7, status.0);
        }
        if status == NvStatus::OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline(never)]
    fn verify_fll(io: &mut PmuIo<'_, '_>, fll: &[u8], expected: FllClocks) -> Result<(), NvStatus> {
        let start = io.clock.monotonic_ns();
        loop {
            let observed = Self::read_fll_requests(io, fll);
            if observed == Ok(expected) {
                return Ok(());
            }
            if io.clock.monotonic_ns().wrapping_sub(start) >= DEADLINE_NS {
                return match observed {
                    Ok(clocks) => {
                        io.note(0x4c47_01c0, expected.gpc_khz);
                        io.note(0x4c47_01c1, clocks.gpc_khz);
                        io.note(0x4c47_01c2, expected.xbar_khz);
                        io.note(0x4c47_01c3, clocks.xbar_khz);
                        io.note(0x4c47_01c4, expected.sys_khz);
                        io.note(0x4c47_01c5, clocks.sys_khz);
                        Err(pmu_ls_start::TIMEOUT)
                    }
                    Err(status) => Err(status),
                };
            }
            unsafe { nv_rs_os_schedule_tick() };
        }
    }

    #[inline(never)]
    fn read_fll_requests(io: &mut PmuIo<'_, '_>, fll: &[u8]) -> Result<FllClocks, NvStatus> {
        // Controller IDs 3, 4, 2 and 0 in the signed GP107 firmware's
        // register table. Match the class-04 descriptors before sampling.
        let read = |io: &mut PmuIo<'_, '_>, index: usize| {
            let (domain, id) = FLL_READBACK[index];
            let base = FLL_BASES[index];
            let scale = gp107_clock_fll::frequency_scale(fll, domain, Some(id))?;
            let control = super::read_pri_status(io.aperture.guard, base).map_err(|_| IO_ERROR)?;
            let request =
                super::read_pri_status(io.aperture.guard, base + 0x58).map_err(|_| IO_ERROR)?;
            let coefficient = ((request >> 4) & 0x1ff) as u16;
            if control & FLL_LOCK_ENABLED != FLL_LOCK_ENABLED
                || coefficient == 0
                || !matches!((request >> 2) & 3, 1 | 3)
            {
                return Err(INVALID_STATE);
            }
            scale
                .coefficient_mhz(coefficient)
                .checked_mul(1000)
                .ok_or(INVALID_STATE)
        };
        let gpc_khz = read(io, 0)?;
        if gpc_khz != read(io, 1)? {
            return Err(INVALID_STATE);
        }
        Ok(FllClocks {
            gpc_khz,
            xbar_khz: read(io, 2)?,
            sys_khz: read(io, 3)?,
        })
    }

    #[inline(never)]
    fn set_verified_voltage(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        vid: &gp107_voltage::ThermalVid,
        rail: LogicRail,
        packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES],
        voltage_changed: &mut bool,
    ) -> Result<u32, NvStatus> {
        let duty = vid.expected_duty(rail.target_uv)?;
        Self::set_logic_voltage(io, transport, rail, packet, voltage_changed)?;
        Self::verify_voltage(io, transport, vid, duty, rail.target_uv)?;
        // The latched PWM duty establishes when to start the board's analog
        // settling interval. Only then can the caller request the higher FLL.
        unsafe extern "C" {
            fn nv_rs_os_sleep_us(microseconds: u32);
        }
        unsafe { nv_rs_os_sleep_us(vid.settle_us()) };
        Ok(duty)
    }

    #[inline(never)]
    fn verify_voltage(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        vid: &gp107_voltage::ThermalVid,
        duty: u32,
        target_uv: u32,
    ) -> Result<(), NvStatus> {
        Self::wait_for_vid(io, vid, duty, target_uv)?;
        if Self::read_logic_voltage(io, transport)? != target_uv {
            return Err(INVALID_STATE);
        }
        Ok(())
    }

    #[inline(never)]
    fn set_logic_voltage(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        rail: LogicRail,
        packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES],
        voltage_changed: &mut bool,
    ) -> Result<(), NvStatus> {
        for action in [VoltageAction::Validate, VoltageAction::Set] {
            rail.voltage_request(action, packet)?;
            if matches!(action, VoltageAction::Set) {
                // A lost reply cannot prove that the firmware left the rail unchanged.
                *voltage_changed = true;
            }
            let status = transport
                .execute(io, packet)
                .inspect_err(|status| io.note(0x4c47_01ca, status.0))?;
            if status != NvStatus::OK {
                return Err(status);
            }
        }
        Ok(())
    }

    fn read_logic_voltage(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<u32, NvStatus> {
        let mut request = pmu_volt::build_volt_rail_get_voltage_rpc(0);
        let status = transport
            .execute(io, &mut request)
            .inspect_err(|status| io.note(0x4c47_01cb, status.0))?;
        if status != NvStatus::OK {
            return Err(status);
        }
        Ok(pmu_volt::parse_volt_rail_get_voltage_reply(&request))
    }

    fn read_vid(
        io: &mut PmuIo<'_, '_>,
        vid: &gp107_voltage::ThermalVid,
    ) -> Result<(u32, u32), NvStatus> {
        let period = io.register(gp107_voltage::VID_PERIOD_REGISTER)?;
        let duty = io.register(gp107_voltage::VID_DUTY_REGISTER)?;
        vid.readback(period, duty)
    }

    fn wait_for_vid(
        io: &mut PmuIo<'_, '_>,
        vid: &gp107_voltage::ThermalVid,
        duty: u32,
        uv: u32,
    ) -> Result<(), NvStatus> {
        let start = io.clock.monotonic_ns();
        loop {
            match Self::read_vid(io, vid) {
                Ok(observed) if observed == (duty, uv) => return Ok(()),
                Err(IO_ERROR) => return Err(IO_ERROR),
                // The PWM trigger can remain set while a new duty is latching.
                _ => {}
            }
            if io.clock.monotonic_ns().wrapping_sub(start) >= DEADLINE_NS {
                return Err(pmu_ls_start::TIMEOUT);
            }
            unsafe { nv_rs_os_schedule_tick() };
        }
    }

    fn set_vfe_active(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        enabled: bool,
    ) -> Result<(), NvStatus> {
        // _nv050799rm uses the legacy PERF VFE load RPC. The Falcon runs
        // 0x26e39 synchronously on enable to refresh the initial VF curve.
        let mut request = [0u8; 0x14];
        request[1] = 0x13;
        request[2] = 2;
        request[0x10] = u8::from(enabled);
        let result = transport.execute(io, &mut request);
        let observed = match result {
            Ok(status) | Err(status) => status,
        };
        io.note(if enabled { 0x4c47_0199 } else { 0x4c47_019c }, observed.0);
        let status = result?;
        if status == NvStatus::OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline(never)]
    fn read_clock_curve(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        surface: &mut [u8],
    ) -> Result<(), NvStatus> {
        use pmu_fbq::{Io, Queue};
        const OFFSET: u32 = 0x0b8c50;
        let count = u16::from_le_bytes([surface[4], surface[5]]);
        if count == 0 {
            return Err(INVALID_STATE);
        }
        io.surface_write(OFFSET, surface)?;
        // _nv012207rm selects copy-out for the separate class 05 status
        // surface. The request header carries the SET group's object mask.
        let mut request = pmu_volt::build_volt_boardobjgrp_set_rpc(5);
        request[1] = 0x0d;
        request[0x11] = 1;
        let status = transport.execute_with_scratch(io, Queue::Low, &mut request, 0x110)?;
        io.note(0x4c47_019a, status.0);
        if status != NvStatus::OK {
            return Err(status);
        }
        io.surface_read(OFFSET, surface)?;
        for index in 0..usize::from(count) {
            gp107_clock_points::evaluated_point(surface, index)?;
        }
        io.note(0x4c47_019b, u32::from(count));
        let first = gp107_clock_points::evaluated_point(surface, 0)?;
        io.note(0x4c47_019d, u32::from(first.frequency_mhz));
        io.note(0x4c47_019e, first.voltage_uv);
        Ok(())
    }

    #[inline(never)]
    fn upload_group(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        unit: u8,
        class: u8,
        offset: u32,
        scratch: usize,
        group: &[u8],
        note: u32,
    ) -> Result<(), NvStatus> {
        use pmu_fbq::{Io, Queue};
        io.surface_write(offset, group)?;
        // All Pascal board-object units use the _nv012207rm envelope.
        let mut request = pmu_volt::build_volt_boardobjgrp_set_rpc(class);
        request[1] = unit;
        let status = transport.execute_with_scratch(io, Queue::Low, &mut request, scratch)?;
        io.note(note, status.0);
        if status == NvStatus::OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline(never)]
    fn load_voltage(
        &self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        let mut bytes = self.voltage.bytes();
        // GP107's _nv060941rm, _nv060968rm and _nv060945rm submit these
        // three group commands and their scratch sizes before VOLT_LOAD.
        for (index, (class, offset, size, scratch)) in [
            (0x13, 0x1e4b50, gp107_voltage::DEVICE_GROUP_BYTES, 0x40),
            (0x12, 0x1e5770, gp107_voltage::RAIL_GROUP_BYTES, 0x50),
            (0x14, 0x1e5360, gp107_voltage::POLICY_GROUP_BYTES, 0x20),
        ]
        .into_iter()
        .enumerate()
        {
            let (group, rest) = bytes.split_at(size);
            bytes = rest;
            Self::upload_group(
                io,
                transport,
                0x0e,
                class,
                offset,
                scratch,
                group,
                0x4c47_018b + index as u32,
            )?;
        }
        let mut load = pmu_volt::build_volt_load_rpc();
        let result = transport.execute(io, &mut load);
        let observed = match result {
            Ok(status) | Err(status) => status,
        };
        io.note(0x4c47_018e, observed.0);
        let status = result?;
        if status != NvStatus::OK {
            return Err(status);
        }
        let read = Self::read_logic_voltage(io, transport);
        io.note(
            0x4c47_018f,
            read.as_ref().err().map_or(0, |status| status.0),
        );
        let uv = read?;
        io.note(0x4c47_0190, uv);
        if uv == 0 {
            Err(INVALID_STATE)
        } else {
            Ok(())
        }
    }
}

pub(super) struct Session {
    framebuffer: Framebuffer,
    transport: pmu_fbq::Transport,
    gating: [u32; GATING_REGISTERS.len()],
    reset_on_stop: bool,
}

pub(super) struct SessionStorage(ImageBuffer);

impl SessionStorage {
    #[inline(never)]
    pub(super) fn allocate(framebuffer: Framebuffer) -> Result<Self, i32> {
        let storage = ImageBuffer::allocate(core::mem::size_of::<Session>())?;
        let session = core::mem::ManuallyDrop::new(Session::new(framebuffer));
        unsafe {
            unsafe extern "C" {
                fn nv_rs_copy_owned(destination: *mut c_void, source: *const c_void, bytes: usize);
            }
            nv_rs_copy_owned(
                storage.ptr.as_ptr().cast(),
                (&*session as *const Session).cast(),
                core::mem::size_of::<Session>(),
            );
        }
        Ok(Self(storage))
    }

    pub(super) fn get(&mut self) -> &mut Session {
        unsafe { &mut *self.0.ptr.cast::<Session>().as_ptr() }
    }
}

impl Drop for SessionStorage {
    fn drop(&mut self) {
        unsafe { core::ptr::drop_in_place(self.get()) };
    }
}

impl Session {
    pub(super) fn new(framebuffer: Framebuffer) -> Self {
        Self {
            framebuffer,
            transport: pmu_fbq::Transport::for_gp107(),
            gating: [0; GATING_REGISTERS.len()],
            reset_on_stop: false,
        }
    }

    #[inline(never)]
    pub(super) fn start(&mut self, aperture: &mut Aperture<'_>) -> Result<(), StartError> {
        let tables = prepare(aperture, self.framebuffer, &mut self.gating)?;
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: tables.bytes(),
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        let result = gp107_pmu_init::start(
            &mut io,
            &inputs(self.framebuffer),
            &mut self.transport,
            || unsafe { nv_rs_os_schedule_tick() },
        );
        let result = match &result {
            Ok(receipt) => {
                io.note(0x4c47_00d1, u32::from(receipt.falcon_value));
                io.register_acr_region(&mut self.transport)
                    .and_then(|()| io.bootstrap_sec2(&mut self.transport))
            }
            Err(error) => Err(*error),
        };
        match result {
            Ok(()) => Ok(()),
            Err(error) => {
                io.note(0x4c47_00d2, error.0);
                io.stop(&mut self.transport, false).map_err(|status| {
                    io.note(0x4c47_00d3, status.0);
                    StartError::Stop(errno(status))
                })?;
                self.transport.shut_down();
                Err(StartError::Init(errno(error)))
            }
        }
    }

    #[inline(never)]
    pub(super) fn start_runtime_clock(
        &mut self,
        aperture: &mut Aperture<'_>,
        board: &BoardGroups,
    ) -> Result<RuntimeClock, StartError> {
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: &[],
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        let baseline = read_clock_state(io.aperture.guard)
            .map_err(|status| StartError::Init(errno(status)))?;
        let mut vfe_touched = false;
        let result =
            Self::configure_runtime_clock(&mut io, &mut self.transport, board, &mut vfe_touched);
        match result {
            Ok(clock) => Ok(clock),
            Err(error) => {
                let cleanup = if vfe_touched && !self.transport.has_failed() {
                    BoardGroups::set_vfe_active(&mut io, &mut self.transport, false)
                } else {
                    Ok(())
                };
                if self.transport.has_failed() || self.transport.has_unretired_reply() {
                    // The signed transaction checks the saved operating point
                    // after the Falcon is reset and before allowing fallback.
                    self.reset_on_stop = true;
                    io.note(0x4c47_01b5, error as u32);
                    return Err(StartError::Init(error));
                }
                let cleanup =
                    cleanup.and_then(|()| verify_clock_state(io.aperture.guard, &baseline));
                if let Err(status) = cleanup {
                    io.note(0x4c47_01b6, status.0);
                    // Reset the Falcon and let the outer transaction verify its
                    // original clock baseline before releasing the reservation.
                    self.reset_on_stop = true;
                }
                io.note(0x4c47_01b5, error as u32);
                Err(StartError::Init(error))
            }
        }
    }

    #[inline(never)]
    fn configure_runtime_clock(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        board: &BoardGroups,
        vfe_touched: &mut bool,
    ) -> Result<RuntimeClock, i32> {
        let tables = board.load_tables(io, transport).map_err(errno)?;
        let mut status = ImageBuffer::allocate(gp107_clock_points::STATUS_BYTES)?;
        gp107_clock_points::serialize_status(tables.points, status.bytes_mut()).map_err(errno)?;
        *vfe_touched = true;
        BoardGroups::set_vfe_active(io, transport, true).map_err(errno)?;
        Self::apply_runtime_clock(io, transport, board, &tables, status.bytes_mut()).map_err(errno)
    }

    #[inline(never)]
    fn apply_runtime_clock(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        board: &BoardGroups,
        tables: &ClockTables<'_>,
        status: &mut [u8],
    ) -> Result<RuntimeClock, NvStatus> {
        BoardGroups::read_clock_curve(io, transport, status)?;
        let point = BoardGroups::note_operating_point(io, tables.rom, tables.fll, status)?;
        let vid = gp107_voltage::ThermalVid::from_groups(board.voltage.bytes())?;
        vid.expected_duty(point.rail.target_uv)?;
        let (duty, initial_uv) = BoardGroups::read_vid(io, &vid)?;
        let initial = BoardGroups::read_fll_requests(io, tables.fll)?;
        if initial_uv != BoardGroups::read_logic_voltage(io, transport)?
            || initial_uv < point.rail.minimum_uv
            || initial_uv >= point.rail.target_uv
            || initial.gpc_khz >= point.clocks.gpc_khz
            || initial.xbar_khz > point.clocks.xbar_khz
            || initial.sys_khz > point.clocks.sys_khz
        {
            return Err(INVALID_STATE);
        }
        let baseline = OperatingPoint {
            clocks: initial,
            rail: LogicRail {
                target_uv: initial_uv,
                minimum_uv: initial_uv,
            },
        };
        if vid.expected_duty(initial_uv)? != duty {
            return Err(INVALID_STATE);
        }
        let levels = gp107_clock_pstate::ClockPstates::from_rom(tables.rom)?;
        RuntimeClock::allocate(tables.fll, vid, baseline, point, levels.highest_target())
    }

    #[inline(never)]
    pub(super) fn stop_runtime_clock(
        &mut self,
        aperture: &mut Aperture<'_>,
        clock: &mut RuntimeClock,
    ) -> Result<(), i32> {
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: &[],
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        let hardware = &mut clock.data().hardware;
        if let Err(status) = hardware.restore_with_retries(&mut io, &mut self.transport) {
            if !self.transport.has_failed() && !self.transport.has_unretired_reply() {
                return Err(errno(status));
            }
            // A lost reply may follow a completed transition. Confirm the
            // FLL requests and regulator without issuing another PMU command.
            BoardGroups::verify_fll(&mut io, hardware.fll.bytes(), hardware.baseline.clocks)
                .map_err(errno)?;
            let uv = hardware.baseline.rail.target_uv;
            let duty = hardware.vid.expected_duty(uv).map_err(errno)?;
            if BoardGroups::read_vid(&mut io, &hardware.vid).map_err(errno)? != (duty, uv) {
                return Err(errno(INVALID_STATE));
            }
            self.reset_on_stop = true;
            return Ok(());
        }
        if BoardGroups::set_vfe_active(&mut io, &mut self.transport, false).is_err() {
            // The clock and regulator rollback succeeded. Disable VFE by
            // resetting the Falcon if firmware rejects or loses the request.
            self.reset_on_stop = true;
        }
        Ok(())
    }

    pub(super) fn failed_at_default_clocks(&self, clock: &mut RuntimeClock) -> bool {
        let hardware = &clock.data().hardware;
        self.transport.has_failed() && !hardware.clock_changed && !hardware.voltage_changed
    }

    pub(super) fn rollback_requires_retirement(&self, clock: &mut RuntimeClock) -> bool {
        let hardware = &clock.data().hardware;
        hardware.has_pending_rollback() && !hardware.can_retry_rollback(&self.transport)
    }

    #[inline(never)]
    pub(super) fn service_runtime_clock(
        &mut self,
        aperture: &mut Aperture<'_>,
        clock: &mut RuntimeClock,
        request: Option<[u32; 5]>,
    ) -> Result<(), NvStatus> {
        let clock = clock.data();
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: &[],
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        if request.is_none() && clock.hardware.has_pending_rollback() {
            return clock.hardware.retry_rollback(&mut io, &mut self.transport);
        }
        let mut policy = RuntimeClockPolicy {
            io: &mut io,
            transport: &mut self.transport,
            hardware: &mut clock.hardware,
        };
        if let Some([client, handle, flags, duration, _]) = request {
            let existing = clock.owners.iter().position(|slot| {
                slot.as_ref()
                    .is_some_and(|owner| owner.client == client && owner.handle == handle)
            });
            let index = match existing {
                Some(index) => index,
                None if (flags, duration)
                    == (gp107_boost::ACQUIRE_CUDA, gp107_boost::PERMANENT) =>
                {
                    let owner = Some(BoostOwner {
                        client,
                        handle,
                        state: gp107_boost::Owner::default(),
                    });
                    if let Some(index) = clock.owners.iter().position(Option::is_none) {
                        clock.owners.as_mut_slice()[index] = owner;
                        index
                    } else {
                        clock
                            .owners
                            .push(owner)
                            .ok_or(NvStatus::INSUFFICIENT_RESOURCES)?
                    }
                }
                None => {
                    return clock.boost.control(
                        &mut gp107_boost::Owner::default(),
                        &mut policy,
                        flags,
                        duration,
                    );
                }
            };
            let slot = &mut clock.owners.as_mut_slice()[index];
            let owner = &mut slot.as_mut().ok_or(INVALID_STATE)?.state;
            let result = clock.boost.control(owner, &mut policy, flags, duration);
            if owner.is_empty() {
                *slot = None;
            }
            result
        } else {
            clock.boost.tick(&mut policy).map(|_| ())
        }
    }

    #[inline(never)]
    pub(super) fn start_graphics(&mut self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        if !self.transport.region_sent() {
            return Err(-5);
        }
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: &[],
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        for (index, falcon) in [pmu_fbq::FALCON_FECS, pmu_fbq::FALCON_GPCCS]
            .into_iter()
            .enumerate()
        {
            let mut request = pmu_fbq::bootstrap_request(falcon, true);
            let status = self
                .transport
                .execute(&mut io, &mut request)
                .map_err(errno)?;
            io.note(0x4c47_0189 + index as u32, status.0);
            if status != NvStatus::OK {
                return Err(errno(status));
            }
        }
        Ok(())
    }

    #[inline(never)]
    pub(super) fn stop(&mut self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: &[],
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        io.stop(&mut self.transport, self.reset_on_stop).map_err(|status| {
            io.note(0x4c47_00d3, status.0);
            errno(status)
        })?;
        self.transport.shut_down();
        Ok(())
    }
}

impl RuntimeClock {
    pub(super) fn destroy(&mut self, client: u32, handle: u32) -> Result<(), NvStatus> {
        let clock = self.data();
        let existing = clock.owners.iter().position(|slot| {
            slot.as_ref()
                .is_some_and(|owner| owner.client == client && owner.handle == handle)
        });
        if let Some(index) = existing {
            let slot = &mut clock.owners.as_mut_slice()[index];
            clock
                .boost
                .destroy(&mut slot.as_mut().ok_or(INVALID_STATE)?.state)?;
            *slot = None;
        }
        Ok(())
    }

    pub(super) fn has_pending_rollback(&mut self) -> bool {
        self.data().hardware.has_pending_rollback()
    }

    #[inline(never)]
    fn allocate(
        fll: &[u8],
        vid: gp107_voltage::ThermalVid,
        baseline: OperatingPoint,
        peak: OperatingPoint,
        highest_target: u32,
    ) -> Result<Self, NvStatus> {
        let allocation =
            |bytes| ImageBuffer::allocate(bytes).map_err(|_| NvStatus::INSUFFICIENT_RESOURCES);
        let packet = allocation(gp107_clock_transition::REQUEST_BYTES)?;
        let mut fll_group = allocation(fll.len())?;
        for (byte, source) in fll_group.bytes_mut().iter_mut().zip(fll) {
            *byte = core::hint::black_box(*source);
        }
        let storage = allocation(core::mem::size_of::<RuntimeClockData>())?;
        let data = storage.ptr.as_ptr().cast::<RuntimeClockData>();
        // The zeroed kernel allocation provides the alignment of all fields.
        // Initialize in place to avoid copying the aggregate in kernel code.
        unsafe {
            let hardware = core::ptr::addr_of_mut!((*data).hardware);
            core::ptr::addr_of_mut!((*hardware).fll).write(fll_group);
            core::ptr::addr_of_mut!((*hardware).vid).write(vid);
            core::ptr::addr_of_mut!((*hardware).baseline).write(baseline);
            core::ptr::addr_of_mut!((*hardware).peak).write(peak);
            core::ptr::addr_of_mut!((*hardware).highest_target).write(highest_target);
            core::ptr::addr_of_mut!((*hardware).voltage_changed).write(false);
            core::ptr::addr_of_mut!((*hardware).clock_changed).write(false);
            core::ptr::addr_of_mut!((*hardware).raised).write(false);
            core::ptr::addr_of_mut!((*hardware).fll_restore_accepted).write(false);
            core::ptr::addr_of_mut!((*hardware).voltage_restore_accepted).write(false);
            core::ptr::addr_of_mut!((*hardware).rollback_retries).write(0);
            core::ptr::addr_of_mut!((*hardware).packet).write(packet);
            core::ptr::addr_of_mut!((*data).boost).write(gp107_boost::State::default());
            core::ptr::addr_of_mut!((*data).owners).write(KernelVec::new());
        }
        Ok(Self { storage })
    }

    fn data(&mut self) -> &mut RuntimeClockData {
        unsafe { &mut *self.storage.ptr.as_ptr().cast::<RuntimeClockData>() }
    }
}

impl Drop for RuntimeClock {
    fn drop(&mut self) {
        let data = self.data();
        data.owners.clear_and_free();
        unsafe { core::ptr::drop_in_place(data) }
    }
}

impl ClockHardware {
    fn raise(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if self.raised {
            return Ok(());
        }
        if self.has_pending_rollback() && !self.can_retry_rollback(transport) {
            return Err(gp107_boost::RESET_REQUIRED);
        }
        self.restore(io, transport)?;
        let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] = self
            .packet
            .bytes_mut()
            .try_into()
            .map_err(|_| INVALID_STATE)?;
        let (duty, actual_uv) = BoardGroups::read_vid(io, &self.vid)?;
        let clocks = BoardGroups::read_fll_requests(io, self.fll.bytes())?;
        if self.vid.expected_duty(actual_uv)? != duty
            || actual_uv != BoardGroups::read_logic_voltage(io, transport)?
            || actual_uv < self.peak.rail.minimum_uv
            || actual_uv >= self.peak.rail.target_uv
            || clocks.gpc_khz >= self.peak.clocks.gpc_khz
            || clocks.xbar_khz > self.peak.clocks.xbar_khz
            || clocks.sys_khz > self.peak.clocks.sys_khz
        {
            return Err(INVALID_STATE);
        }
        self.baseline = OperatingPoint {
            clocks,
            rail: LogicRail {
                target_uv: actual_uv,
                minimum_uv: actual_uv,
            },
        };
        io.note(0x4c47_01a6, duty);
        let result = (|| {
            let raised = BoardGroups::set_verified_voltage(
                io,
                transport,
                &self.vid,
                self.peak.rail,
                packet,
                &mut self.voltage_changed,
            )?;
            io.note(0x4c47_01a7, raised);
            io.note(0x4c47_01aa, 1);
            self.clock_changed = true;
            BoardGroups::request_fll(io, transport, self.peak, true, packet)?;
            BoardGroups::verify_fll(io, self.fll.bytes(), self.peak.clocks)?;
            Ok(())
        })();
        if let Err(error) = result {
            // An exhausted rollback belongs to the runtime, even when the
            // first acquire failed and the caller owns no boost reference.
            self.restore_with_retries(io, transport)
                .map_err(|_| gp107_boost::RESET_REQUIRED)?;
            return Err(error);
        }
        self.raised = true;
        io.note(0x4c47_01b3, self.peak.clocks.gpc_khz);
        Ok(())
    }

    fn has_pending_rollback(&self) -> bool {
        !self.raised && (self.clock_changed || self.voltage_changed)
    }

    fn can_retry_rollback(&self, transport: &pmu_fbq::Transport) -> bool {
        !transport.has_failed() && self.rollback_retries < LIVE_ROLLBACK_RETRIES
    }

    #[inline(never)]
    fn restore_with_retries(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        let mut restored = self.restore(io, transport);
        while restored.is_err() && self.can_retry_rollback(transport) {
            restored = self.retry_rollback(io, transport);
        }
        restored
    }

    #[inline(never)]
    fn retry_rollback(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if !self.can_retry_rollback(transport) {
            return Err(INVALID_STATE);
        }
        self.rollback_retries += 1;
        io.note(0x4c47_01bd, u32::from(self.rollback_retries));
        self.restore(io, transport)
    }

    #[inline(never)]
    fn restore(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if !self.voltage_changed && !self.clock_changed {
            return Ok(());
        }
        self.raised = false;
        if transport.has_failed() {
            io.note(0x4c47_01be, INVALID_STATE.0);
            return Err(INVALID_STATE);
        }
        let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] = self
            .packet
            .bytes_mut()
            .try_into()
            .map_err(|_| INVALID_STATE)?;
        let fll_needed_restore = self.clock_changed;
        if fll_needed_restore {
            if !self.fll_restore_accepted {
                BoardGroups::request_fll(io, transport, self.baseline, false, packet)?;
                self.fll_restore_accepted = true;
            }
            BoardGroups::verify_fll(io, self.fll.bytes(), self.baseline.clocks)
                .inspect_err(|status| io.note(0x4c47_01b9, status.0))?;
            self.clock_changed = false;
            self.fll_restore_accepted = false;
            io.note(0x4c47_01ae, 1);
        }
        if self.voltage_changed {
            // A previous restore attempt may have reached the FLL baseline
            // before failing to lower the rail. Verify it is still there.
            if !fll_needed_restore {
                BoardGroups::verify_fll(io, self.fll.bytes(), self.baseline.clocks)
                    .inspect_err(|status| io.note(0x4c47_01b9, status.0))?;
            }
            let target = self.baseline.rail.target_uv;
            let duty = self.vid.expected_duty(target)?;
            if !self.voltage_restore_accepted {
                BoardGroups::set_logic_voltage(
                    io,
                    transport,
                    self.baseline.rail,
                    packet,
                    &mut self.voltage_changed,
                )
                .inspect_err(|status| io.note(0x4c47_01ba, status.0))?;
                self.voltage_restore_accepted = true;
            }
            BoardGroups::verify_voltage(io, transport, &self.vid, duty, target)
                .inspect_err(|status| io.note(0x4c47_01bb, status.0))?;
            self.voltage_changed = false;
            self.voltage_restore_accepted = false;
            io.note(0x4c47_01a8, duty);
        }
        self.rollback_retries = 0;
        Ok(())
    }
}

struct RuntimeClockPolicy<'a, 'io, 'regs> {
    io: &'a mut PmuIo<'io, 'regs>,
    transport: &'a mut pmu_fbq::Transport,
    hardware: &'a mut ClockHardware,
}

impl gp107_boost::Policy for RuntimeClockPolicy<'_, '_, '_> {
    fn admit_cuda(&mut self) -> Result<gp107_boost::Admission, NvStatus> {
        // The supported GP107 policy exposes one board-derived boost point.
        Ok(gp107_boost::Admission {
            cuda_selector: 0x13,
            highest_target: self.hardware.highest_target,
        })
    }

    fn acquire_cuda(&mut self, _target: u32) -> Result<(), NvStatus> {
        self.hardware.raise(self.io, self.transport)
    }

    fn update_demand(&mut self, demand: gp107_boost::Demand) -> Result<(), NvStatus> {
        if demand.highest_target.is_some() {
            self.hardware.raise(self.io, self.transport)
        } else {
            self.hardware.restore(self.io, self.transport).map_err(|status| {
                if self.hardware.has_pending_rollback() && !self.hardware.can_retry_rollback(self.transport) {
                    gp107_boost::RESET_REQUIRED
                } else {
                    status
                }
            })
        }
    }
}

struct PmuIo<'a, 'b> {
    aperture: &'a mut Aperture<'b>,
    framebuffer: Framebuffer,
    tables: &'a [u8],
    saved_gating: [u32; GATING_REGISTERS.len()],
    clock: LinuxClock,
}

impl PmuIo<'_, '_> {
    fn note(&self, stage: u32, value: u32) {
        unsafe { nv_rs_bringup_note(self.aperture.guard.pci_token(), stage, value) }
    }

    fn register(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.aperture.guard.read(offset).map_err(|_| IO_ERROR)
    }

    fn write_register(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.aperture
            .guard
            .write(offset, value)
            .map_err(|_| IO_ERROR)
    }

    fn now(&mut self) -> Result<u64, NvStatus> {
        Ok(self.clock.monotonic_ns())
    }

    fn timeout(&mut self, started: u64) -> Result<NvStatus, NvStatus> {
        if self.clock.monotonic_ns().wrapping_sub(started) >= DEADLINE_NS {
            Ok(pmu_ls_start::TIMEOUT)
        } else {
            Ok(NvStatus::OK)
        }
    }

    fn stop(&mut self, transport: &mut pmu_fbq::Transport, reset: bool) -> Result<(), NvStatus> {
        let detached = transport.is_ready()
            && !transport.has_failed()
            && !reset
            && self.detach(transport).is_ok();
        if !detached {
            self.stop_partial_start()?;
        }
        for (register, value) in GATING_REGISTERS.into_iter().zip(self.saved_gating) {
            self.write_register(register, value)?;
            if self.register(register)? != value {
                return Err(IO_ERROR);
            }
        }
        Ok(())
    }

    #[inline(never)]
    fn register_acr_region(&mut self, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        // _nv016743rm registers the WPR header at region 1, offset 0
        // before its first Falcon bootstrap request.
        let status = transport.register_region(self, (1, 0))?;
        self.note(0x4c47_0185, status.0);
        if status == NvStatus::OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline(never)]
    fn bootstrap_sec2(&mut self, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        // _nv016743rm uses function 2 with reset set after registering the
        // signed WPR. The ACR owner resets SEC2 during rollback.
        let mut request = pmu_fbq::bootstrap_request(pmu_fbq::FALCON_SEC2, true);
        let status = transport.execute(self, &mut request)?;
        self.note(0x4c47_0186, status.0);
        if status != NvStatus::OK {
            return Err(status);
        }
        let cpuctl = self.register(SEC2 + 0x100)?;
        let sctl = self.register(SEC2 + 0x240)?;
        self.note(0x4c47_0187, cpuctl);
        self.note(0x4c47_0188, sctl);
        if sctl & 3 != 1 {
            return Err(INVALID_STATE);
        }
        Ok(())
    }

    #[inline(never)]
    fn wait_for_ltc_slices(&mut self) -> Result<(), NvStatus> {
        use nv_rs_core::gpu::pmu_level::{
            LTC_BASE, LTC_BROADCAST, LTC_COMMAND, LTC_COUNT, LTC_OBJECTS, LTC_SLICES,
            LTC_SLICE_STATUS, LTC_SLICE_STRIDE, LTC_STRIDE,
        };
        use super::{read_pri_status, wait_register};

        let guard = &mut *self.aperture.guard;
        let count = read_pri_status(guard, LTC_COUNT).map_err(|_| IO_ERROR)? & 0x1f;
        if count == 0 || count > LTC_OBJECTS {
            return Err(INVALID_STATE);
        }
        const CLEAN: u32 = 1;
        guard.write(LTC_BROADCAST + LTC_COMMAND, CLEAN).map_err(|_| IO_ERROR)?;
        for ltc in 0..count {
            let base = LTC_BASE + ltc * LTC_STRIDE;
            let slices = read_pri_status(guard, base + LTC_SLICES).map_err(|_| IO_ERROR)? >> 28;
            for slice in 0..slices {
                wait_register(guard, base + LTC_SLICE_STATUS + slice * LTC_SLICE_STRIDE,
                    |value| value & CLEAN == 0)
                    .map_err(|error| if error == -110 { pmu_ls_start::TIMEOUT } else { IO_ERROR })?;
            }
        }
        Ok(())
    }

    #[inline(never)]
    fn detach(&mut self, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        // The session owns the framebuffer range. Leave
        // the firmware transport available until it acknowledges detach.
        self.flush_instance()?;
        // GP107 selects gp102_ltc, which uses gf100_ltc_flush in Nouveau.
        self.write_register(LTC_FLUSH, 1)?;
        super::wait_register(self.aperture.guard, LTC_FLUSH, |value| value & 3 == 0).map_err(
            |error| {
                if error == -110 {
                    pmu_ls_start::TIMEOUT
                } else {
                    IO_ERROR
                }
            },
        )?;
        self.wait_for_ltc_slices()?;
        if !pmu_unload::detach(self, transport)? {
            return Err(INVALID_STATE);
        }
        self.note(0x4c47_0182, 1);
        self.write_register(pmu_ls_start::IRQMCLR, pmu_unload::MESSAGE_INTERRUPT)?;
        // The firmware can still be retiring its last access after sending
        // the detach event. Keep its mapping until both checks settle.
        for (register, mask) in [
            (pmu_irq_service::IRQMASK, pmu_unload::MESSAGE_INTERRUPT),
            (pmu_ls_start::IDLESTATE, 0xffff),
        ] {
            super::wait_register(self.aperture.guard, register, |value| value & mask == 0)
                .map_err(|error| {
                    if error == -110 {
                        pmu_ls_start::TIMEOUT
                    } else {
                        IO_ERROR
                    }
                })?;
        }
        let status = pmu_ls_start::unbind(
            self,
            &pmu_ls_start::UnbindInputs {
                gpu_917: false,
                gpu_918: 0,
                gpu_926: false,
                falcon_3af: false,
                mode: 1,
            },
        )?;
        if status != NvStatus::OK {
            return Err(status);
        }
        if self.register(pmu_ls_start::REG_10A050)? != 0 {
            return Err(INVALID_STATE);
        }
        self.note(0x4c47_0183, 1);
        Ok(())
    }

    fn stop_partial_start(&mut self) -> Result<(), NvStatus> {
        // The session owns the Falcon. Mask host delivery and reset while
        // every address the Falcon could reach remains reserved.
        let masked = self.write_register(pmu_ls_start::IRQMCLR, pmu_ls_start::IRQMCLR_ALL);
        let reset = reset_falcon(self.aperture.guard, PMU).map_err(|error| {
            if error == -110 {
                pmu_ls_start::TIMEOUT
            } else {
                IO_ERROR
            }
        });
        masked.and(reset)?;
        self.write_register(pmu_ls_start::IRQMCLR, pmu_ls_start::IRQMCLR_ALL)?;
        let irq_mask = super::read_pri_status(self.aperture.guard, pmu_irq_service::IRQMASK)
            .map_err(|_| IO_ERROR)?;
        let idle = super::read_pri_status(self.aperture.guard, pmu_ls_start::IDLESTATE)
            .map_err(|_| IO_ERROR)?;
        if irq_mask & pmu_ls_start::IRQMCLR_ALL != 0 || idle & 0xffff != 0 {
            return Err(INVALID_STATE);
        }
        Ok(())
    }

    fn flush_instance(&mut self) -> Result<(), NvStatus> {
        // Drain CPU writes through PRAMIN before asking the GPU to flush its
        // bus. NVIDIA's _nv052304rm also flushes the GPU bus before binding the
        // PMU instance, so the Falcon sees the published framebuffer words.
        fence(Ordering::SeqCst);
        self.aperture
            .read(self.framebuffer.instance + 0x200)
            .map_err(|_| IO_ERROR)?;
        self.write_register(BUS_FLUSH, 1)?;
        super::wait_register(self.aperture.guard, BUS_FLUSH, |value| value & 3 == 0).map_err(
            |error| {
                if error == -110 {
                    pmu_ls_start::TIMEOUT
                } else {
                    IO_ERROR
                }
            },
        )?;
        Ok(())
    }
}

impl nv_rs_core::gpu::registers::RegisterIo for PmuIo<'_, '_> {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.register(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.write_register(offset, value)
    }
}

impl gr_level::FuseDiagnostics for PmuIo<'_, '_> {
    fn jtag_asserted(&mut self) -> Result<(), NvStatus> {
        self.note(0x4c47_00d9, 1);
        Ok(())
    }
}

impl pmu_ls_start::Io for PmuIo<'_, '_> {
    type Timeout = u64;

    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.register(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.write_register(offset, value)
    }

    fn timeout_start(&mut self) -> Result<Self::Timeout, NvStatus> {
        self.now()
    }

    fn timeout_check(&mut self, started: &mut u64, _line: u32) -> Result<NvStatus, NvStatus> {
        self.timeout(*started)
    }

    fn gpu_section(&mut self, _begin: bool) -> Result<(), NvStatus> {
        // The caller holds the register lease throughout the operation.
        Ok(())
    }

    fn feature_state(&mut self, feature: u32, engine: u32) -> Result<u32, NvStatus> {
        if engine != pmu_ls_start::PMU_ENGINE {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        // NVIDIA's GP107 driver reapplies the enabled profiles on each reset and after
        // start. The session has no persistent RM policy object.
        if matches!(
            feature,
            pmu_ls_start::FEATURE_FIRST | pmu_ls_start::FEATURE_SECOND
        ) {
            Ok(0)
        } else {
            Err(NvStatus::NOT_SUPPORTED)
        }
    }

    fn record_feature(&mut self, feature: u32, engine: u32, enabled: bool) -> Result<(), NvStatus> {
        if engine == pmu_ls_start::PMU_ENGINE
            && matches!(
                feature,
                pmu_ls_start::FEATURE_FIRST | pmu_ls_start::FEATURE_SECOND
            )
            && enabled
        {
            Ok(())
        } else {
            Err(NvStatus::NOT_SUPPORTED)
        }
    }

    fn vbios_slot_238(&mut self, _argument: u32) -> Result<u32, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }

    fn gcx_slot_30(&mut self) -> Result<NvStatus, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }

    fn page_size(&mut self, memory: pmu_ls_start::Memory) -> Result<NvStatus, NvStatus> {
        Ok(if memory == pmu_ls_start::Memory::Surface {
            NvStatus::OK
        } else {
            NvStatus::NOT_SUPPORTED
        })
    }

    fn address_space_map(
        &mut self,
        memory: pmu_ls_start::Memory,
    ) -> Result<Result<u64, NvStatus>, NvStatus> {
        if memory != pmu_ls_start::Memory::Surface {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        write_image(
            self.aperture,
            self.framebuffer.instance + PAGE,
            self.tables
                .get(PAGE as usize..(2 * PAGE) as usize)
                .ok_or(INVALID_STATE)?,
        )
        .map_err(|_| IO_ERROR)?;
        Ok(Ok(gp107_pmu_init::SURFACE_VA))
    }

    fn instance_block_init(&mut self) -> Result<NvStatus, NvStatus> {
        write_image(
            self.aperture,
            self.framebuffer.instance,
            self.tables.get(..PAGE as usize).ok_or(INVALID_STATE)?,
        )
        .map_err(|_| IO_ERROR)?;
        Ok(NvStatus::OK)
    }

    fn bus_flush(&mut self) -> Result<(), NvStatus> {
        self.flush_instance()
    }

    fn surface_store_address(&mut self, address: u64) -> Result<bool, NvStatus> {
        if address != self.framebuffer.surface {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        write_image(
            self.aperture,
            self.framebuffer.instance + 2 * PAGE,
            self.tables
                .get((2 * PAGE) as usize..)
                .filter(|bytes| !bytes.is_empty())
                .ok_or(INVALID_STATE)?,
        )
        .map_err(|_| IO_ERROR)?;
        // The Falcon was bound before these directories and PTEs were
        // installed. Flush the CPU writes and invalidate this GP100 PDB
        // before the PMU can fetch or DMA through the new mapping.
        self.flush_instance()?;
        super::invalidate_context_table(
            self.aperture.guard,
            self.framebuffer.instance + PAGE,
            false,
        )
        .map_err(|error| {
            if error == -110 {
                pmu_ls_start::TIMEOUT
            } else {
                IO_ERROR
            }
        })?;
        write_image(
            self.aperture,
            address + pmu_ls_start::SURFACE_ADDRESS_OFFSET,
            &address.to_le_bytes(),
        )
        .map_err(|_| IO_ERROR)?;
        self.flush_instance()?;
        Ok(true)
    }

    fn clock_frequency_khz(&mut self) -> Result<Result<u32, NvStatus>, NvStatus> {
        pmu_level::clock_domain_13_khz(self, false, false)
    }

    fn fuse_slot_150(&mut self) -> Result<(NvStatus, bool), NvStatus> {
        pmu_level::fuse_slot_150(self, false, false, true)
    }

    fn state_dump(&mut self) -> Result<(), NvStatus> {
        self.note(0x4c47_00da, 1);
        Ok(())
    }
}

impl pmu_fbq::Io for PmuIo<'_, '_> {
    type Timeout = u64;

    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.register(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.write_register(offset, value)
    }

    fn surface_read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), NvStatus> {
        if offset % 4 != 0
            || out.len() % 4 != 0
            || u64::from(offset) + out.len() as u64 > u64::from(gp107_pmu_init::SURFACE_BYTES)
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        super::read_snapshot(
            self.aperture,
            self.framebuffer.surface + u64::from(offset),
            out,
        )
        .map_err(|_| IO_ERROR)
    }

    fn surface_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NvStatus> {
        if offset % 4 != 0
            || bytes.len() % 4 != 0
            || u64::from(offset) + bytes.len() as u64 > u64::from(gp107_pmu_init::SURFACE_BYTES)
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        write_image(
            self.aperture,
            self.framebuffer.surface + u64::from(offset),
            bytes,
        )
        .map_err(|_| IO_ERROR)
    }

    fn surface_write_command(
        &mut self,
        offset: u32,
        header: &[u8; pmu_fbq::REQUEST_OFFSET as usize],
        request: &[u8],
    ) -> Result<(), NvStatus> {
        let length = header.len() + request.len();
        if length > pmu_fbq::COMMAND_ELEMENT as usize
            || request.len() % 4 != 0
            || u64::from(offset) + u64::from(pmu_fbq::COMMAND_ELEMENT)
                > u64::from(gp107_pmu_init::SURFACE_BYTES)
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        self.surface_write(offset, header)?;
        self.surface_write(offset + header.len() as u32, request)?;
        for remaining in (length as u32..pmu_fbq::COMMAND_ELEMENT).step_by(4) {
            let address = self.framebuffer.surface + u64::from(offset + remaining);
            self.aperture.write(address, 0).map_err(|_| IO_ERROR)?;
        }
        Ok(())
    }

    fn bus_flush(&mut self) -> Result<(), NvStatus> {
        self.flush_instance()
    }

    fn timeout_start(&mut self) -> Result<Self::Timeout, NvStatus> {
        self.now()
    }

    fn timeout_check(&mut self, started: &mut u64, line: u32) -> Result<NvStatus, NvStatus> {
        let status = self.timeout(*started)?;
        if line == pmu_fbq::REPLY_CHECK_LINE && status == NvStatus::OK {
            unsafe { nv_rs_os_schedule_tick() };
        }
        Ok(status)
    }

    fn interrupt_pass(&mut self) -> Result<bool, NvStatus> {
        // Poll the real Falcon interrupt under the exclusive register lease.
        // pmu_irq_service tests the local destination and mask before consuming it.
        Ok(self.register(pmu_irq_service::IRQSTAT)?
            & (pmu_irq_service::BIT_MESSAGE
                | pmu_irq_service::BIT_HALT
                | pmu_irq_service::BIT_EXTERNAL_ERROR)
            != 0)
    }

    fn init_done(&mut self) -> Result<(), NvStatus> {
        let magic = self
            .aperture
            .read(self.framebuffer.surface + BUILD_MAGIC_OFFSET)
            .map_err(|_| IO_ERROR)?;
        self.note(0x4c47_00db, magic);
        Ok(())
    }

    fn gpu_section(&mut self, _begin: bool) -> Result<(), NvStatus> {
        Ok(())
    }

    fn falcon_lookup(&mut self, _falcon: u32) -> Result<Option<bool>, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }

    fn event_time(&mut self) -> Result<u32, NvStatus> {
        Ok(self.clock.monotonic_ns() as u32)
    }

    fn event(
        &mut self,
        _handler: Option<&'static pmu_events::Handler>,
        message: &[u8; pmu_fbq::MESSAGE_ELEMENT as usize],
    ) -> Result<NvStatus, NvStatus> {
        // The transport handles the detach completion. The probe owns no
        // other PMU clients and records their events without acting on them.
        self.note(
            0x4c47_0184,
            u32::from(message[5]) << 8 | u32::from(message[6]),
        );
        Ok(NvStatus::OK)
    }

    fn state_dump(&mut self, _kind: u32) -> Result<(), NvStatus> {
        Err(IO_ERROR)
    }

    fn halted(&mut self) -> Result<(), NvStatus> {
        Err(INVALID_STATE)
    }
}
