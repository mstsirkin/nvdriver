//! GP107 PMU startup and shutdown on the authenticated firmware image.
//!
//! The caller owns the saved framebuffer range, the exclusive register lease,
//! and the ACR rollback. The transport lives until the caller closes it.

use core::{ffi::c_void, sync::atomic::{fence, Ordering}};
use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::{
    gp107_clock_control, gp107_clock_domains, gp107_clock_fll, gp107_clock_points,
    gp107_clock_programs, gp107_clock_pstate, gp107_clock_thermal, gp107_clock_transition, gp107_clock_vfe,
    gp107_clock_vin, gp107_pmu_init, gp107_voltage,
    gr_level, pmu_bar2, pmu_events, pmu_fbq, pmu_irq_service,
    pmu_level, pmu_ls_start, pmu_unload, pmu_volt,
};
use nv_rs_core::gpu::gp107_pmu_init::Framebuffer;
use nv_rs_core::{gpu::gp107_boost, rmapi::slab::Slab};
use crate::rmapi_node::KernelAlloc;
use nv_rs_core::gpu::gp107_clock_transition::{
    FllClocks, LogicRail, OperatingPoint, VoltageAction, GPC2CLK, SYS2CLK, XBAR2CLK,
};

use super::{instance_image, reset_falcon, write_image, Aperture, ImageBuffer, PAGE, PMU, SEC2,
    nv_rs_bringup_note, nv_rs_os_schedule_tick};
use crate::{clock::LinuxClock, gpu::LockedGpuRegisters};

const DEADLINE_NS: u64 = 2_000_000_000;
const INVALID_STATE: NvStatus = NvStatus(0x40);
const IO_ERROR: NvStatus = NvStatus(0xffff);
const BOOT_VECTOR: u32 = 0x5e00;
const OS_WORD: u32 = 0x0249_8436;
const BUILD_MAGIC_OFFSET: u64 = 0x1_0610;
const NOTE_INIT: u32 = 0x4c47_00d0;
const BUS_FLUSH: u32 = 0x7_0000;
const TRACE_INDEX: u32 = PMU + 0x148;
const TRACE_PC: u32 = PMU + 0x14c;
const CPU_HALTED: u32 = 0x10;
// Controller IDs 3 and 4 (GPC), 2 (XBAR), and 0 (SYS).
const FLL_BASES: [u32; 4] = [0x1e0200, 0x1e0600, 0x136400, 0x136e00];
const FLL_LOCK_ENABLED: u32 = 0x0001_0001;

/// Snapshot the voltage command and the clock controllers before loading the
/// optional firmware policy. Keep the raw requests for comparison even when a
/// controller has not been initialized by the PMU yet.
#[inline(never)]
fn read_clock_state(io: &mut ProbeIo<'_, '_>) -> Result<[u32; 10], NvStatus> {
    let mut state = [0; 10];
    state[0] = io.register(gp107_voltage::VID_PERIOD_REGISTER)?;
    state[1] = io.register(gp107_voltage::VID_DUTY_REGISTER)?;
    for (pair, base) in state[2..].chunks_exact_mut(2).zip(FLL_BASES) {
        pair[0] = io.register(base)? & FLL_LOCK_ENABLED;
        pair[1] = io.register(base + 0x58)?;
    }
    Ok(state)
}

#[inline(never)]
fn verify_clock_state(io: &mut ProbeIo<'_, '_>, state: &[u32; 10]) -> Result<(), NvStatus> {
    if io.register(gp107_voltage::VID_PERIOD_REGISTER)? != state[0]
        || io.register(gp107_voltage::VID_DUTY_REGISTER)? != state[1]
    {
        return Err(INVALID_STATE);
    }
    for (pair, base) in state[2..].chunks_exact(2).zip(FLL_BASES) {
        if io.register(base)? & FLL_LOCK_ENABLED != pair[0] || io.register(base + 0x58)? != pair[1] {
            return Err(INVALID_STATE);
        }
    }
    Ok(())
}

unsafe extern "C" {
    fn nv_rs_gp107_pmu_voltage_transition_probe() -> bool;
    fn nv_rs_gp107_pmu_clock_transition_probe() -> bool;
    fn nv_rs_gp107_pmu_runtime_clock_probe() -> bool;
    fn nv_rs_gp107_pmu_runtime_clock_control() -> bool;
}

pub(super) fn runtime_clock_probe_enabled() -> bool {
    unsafe { nv_rs_gp107_pmu_runtime_clock_probe() || nv_rs_gp107_pmu_runtime_clock_control() }
}

pub(super) fn automatic_runtime_boost() -> bool {
    unsafe { nv_rs_gp107_pmu_runtime_clock_control() && !nv_rs_gp107_pmu_runtime_clock_probe() }
}

const GATING_REGISTERS: [u32; 4] = [
    pmu_ls_start::GATING_FIRST[0].0,
    pmu_ls_start::GATING_FIRST[1].0,
    pmu_ls_start::GATING_FIRST[2].0,
    pmu_ls_start::GATING_SECOND.0,
];

const BOOT_REGISTERS: [(u32, u32); 15] = [
    (0x4c47_0110, pmu_ls_start::CPUCTL),
    (0x4c47_0111, pmu_ls_start::CPUCTL_ALIAS),
    (0x4c47_0112, pmu_irq_service::IRQSTAT),
    (0x4c47_0113, pmu_ls_start::MAILBOX0),
    (0x4c47_0114, PMU + 0x044),
    (0x4c47_0115, pmu_irq_service::EXTERNAL_ERROR),
    (0x4c47_0116, pmu_ls_start::DMACTL),
    (0x4c47_0117, PMU + 0x240),
    (0x4c47_0118, pmu_ls_start::BOOTVEC),
    (0x4c47_0119, pmu_ls_start::OS),
    (0x4c47_011a, GATING_REGISTERS[0]),
    (0x4c47_011b, GATING_REGISTERS[1]),
    (0x4c47_011c, GATING_REGISTERS[2]),
    (0x4c47_011d, GATING_REGISTERS[3]),
    (0x4c47_011e, PMU + 0xe24),
];

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum ProbeError {
    Init(i32),
    Stop(i32),
}

fn errno(status: NvStatus) -> i32 {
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
) -> Result<ImageBuffer, ProbeError> {
    if Framebuffer::place(framebuffer.instance, framebuffer.end) != Ok(framebuffer) {
        return Err(ProbeError::Init(-22));
    }

    let mut tables = ImageBuffer::allocate(gp107_pmu_init::INSTANCE_BYTES as usize)
        .map_err(ProbeError::Init)?;
    instance_image(
        framebuffer.instance,
        framebuffer.surface,
        gp107_pmu_init::SURFACE_VA,
        gp107_pmu_init::SURFACE_BYTES as usize,
        0,
        tables.bytes_mut(),
    )
    .map_err(ProbeError::Init)?;
    // NVIDIA's _nv052304rm programs an inclusive 0x23ff_ffff limit on GP107
    // for the PMU instance. The shared image builder uses the GR VA limit.
    tables.bytes_mut()[0x208..0x210].copy_from_slice(&pmu_bar2::VA_LIMIT.to_le_bytes());

    // Remove any previous framebuffer contents, including the INIT slot, before
    // a Falcon can use this instance. The caller already saved these pages.
    for address in (framebuffer.instance..framebuffer.end).step_by(4) {
        aperture.write(address, 0).map_err(ProbeError::Init)?;
    }
    for (register, value) in GATING_REGISTERS.into_iter().zip(saved_gating) {
        *value = aperture.guard.read(register).map_err(ProbeError::Init)?;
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

pub(super) fn verify(
    aperture: &mut Aperture<'_>,
    framebuffer: Framebuffer,
    has_complete_wpr: bool,
    board: Option<&BoardGroups>,
) -> Result<(), ProbeError> {
    let mut saved_gating = [0; GATING_REGISTERS.len()];
    let tables = prepare(aperture, framebuffer, &mut saved_gating)?;
    let mut io = ProbeIo {
        aperture, framebuffer, tables: tables.bytes(), saved_gating, clock: LinuxClock, boot_arg: None,
    };
    let result = gp107_pmu_init::verify(
        &mut io, &inputs(framebuffer), || unsafe { nv_rs_os_schedule_tick() },
        |io, transport| {
            if let Some(groups) = board {
                groups.load(io, transport)?;
            }
            io.register_acr_region(transport)?;
            if has_complete_wpr {
                io.bootstrap_sec2(transport)?;
            }
            Ok(())
        },
        ProbeIo::stop,
    );
    match &result {
        Ok(receipt) => {
            note_receipt(&io, receipt);
            Ok(())
        }
        Err(gp107_pmu_init::Error::Init(status)) => {
            io.note(0x4c47_00d2, status.0);
            Err(ProbeError::Init(errno(*status)))
        }
        Err(gp107_pmu_init::Error::Stop { status, init_error }) => {
            io.note(0x4c47_00d3, status.0);
            if let Some(status) = init_error {
                io.note(0x4c47_00d2, status.0);
            }
            Err(ProbeError::Stop(errno(*status)))
        }
    }
}

pub(super) fn read_vin_fuses(guard: &mut LockedGpuRegisters) -> Result<gp107_clock_vin::Fuses, i32> {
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
    clock: Option<ClockBoard>,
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

pub(super) struct RuntimeClock<'a> {
    storage: ImageBuffer,
    board: core::marker::PhantomData<&'a [u8]>,
}

struct RuntimeClockData<'a> {
    on_demand: bool,
    hardware: ClockHardware<'a>,
    boost: gp107_boost::State,
    owners: Slab<BoostOwner, 0, KernelAlloc>,
}

struct BoostOwner {
    client: u32,
    handle: u32,
    state: gp107_boost::Owner,
}

struct ClockHardware<'a> {
    fll: &'a [u8],
    vid: gp107_voltage::ThermalVid,
    baseline: OperatingPoint,
    peak: OperatingPoint,
    highest_target: u32,
    voltage_changed: bool,
    clock_changed: bool,
    raised: bool,
    packet: ImageBuffer,
}

struct ClockGroup {
    class: u8,
    offset: u32,
    bytes: usize,
    scratch: usize,
}

const CLOCK_GROUPS: [ClockGroup; 6] = [
    ClockGroup { class: 1, offset: 0x079d30, bytes: gp107_clock_domains::GROUP_BYTES, scratch: 0x190 },
    ClockGroup { class: 2, offset: 0x07f3f0, bytes: gp107_clock_programs::GROUP_BYTES, scratch: 0xb0 },
    ClockGroup { class: 3, offset: 0x079500, bytes: gp107_clock_vin::GROUP_BYTES, scratch: 0x40 },
    ClockGroup { class: 4, offset: 0x07ebc0, bytes: gp107_clock_fll::GROUP_BYTES, scratch: 0x40 },
    ClockGroup { class: 5, offset: 0x08a370, bytes: gp107_clock_points::GROUP_BYTES, scratch: 0x110 },
    ClockGroup { class: 6, offset: 0x07cfa0, bytes: gp107_clock_control::GROUP_BYTES, scratch: 0xe0 },
];

const VFE_GROUPS: [ClockGroup; 2] = [
    ClockGroup { class: 0x19, offset: 0x1a23b0, bytes: gp107_clock_vfe::VARIABLE_GROUP_BYTES, scratch: 0x1e0 },
    ClockGroup { class: 0x1a, offset: 0x15a2a0, bytes: gp107_clock_vfe::EQUATION_GROUP_BYTES, scratch: 0x110 },
];

const THERMAL_GROUPS: [ClockGroup; 2] = [
    ClockGroup { class: 0x22, offset: 0x03c4b0, bytes: gp107_clock_thermal::DEVICE_GROUP_BYTES, scratch: 0x20 },
    ClockGroup { class: 0x23, offset: 0x0394b0, bytes: gp107_clock_thermal::CHANNEL_GROUP_BYTES, scratch: 0x30 },
];

impl BoardGroups {
    /// Read the board's own legacy image from ACPI before locking its BAR.
    #[inline(never)]
    pub(super) unsafe fn from_acpi(
        pci: *mut c_void, fuses: Option<&gp107_clock_vin::Fuses>,
    ) -> Result<Self, i32> {
        unsafe {
            let mut header = ImageBuffer::allocate(PAGE as usize)?;
            Self::read_rom(pci, 0, header.bytes_mut())?;
            let header = header.bytes();
            if header[..2] != [0x55, 0xaa] {
                return Err(-22);
            }
            let offset = usize::from(u16::from_le_bytes([header[0x18], header[0x19]]));
            let pcir = header.get(offset..offset + 0x18).ok_or(-22)?;
            // This probe has been verified on the GP107GLM Quadro P2000 Mobile.
            if pcir[..8] != *b"PCIR\xde\x10\xba\x1c" || pcir[0x14] != 0 {
                return Err(-95);
            }
            let size = usize::from(u16::from_le_bytes([pcir[0x10], pcir[0x11]])) * 512;
            if !(PAGE as usize..=nv_rs_core::gpu::rom_acpi::CAPACITY).contains(&size) {
                return Err(-22);
            }
            let mut image = ImageBuffer::allocate(size)?;
            for (index, page) in image.bytes_mut().chunks_mut(PAGE as usize).enumerate() {
                Self::read_rom(pci, index as u32 * PAGE as u32, page)?;
            }
            let mut voltage = ImageBuffer::allocate(gp107_voltage::GROUP_BYTES)?;
            gp107_voltage::serialize_groups(image.bytes(), voltage.bytes_mut()).map_err(errno)?;
            let clock = if let Some(fuses) = fuses {
                Some(ClockBoard { groups: Self::make_clock_groups(image.bytes(), fuses)?, rom: image })
            } else {
                None
            };
            Ok(Self { voltage, clock })
        }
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
        Self::make_vfe_groups(rom, vfe)?;
        Self::make_thermal_groups(rom, thermal)?;
        for group in &CLOCK_GROUPS {
            let (payload, tail) = rest.split_at_mut(group.bytes);
            rest = tail;
            match group.class {
                1 => domains.serialize_group(payload),
                2 => programs.serialize_group(&domains, gp107_clock_fll::LUT_POINTS, payload),
                3 => gp107_clock_vin::serialize_group(rom, fuses, payload),
                4 => gp107_clock_fll::serialize_group(rom, &domains, payload),
                5 => gp107_clock_points::serialize_group(&programs, &domains, payload),
                6 => gp107_clock_control::serialize_group(rom, &domains, payload),
                _ => Err(INVALID_STATE),
            }.map_err(errno)?;
        }
        Ok(groups)
    }

    #[inline(never)]
    fn make_vfe_groups(rom: &[u8], groups: &mut [u8]) -> Result<(), i32> {
        let vfe = gp107_clock_vfe::ClockVfe::from_rom(rom).map_err(errno)?;
        let (variables, equations) = groups.split_at_mut(gp107_clock_vfe::VARIABLE_GROUP_BYTES);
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
                    pci: *mut c_void, offset: u32, bytes: u32, destination: *mut c_void, status: *mut u32,
                ) -> i32;
            }
            let mut result = IO_ERROR.0;
            let error = nv_rs_rom_acpi_read(
                pci, offset, bytes.len() as u32, bytes.as_mut_ptr().cast(), &mut result,
            );
            if error != 0 {
                return Err(error);
            }
            if result == NvStatus::OK.0 { Ok(()) } else { Err(errno(NvStatus(result))) }
        }
    }

    #[inline(never)]
    fn load(&self, io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        let vin = unsafe { nv_rs_gp107_pmu_clock_transition_probe() };
        if let Some(tables) = self.load_tables(io, transport, vin)? {
            self.verify_clock_curve(io, transport, &tables)?;
        }
        Ok(())
    }

    #[inline(never)]
    fn load_tables(
        &self, io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport, vin: bool,
    ) -> Result<Option<ClockTables<'_>>, NvStatus> {
        let Some(clock) = &self.clock else {
            self.load_voltage(io, transport)?;
            return Ok(None);
        };
        let mut rest = clock.groups.bytes();
        for (index, group) in VFE_GROUPS.iter().enumerate() {
            let (payload, tail) = rest.split_at(group.bytes);
            rest = tail;
            Self::upload_group(io, transport, 0x13, group.class, group.offset,
                group.scratch, payload, 0x4c47_0197 + index as u32)?;
        }
        self.load_voltage(io, transport)?;
        for (index, group) in THERMAL_GROUPS.iter().enumerate() {
            let (payload, tail) = rest.split_at(group.bytes);
            rest = tail;
            Self::upload_group(io, transport, 0x14, group.class, group.offset,
                group.scratch, payload, 0x4c47_019f + index as u32)?;
        }
        let mut fll = None;
        let mut vf_points = None;
        for group in &CLOCK_GROUPS {
            let (payload, tail) = rest.split_at(group.bytes);
            rest = tail;
            Self::upload_group(io, transport, 0x0d, group.class, group.offset,
                group.scratch, payload, 0x4c47_0190 + u32::from(group.class))?;
            if group.class == 5 && vin {
                Self::load_vin(io, transport)?;
            }
            match group.class {
                4 => fll = Some(payload),
                5 => vf_points = Some(payload),
                _ => {}
            }
        }
        Ok(Some(ClockTables {
            fll: fll.ok_or(INVALID_STATE)?,
            points: vf_points.ok_or(INVALID_STATE)?,
            rom: clock.rom.bytes(),
        }))
    }

    #[inline(never)]
    fn verify_clock_curve(
        &self, io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport, tables: &ClockTables<'_>,
    ) -> Result<(), NvStatus> {
        let mut status = ImageBuffer::allocate(gp107_clock_points::STATUS_BYTES)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        gp107_clock_points::serialize_status(tables.points, status.bytes_mut())?;
        Self::set_vfe_active(io, transport, true)?;
        let evaluated = Self::read_clock_curve(io, transport, status.bytes_mut())
            .and_then(|()| Self::note_operating_point(io, tables.rom, tables.fll, status.bytes()))
            .and_then(|point| {
                let clock_transition = unsafe { nv_rs_gp107_pmu_clock_transition_probe() };
                if clock_transition || unsafe { nv_rs_gp107_pmu_voltage_transition_probe() } {
                    self.verify_transition(io, transport, point,
                        clock_transition.then_some(tables.fll))?;
                }
                Ok(())
            });
        let disabled = Self::set_vfe_active(io, transport, false);
        evaluated.and(disabled)
    }

    #[inline(never)]
    fn note_operating_point(
        io: &ProbeIo<'_, '_>, rom: &[u8], fll: &[u8], status: &[u8],
    ) -> Result<OperatingPoint, NvStatus> {
        let point = gp107_clock_transition::boost_operating_point(rom, fll, status)?;
        io.note(0x4c47_01a1, point.clocks.gpc_khz);
        io.note(0x4c47_01a2, point.clocks.xbar_khz);
        io.note(0x4c47_01a3, point.clocks.sys_khz);
        io.note(0x4c47_01a4, point.rail.target_uv);
        io.note(0x4c47_01a5, point.rail.minimum_uv);
        Ok(point)
    }

    #[inline(never)]
    fn verify_transition(
        &self, io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport,
        point: OperatingPoint, clock_fll: Option<&[u8]>,
    ) -> Result<(), NvStatus> {
        let target = point.rail;
        let vid = gp107_voltage::ThermalVid::from_groups(self.voltage.bytes())?;
        let (initial_duty, initial_uv) = Self::read_vid(io, &vid)?;
        if initial_uv != Self::read_logic_voltage(io, transport)?
            || initial_uv < target.minimum_uv || initial_uv >= target.target_uv
        {
            return Err(INVALID_STATE);
        }
        let mut packet = ImageBuffer::allocate(gp107_clock_transition::REQUEST_BYTES)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
            packet.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
        let initial = clock_fll.map(|fll| Self::read_fll_requests(io, fll)).transpose()?;
        if initial.is_some_and(|clocks| {
            clocks.gpc_khz >= point.clocks.gpc_khz || clocks.xbar_khz > point.clocks.xbar_khz
                || clocks.sys_khz > point.clocks.sys_khz
        }) {
            return Err(INVALID_STATE);
        }
        io.note(0x4c47_01a6, initial_duty);
        let raised = Self::set_verified_voltage(io, transport, &vid, target, packet)
            .map(|duty| io.note(0x4c47_01a7, duty));
        let restore = LogicRail { target_uv: initial_uv, minimum_uv: initial_uv };
        let moved = match (raised, initial, clock_fll) {
            (Ok(()), Some(initial), Some(fll)) => {
                // Keep the higher duty until every original FLL request has
                // been restored, including after a partially applied request.
                Self::exercise_fll_requests(io, transport, fll, point,
                    initial, restore, packet)?
            }
            (result, _, _) => result,
        };
        let restored = Self::set_verified_voltage(io, transport, &vid, restore, packet)
            .map(|duty| io.note(0x4c47_01a8, duty));
        moved.and(restored)
    }

    fn load_vin(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport,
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
        if status == NvStatus::OK { Ok(()) } else { Err(status) }
    }

    #[inline(never)]
    fn exercise_fll_requests(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport,
        fll: &[u8], point: OperatingPoint, initial: FllClocks, rail: LogicRail,
        packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES],
    ) -> Result<Result<(), NvStatus>, NvStatus> {
        let before = Self::sample_gpc_clock(io, transport);
        io.note(0x4c47_01b1, before.as_ref().err().map_or(0, |status| status.0));
        io.note(0x4c47_01af, before.unwrap_or(0));
        io.note(0x4c47_01aa, 1);
        let raised = Self::set_fll_requests(io, transport, fll, point, true, packet);
        if raised.is_ok() {
            io.note(0x4c47_01ab, point.clocks.gpc_khz);
            io.note(0x4c47_01ac, point.clocks.xbar_khz);
            io.note(0x4c47_01ad, point.clocks.sys_khz);
            let during = Self::sample_gpc_clock(io, transport);
            io.note(0x4c47_01b2, during.as_ref().err().map_or(0, |status| status.0));
            io.note(0x4c47_01b0, during.unwrap_or(0));
        }
        Self::set_fll_requests(io, transport, fll, OperatingPoint { clocks: initial, rail },
            false, packet)?;
        io.note(0x4c47_01ae, 1);
        Ok(raised)
    }

    #[inline(never)]
    fn sample_gpc_clock(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport,
    ) -> Result<u32, NvStatus> {
        let mut packet = ImageBuffer::allocate(0x108).map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        let (start, cycles) = Self::gpc_clock_snapshot(io, transport, packet.bytes_mut())?;
        let started = io.clock.monotonic_ns();
        while io.clock.monotonic_ns().wrapping_sub(started) < 10_000_000 {
            unsafe { nv_rs_os_schedule_tick() };
        }
        let (end, new_cycles) = Self::gpc_clock_snapshot(io, transport, packet.bytes_mut())?;
        // _nv020607rm derives kHz from two PMU cycle and timestamp samples.
        let delta_cycles = new_cycles.checked_sub(cycles).filter(|value| *value != 0)
            .ok_or(INVALID_STATE)?;
        let elapsed = end.checked_sub(start).ok_or(INVALID_STATE)?;
        let khz = delta_cycles.checked_mul(1_000_000).and_then(|value| value.checked_div(elapsed))
            .ok_or(INVALID_STATE)?;
        u32::try_from(khz).map_err(|_| INVALID_STATE)
    }

    #[inline(never)]
    fn gpc_clock_snapshot(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport, packet: &mut [u8],
    ) -> Result<(u64, u64), NvStatus> {
        let zero = core::hint::black_box(0);
        for byte in packet.iter_mut() {
            *byte = core::hint::black_box(zero);
        }
        packet[1] = 0x0d;
        packet[2] = 2;
        packet[0x11] = 0x10; // GPC2CLK mask, 0x1000.
        packet[0x14] = 1;
        packet[0x18] = u8::MAX; // The global GPC clock counter.
        let status = transport.execute(io, packet)?;
        if status != NvStatus::OK {
            return Err(status);
        }
        let timestamp = u64::from_le_bytes(packet[0x1c..0x24].try_into().map_err(|_| INVALID_STATE)?);
        let cycles = u64::from_le_bytes(packet[0x24..0x2c].try_into().map_err(|_| INVALID_STATE)?);
        Ok((timestamp, cycles))
    }

    #[inline(never)]
    fn set_fll_requests(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport,
        fll: &[u8], point: OperatingPoint, ascending: bool,
        packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES],
    ) -> Result<(), NvStatus> {
        point.clocks.clock_request(point.rail, ascending, packet)?;
        let status = transport.execute(io, packet)?;
        if status != NvStatus::OK {
            return Err(status);
        }
        let start = io.clock.monotonic_ns();
        loop {
            if Self::read_fll_requests(io, fll) == Ok(point.clocks) {
                return Ok(());
            }
            if io.clock.monotonic_ns().wrapping_sub(start) >= DEADLINE_NS {
                return Err(pmu_ls_start::TIMEOUT);
            }
            unsafe { nv_rs_os_schedule_tick() };
        }
    }

    #[inline(never)]
    fn read_fll_requests(io: &mut ProbeIo<'_, '_>, fll: &[u8]) -> Result<FllClocks, NvStatus> {
        // Controller IDs 3, 4, 2 and 0 in the signed GP107 firmware's
        // register table. Match the class-04 descriptors before sampling.
        let read = |io: &mut ProbeIo<'_, '_>, domain, id, base| {
            let scale = gp107_clock_fll::frequency_scale(fll, domain, Some(id))?;
            let control = io.register(base)?;
            let request = io.register(base + 0x58)?;
            let coefficient = ((request >> 4) & 0x1ff) as u16;
            if control & FLL_LOCK_ENABLED != FLL_LOCK_ENABLED || coefficient == 0
                || !matches!((request >> 2) & 3, 1 | 3)
            {
                return Err(INVALID_STATE);
            }
            scale.coefficient_mhz(coefficient).checked_mul(1000).ok_or(INVALID_STATE)
        };
        let gpc_khz = read(io, GPC2CLK, 3, FLL_BASES[0])?;
        if gpc_khz != read(io, GPC2CLK, 4, FLL_BASES[1])? {
            return Err(INVALID_STATE);
        }
        Ok(FllClocks {
            gpc_khz,
            xbar_khz: read(io, XBAR2CLK, 2, FLL_BASES[2])?,
            sys_khz: read(io, SYS2CLK, 0, FLL_BASES[3])?,
        })
    }

    #[inline(never)]
    fn set_verified_voltage(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport, vid: &gp107_voltage::ThermalVid,
        rail: LogicRail, packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES],
    ) -> Result<u32, NvStatus> {
        let duty = vid.expected_duty(rail.target_uv)?;
        Self::set_logic_voltage(io, transport, rail, packet)?;
        Self::wait_for_vid(io, vid, duty, rail.target_uv)?;
        if Self::read_logic_voltage(io, transport)? != rail.target_uv {
            return Err(INVALID_STATE);
        }
        Ok(duty)
    }

    #[inline(never)]
    fn set_logic_voltage(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport, rail: LogicRail,
        packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES],
    ) -> Result<(), NvStatus> {
        for action in [VoltageAction::Validate, VoltageAction::Set] {
            rail.voltage_request(action, packet)?;
            let status = transport.execute(io, packet)?;
            if status != NvStatus::OK {
                return Err(status);
            }
        }
        Ok(())
    }

    fn read_logic_voltage(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport,
    ) -> Result<u32, NvStatus> {
        let mut request = pmu_volt::build_volt_rail_get_voltage_rpc(0);
        let status = transport.execute(io, &mut request)?;
        if status != NvStatus::OK {
            return Err(status);
        }
        Ok(pmu_volt::parse_volt_rail_get_voltage_reply(&request))
    }

    fn read_vid(
        io: &mut ProbeIo<'_, '_>, vid: &gp107_voltage::ThermalVid,
    ) -> Result<(u32, u32), NvStatus> {
        let period = io.register(gp107_voltage::VID_PERIOD_REGISTER)?;
        let duty = io.register(gp107_voltage::VID_DUTY_REGISTER)?;
        vid.readback(period, duty)
    }

    fn wait_for_vid(
        io: &mut ProbeIo<'_, '_>, vid: &gp107_voltage::ThermalVid, duty: u32, uv: u32,
    ) -> Result<(), NvStatus> {
        let start = io.clock.monotonic_ns();
        loop {
            if Self::read_vid(io, vid) == Ok((duty, uv)) {
                return Ok(());
            }
            if io.clock.monotonic_ns().wrapping_sub(start) >= DEADLINE_NS {
                return Err(pmu_ls_start::TIMEOUT);
            }
            unsafe { nv_rs_os_schedule_tick() };
        }
    }

    fn set_vfe_active(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport, enabled: bool,
    ) -> Result<(), NvStatus> {
        // _nv050799rm uses the legacy PERF VFE load RPC. The Falcon runs
        // 0x26e39 synchronously on enable to refresh the initial VF curve.
        let mut request = [0u8; 0x14];
        request[1] = 0x13;
        request[2] = 2;
        request[0x10] = u8::from(enabled);
        let status = transport.execute(io, &mut request)?;
        io.note(if enabled { 0x4c47_0199 } else { 0x4c47_019c }, status.0);
        if status == NvStatus::OK { Ok(()) } else { Err(status) }
    }

    #[inline(never)]
    fn read_clock_curve(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport, surface: &mut [u8],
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
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport, unit: u8, class: u8,
        offset: u32, scratch: usize, group: &[u8], note: u32,
    ) -> Result<(), NvStatus> {
        use pmu_fbq::{Io, Queue};
        io.surface_write(offset, group)?;
        // All Pascal board-object units use the _nv012207rm envelope.
        let mut request = pmu_volt::build_volt_boardobjgrp_set_rpc(class);
        request[1] = unit;
        let status = transport.execute_with_scratch(io, Queue::Low, &mut request, scratch)?;
        io.note(note, status.0);
        if status == NvStatus::OK { Ok(()) } else { Err(status) }
    }

    #[inline(never)]
    fn load_voltage(&self, io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        let mut bytes = self.voltage.bytes();
        // GP107's _nv060941rm, _nv060968rm and _nv060945rm submit these
        // three group commands and their scratch sizes before VOLT_LOAD.
        for (index, (class, offset, size, scratch)) in [
            (0x13, 0x1e4b50, gp107_voltage::DEVICE_GROUP_BYTES, 0x40),
            (0x12, 0x1e5770, gp107_voltage::RAIL_GROUP_BYTES, 0x50),
            (0x14, 0x1e5360, gp107_voltage::POLICY_GROUP_BYTES, 0x20),
        ].into_iter().enumerate() {
            let (group, rest) = bytes.split_at(size);
            bytes = rest;
            Self::upload_group(io, transport, 0x0e, class, offset, scratch, group, 0x4c47_018b + index as u32)?;
        }
        let mut load = pmu_volt::build_volt_load_rpc();
        let status = transport.execute(io, &mut load)?;
        io.note(0x4c47_018e, status.0);
        if status != NvStatus::OK {
            return Err(status);
        }
        let read = Self::read_logic_voltage(io, transport);
        io.note(0x4c47_018f, read.as_ref().err().map_or(0, |status| status.0));
        let uv = read?;
        io.note(0x4c47_0190, uv);
        if uv == 0 { Err(INVALID_STATE) } else { Ok(()) }
    }
}

fn note_receipt(io: &ProbeIo<'_, '_>, receipt: &gp107_pmu_init::Receipt) {
    io.note(0x4c47_00d1, u32::from(receipt.falcon_value));
    for (index, word) in receipt.arguments.chunks_exact(4).enumerate() {
        io.note(0x4c47_00e0 + index as u32, super::get_word(word));
    }
    for (index, word) in receipt.build.iter().flat_map(|field| field.chunks_exact(4)).enumerate() {
        io.note(0x4c47_00f0 + index as u32, super::get_word(word));
    }
    io.note(NOTE_INIT, 1);
}

pub(super) struct Session {
    framebuffer: Framebuffer,
    transport: pmu_fbq::Transport,
    gating: [u32; GATING_REGISTERS.len()],
}

impl Session {
    pub(super) fn new(framebuffer: Framebuffer) -> Self {
        Self {
            framebuffer,
            transport: pmu_fbq::Transport::for_gp107(),
            gating: [0; GATING_REGISTERS.len()],
        }
    }

    #[inline(never)]
    pub(super) fn start(&mut self, aperture: &mut Aperture<'_>) -> Result<(), ProbeError> {
        let tables = prepare(aperture, self.framebuffer, &mut self.gating)?;
        let mut io = ProbeIo {
            aperture, framebuffer: self.framebuffer, tables: tables.bytes(),
            saved_gating: self.gating, clock: LinuxClock, boot_arg: None,
        };
        let result = gp107_pmu_init::start(
            &mut io, &inputs(self.framebuffer), &mut self.transport,
            || unsafe { nv_rs_os_schedule_tick() },
        );
        let result = match &result {
            Ok(receipt) => io.register_acr_region(&mut self.transport)
                .and_then(|()| io.bootstrap_sec2(&mut self.transport))
                .map(|()| note_receipt(&io, receipt)),
            Err(error) => Err(*error),
        };
        match result {
            Ok(()) => Ok(()),
            Err(error) => {
                io.note(0x4c47_00d2, error.0);
                io.stop(&mut self.transport).map_err(|status| {
                    io.note(0x4c47_00d3, status.0);
                    ProbeError::Stop(errno(status))
                })?;
                self.transport.shut_down();
                Err(ProbeError::Init(errno(error)))
            }
        }
    }

    #[inline(never)]
    pub(super) fn start_runtime_clock<'a>(
        &mut self, aperture: &mut Aperture<'_>, board: &'a BoardGroups, automatic: bool,
    ) -> Result<Option<RuntimeClock<'a>>, i32> {
        let mut io = ProbeIo {
            aperture, framebuffer: self.framebuffer, tables: &[],
            saved_gating: self.gating, clock: LinuxClock, boot_arg: None,
        };
        let baseline = automatic.then(|| read_clock_state(&mut io)).transpose().map_err(errno)?;
        let result = Self::configure_runtime_clock(&mut io, &mut self.transport, board, automatic);
        match (result, baseline) {
            (Ok(clock), _) => Ok(Some(clock)),
            (Err(error), Some(baseline)) => {
                let cleanup = BoardGroups::set_vfe_active(&mut io, &mut self.transport, false)
                    .and_then(|()| verify_clock_state(&mut io, &baseline));
                if let Err(status) = cleanup {
                    io.note(0x4c47_01b6, status.0);
                    return Err(errno(status));
                }
                io.note(0x4c47_01b5, error as u32);
                Ok(None)
            }
            (Err(error), None) => Err(error),
        }
    }

    #[inline(never)]
    fn configure_runtime_clock<'a>(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport, board: &'a BoardGroups,
        automatic: bool,
    ) -> Result<RuntimeClock<'a>, i32> {
        let tables = board.load_tables(io, transport, true)
            .and_then(|tables| tables.ok_or(INVALID_STATE)).map_err(errno)?;
        let mut status = ImageBuffer::allocate(gp107_clock_points::STATUS_BYTES)?;
        gp107_clock_points::serialize_status(tables.points, status.bytes_mut()).map_err(errno)?;
        BoardGroups::set_vfe_active(io, transport, true).map_err(errno)?;
        let result = Self::apply_runtime_clock(io, transport, board, &tables,
            status.bytes_mut());
        if result.is_err() && !automatic {
            BoardGroups::set_vfe_active(io, transport, false).map_err(errno)?;
        }
        result.map_err(errno)
    }

    #[inline(never)]
    fn apply_runtime_clock<'a>(
        io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport, board: &BoardGroups,
        tables: &ClockTables<'a>, status: &mut [u8],
    ) -> Result<RuntimeClock<'a>, NvStatus> {
        BoardGroups::read_clock_curve(io, transport, status)?;
        let point = BoardGroups::note_operating_point(io, tables.rom, tables.fll, status)?;
        let vid = gp107_voltage::ThermalVid::from_groups(board.voltage.bytes())?;
        let (duty, initial_uv) = BoardGroups::read_vid(io, &vid)?;
        let initial = BoardGroups::read_fll_requests(io, tables.fll)?;
        if initial_uv != BoardGroups::read_logic_voltage(io, transport)?
            || initial_uv < point.rail.minimum_uv || initial_uv >= point.rail.target_uv
            || initial.gpc_khz >= point.clocks.gpc_khz || initial.xbar_khz > point.clocks.xbar_khz
            || initial.sys_khz > point.clocks.sys_khz
        {
            return Err(INVALID_STATE);
        }
        let baseline = OperatingPoint {
            clocks: initial,
            rail: LogicRail { target_uv: initial_uv, minimum_uv: initial_uv },
        };
        if vid.expected_duty(initial_uv)? != duty {
            return Err(INVALID_STATE);
        }
        let on_demand = automatic_runtime_boost();
        let levels = gp107_clock_pstate::ClockPstates::from_rom(tables.rom)?;
        let mut clock = RuntimeClock::allocate(tables.fll, vid, baseline, point, on_demand,
            levels.highest_target())?;
        if !on_demand {
            clock.data().hardware.raise(io, transport)?;
        }
        Ok(clock)
    }

    #[inline(never)]
    pub(super) fn stop_runtime_clock(
        &mut self, aperture: &mut Aperture<'_>, clock: &mut RuntimeClock<'_>,
    ) -> Result<(), i32> {
        let mut io = ProbeIo {
            aperture, framebuffer: self.framebuffer, tables: &[],
            saved_gating: self.gating, clock: LinuxClock, boot_arg: None,
        };
        let restored = clock.data().hardware.restore(&mut io, &mut self.transport);
        let disabled = BoardGroups::set_vfe_active(&mut io, &mut self.transport, false);
        restored.and(disabled).map_err(errno)
    }

    #[inline(never)]
    pub(super) fn service_runtime_clock(
        &mut self, aperture: &mut Aperture<'_>, clock: &mut RuntimeClock<'_>,
        request: Option<[u32; 5]>,
    ) -> Result<(), NvStatus> {
        let clock = clock.data();
        let mut io = ProbeIo {
            aperture, framebuffer: self.framebuffer, tables: &[],
            saved_gating: self.gating, clock: LinuxClock, boot_arg: None,
        };
        let mut policy = RuntimeClockPolicy {
            io: &mut io, transport: &mut self.transport, hardware: &mut clock.hardware,
        };
        if let Some([client, handle, flags, duration, destroy]) = request {
            let existing = clock.owners.iter().position(|slot| {
                slot.as_ref().is_some_and(|owner| owner.client == client && owner.handle == handle)
            });
            if destroy != 0 {
                if let Some(index) = existing {
                    let slot = &mut clock.owners.as_mut_slice()[index];
                    clock.boost.destroy(&mut slot.as_mut().ok_or(INVALID_STATE)?.state)?;
                    *slot = None;
                }
                return Ok(());
            }
            let index = match existing {
                Some(index) => index,
                None if (flags, duration) == (gp107_boost::ACQUIRE_CUDA, gp107_boost::PERMANENT) => {
                    clock.owners.insert(BoostOwner { client, handle, state: gp107_boost::Owner::default() })
                        .ok_or(NvStatus::INSUFFICIENT_RESOURCES)?
                }
                None => {
                    return clock.boost.control(&mut gp107_boost::Owner::default(),
                        &mut policy, flags, duration);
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
        let mut io = ProbeIo {
            aperture, framebuffer: self.framebuffer, tables: &[],
            saved_gating: self.gating, clock: LinuxClock, boot_arg: None,
        };
        for (index, falcon) in [pmu_fbq::FALCON_FECS, pmu_fbq::FALCON_GPCCS].into_iter().enumerate() {
            let mut request = pmu_fbq::bootstrap_request(falcon, true);
            let status = self.transport.execute(&mut io, &mut request).map_err(errno)?;
            io.note(0x4c47_0189 + index as u32, status.0);
            if status != NvStatus::OK {
                return Err(errno(status));
            }
        }
        Ok(())
    }

    #[inline(never)]
    pub(super) fn stop(&mut self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        let mut io = ProbeIo {
            aperture, framebuffer: self.framebuffer, tables: &[],
            saved_gating: self.gating, clock: LinuxClock, boot_arg: None,
        };
        io.stop(&mut self.transport).map_err(|status| {
            io.note(0x4c47_00d3, status.0);
            errno(status)
        })?;
        self.transport.shut_down();
        Ok(())
    }
}

impl<'a> RuntimeClock<'a> {
    #[inline(never)]
    fn allocate(
        fll: &'a [u8], vid: gp107_voltage::ThermalVid, baseline: OperatingPoint, peak: OperatingPoint,
        on_demand: bool, highest_target: u32,
    ) -> Result<Self, NvStatus> {
        let allocation = |bytes| ImageBuffer::allocate(bytes)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES);
        let packet = allocation(gp107_clock_transition::REQUEST_BYTES)?;
        let storage = allocation(core::mem::size_of::<RuntimeClockData<'a>>())?;
        let data = storage.ptr.as_ptr().cast::<RuntimeClockData<'a>>();
        // The zeroed kernel allocation provides the alignment of all fields.
        // Initialize in place to avoid copying the aggregate in kernel code.
        unsafe {
            let hardware = core::ptr::addr_of_mut!((*data).hardware);
            core::ptr::addr_of_mut!((*hardware).fll).write(fll);
            core::ptr::addr_of_mut!((*hardware).vid).write(vid);
            core::ptr::addr_of_mut!((*hardware).baseline).write(baseline);
            core::ptr::addr_of_mut!((*hardware).peak).write(peak);
            core::ptr::addr_of_mut!((*hardware).highest_target).write(highest_target);
            core::ptr::addr_of_mut!((*hardware).voltage_changed).write(false);
            core::ptr::addr_of_mut!((*hardware).clock_changed).write(false);
            core::ptr::addr_of_mut!((*hardware).raised).write(false);
            core::ptr::addr_of_mut!((*hardware).packet).write(packet);
            core::ptr::addr_of_mut!((*data).on_demand).write(on_demand);
            core::ptr::addr_of_mut!((*data).boost).write(gp107_boost::State::default());
            core::ptr::addr_of_mut!((*data).owners).write(Slab::new());
        }
        Ok(Self { storage, board: core::marker::PhantomData })
    }

    fn data(&mut self) -> &mut RuntimeClockData<'a> {
        unsafe { &mut *self.storage.ptr.as_ptr().cast::<RuntimeClockData<'a>>() }
    }

    pub(super) fn on_demand(&self) -> bool {
        unsafe { (*self.storage.ptr.as_ptr().cast::<RuntimeClockData<'a>>()).on_demand }
    }
}

impl Drop for RuntimeClock<'_> {
    fn drop(&mut self) {
        unsafe { core::ptr::drop_in_place(self.data()) }
    }
}

impl ClockHardware<'_> {
    fn raise(&mut self, io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        if self.raised {
            return Ok(());
        }
        self.restore(io, transport)?;
        let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
            self.packet.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
        let (duty, actual_uv) = BoardGroups::read_vid(io, &self.vid)?;
        let clocks = BoardGroups::read_fll_requests(io, self.fll)?;
        if actual_uv != BoardGroups::read_logic_voltage(io, transport)?
            || actual_uv < self.peak.rail.minimum_uv || actual_uv >= self.peak.rail.target_uv
            || clocks.gpc_khz >= self.peak.clocks.gpc_khz || clocks.xbar_khz > self.peak.clocks.xbar_khz
            || clocks.sys_khz > self.peak.clocks.sys_khz
        {
            return Err(INVALID_STATE);
        }
        self.baseline = OperatingPoint {
            clocks, rail: LogicRail { target_uv: actual_uv, minimum_uv: actual_uv },
        };
        io.note(0x4c47_01a6, duty);
        self.voltage_changed = true;
        let result = (|| {
            let raised = BoardGroups::set_verified_voltage(io, transport, &self.vid, self.peak.rail, packet)?;
            io.note(0x4c47_01a7, raised);
            io.note(0x4c47_01aa, 1);
            self.clock_changed = true;
            BoardGroups::set_fll_requests(io, transport, self.fll, self.peak, true, packet)?;
            Ok(())
        })();
        if let Err(error) = result {
            self.restore(io, transport)?;
            return Err(error);
        }
        self.raised = true;
        io.note(0x4c47_01b3, self.peak.clocks.gpc_khz);
        Ok(())
    }

    fn restore(&mut self, io: &mut ProbeIo<'_, '_>, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        if !self.voltage_changed && !self.clock_changed {
            return Ok(());
        }
        let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
            self.packet.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
        self.raised = false;
        if self.clock_changed {
            BoardGroups::set_fll_requests(io, transport, self.fll, self.baseline, false, packet)?;
            self.clock_changed = false;
            io.note(0x4c47_01ae, 1);
        }
        if self.voltage_changed {
            let duty = BoardGroups::set_verified_voltage(io, transport, &self.vid, self.baseline.rail, packet)?;
            self.voltage_changed = false;
            io.note(0x4c47_01a8, duty);
        }
        Ok(())
    }
}

struct RuntimeClockPolicy<'a, 'io, 'regs, 'board> {
    io: &'a mut ProbeIo<'io, 'regs>,
    transport: &'a mut pmu_fbq::Transport,
    hardware: &'a mut ClockHardware<'board>,
}

impl gp107_boost::Policy for RuntimeClockPolicy<'_, '_, '_, '_> {
    fn admit_cuda(&mut self) -> Result<gp107_boost::Admission, NvStatus> {
        // The supported GP107 policy exposes one board-derived boost point.
        Ok(gp107_boost::Admission {
            cuda_selector: 0x13, highest_target: self.hardware.highest_target,
        })
    }

    fn acquire_cuda(&mut self, _target: u32) -> Result<(), NvStatus> {
        self.hardware.raise(self.io, self.transport)
    }

    fn update_demand(&mut self, demand: gp107_boost::Demand) -> Result<(), NvStatus> {
        if demand.highest_target.is_some() {
            self.hardware.raise(self.io, self.transport)
        } else {
            self.hardware.restore(self.io, self.transport)
        }
    }
}

struct ProbeIo<'a, 'b> {
    aperture: &'a mut Aperture<'b>,
    framebuffer: Framebuffer,
    tables: &'a [u8],
    saved_gating: [u32; GATING_REGISTERS.len()],
    clock: LinuxClock,
    boot_arg: Option<u32>,
}

impl ProbeIo<'_, '_> {
    fn note(&self, stage: u32, value: u32) {
        unsafe { nv_rs_bringup_note(self.aperture.guard.pci_token(), stage, value) }
    }

    fn register(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.aperture.guard.read(offset).map_err(|_| IO_ERROR)
    }

    fn write_register(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.aperture.guard.write(offset, value).map_err(|_| IO_ERROR)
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

    #[inline(never)]
    fn note_boot_registers(&mut self, phase: u32) {
        for (stage, offset) in BOOT_REGISTERS {
            if let Ok(value) = self.register(offset) {
                self.note(stage + phase, value);
            }
        }
    }

    #[inline(never)]
    fn note_halt_trace(&mut self) -> Result<(), NvStatus> {
        if self.register(pmu_ls_start::CPUCTL)? & CPU_HALTED == 0 {
            return Ok(());
        }
        // GM200-family Falcons expose their recent PCs through a bank
        // selector. Read it only while halted and restore the original bank.
        let selector = self.register(TRACE_INDEX)?;
        self.note(0x4c47_0160, selector);
        let count = ((selector >> 16) & 0xff).min(32);
        let captured = (|| {
            for index in 0..count {
                self.write_register(TRACE_INDEX, index)?;
                let address = self.register(TRACE_PC)?;
                self.note(0x4c47_0161 + index, address);
            }
            Ok(())
        })();
        captured.and(self.write_register(TRACE_INDEX, selector & 0xff))
    }

    fn stop(&mut self, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        // Keep the sampled status diagnostic even if INIT failed. None of the
        // sampled words can by itself count as the firmware INIT receipt.
        for (stage, offset) in [
            (0x4c47_00d4, pmu_ls_start::CPUCTL),
            (0x4c47_00d5, pmu_ls_start::IDLESTATE),
            (0x4c47_00d6, pmu_irq_service::IRQSTAT),
            (0x4c47_00d7, pmu_fbq::MSGQ_HEAD),
            (0x4c47_00d8, pmu_fbq::MSGQ_TAIL),
        ] {
            if let Ok(value) = self.register(offset) {
                self.note(stage, value);
            }
        }
        self.note_boot_registers(0x20);
        if let Err(status) = self.note_halt_trace() {
            self.note(0x4c47_0181, status.0);
        }

        if transport.is_ready() {
            self.detach(transport)?;
        } else {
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
        if status == NvStatus::OK { Ok(()) } else { Err(status) }
    }

    #[inline(never)]
    fn bootstrap_sec2(&mut self, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        // _nv016743rm uses function 2 with reset set after registering the
        // signed WPR. The diagnostic owner already resets SEC2 on rollback.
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
    fn detach(&mut self, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        // The diagnostic is the sole owner of the framebuffer range. Leave
        // the firmware transport available until it acknowledges detach.
        self.flush_instance()?;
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
                .map_err(|error| if error == -110 { pmu_ls_start::TIMEOUT } else { IO_ERROR })?;
        }
        let status = pmu_ls_start::unbind(self, &pmu_ls_start::UnbindInputs {
            gpu_917: false, gpu_918: 0, gpu_926: false, falcon_3af: false, mode: 1,
        })?;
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
        // The diagnostic owns the Falcon. Mask host delivery and reset while
        // every address the Falcon could reach remains reserved.
        let masked = self.write_register(pmu_ls_start::IRQMCLR, pmu_ls_start::IRQMCLR_ALL);
        let reset = reset_falcon(self.aperture.guard, PMU).map_err(|error| {
            if error == -110 { pmu_ls_start::TIMEOUT } else { IO_ERROR }
        });
        masked.and(reset)?;
        self.write_register(pmu_ls_start::IRQMCLR, pmu_ls_start::IRQMCLR_ALL)?;
        if self.register(pmu_irq_service::IRQMASK)? & pmu_ls_start::IRQMCLR_ALL != 0
            || self.register(pmu_ls_start::IDLESTATE)? & 0xffff != 0
        {
            return Err(INVALID_STATE);
        }
        Ok(())
    }

    fn flush_instance(&mut self) -> Result<(), NvStatus> {
        // Drain CPU writes through PRAMIN before asking the GPU to flush its
        // bus. NVIDIA's _nv052304rm also flushes the GPU bus before binding the
        // PMU instance, so the Falcon sees the published framebuffer words.
        fence(Ordering::SeqCst);
        self.aperture.read(self.framebuffer.instance + 0x200)
            .map_err(|_| IO_ERROR)?;
        self.write_register(BUS_FLUSH, 1)?;
        super::wait_register(self.aperture.guard, BUS_FLUSH, |value| value & 3 == 0)
            .map_err(|error| {
                if error == -110 { pmu_ls_start::TIMEOUT } else { IO_ERROR }
            })?;
        Ok(())
    }
}

impl nv_rs_core::gpu::registers::RegisterIo for ProbeIo<'_, '_> {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.register(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.write_register(offset, value)
    }
}

impl gr_level::FuseDiagnostics for ProbeIo<'_, '_> {
    fn jtag_asserted(&mut self) -> Result<(), NvStatus> {
        self.note(0x4c47_00d9, 1);
        Ok(())
    }
}

impl pmu_ls_start::Io for ProbeIo<'_, '_> {
    type Timeout = u64;

    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.register(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        if offset == pmu_ls_start::DMEMC {
            self.boot_arg = Some(0);
            self.note(0x4c47_0100, value);
        }
        if offset == pmu_ls_start::DMEMD {
            if let Some(word) = self.boot_arg.as_mut() {
                let stage = 0x4c47_0101 + *word;
                *word += 1;
                self.note(stage, value);
            }
        }
        if offset == pmu_ls_start::CPUCTL && value & 2 != 0 {
            self.note_boot_registers(0);
        }
        self.write_register(offset, value)?;
        if offset == pmu_ls_start::CPUCTL_ALIAS && value & 2 != 0 {
            self.note_boot_registers(0x10);
        }
        Ok(())
    }

    fn timeout_start(&mut self) -> Result<Self::Timeout, NvStatus> {
        self.now()
    }

    fn timeout_check(&mut self, started: &mut u64, _line: u32) -> Result<NvStatus, NvStatus> {
        self.timeout(*started)
    }

    fn gpu_section(&mut self, _begin: bool) -> Result<(), NvStatus> {
        // The caller holds the register lease throughout the probe.
        Ok(())
    }

    fn feature_state(&mut self, feature: u32, engine: u32) -> Result<u32, NvStatus> {
        if engine != pmu_ls_start::PMU_ENGINE {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        // NVIDIA's GP107 driver reapplies the enabled profiles on each reset and after
        // start. The diagnostic has no persistent RM policy object.
        if matches!(feature, pmu_ls_start::FEATURE_FIRST | pmu_ls_start::FEATURE_SECOND) {
            Ok(0)
        } else {
            Err(NvStatus::NOT_SUPPORTED)
        }
    }

    fn record_feature(&mut self, feature: u32, engine: u32, enabled: bool) -> Result<(), NvStatus> {
        if engine == pmu_ls_start::PMU_ENGINE
            && matches!(feature, pmu_ls_start::FEATURE_FIRST | pmu_ls_start::FEATURE_SECOND)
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
            self.tables.get(PAGE as usize..(2 * PAGE) as usize).ok_or(INVALID_STATE)?,
        )
        .map_err(|_| IO_ERROR)?;
        Ok(Ok(gp107_pmu_init::SURFACE_VA))
    }

    fn instance_block_init(&mut self) -> Result<NvStatus, NvStatus> {
        write_image(
            self.aperture, self.framebuffer.instance, self.tables.get(..PAGE as usize).ok_or(INVALID_STATE)?,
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
            self.aperture, self.framebuffer.instance + 2 * PAGE,
            self.tables.get((2 * PAGE) as usize..).filter(|bytes| !bytes.is_empty()).ok_or(INVALID_STATE)?,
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
        ).map_err(|error| {
            if error == -110 { pmu_ls_start::TIMEOUT } else { IO_ERROR }
        })?;
        write_image(
            self.aperture, address + pmu_ls_start::SURFACE_ADDRESS_OFFSET, &address.to_le_bytes(),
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

impl pmu_fbq::Io for ProbeIo<'_, '_> {
    type Timeout = u64;

    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.register(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.write_register(offset, value)
    }

    fn surface_read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), NvStatus> {
        if offset % 4 != 0 || out.len() % 4 != 0
            || u64::from(offset) + out.len() as u64 > u64::from(gp107_pmu_init::SURFACE_BYTES)
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        super::read_snapshot(self.aperture, self.framebuffer.surface + u64::from(offset), out)
            .map_err(|_| IO_ERROR)
    }

    fn surface_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NvStatus> {
        if offset % 4 != 0 || bytes.len() % 4 != 0
            || u64::from(offset) + bytes.len() as u64 > u64::from(gp107_pmu_init::SURFACE_BYTES)
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        write_image(self.aperture, self.framebuffer.surface + u64::from(offset), bytes)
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

    fn timeout_check(&mut self, started: &mut u64, _line: u32) -> Result<NvStatus, NvStatus> {
        self.timeout(*started)
    }

    fn interrupt_pass(&mut self) -> Result<bool, NvStatus> {
        // Poll the real Falcon interrupt under the exclusive diagnostic lease.
        // pmu_irq_service tests the local destination and mask before consuming it.
        Ok(self.register(pmu_irq_service::IRQSTAT)? & (pmu_irq_service::BIT_MESSAGE
            | pmu_irq_service::BIT_HALT | pmu_irq_service::BIT_EXTERNAL_ERROR) != 0)
    }

    fn init_done(&mut self) -> Result<(), NvStatus> {
        let magic = self.aperture.read(self.framebuffer.surface + BUILD_MAGIC_OFFSET)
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
        self.note(0x4c47_0184, u32::from(message[5]) << 8 | u32::from(message[6]));
        Ok(NvStatus::OK)
    }

    fn state_dump(&mut self, _kind: u32) -> Result<(), NvStatus> {
        Err(IO_ERROR)
    }

    fn halted(&mut self) -> Result<(), NvStatus> {
        Err(INVALID_STATE)
    }
}
