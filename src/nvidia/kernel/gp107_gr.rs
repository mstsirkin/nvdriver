//! GP107 graphics engine setup before starting the context controllers.
//! Register sequence and firmware layout references: Linux v6.8 Nouveau
//! nvkm/engine/gr/{gf100,gf117,gk104,gk20a,gm107,gm200,gp100,gp102,gp107}.c.
use core::ffi::c_void;

use crate::{clock::LinuxClock, firmware_pack::FirmwareBytes, gpu::LockedGpuRegisters};
use nv_rs_core::gpu::pascal_sm_order::{
    self, PesMasks, MAX_DIST_WORDS, MAX_GPC_ID_WORDS, MAX_PES_PER_GPC,
};
use nv_rs_core::rmapi::gpu::GrFloorsweeping;

const FIFO_ACCESS: u32 = 0x400500;
const FIFO_ACCESS_ENABLE: u32 = 0x0001_0001;
const GR_STATUS: u32 = 0x40060c;
const GR_ACTIVITY: u32 = 0x400700;
const HUB_MMU_CONTROL: u32 = 0x100c80;
const GPC_MMU_CONTROL: u32 = 0x418880;
const MAX_GPCS: usize = 2;
const MAX_TPCS_PER_GPC: u32 = 3;

unsafe extern "C" {
    fn nv_rs_os_schedule_tick();
    fn nv_rs_bringup_note(pci: *mut c_void, stage: u32, value: u32);
}

pub(crate) struct NonContextInit {
    registers: FirmwareBytes,
    golden: Option<GoldenInit>,
}

impl NonContextInit {
    pub(crate) unsafe fn request(pci: *mut c_void, with_golden: bool) -> Result<Self, i32> {
        unsafe {
            let data = FirmwareBytes::request(pci, b"nvidia/gp107/gr/sw_nonctx.bin\0")?;
            let (rows, remainder) = data.bytes().as_chunks::<8>();
            if rows.is_empty() || rows.len() > 4096 || !remainder.is_empty() {
                return Err(-22);
            }
            for row in rows {
                let address = u32::from_le_bytes([row[0], row[1], row[2], row[3]]);
                if !(0x400000..0x420000).contains(&address) || address & 3 != 0 {
                    return Err(-22);
                }
            }
            let golden = with_golden.then(|| GoldenInit::request(pci)).transpose()?;
            Ok(Self {
                registers: data,
                golden,
            })
        }
    }

    pub(crate) fn initialize_context(
        &self,
        guard: &mut LockedGpuRegisters,
        buffer_base: u64,
    ) -> Result<(), i32> {
        self.golden.as_ref().ok_or(-22)?.program(guard, buffer_base)
    }

    /// Run under the GPU register lock immediately after resetting GR. The
    /// caller owns cleanup and ensures no FIFO channels can address GR.
    #[inline(never)]
    pub(crate) fn initialize(
        &self,
        guard: &mut LockedGpuRegisters,
    ) -> Result<(GrFloorsweeping, PesMasks), i32> {
        let fifo_access = super::gp107_firmware::read_pri_status(guard, FIFO_ACCESS)?;
        guard.write(FIFO_ACCESS, fifo_access & !FIFO_ACCESS_ENABLE)?;
        let result = self.program(guard);
        if result.is_err() {
            guard.write(FIFO_ACCESS, fifo_access)?;
        }
        result
    }

    fn program(&self, guard: &mut LockedGpuRegisters) -> Result<(GrFloorsweeping, PesMasks), i32> {
        let fb_mmu = super::gp107_firmware::read_pri_status(guard, HUB_MMU_CONTROL)?;
        guard.write(GPC_MMU_CONTROL, fb_mmu & 0xf000_1fff)?;
        guard.write(0x418890, 0)?;
        guard.write(0x418894, 0)?;
        for (hub, gpc) in [
            (0x100cc8, 0x4188b4),
            (0x100ccc, 0x4188b8),
            (0x100cc4, 0x4188b0),
        ] {
            let value = super::gp107_firmware::read_pri_status(guard, hub)?;
            guard.write(gpc, value)?;
        }

        let (rows, _) = self.registers.bytes().as_chunks::<8>();
        for row in rows {
            let address = u32::from_le_bytes([row[0], row[1], row[2], row[3]]);
            let value = u32::from_le_bytes([row[4], row[5], row[6], row[7]]);
            guard.write(address, value)?;
        }

        let mut clock = LinuxClock;
        let start = clock.monotonic_ns();
        loop {
            let _ = guard.read(GR_ACTIVITY)?;
            if super::gp107_firmware::read_pri_status(guard, GR_STATUS)? & 1 == 0 {
                break;
            }
            if clock.monotonic_ns().wrapping_sub(start) >= 2_000_000_000 {
                return Err(-110);
            }
            unsafe { nv_rs_os_schedule_tick() };
        }
        let topology = Topology::read(guard)?;
        topology.program_raster(guard)?;
        guard.write(FIFO_ACCESS, FIFO_ACCESS_ENABLE)?;
        topology.initialize_exceptions(guard)?;
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_004d, rows.len() as u32) };
        Ok((topology.floorsweeping(), topology.pes_masks()))
    }
}

// A GP107 PPC owns each GPC's TPCs. The largest supported arrangement has
// six TPCs in two GPCs, as verified on Quadro P2000.
const ALPHA_RECORDS: u32 = 0x800;
const ALPHA_CAPACITY: u32 = 0xc00;
const BETA_RECORDS: u32 = 0x540;
const PREEMPT_RECORDS: u32 = 0xe94;
const ATTR_RECORD_BYTES: u32 = 32;
pub(crate) const BUNDLE_BYTES: u32 = 0x3000;
pub(crate) const PAGEPOOL_BYTES: u32 = 0x20000;
pub(crate) const GOLDEN_BUFFER_BYTES: usize = 0x162000;
const IDLE_TIMEOUT: u32 = 0x404154;

struct GoldenInit {
    context: FirmwareBytes,
    bundles: FirmwareBytes,
    methods: FirmwareBytes,
}

impl GoldenInit {
    unsafe fn request(pci: *mut c_void) -> Result<Self, i32> {
        unsafe {
            let context = FirmwareBytes::request(pci, b"nvidia/gp107/gr/sw_ctx.bin\0")?;
            let bundles = FirmwareBytes::request(pci, b"nvidia/gp107/gr/sw_bundle_init.bin\0")?;
            let methods = FirmwareBytes::request(pci, b"nvidia/gp107/gr/sw_method_init.bin\0")?;
            let (registers, remainder) = context.bytes().as_chunks::<12>();
            if registers.is_empty() || registers.len() > 4096 || !remainder.is_empty() {
                return Err(-22);
            }
            for record in registers {
                let address = word(&record[..4]);
                if !(0x400000..0x420000).contains(&address)
                    || address & 3 != 0
                    || word(&record[4..8]) != 0
                {
                    return Err(-22);
                }
            }
            let (bundles_rows, remainder) = bundles.bytes().as_chunks::<8>();
            if bundles_rows.is_empty()
                || bundles_rows.len() > 4096
                || !remainder.is_empty()
                || bundles_rows
                    .iter()
                    .any(|record| word(&record[..4]) >= 0x20000)
            {
                return Err(-22);
            }
            let (method_rows, remainder) = methods.bytes().as_chunks::<8>();
            if method_rows.is_empty()
                || method_rows.len() > 4096
                || !remainder.is_empty()
                || method_rows.iter().any(|record| {
                    let address = word(&record[..4]);
                    address & 0xf000_0000 != 0
                        || !matches!(address as u16, 0x902d | 0xc197 | 0xc1c0)
                })
            {
                return Err(-22);
            }
            Ok(Self {
                context,
                bundles,
                methods,
            })
        }
    }

    #[inline(never)]
    fn program(&self, guard: &mut LockedGpuRegisters, buffer_base: u64) -> Result<(), i32> {
        let topology = Topology::read(guard)?;
        let (records, _) = self.context.bytes().as_chunks::<12>();
        for record in records {
            guard.write(word(&record[..4]), word(&record[8..]))?;
        }
        wait_graphics(guard, GR_STATUS, 1)?;
        let saved_timeout = super::gp107_firmware::read_pri_status(guard, IDLE_TIMEOUT)?;
        guard.write(IDLE_TIMEOUT, 0)?;
        let setup = topology
            .program_context_buffers(guard, buffer_base)
            .and_then(|()| topology.program_context_topology(guard))
            .and_then(|()| wait_graphics(guard, GR_STATUS, 1))
            .and_then(|()| self.program_bundles(guard));
        let timeout_restore = guard.write(IDLE_TIMEOUT, saved_timeout);
        timeout_restore.and(setup)?;

        let (records, _) = self.methods.bytes().as_chunks::<8>();
        let mut previous = None;
        for record in records {
            let data = word(&record[4..]);
            if previous != Some(data) {
                guard.write(0x40448c, data)?;
                previous = Some(data);
            }
            guard.write(0x404488, 0x8000_0000 | word(&record[..4]))?;
        }
        let value = super::gp107_firmware::read_pri_status(guard, 0x419a3c)?;
        guard.write(0x419a3c, value & !0x14)?;
        wait_graphics(guard, GR_STATUS, 1)?;

        let pipe_count = topology.tpcs[0] | topology.tpcs[1] << 4;
        if guard.read(0x406028)? != pipe_count
            || guard.read(0x408004)? != (buffer_base >> 8) as u32
            || guard.read(0x408008)? != 0x8000_0030
        {
            return Err(-5);
        }
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_00bd, records.len() as u32) };
        Ok(())
    }

    #[inline(never)]
    fn program_bundles(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        guard.write(0x400208, 0x8000_0000)?;
        let result = (|| {
            let (records, _) = self.bundles.bytes().as_chunks::<8>();
            let mut previous = None;
            for record in records {
                let address = word(&record[..4]);
                let data = word(&record[4..]);
                if previous != Some(data) {
                    guard.write(0x400204, data)?;
                    previous = Some(data);
                }
                guard.write(0x400200, address)?;
                if address as u16 == 0xe100 {
                    wait_graphics(guard, GR_STATUS, 1)?;
                }
                wait_graphics(guard, GR_ACTIVITY, 4)?;
            }
            Ok(())
        })();
        guard.write(0x400208, 0).and(result)
    }
}

fn word(bytes: &[u8]) -> u32 {
    u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
}

#[inline(never)]
fn wait_graphics(guard: &mut LockedGpuRegisters, status: u32, busy: u32) -> Result<(), i32> {
    let mut clock = LinuxClock;
    let start = clock.monotonic_ns();
    loop {
        if super::gp107_firmware::read_pri_status(guard, status)? & busy == 0 {
            return Ok(());
        }
        if clock.monotonic_ns().wrapping_sub(start) >= 2_000_000_000 {
            return Err(-110);
        }
        unsafe { nv_rs_os_schedule_tick() };
    }
}

fn gpc_register(gpc: usize, offset: u32) -> u32 {
    0x500000 + gpc as u32 * 0x8000 + offset
}

fn set_bits(guard: &mut LockedGpuRegisters, register: u32, bits: u32) -> Result<(), i32> {
    let value = super::gp107_firmware::read_pri_status(guard, register)?;
    guard.write(register, value | bits)
}

struct Topology {
    tpcs: [u32; MAX_GPCS],
    tpc_masks: [u32; MAX_GPCS],
    gpcs: usize,
    rops: u32,
}

impl Topology {
    fn read(guard: &mut LockedGpuRegisters) -> Result<Self, i32> {
        // These configuration registers pack fields. Nouveau's GP107
        // topology stores the TPC and ROP counts as eight-bit values.
        let gpc_config = super::gp107_firmware::read_pri_status(guard, 0x409604)?;
        let rop_config = super::gp107_firmware::read_pri_status(guard, 0x12006c)?;
        let gpcs = (gpc_config & 0x1f) as usize;
        let rops = rop_config & 0xff;
        let pci = guard.pci_token();
        unsafe {
            nv_rs_bringup_note(pci, 0x4c47_00b0, gpc_config);
            nv_rs_bringup_note(pci, 0x4c47_00b1, rop_config);
        }
        if !(1..=MAX_GPCS).contains(&gpcs) || !(1..=15).contains(&rops) {
            return Err(-19);
        }
        let mut tpcs = [0; MAX_GPCS];
        let mut tpc_masks = [0; MAX_GPCS];
        for gpc in 0..gpcs {
            let tpc_config = super::gp107_firmware::read_pri_status(guard, gpc_register(gpc, 0x2608))?;
            unsafe { nv_rs_bringup_note(pci, 0x4c47_00b2 + gpc as u32, tpc_config) };
            tpcs[gpc] = tpc_config & 0xff;
            if !(1..=MAX_TPCS_PER_GPC).contains(&tpcs[gpc]) {
                return Err(-19);
            }
            tpc_masks[gpc] = super::gp107_firmware::read_pri_status(guard, gpc_register(gpc, 0x0c30))? & 0xff;
            // Per-GPC PES masks (`pes0 | pes1<<8 | pes2<<16`), matching GP100's 0x4c47_0336..3b.
            unsafe {
                nv_rs_bringup_note(pci, 0x4c47_0336 + gpc as u32, tpc_masks[gpc]);
            }
            if tpc_masks[gpc].count_ones() != tpcs[gpc] {
                return Err(-19);
            }
        }
        let topology = Self {
            tpcs,
            tpc_masks,
            gpcs,
            rops,
        };
        if !topology.pes_masks().valid() {
            return Err(-19);
        }
        Ok(topology)
    }

    fn floorsweeping(&self) -> GrFloorsweeping {
        // GP107 has one PPC per active GPC, containing all of that GPC's TPCs.
        let mut tpc_masks = [0; 8];
        for (dst, &mask) in tpc_masks.iter_mut().zip(self.tpc_masks.iter()) {
            *dst = core::hint::black_box(mask);
        }
        GrFloorsweeping {
            gpc_mask: (1 << self.gpcs) - 1,
            tpc_masks,
        }
    }

    fn pes_masks(&self) -> PesMasks {
        let mut masks = [[0u8; MAX_PES_PER_GPC]; pascal_sm_order::MAX_GPCS];
        for (dst, &mask) in masks.iter_mut().zip(self.tpc_masks.iter()).take(self.gpcs) {
            dst[0] = core::hint::black_box(mask as u8);
        }
        PesMasks {
            gpcs: self.gpcs as u8,
            ppc_nr: 1,
            masks,
        }
    }

    /// Distribute screen tiles across the active GPCs in proportion to their
    /// TPC counts, with the largest GPC first and ties in hardware order.
    fn raster_map(&self, total: u32) -> (u32, [u8; 6]) {
        let order = if self.tpcs[0] >= self.tpcs[1] {
            [0, 1]
        } else {
            [1, 0]
        };
        let maximum = self.tpcs[order[0]] as i32;
        let gpcs = self.gpcs as i32;
        let scale = if (gpcs * maximum) & 1 != 0 { 2 } else { 1 };
        let period = gpcs * maximum * scale;
        let mut share = [0; MAX_GPCS];
        let mut error = [0; MAX_GPCS];
        for (rank, &gpc) in order[..self.gpcs].iter().enumerate() {
            share[gpc] = self.tpcs[gpc] as i32 * gpcs * scale;
            error[gpc] = share[gpc] + rank as i32 * maximum * scale - period / 2;
        }
        let mut banks = [0; MAX_GPCS];
        let mut tiles = 0;
        let mut packed = 0;
        let mut gpcs_for_tile = [0; 6];
        while tiles < total {
            for &gpc in &order[..self.gpcs] {
                if error[gpc] * 2 >= period && tiles < total {
                    packed |= banks[gpc] << (4 * tiles);
                    gpcs_for_tile[tiles as usize] = gpc as u8;
                    banks[gpc] += 1;
                    tiles += 1;
                    error[gpc] -= period;
                }
                error[gpc] += share[gpc];
            }
        }
        (packed, gpcs_for_tile)
    }

    fn tile_row(tpcs: u32) -> u32 {
        [1, 1, 2, 3, 1, 5][(tpcs - 1) as usize]
    }

    #[inline(never)]
    fn program_raster(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        guard.write(gpc_register(0, 0x3018), 1)?;
        let total = self.tpcs.iter().sum::<u32>();
        let row = Self::tile_row(total);
        let zcull_limit = 0x0080_0000u32.div_ceil(total);
        guard.write(0x418980, self.raster_map(total).0)?;
        let mut pes = 0;
        for gpc in 0..self.gpcs {
            guard.write(gpc_register(gpc, 0x914), (row << 8) | self.tpcs[gpc])?;
            guard.write(gpc_register(gpc, 0x910), 0x0004_0000 | total)?;
            guard.write(gpc_register(gpc, 0x918), zcull_limit)?;
            let value = super::gp107_firmware::read_pri_status(guard, gpc_register(gpc, 0xc50))?;
            pes |= (value & 0xf) << (4 * gpc);
        }
        guard.write(0x41bfd4, zcull_limit)?;
        for (source, target) in [(0x100800, 0x4188ac), (0x100804, 0x41833c)] {
            let value = super::gp107_firmware::read_pri_status(guard, source)?;
            guard.write(target, value)?;
        }
        for register in [0x408850, 0x408958] {
            let value = super::gp107_firmware::read_pri_status(guard, register)?;
            guard.write(register, (value & !0xf) | self.rops)?;
        }
        guard.write(0x4181d0, pes)?;
        unsafe {
            nv_rs_bringup_note(
                guard.pci_token(),
                0x4c47_006d,
                self.gpcs as u32 | total << 8,
            )
        };
        Ok(())
    }

    #[inline(never)]
    fn program_context_buffers(
        &self,
        guard: &mut LockedGpuRegisters,
        base: u64,
    ) -> Result<(), i32> {
        let tpc_total = self.tpcs.iter().sum::<u32>();
        let tpc_max = self.tpcs[0].max(self.tpcs[1]);
        let gfxp = PREEMPT_RECORDS * tpc_max;
        let attr_bytes = ((ALPHA_CAPACITY * tpc_total + gfxp * self.gpcs as u32)
            * ATTR_RECORD_BYTES)
            .next_multiple_of(128);
        let attr_offset = BUNDLE_BYTES + PAGEPOOL_BYTES;
        if base & 0xfff != 0 || (attr_offset + attr_bytes) as usize > GOLDEN_BUFFER_BYTES {
            return Err(-22);
        }

        let bundle = (base >> 8) as u32;
        let pagepool = ((base + u64::from(BUNDLE_BYTES)) >> 8) as u32;
        let attr = ((base + u64::from(attr_offset)) >> 12) as u32;
        for (register, value) in [
            (0x40800c, pagepool),
            (0x408010, 0x8007_d800),
            (0x419004, pagepool),
            (0x419008, 0),
            (0x408004, bundle),
            (0x408008, 0x8000_0000 | BUNDLE_BYTES >> 8),
            (0x418e24, bundle),
            (0x418e28, 0x8000_0000 | BUNDLE_BYTES >> 8),
            (0x4064c8, 0x0180_0300),
            (0x418810, 0x8000_0000 | attr),
            (0x419848, 0x1000_0000 | attr),
            (0x419c2c, 0x1000_0000 | attr),
            (0x419b00, attr),
            (0x419b04, 0x8000_0000 | attr_bytes >> 7),
            (0x405830, BETA_RECORDS),
            (0x40585c, ALPHA_RECORDS),
            (0x4064c4, (ALPHA_RECORDS / 4) << 16 | 0xffff),
        ] {
            guard.write(register, value)?;
        }
        let beta_size = BETA_RECORDS * tpc_max;
        let mut alpha_offset = 0;
        let mut beta_offset = ALPHA_CAPACITY * tpc_total;
        for (gpc, &tpcs) in self.tpcs[..self.gpcs].iter().enumerate() {
            if self.tpc_masks[gpc] == 0 {
                return Err(-19);
            }
            let ppc = gpc_register(gpc, 0x3000);
            for (offset, value) in [
                (0xc0, gfxp),
                (0xf4, beta_offset),
                (0xf0, beta_size),
                (0xe4, ALPHA_RECORDS * tpcs),
                (0xf8, alpha_offset),
            ] {
                guard.write(ppc + offset, value)?;
            }
            guard.write(gpc_register(gpc, 0xc44), beta_size)?;
            guard.write(0x418ea0 + gpc as u32 * 4, beta_size)?;
            beta_offset += gfxp;
            alpha_offset += ALPHA_CAPACITY * tpcs;
        }

        guard.write(0x4181e4, 0x100)?;
        guard.write(0x41befc, 0x100)?;
        for (register, bits) in [
            (0x418c6c, 1),
            (0x41980c, 0x10),
            (0x41be08, 4),
            (0x4064c0, 0x8000_0000),
            (0x405800, 0x0800_0000),
            (0x419c00, 8),
        ] {
            set_bits(guard, register, bits)?;
        }
        Ok(())
    }

    /// gf100_grctx_generate_floorsweep with gv100 oneinit PES-aware SM order (`pascal_sm_order`),
    /// gf117 rop_mapping, gm200 dist_skip_table / r406500 / tpc_mask, gk104 gpc_tpc_nr, gp100
    /// smid_config.
    ///
    /// Per-TPC SM id registers (TPC 0x698, GPC 0xc10, TPC 0x088) are addressed by the
    /// non-PES-aware register index (`logical_tpc`); the work distributor tables 0x405b60 /
    /// 0x405ba0 take the PES-aware TPC bit number.
    #[inline(never)]
    fn program_context_topology(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let pes = self.pes_masks();
        let order = pes.sm_order().ok_or(-19)?;
        let total = self.tpcs[..self.gpcs].iter().sum::<u32>();
        if order.len() != total as usize {
            return Err(-19);
        }
        let mut dist = [0u32; MAX_DIST_WORDS];
        let mut gpc_ids = [0u32; MAX_GPC_ID_WORDS];
        if !order.fill_distributor_tables(MAX_GPCS as u32, &mut dist, &mut gpc_ids) {
            return Err(-19);
        }
        let mut chip_tpc_mask = 0;
        for index in 0..order.len() {
            let slot = order.get(index).ok_or(-19)?;
            let gpc = usize::from(slot.gpc);
            let pes_tpc = u32::from(slot.pes_tpc);
            let tpc = pes.logical_tpc(gpc, pes_tpc).ok_or(-19)?;
            if gpc >= self.gpcs || pes_tpc >= 4 || tpc >= self.tpcs[gpc] {
                return Err(-19);
            }
            let sm = index as u32;
            let tpc_base = gpc_register(gpc, 0x4000 + tpc * 0x800);
            guard.write(tpc_base + 0x698, sm)?;
            guard.write(gpc_register(gpc, 0xc10 + tpc * 4), sm)?;
            guard.write(tpc_base + 0x088, sm)?;
            chip_tpc_mask |= 1 << (gpc as u32 * MAX_TPCS_PER_GPC + tpc);
        }
        let sm = order.len() as u32;

        let counts = self.tpcs[0] | self.tpcs[1] << 4;
        for index in 0..4 {
            let value = if index == 0 { counts } else { 0 };
            guard.write(0x405870 + index * 4, value)?;
            guard.write(0x406028 + index * 4, value)?;
        }
        self.program_tile_mapping(guard, sm)?;
        let minimum = self.tpcs[..self.gpcs].iter().copied().min().ok_or(-19)?;
        let mut skipped = 0;
        for (gpc, &count) in self.tpcs[..self.gpcs].iter().enumerate() {
            let ppc_mask = self.tpc_masks[gpc];
            if ppc_mask.count_ones() != count {
                return Err(-19);
            }
            let mut retained = ppc_mask;
            for _ in minimum..count {
                retained &= retained - 1;
            }
            skipped |= (ppc_mask ^ retained) << (gpc * 8);
        }
        guard.write(0x4064d0, skipped)?;
        for index in 1..8 {
            guard.write(0x4064d0 + index * 4, 0)?;
        }
        guard.write(0x406500, 0)?;
        guard.write(0x405b00, sm << 8 | self.gpcs as u32)?;
        guard.write(0x4041c4, chip_tpc_mask)?;
        for index in 0..sm.div_ceil(4) {
            guard.write(0x405b60 + index * 4, dist[index as usize])?;
        }
        for (index, &value) in gpc_ids[..MAX_GPCS].iter().enumerate() {
            guard.write(0x405ba0 + index as u32 * 4, value)?;
        }
        Ok(())
    }

    #[inline(never)]
    fn program_tile_mapping(&self, guard: &mut LockedGpuRegisters, tpcs: u32) -> Result<(), i32> {
        let mut packed = [0u32; 6];
        let (_, tiles) = self.raster_map(tpcs);
        // NVIDIA's driver and Nouveau encode unused tile slots as 7.
        let mapped_tiles = tiles[..tpcs as usize].iter().copied();
        for (index, gpc) in mapped_tiles
            .chain(core::iter::repeat(7))
            .take(32)
            .enumerate()
        {
            packed[index / 6] |= u32::from(gpc) << ((index % 6) * 5);
        }
        let shift = tpcs.leading_zeros() - (u32::BITS - 5);
        let normalized = tpcs << shift;
        let mod_first = (32 % normalized) << 24;
        let mut mod_other = 0;
        for index in 0..6 {
            mod_other |= ((1 << (index + 6)) % normalized) << (index * 5);
        }
        let tile_config = tpcs << 8 | Self::tile_row(tpcs);
        guard.write(0x418bb8, tile_config)?;
        guard.write(
            0x41bfd0,
            tile_config | normalized << 16 | shift << 21 | mod_first,
        )?;
        guard.write(0x41bfe4, mod_other)?;
        guard.write(0x4078bc, tile_config)?;
        for (index, value) in packed.into_iter().enumerate() {
            for register in [0x418b08, 0x41bf00, 0x40780c] {
                guard.write(register + index as u32 * 4, value)?;
            }
        }
        Ok(())
    }

    #[inline(never)]
    fn initialize_exceptions(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        for (register, value) in [
            (0x400100, u32::MAX),
            (0x40013c, u32::MAX),
            (0x400124, 2),
            (0x409c24, 0x000e_0002),
            (0x405848, 0xc000_0000),
        ] {
            guard.write(register, value)?;
        }
        set_bits(guard, 0x40584c, 1)?;

        for register in [0x404000, 0x404600, 0x408030, 0x406018, 0x404490] {
            guard.write(register, 0xc000_0000)?;
        }
        guard.write(0x407020, 0x4000_0000)?;
        guard.write(0x405840, 0xc000_0000)?;
        guard.write(0x405844, 0x00ff_ffff)?;
        set_bits(guard, 0x419cc0, 8)?;
        for gpc in 0..self.gpcs {
            for tpc in 0..self.tpcs[gpc] {
                guard.write(gpc_register(gpc, 0x448c + tpc * 0x800), 0xc000_0000)?;
            }
        }
        for gpc in 0..self.gpcs {
            if self.tpc_masks[gpc] != 0 {
                guard.write(gpc_register(gpc, 0x3038), 0xc000_0000)?;
            }
        }
        for gpc in 0..self.gpcs {
            for offset in [0x420, 0x900, 0x1028, 0x824] {
                guard.write(gpc_register(gpc, offset), 0xc000_0000)?;
            }
            for tpc in 0..self.tpcs[gpc] {
                let base = gpc_register(gpc, 0x4000 + tpc * 0x800);
                for (offset, value) in [
                    (0x508, u32::MAX),
                    (0x50c, u32::MAX),
                    (0x224, 0xc000_0000),
                    (0x084, 0xc000_0000),
                    (0x430, 0xc000_0000),
                    (0x644, 0x00df_fffe),
                    (0x64c, 0x105),
                ] {
                    guard.write(base + offset, value)?;
                }
            }
            guard.write(gpc_register(gpc, 0x2c90), u32::MAX)?;
            guard.write(gpc_register(gpc, 0x2c94), u32::MAX)?;
        }
        for rop in 0..self.rops {
            let base = 0x410000 + rop * 0x400;
            guard.write(base + 0x144, 0x4000_0000)?;
            guard.write(base + 0x070, 0x4000_0000)?;
            guard.write(base + 0x204, u32::MAX)?;
            guard.write(base + 0x208, u32::MAX)?;
        }
        for register in [0x400108, 0x400138, 0x400118, 0x400130, 0x40011c, 0x400134] {
            guard.write(register, u32::MAX)?;
        }
        Ok(())
    }
}
