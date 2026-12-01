//! GP107 graphics engine setup before starting the context controllers.
//! Register sequence and firmware layout references: Linux v6.8 Nouveau
//! nvkm/engine/gr/{gf100,gf117,gk104,gk20a,gm107,gm200,gp100,gp102,gp107}.c.
use core::ffi::c_void;

use crate::{clock::LinuxClock, firmware_pack::FirmwareBytes, gpu::LockedGpuRegisters};

const FIFO_ACCESS: u32 = 0x400500;
const FIFO_ACCESS_ENABLE: u32 = 0x0001_0001;
const GR_STATUS: u32 = 0x40060c;
const GR_ACTIVITY: u32 = 0x400700;
const HUB_MMU_CONTROL: u32 = 0x100c80;
const GPC_MMU_CONTROL: u32 = 0x418880;
const MAX_GPCS: usize = 2;
const MAX_TPCS_PER_GPC: u32 = 3;

extern "C" {
    fn nv_rs_os_schedule_tick();
    fn nv_rs_bringup_note(pci: *mut c_void, stage: u32, value: u32);
}

pub(crate) struct NonContextInit(FirmwareBytes);

impl NonContextInit {
    pub(crate) unsafe fn request(pci: *mut c_void) -> Result<Self, i32> {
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
        Ok(Self(data))
    }

    /// Run under the GPU register lock immediately after resetting GR. The
    /// caller owns cleanup and ensures no FIFO channels can address GR.
    #[inline(never)]
    pub(crate) fn initialize(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let fifo_access = guard.read(FIFO_ACCESS)?;
        guard.write(FIFO_ACCESS, fifo_access & !FIFO_ACCESS_ENABLE)?;
        let result = self.program(guard);
        if result.is_err() {
            guard.write(FIFO_ACCESS, fifo_access)?;
        }
        result
    }

    fn program(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        let fb_mmu = guard.read(HUB_MMU_CONTROL)?;
        guard.write(GPC_MMU_CONTROL, fb_mmu & 0xf000_1fff)?;
        guard.write(0x418890, 0)?;
        guard.write(0x418894, 0)?;
        for (hub, gpc) in [
            (0x100cc8, 0x4188b4),
            (0x100ccc, 0x4188b8),
            (0x100cc4, 0x4188b0),
        ] {
            let value = guard.read(hub)?;
            guard.write(gpc, value)?;
        }

        let (rows, _) = self.0.bytes().as_chunks::<8>();
        for row in rows {
            let address = u32::from_le_bytes([row[0], row[1], row[2], row[3]]);
            let value = u32::from_le_bytes([row[4], row[5], row[6], row[7]]);
            guard.write(address, value)?;
        }

        let mut clock = LinuxClock;
        let start = clock.monotonic_ns();
        loop {
            let _ = guard.read(GR_ACTIVITY)?;
            if guard.read(GR_STATUS)? & 1 == 0 {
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
        Ok(())
    }
}

fn gpc_register(gpc: usize, offset: u32) -> u32 {
    0x500000 + gpc as u32 * 0x8000 + offset
}

fn set_bits(guard: &mut LockedGpuRegisters, register: u32, bits: u32) -> Result<(), i32> {
    let value = guard.read(register)?;
    guard.write(register, value | bits)
}

struct Topology {
    tpcs: [u32; MAX_GPCS],
    ppc_present: [bool; MAX_GPCS],
    gpcs: usize,
    rops: u32,
}

impl Topology {
    fn read(guard: &mut LockedGpuRegisters) -> Result<Self, i32> {
        // These configuration registers pack fields. Nouveau's GP107
        // topology stores the TPC and ROP counts as eight-bit values.
        let gpc_config = guard.read(0x409604)?;
        let rop_config = guard.read(0x12006c)?;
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
        let mut ppc_present = [false; MAX_GPCS];
        for gpc in 0..gpcs {
            let tpc_config = guard.read(gpc_register(gpc, 0x2608))?;
            unsafe { nv_rs_bringup_note(pci, 0x4c47_00b2 + gpc as u32, tpc_config) };
            tpcs[gpc] = tpc_config & 0xff;
            if !(1..=MAX_TPCS_PER_GPC).contains(&tpcs[gpc]) {
                return Err(-19);
            }
            ppc_present[gpc] = guard.read(gpc_register(gpc, 0x0c30))? & 0xff != 0;
        }
        Ok(Self { tpcs, ppc_present, gpcs, rops })
    }

    /// Distribute screen tiles across the active GPCs in proportion to their
    /// TPC counts, with the largest GPC first and ties in hardware order.
    fn zcull_banks(&self, total: u32) -> u32 {
        let order = if self.tpcs[0] >= self.tpcs[1] { [0, 1] } else { [1, 0] };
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
        while tiles < total {
            for &gpc in &order[..self.gpcs] {
                if error[gpc] * 2 >= period && tiles < total {
                    packed |= banks[gpc] << (4 * tiles);
                    banks[gpc] += 1;
                    tiles += 1;
                    error[gpc] -= period;
                }
                error[gpc] += share[gpc];
            }
        }
        packed
    }

    #[inline(never)]
    fn program_raster(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        guard.write(gpc_register(0, 0x3018), 1)?;
        let total = self.tpcs.iter().sum::<u32>();
        let row = [1, 1, 2, 3, 1, 5][(total - 1) as usize];
        let zcull_limit = 0x0080_0000u32.div_ceil(total);
        guard.write(0x418980, self.zcull_banks(total))?;
        let mut pes = 0;
        for gpc in 0..self.gpcs {
            guard.write(gpc_register(gpc, 0x914), (row << 8) | self.tpcs[gpc])?;
            guard.write(gpc_register(gpc, 0x910), 0x0004_0000 | total)?;
            guard.write(gpc_register(gpc, 0x918), zcull_limit)?;
            pes |= (guard.read(gpc_register(gpc, 0xc50))? & 0xf) << (4 * gpc);
        }
        guard.write(0x41bfd4, zcull_limit)?;
        for (source, target) in [(0x100800, 0x4188ac), (0x100804, 0x41833c)] {
            let value = guard.read(source)?;
            guard.write(target, value)?;
        }
        for register in [0x408850, 0x408958] {
            let value = guard.read(register)?;
            guard.write(register, (value & !0xf) | self.rops)?;
        }
        guard.write(0x4181d0, pes)?;
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_006d, self.gpcs as u32 | total << 8) };
        Ok(())
    }

    #[inline(never)]
    fn initialize_exceptions(&self, guard: &mut LockedGpuRegisters) -> Result<(), i32> {
        for (register, value) in [
            (0x400100, u32::MAX), (0x40013c, u32::MAX), (0x400124, 2),
            (0x409c24, 0x000e_0002), (0x405848, 0xc000_0000),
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
            if self.ppc_present[gpc] {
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
                    (0x508, u32::MAX), (0x50c, u32::MAX), (0x224, 0xc000_0000),
                    (0x084, 0xc000_0000), (0x430, 0xc000_0000),
                    (0x644, 0x00df_fffe), (0x64c, 0x105),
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
