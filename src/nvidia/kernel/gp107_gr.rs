//! GP107 graphics engine setup before starting the context controllers.
//! Register sequence and firmware layout references: Linux v6.8 Nouveau
//! nvkm/engine/gr/{gf100,gm200,gk20a,gp107}.c.
use core::ffi::c_void;

use crate::{clock::LinuxClock, firmware_pack::FirmwareBytes, gpu::LockedGpuRegisters};

const FIFO_ACCESS: u32 = 0x400500;
const FIFO_ACCESS_ENABLE: u32 = 0x0001_0001;
const GR_STATUS: u32 = 0x40060c;
const GR_ACTIVITY: u32 = 0x400700;
const HUB_MMU_CONTROL: u32 = 0x100c80;
const GPC_MMU_CONTROL: u32 = 0x418880;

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
        let restored = if result.is_ok() {
            fifo_access | FIFO_ACCESS_ENABLE
        } else {
            fifo_access
        };
        guard.write(FIFO_ACCESS, restored).and(result)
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
        unsafe { nv_rs_bringup_note(guard.pci_token(), 0x4c47_004d, rows.len() as u32) };
        Ok(())
    }
}
