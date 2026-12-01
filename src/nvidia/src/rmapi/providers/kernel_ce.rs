//! Copy-engine topology as the information controls see it: which logical copy engines
//! (LCE) are stubbed, and the engine list that follows from it.
//!
//! Original (580.178.04, GV100), executed by `tools/check_rmapi_binary.py` (cases
//! `gpu-slice3c-*`) with the copy-engine stage bodies of the first open in front of the
//! handler: OBJCE StatePreInitLocked `_nv019109rm`, KernelCE StateInitLocked
//! `_nv039835rm`, OBJCE StateInitUnlocked `_nv019107rm`, OBJCE StatePreLoad `_nv019113rm`
//! and KernelCE StateLoad `_nv039837rm` (HAL +0x120). The Load of the shim owner calls
//! `_nv039840rm` (kceTopLevelPceLceMappingsUpdate), which issues the internal control
//! 0x20802a0d (`_nv057499rm` -> `_nv057498rm` -> OBJCE HAL +0x2b8 `_nv019124rm`); that
//! ends in the class-database pass `_nv019120rm` (OBJCE HAL +0x2a8), read at instruction
//! level:
//!
//! * for LCE `i`, `no_pce` is true when no PCE2LCE_CONFIG word (BAR0 0x104040 + 4 p,
//!   p < 9) has `i` in its low four bits;
//! * LCE 0 and 1 are the graphics copy engines: for them the LCE is kept when bit 30
//!   (shared) of GRCE_CONFIG(i) (BAR0 0x104034 + 4 i) is set, whatever `no_pce` says;
//! * a stubbed LCE gets OBJCE+0x488 = 1 and its class records (engine descriptor
//!   0x793ceb00 | i) are deleted; KernelCE mirrors the byte at +0x24d (`_nv039842rm`).
//!
//! `gpuUpdateEngineTable` `_nv031235rm` then lists every engine of its static table that
//! still owns a class record, and 0x20800170 (`_nv057800rm`) reports the list converted to
//! NV2080 engine types (`_nv030671rm`).
//!
//! What this module covers is the path the oracle executes: the mapping update with no
//! NVLink topology (KernelNvlink absent, so `_nv039739rm` answers NOT_SUPPORTED and the
//! physical side derives everything from the registers as it finds them). With KernelNvlink
//! present the original first rewrites the registers from its auto-configuration table
//! (`.data` records of 0xd4 bytes keyed by the NVLink topology); the result is again read
//! back from the same registers, so the rule above still describes the state, but the
//! register values are then the driver's own choice. This driver programs nothing: the
//! words are whatever the registers hold when its device node is first opened.
//!
//! Not modelled: the MIG filter `_nv041750rm` and the decompression-engine substitution
//! `_nv039783rm` of the handler, neither of which changed an entry in the executed cases.
use super::class_db::{self, DisplayFuse, Stage};
use crate::rmapi::status;
use nv_rs_abi::NvStatus;

/// Physical copy engines of a GV100 (OBJCE HAL +0x338 `_nv018952rm`).
pub const PCE_COUNT: usize = 9;
/// Graphics copy engines (OBJCE HAL +0x330).
pub const GRCE_COUNT: usize = 2;
/// Logical copy engines the GPU object constructs (GPU+0xdf4).
pub const LCE_COUNT: usize = 9;
/// BAR0 offsets, in the order the kernel adapter reads them: PCE2LCE_CONFIG(0..9), then
/// GRCE_CONFIG(0..2).
pub const REGISTERS: [u32; PCE_COUNT + GRCE_COUNT] = [
    0x10_4040, 0x10_4044, 0x10_4048, 0x10_404c, 0x10_4050, 0x10_4054, 0x10_4058, 0x10_405c,
    0x10_4060, 0x10_4034, 0x10_4038,
];
const GRCE_SHARED: u32 = 1 << 30;
/// Size of 0x20800170 `NV2080_CTRL_GPU_GET_ENGINES_V2_PARAMS`: a count and 84 types.
pub const ENGINES_BYTES: usize = 340;

/// The PCE-LCE words of the first copy-engine shim as read from the GPU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CeMapping {
    pub pce2lce: [u32; PCE_COUNT],
    pub grce: [u32; GRCE_COUNT],
}

impl CeMapping {
    /// From the values of [`REGISTERS`]. A word with the pattern the bus returns for a
    /// register that did not answer (0xbadxxxxx) makes the mapping unknown.
    pub fn from_registers(values: &[u32; PCE_COUNT + GRCE_COUNT]) -> Option<Self> {
        if values.iter().any(|value| value >> 20 == 0xbad) {
            return None;
        }
        let mut mapping = Self {
            pce2lce: [0; PCE_COUNT],
            grce: [0; GRCE_COUNT],
        };
        mapping.pce2lce.copy_from_slice(&values[..PCE_COUNT]);
        mapping.grce.copy_from_slice(&values[PCE_COUNT..]);
        Some(mapping)
    }
    /// `_nv019120rm`: bit i set when LCE i is stubbed.
    pub fn stubbed(&self) -> u32 {
        let mut mask = 0;
        for lce in 0..LCE_COUNT {
            let no_pce = self.pce2lce.iter().all(|word| word & 0xf != lce as u32);
            let stub = if lce < GRCE_COUNT {
                no_pce && self.grce[lce] & GRCE_SHARED == 0
            } else {
                no_pce
            };
            mask |= u32::from(stub) << lce;
        }
        mask
    }
}

/// The class database after KernelCE StateLoad.
pub fn stage(fuse: DisplayFuse, mapping: &CeMapping) -> Stage {
    Stage::Loaded(fuse, mapping.stubbed())
}

/// The static table `_nv031235rm` walks (`.rodata`, 16-byte records): RM engine type,
/// engine descriptor (class id << 8 | instance), valid byte, and the NV2080 engine type
/// `_nv030671rm` converts the RM type to.
#[rustfmt::skip]
pub static ENGINE_TABLE: [(u32, u32, bool, u32); 57] = [
    (0x1, 0xd334df00, true, 0x1),
    (0x2, 0xd334df01, true, 0x2),
    (0x3, 0xd334df02, true, 0x3),
    (0x4, 0xd334df03, true, 0x4),
    (0x5, 0xd334df04, true, 0x5),
    (0x6, 0xd334df05, true, 0x6),
    (0x7, 0xd334df06, true, 0x7),
    (0x8, 0xd334df07, true, 0x8),
    (0x9, 0x793ceb00, true, 0x9),
    (0xa, 0x793ceb01, true, 0xa),
    (0xb, 0x793ceb02, true, 0xb),
    (0xc, 0x793ceb03, true, 0xc),
    (0xd, 0x793ceb04, true, 0xd),
    (0xe, 0x793ceb05, true, 0xe),
    (0xf, 0x793ceb06, true, 0xf),
    (0x10, 0x793ceb07, true, 0x10),
    (0x11, 0x793ceb08, true, 0x11),
    (0x12, 0x793ceb09, true, 0x12),
    (0x13, 0x793ceb0a, true, 0x34),
    (0x14, 0x793ceb0b, true, 0x35),
    (0x15, 0x793ceb0c, true, 0x36),
    (0x16, 0x793ceb0d, true, 0x37),
    (0x17, 0x793ceb0e, true, 0x38),
    (0x18, 0x793ceb0f, true, 0x39),
    (0x19, 0x793ceb10, true, 0x3a),
    (0x1a, 0x793ceb11, true, 0x3b),
    (0x1b, 0x793ceb12, true, 0x3c),
    (0x1c, 0x793ceb13, true, 0x3d),
    (0x1d, 0x8f99e100, true, 0x13),
    (0x1e, 0x8f99e101, true, 0x14),
    (0x1f, 0x8f99e102, true, 0x15),
    (0x20, 0x8f99e103, true, 0x16),
    (0x21, 0x8f99e104, true, 0x17),
    (0x22, 0x8f99e105, true, 0x18),
    (0x23, 0x8f99e106, true, 0x19),
    (0x24, 0x8f99e107, true, 0x1a),
    (0x2e, 0x8dd91100, true, 0x23),
    (0x25, 0xe97b6c00, true, 0x1b),
    (0x26, 0xe97b6c01, true, 0x1c),
    (0x27, 0xe97b6c02, true, 0x1d),
    (0x28, 0xe97b6c03, true, 0x3f),
    (0x2d, 0x95a6f500, true, 0x22),
    (0x31, 0x28c40800, true, 0x26),
    (0x36, 0x2b3a5400, true, 0x2b),
    (0x37, 0x2b3a5401, true, 0x2c),
    (0x38, 0x2b3a5402, true, 0x2d),
    (0x39, 0x2b3a5403, true, 0x2e),
    (0x3a, 0x2b3a5404, true, 0x2f),
    (0x3b, 0x2b3a5405, true, 0x30),
    (0x3c, 0x2b3a5406, true, 0x31),
    (0x3d, 0x2b3a5407, true, 0x32),
    (0x3e, 0xdd7bab00, true, 0x33),
    (0x3f, 0xdd7bab01, true, 0x3e),
    (0x33, 0x23486d00, false, 0x28),
    (0x34, 0xf3d72200, false, 0x29),
    (0x35, 0x8a20bf00, false, 0x2a),
    (0x32, 0xf3e15500, false, 0x27),
];

/// 0x20800170 `NV2080_CTRL_CMD_GPU_GET_ENGINES_V2`: the count, then one NV2080 engine type
/// for each valid table entry whose engine descriptor still owns a class record. Words
/// after the list are not written.
pub fn engines(stage: Stage, params: &mut [u8]) -> NvStatus {
    let mut count = 0usize;
    // By reference: iterating the table by value copies it with a memcpy call, which the
    // kernel build of this crate does not link.
    for (_, descriptor, valid, reported) in ENGINE_TABLE.iter() {
        if !valid || !class_db::records(stage).any(|(_, engine)| engine == *descriptor) {
            continue;
        }
        let offset = 4 + 4 * count;
        if offset + 4 > params.len() {
            return status::INVALID_STATE;
        }
        params[offset..offset + 4].copy_from_slice(&reported.to_le_bytes());
        count += 1;
    }
    params[..4].copy_from_slice(&(count as u32).to_le_bytes());
    status::OK
}

/// 0x20800170 lists these NV2080 engine types in order on the GP107 P2000.
pub fn gp107_p2000_engines(params: &mut [u8]) -> NvStatus {
    const ENGINES: [u32; 9] = [1, 9, 10, 11, 12, 0x13, 0x1b, 0x22, 0x26];
    if params.len() < ENGINES_BYTES {
        return status::INVALID_ARGUMENT;
    }
    params[..4].copy_from_slice(&(ENGINES.len() as u32).to_le_bytes());
    for (word, &engine) in params[4..]
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(ENGINES.iter())
    {
        *word = core::hint::black_box(engine).to_le_bytes();
    }
    status::OK
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn traced_board_stubs_only_the_last_engine() {
        // First reads of the physical transcript of 0000:b3:00.0.
        let mapping = CeMapping {
            pce2lce: [2, 3, 4, 4, 5, 5, 6, 7, 0xf],
            grce: [0x4000_0004, 0x4000_0005],
        };
        assert_eq!(mapping.stubbed(), 0x100);
        let fuse = DisplayFuse { jtag: 0xa, fuse: 1 };
        let mut block = [0xa5u8; ENGINES_BYTES];
        assert_eq!(engines(stage(fuse, &mapping), &mut block), status::OK);
        let word =
            |index: usize| u32::from_le_bytes(block[4 * index..4 * index + 4].try_into().unwrap());
        assert_eq!(word(0), 15);
        assert_eq!(
            (word(1), word(2), word(9), word(10), word(15)),
            (1, 9, 0x10, 0x13, 0x26)
        );
        assert_eq!(word(16), 0xa5a5_a5a5);
    }
    #[test]
    fn unanswered_register_gives_no_mapping() {
        let mut values = [0u32; PCE_COUNT + GRCE_COUNT];
        assert!(CeMapping::from_registers(&values).is_some());
        values[3] = 0xbad0_0200;
        assert!(CeMapping::from_registers(&values).is_none());
    }
}
