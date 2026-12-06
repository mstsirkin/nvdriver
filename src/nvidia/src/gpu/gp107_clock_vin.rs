//! GP107 CLK VIN group. The voltage-sense calibration comes from the
//! VBIOS and the matching on-board fuse revision.

use super::{gp107_voltage, pmu_pmgr::write_boardobjgrp_e32_header, rom_bit};
use nv_rs_abi::NvStatus;

const HEADER_BYTES: usize = 0x30;
const RECORD_BYTES: usize = 0x40;
pub const GROUP_BYTES: usize = HEADER_BYTES + 32 * RECORD_BYTES;

/// The read-only Pascal VIN fuse words, captured under the card's lease.
pub struct Fuses {
    pub revision: u32,
    pub gpc0: u32,
    pub gpc1: u32,
    pub shared: u32,
    pub sram: u32,
}

impl Fuses {
    fn calibration(&self, id: u8) -> Result<(u32, u32), NvStatus> {
        let delta = match id {
            0 => self.shared,
            3 => 0,
            4 => self.gpc1,
            10 => self.sram,
            _ => return Err(NvStatus::NOT_SUPPORTED),
        };
        if super::gr_golden::is_pri_error(self.gpc0) || super::gr_golden::is_pri_error(delta) {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        let slope = (self.gpc0 & 0x3fff) * 1000 / 1024;
        let intercept = ((self.gpc0 >> 14) & 0x3fff) * 250;
        let slope_delta = (delta & 0x7ff) * 1000 / 1024;
        let intercept_delta = if id == 10 {
            ((delta >> 12) & 0x3ff) * 500
        } else {
            ((delta >> 12) & 0x3ff) * 250
        };
        let apply = |base: u32, amount: u32, negative: bool| {
            (if negative {
                base.checked_sub(amount)
            } else {
                base.checked_add(amount)
            })
            .filter(|value| *value != 0)
            .ok_or(NvStatus::INVALID_ARGUMENT)
        };
        Ok((
            apply(slope, slope_delta, delta & (1 << 11) != 0)?,
            apply(intercept, intercept_delta, delta & (1 << 22) != 0)?,
        ))
    }
}

fn write_u32(row: &mut [u8], offset: usize, value: u32) {
    for (byte, value) in row[offset..offset + 4].iter_mut().zip(value.to_le_bytes()) {
        *byte = core::hint::black_box(value);
    }
}

/// Serialize the board's VIN sensors and the FLL sharing masks. The
/// supported version uses calibrated logic-rail VIN sensors and a
/// single FLL descriptor table. Unsupported revisions fail before use.
pub fn serialize_group(rom: &[u8], fuses: &Fuses, out: &mut [u8]) -> Result<(), NvStatus> {
    if out.len() != GROUP_BYTES || super::gr_golden::is_pri_error(fuses.revision) {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let bit = rom_bit::locate(rom, 0).map_err(|_| NvStatus::INVALID_ARGUMENT)?;
    if bit.status != NvStatus::OK {
        return Err(bit.status);
    }
    let clock = gp107_voltage::token_v2(rom, bit.offset, rom_bit::BitTokenId::Clock)?;
    let (vin_header, vin, vin_stride) = gp107_voltage::table_v10(rom, clock, 0x14, 9, 3)?;
    let (_, fll, fll_stride) = gp107_voltage::table_v10(rom, clock, 0x10, 6, 15)?;
    if vin_stride != 3 || fll_stride != 15 || u32::from(vin_header[4] & 7) != fuses.revision & 3 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let zero = core::hint::black_box(0);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    let mut shared = [0u32; 32];
    let mut fll_ids = 0u32;
    for record in fll.chunks_exact(fll_stride).filter(|row| row[0] != 0) {
        let bit = 1u32
            .checked_shl(u32::from(record[2]))
            .filter(|bit| fll_ids & bit == 0)
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        fll_ids |= bit;
        for idx in [record[5], record[6]] {
            let index = usize::from(idx) * vin_stride;
            if vin.get(index).is_none_or(|kind| *kind == 0) {
                return Err(NvStatus::INVALID_ARGUMENT);
            }
            shared[usize::from(idx)] |= bit;
        }
    }
    let mut vin_ids = 0u32;
    let mut mask = 0u32;
    for (index, record) in vin.chunks_exact(vin_stride).enumerate() {
        if record[0] == 0 {
            continue;
        }
        if record[0] != 1 || record[1] != 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let bit = 1u32
            .checked_shl(u32::from(record[2]))
            .filter(|bit| vin_ids & bit == 0)
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        vin_ids |= bit;
        let (slope, intercept) = fuses.calibration(record[2])?;
        let start = HEADER_BYTES + index * RECORD_BYTES;
        let row = &mut out[start..start + RECORD_BYTES];
        row[0] = 1;
        row[4] = record[2];
        row[7] = 1;
        write_u32(row, 8, shared[index]);
        write_u32(row, 0x18, slope);
        write_u32(row, 0x1c, intercept);
        mask |= 1 << index;
    }
    if mask == 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    write_boardobjgrp_e32_header(out, 3, (32 - mask.leading_zeros()) as u8, mask);
    out[1] = 3;
    out[0xc] = (vin_header[4] >> 3) & 1;
    out[0xd] = 1;
    write_u32(out, 0x10, mask);
    Ok(())
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    #[ignore = "requires the board ROM, VIN fuse snapshot and a PMU capture from NVIDIA's driver"]
    fn gp107_vin_group_matches_stock() {
        let mut rom = std::fs::read(std::env::var("GP107_BOARD_ROM").unwrap()).unwrap();
        let captures =
            std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let capture = std::fs::read(captures.join("group_0d_03_079500.bin")).unwrap();
        let fuses = Fuses {
            revision: 1,
            gpc0: 0x01a3_6747,
            gpc1: 0x0001_a835,
            shared: 0x0001_9823,
            sram: 0x0042_300a,
        };
        let mut output = [0u8; GROUP_BYTES];
        assert_eq!(serialize_group(&rom, &fuses, &mut output), Ok(()));
        assert_eq!(output.len(), capture.len());
        for (offset, (actual, stock)) in output.into_iter().zip(capture).enumerate() {
            assert_eq!(actual, stock, "VIN at {offset:#x}");
        }

        let bit = rom_bit::locate(&rom, 0).unwrap();
        let clock = gp107_voltage::token_v2(&rom, bit.offset, rom_bit::BitTokenId::Clock).unwrap();
        let vin = u32::from_le_bytes(clock[0x14..0x18].try_into().unwrap()) as usize;
        rom[vin + 4] = (rom[vin + 4] & !7) | 3;
        let mut fuses = Fuses {
            revision: 3,
            ..fuses
        };
        assert_eq!(serialize_group(&rom, &fuses, &mut output), Ok(()));
        fuses.revision = u32::MAX;
        assert_eq!(
            serialize_group(&rom, &fuses, &mut output),
            Err(NvStatus::INVALID_ARGUMENT)
        );
    }
}
