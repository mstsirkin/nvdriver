//! GP107 CLK frequency-controller descriptors from the VBIOS.

use super::{
    gp107_clock_domains::ClockDomains, gp107_voltage, pmu_pmgr::write_boardobjgrp_e32_header,
    rom_bit,
};
use nv_rs_abi::NvStatus;

const HEADER_BYTES: usize = 0x20;
const RECORD_BYTES: usize = 0xe0;
pub const GROUP_BYTES: usize = HEADER_BYTES + 32 * RECORD_BYTES;

/// Serialize the legacy one-rail frequency-controller table parsed by
/// _nv000184rm and uploaded by _nv019994rm. Additional controller modes
/// and nonzero optional gains are outside this table format.
pub fn serialize_group(
    rom: &[u8],
    domains: &ClockDomains<'_>,
    out: &mut [u8],
) -> Result<(), NvStatus> {
    if out.len() != GROUP_BYTES {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let bit = rom_bit::locate(rom, 0).map_err(|_| NvStatus::INVALID_ARGUMENT)?;
    if bit.status != NvStatus::OK {
        return Err(bit.status);
    }
    let clock = gp107_voltage::token_v2(rom, bit.offset, rom_bit::BitTokenId::Clock)?;
    let (header, records, stride) = gp107_voltage::table_v10(rom, clock, 0x18, 6, 42)?;
    if header.len() != 6 || stride != 42 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let zero = core::hint::black_box(0);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    let mut mask = 0u32;
    let mut controller_ids = 0u32;
    for (index, record) in records.chunks_exact(stride).enumerate() {
        if record[0] == 0 {
            continue;
        }
        if record[0] != 1
            || record[3] != 1
            || record[5] != 1
            || record.iter().enumerate().any(|(offset, value)| {
                *value != 0 && !matches!(offset, 0 | 1 | 2 | 3 | 5 | 0x1a | 0x1b | 0x22 | 0x26)
            })
        {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let id = 1u32
            .checked_shl(u32::from(record[2]))
            .filter(|id| controller_ids & id == 0)
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        controller_ids |= id;
        let domain = domains
            .domains()
            .find(|domain| domain.index == record[1])
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        if domain.program_range.is_none() {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let base = HEADER_BYTES + index * RECORD_BYTES;
        let row = &mut out[base..base + RECORD_BYTES];
        row[0] = 1;
        row[5] = record[2];
        row[6] = record[3];
        for (byte, value) in row[8..12].iter_mut().zip(domain.api_mask.to_le_bytes()) {
            *byte = core::hint::black_box(value);
        }
        row[0xc] = record[0x1a];
        row[0xd] = record[0x1b];
        row[0x39] = record[5];
        row[0x3a] = record[0x22];
        row[0x3e] = record[0x26];
        mask |= 1 << index;
    }
    if mask == 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    write_boardobjgrp_e32_header(out, 6, (32 - mask.leading_zeros()) as u8, mask);
    out[1] = u8::MAX;
    out[0xc] = header[4];
    out[0xd] = header[5];
    Ok(())
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    #[ignore = "requires the board ROM and the NVIDIA PMU controller group"]
    fn gp107_frequency_controllers_match_stock() {
        let rom = std::fs::read(std::env::var("GP107_BOARD_ROM").unwrap()).unwrap();
        let captures =
            std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let stock = std::fs::read(captures.join("group_0d_06_07cfa0.bin")).unwrap();
        let domains = ClockDomains::from_rom(&rom).unwrap();
        let mut actual = [0u8; GROUP_BYTES];
        assert_eq!(serialize_group(&rom, &domains, &mut actual), Ok(()));
        assert_eq!(actual.len(), stock.len());
        for (offset, (actual, stock)) in actual.into_iter().zip(stock).enumerate() {
            assert_eq!(actual, stock, "Controller at {offset:#x}");
        }
    }
}
