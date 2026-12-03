//! GP107 PMU frequency-locked loop descriptors from BIT C v2.

use super::{
    gp107_clock_domains::ClockDomains, gp107_voltage, pmu_pmgr::write_boardobjgrp_e32_header,
    rom_bit,
};
use nv_rs_abi::NvStatus;

const HEADER_BYTES: usize = 0x30;
const RECORD_BYTES: usize = 0x40;
pub const GROUP_BYTES: usize = HEADER_BYTES + 32 * RECORD_BYTES;
// GP107 _nv020616rm initializes a 450 mV LUT and uses the chip's 10 mV step.
pub const LUT_MIN_UV: u32 = 450_000;
pub const LUT_STEP_UV: u32 = 10_000;
pub const LUT_POINTS: u8 = (800_000 / LUT_STEP_UV) as u8;
const MAX_COEFFICIENT: u16 = 0x1ff;

#[derive(Clone, Copy, Eq, PartialEq)]
pub struct FllScale {
    reference_mhz: u32,
    divisor: u32,
}

impl FllScale {
    pub fn coefficient_mhz(self, coefficient: u16) -> u32 {
        (u64::from(coefficient) * u64::from(self.reference_mhz) / u64::from(self.divisor)) as u32
    }

    /// Largest FLL output that does not exceed the requested whole MHz.
    pub fn round_down(self, target_mhz: u16) -> u32 {
        let divisor = u64::from(self.divisor);
        let reference = u64::from(self.reference_mhz);
        let limit = (u64::from(target_mhz) + 1) * divisor;
        // Truncating the quotient permits any numerator strictly below limit.
        let coefficient = ((limit - 1) / reference).min(u64::from(MAX_COEFFICIENT));
        self.coefficient_mhz(coefficient as u16)
    }
}

pub fn frequency_scale(
    group: &[u8],
    domain: u32,
    controller: Option<u8>,
) -> Result<FllScale, NvStatus> {
    if group.len() != GROUP_BYTES || group[..3] != [1, 1, 4] {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let mut scale = None;
    for row in group[HEADER_BYTES..].as_chunks::<RECORD_BYTES>().0 {
        let mask = u32::from_le_bytes([row[0x10], row[0x11], row[0x12], row[0x13]]);
        if row[0] != 1 || mask != domain || controller.is_some_and(|id| row[4] != id) {
            continue;
        }
        // Falcon 0x216d7 populates the operands read by the FLL frequency
        // converters at 0x23811 and 0x238bb.
        let reference_mhz = u32::from(u16::from_le_bytes([row[0xa], row[0xb]]));
        let divisor = u32::from(row[5]) * u32::from(u16::from_le_bytes([row[0xc], row[0xd]]));
        if reference_mhz == 0 || divisor == 0 || row[0x25] != 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let value = FllScale {
            reference_mhz,
            divisor,
        };
        if scale.is_some_and(|other| other != value) {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        scale = Some(value);
    }
    scale.ok_or(NvStatus::NOT_SUPPORTED)
}

fn write(out: &mut [u8], offset: usize, bytes: &[u8]) {
    for (target, source) in out[offset..offset + bytes.len()].iter_mut().zip(bytes) {
        *target = core::hint::black_box(*source);
    }
}

/// Serialize the Pascal FLL controller table. Two GPCs share their
/// LUT through the first matching controller in the domain.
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
    let (header, records, stride) = gp107_voltage::table_v10(rom, clock, 0x10, 6, 15)?;
    if header.len() != 6 || stride != 15 || header[4..6] != [0, 0] {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let zero = core::hint::black_box(0);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    let mut mask = 0u32;
    let mut masters = 0u32;
    let mut dvco_1x = 0u32;
    let mut controller_ids = 0u32;
    let mut domain_master = [u8::MAX; 32];
    let mut broadcast = [0u32; 32];
    for (index, record) in records.chunks_exact(stride).enumerate() {
        if record[0] == 0 {
            continue;
        }
        if record[0] != 1
            || record[5] == u8::MAX
            || record[6] == u8::MAX
            || record[7] & 0x1f == 0
            || record[8] != 0
            || record[11..13] == [0, 0]
        {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let domain_index = record[1] & 0x1f;
        // These are the GP107 GPC2CLK, XBAR2CLK and SYS2CLK FLLs.
        if !matches!(domain_index, 0 | 1 | 3) {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let domain = domains
            .domains()
            .find(|d| d.index == domain_index)
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        let id_bit = 1u32
            .checked_shl(u32::from(record[2]))
            .filter(|id| controller_ids & id == 0)
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        controller_ids |= id_bit;
        let bit = 1 << index;
        mask |= bit;
        let master = &mut domain_master[usize::from(domain_index)];
        if *master == u8::MAX {
            *master = index as u8;
            masters |= bit;
        }
        broadcast[usize::from(*master)] |= bit;

        let base = HEADER_BYTES + index * RECORD_BYTES;
        let row = &mut out[base..base + RECORD_BYTES];
        row[0] = 1;
        row[4] = record[2];
        row[5] = record[7] & 0x1f;
        row[6] = record[5];
        row[7] = record[6];
        write(row, 0xa, &record[11..13]);
        row[0xc] = 1;
        write(row, 0x10, &domain.api_mask.to_le_bytes());
        row[0x14] = record[3] & 3;
        row[0x16] = (record[3] >> 2) & 0xf;
        row[0x1c] = 1; // Fixed-frequency regime until firmware activation.
        write(row, 0x1e, &record[13..15]);
        row[0x20] = record[9];
        row[0x22] = record[10];
        row[0x23] = (record[7] >> 5) & 1;
        row[0x24] = 1;
        dvco_1x |= u32::from(row[0x23]) << index;
    }
    if mask == 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    for (index, attached) in broadcast.into_iter().enumerate() {
        if attached != 0 {
            write(
                out,
                HEADER_BYTES + index * RECORD_BYTES + 0x28,
                &attached.to_le_bytes(),
            );
        }
    }
    write_boardobjgrp_e32_header(out, 4, (32 - mask.leading_zeros()) as u8, mask);
    out[1] = 1;
    write(out, 0xc, &masters.to_le_bytes());
    write(out, 0x10, &LUT_STEP_UV.to_le_bytes());
    write(out, 0x14, &LUT_MIN_UV.to_le_bytes());
    out[0x18] = LUT_POINTS;
    write(out, 0x1c, &mask.to_le_bytes());
    write(out, 0x20, &dvco_1x.to_le_bytes());
    Ok(())
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    fn fll_round_down_respects_the_frequency_grid() {
        let scale = FllScale {
            reference_mhz: 405,
            divisor: 16,
        };
        assert_eq!(scale.round_down(6), 0);
        assert_eq!(scale.round_down(25), 25);
        assert_eq!(scale.round_down(50), 50);

        let scale = FllScale {
            reference_mhz: 20,
            divisor: 30,
        };
        // The first excluded coefficient (9) gives 6 MHz.
        assert_eq!(scale.round_down(5), 5);
    }

    #[test]
    fn fll_round_down_stays_within_the_readback_field() {
        let scale = FllScale {
            reference_mhz: 20,
            divisor: 10,
        };
        assert_eq!(scale.round_down(1020), 1020);
        assert_eq!(scale.round_down(1022), 1022);
        assert_eq!(scale.round_down(1024), 1022);
        assert_eq!(scale.round_down(u16::MAX), 1022);
    }

    #[test]
    #[ignore = "requires the board ROM and the NVIDIA FLL group"]
    fn gp107_fll_group_matches_stock() {
        let rom = std::fs::read(std::env::var("GP107_BOARD_ROM").unwrap()).unwrap();
        let captures =
            std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let stock = std::fs::read(captures.join("group_0d_04_07ebc0.bin")).unwrap();
        let domains = ClockDomains::from_rom(&rom).unwrap();
        let mut actual = [0u8; GROUP_BYTES];
        assert_eq!(serialize_group(&rom, &domains, &mut actual), Ok(()));
        assert_eq!(actual.len(), stock.len());
        for (offset, (actual, stock)) in actual.into_iter().zip(stock).enumerate() {
            assert_eq!(actual, stock, "FLL at {offset:#x}");
        }
        for (mask, id, coefficient, mhz) in [
            (0x1000, 3, 96, 2430),
            (0x1000, 4, 96, 2430),
            (0x4000, 2, 94, 2379),
            (0x8000, 0, 86, 2176),
        ] {
            let scale = frequency_scale(&actual, mask, Some(id)).unwrap();
            assert_eq!(scale.coefficient_mhz(coefficient), mhz);
        }
    }
}
