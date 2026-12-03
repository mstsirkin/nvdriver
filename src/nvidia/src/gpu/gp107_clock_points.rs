//! GP107 CLK voltage/frequency point input and status groups.

use super::{
    gp107_clock_domains::ClockDomains,
    gp107_clock_fll::{LUT_MIN_UV, LUT_POINTS, LUT_STEP_UV},
    gp107_clock_programs::{ClockPrograms, VfSource},
};
use nv_rs_abi::NvStatus;

const HEADER_BYTES: usize = 0x110;
pub(super) const VF_POINT_CAPACITY: usize = 2048;
const RECORD_BYTES: usize = 0x20;
pub const GROUP_BYTES: usize = HEADER_BYTES + VF_POINT_CAPACITY * RECORD_BYTES;
const STATUS_RECORD_BYTES: usize = 0xa0;
pub const STATUS_BYTES: usize = HEADER_BYTES + VF_POINT_CAPACITY * STATUS_RECORD_BYTES;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct VfPair {
    pub frequency_mhz: u16,
    pub voltage_uv: u32,
}

/// Build the first class-05 surface from the same program ranges the
/// class-02 group references. The Pascal firmware evaluates these inputs.
pub fn serialize_group(
    programs: &ClockPrograms<'_>,
    domains: &ClockDomains<'_>,
    out: &mut [u8],
) -> Result<(), NvStatus> {
    if out.len() != GROUP_BYTES {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let zero = core::hint::black_box(0);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    let mut count = 0u16;
    programs.visit_vf_programs(domains, LUT_POINTS, |program| {
        if program.first != count
            || program.last < program.first
            || usize::from(program.last) >= VF_POINT_CAPACITY
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        for index in program.first..=program.last {
            let position = HEADER_BYTES + usize::from(index) * RECORD_BYTES;
            let row = &mut out[position..position + RECORD_BYTES];
            match program.source {
                VfSource::FllVoltage => {
                    let value = LUT_MIN_UV + u32::from(index - program.first) * LUT_STEP_UV;
                    row[0] = 3;
                    for (byte, value) in row[8..12].iter_mut().zip(value.to_le_bytes()) {
                        *byte = core::hint::black_box(value);
                    }
                }
                VfSource::Frequency { max_mhz, step_mhz } => {
                    let frequency = (program.last - index)
                        .checked_mul(u16::from(step_mhz))
                        .and_then(|difference| max_mhz.checked_sub(difference))
                        .ok_or(NvStatus::INVALID_ARGUMENT)?;
                    row[0] = 2;
                    let [lo, hi] = frequency.to_le_bytes();
                    row[6] = lo;
                    row[7] = hi;
                }
            }
            out[8 + usize::from(index / 8)] |= 1 << (index % 8);
        }
        count = program.last + 1;
        Ok(())
    })?;
    if count == 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    out[0] = 5; // E2048
    out[1] = u8::MAX;
    out[2] = 5; // CLK VF_POINT
    let [lo, hi] = count.to_le_bytes();
    out[4] = lo;
    out[5] = hi;
    Ok(())
}

/// Initialize the separate class-05 surface used to read computed points.
/// The firmware receives the same object mask and fills the status rows.
pub fn serialize_status(request: &[u8], out: &mut [u8]) -> Result<(), NvStatus> {
    if request.len() != GROUP_BYTES || out.len() != STATUS_BYTES || request[..3] != [5, 0xff, 5] {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let zero = core::hint::black_box(0);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    for (target, source) in out[..HEADER_BYTES].iter_mut().zip(request) {
        *target = core::hint::black_box(*source);
    }
    Ok(())
}

/// Read an enabled point from the separate PMU status surface.
pub fn evaluated_point(status: &[u8], index: usize) -> Result<VfPair, NvStatus> {
    if status.len() != STATUS_BYTES || status[..3] != [5, 0xff, 5] || index >= VF_POINT_CAPACITY {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    if status[8 + index / 8] & (1 << (index % 8)) == 0 {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let start = HEADER_BYTES + index * STATUS_RECORD_BYTES;
    let row = &status[start..start + STATUS_RECORD_BYTES];
    // Both Pascal VF point types return the same pair (Falcon 0x2ada7).
    if !matches!(row[0], 2 | 3) {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let frequency_mhz = u16::from_le_bytes([row[12], row[13]]);
    let voltage_uv = u32::from_le_bytes([row[16], row[17], row[18], row[19]]);
    if frequency_mhz == 0 || voltage_uv == 0 {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    Ok(VfPair {
        frequency_mhz,
        voltage_uv,
    })
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    #[ignore = "requires the board ROM and the NVIDIA voltage-frequency groups"]
    fn gp107_vf_groups_match_stock() {
        let rom = std::fs::read(std::env::var("GP107_BOARD_ROM").unwrap()).unwrap();
        let captures =
            std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let domains = ClockDomains::from_rom(&rom).unwrap();
        let programs = ClockPrograms::from_rom(&rom).unwrap();
        let mut command = std::vec![0u8; GROUP_BYTES];
        let mut status = std::vec![0u8; STATUS_BYTES];
        assert_eq!(serialize_group(&programs, &domains, &mut command), Ok(()));
        assert_eq!(serialize_status(&command, &mut status), Ok(()));
        for (name, actual) in [
            ("group_0d_05_08a370.bin", command),
            ("group_0d_05_0b8c50.bin", status),
        ] {
            let stock = std::fs::read(captures.join(name)).unwrap();
            assert_eq!(actual.len(), stock.len());
            for (offset, (actual, stock)) in actual.into_iter().zip(stock).enumerate() {
                assert_eq!(actual, stock, "{name} at {offset:#x}");
            }
        }
    }

    #[test]
    #[ignore = "requires the NVIDIA evaluated voltage-frequency surface"]
    fn gp107_vf_status_matches_stock() {
        let path = std::env::var_os("GP107_STOCK_VF_STATUS").unwrap();
        let status = std::fs::read(path).unwrap();
        for (index, frequency_mhz, voltage_uv) in [
            (0, 607, 450_000),
            (30, 2480, 750_000),
            (79, 3619, 1_243_750),
            (80, 405, 600_000),
            (91, 1325, 793_750),
        ] {
            assert_eq!(
                evaluated_point(&status, index),
                Ok(VfPair {
                    frequency_mhz,
                    voltage_uv,
                })
            );
        }
        assert_eq!(
            evaluated_point(&status, 92),
            Err(NvStatus::INVALID_ARGUMENT)
        );
    }
}
