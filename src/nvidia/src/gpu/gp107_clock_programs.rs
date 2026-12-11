//! Pascal clock programs for the legacy CLK unit's class 0x02 group.

use super::{
    gp107_clock_domains::ClockDomains, gp107_clock_points::VF_POINT_CAPACITY,
    gp107_clock_vfe::ClockVfe, rom_bit,
};
use nv_rs_abi::NvStatus;

const CLASS: u8 = 0x02;
const ROM_HEADER_BYTES: usize = 8;
const ROM_PROGRAM_BYTES: usize = 27;
const ROM_SLAVES_OFFSET: usize = 13;
const ROM_VFE_INDEX_OFFSET: usize = 25;
const SLAVE_COUNT: u8 = 4;
const VF_ENTRY_COUNT: u8 = 1;

const SLOT_COUNT: usize = 255;
const HEADER_BYTES: usize = 0x30;
const PROGRAM_BYTES: usize = 0xb0;
pub const GROUP_BYTES: usize = HEADER_BYTES + SLOT_COUNT * PROGRAM_BYTES;

const MASTER_RATIO: u8 = 0;
const MASTER_TABLE: u8 = 1;
const SLAVE: u8 = 2;
const PLL: u8 = 0;
const FLL: u8 = 2;

pub struct ClockPrograms<'a> {
    records: &'a [[u8; ROM_PROGRAM_BYTES]],
}

#[derive(Clone, Copy)]
pub enum VfSource {
    Frequency { max_mhz: u16, step_mhz: u8 },
    FllVoltage,
}

#[derive(Clone, Copy)]
pub struct VfProgram {
    pub program_index: u8,
    pub first: u16,
    pub last: u16,
    pub source: VfSource,
}

fn invalid() -> NvStatus {
    NvStatus::INVALID_ARGUMENT
}

fn write_u16(out: &mut [u8], offset: usize, value: u16) {
    let [lo, hi] = value.to_le_bytes();
    out[offset] = core::hint::black_box(lo);
    out[offset + 1] = core::hint::black_box(hi);
}

fn clock_source(flags: u8) -> u8 {
    (flags >> 4) & 7
}

impl<'a> ClockPrograms<'a> {
    /// Parse the GP107 single-rail clock programming table.
    pub fn from_rom(rom: &'a [u8]) -> Result<Self, NvStatus> {
        let bit = rom_bit::locate(rom, 0).map_err(|_| invalid())?;
        if bit.status != NvStatus::OK {
            return Err(bit.status);
        }
        let token = rom_bit::find_bit_token(rom, bit.offset, rom_bit::BitTokenId::Clock)?
            .filter(|token| token.data_version == 2)
            .ok_or(NvStatus::NOT_SUPPORTED)?;
        let rom_bit::BitClockPtrs::V2 {
            clock_programming_ptr,
            ..
        } = rom_bit::parse_bit_clock_ptrs(rom, &token)?
        else {
            return Err(NvStatus::NOT_SUPPORTED);
        };
        let address = clock_programming_ptr as usize;
        let table = rom
            .get(address..)
            .filter(|_| address != 0)
            .ok_or_else(invalid)?;
        let &[0x10, 8, 13, count, 3, SLAVE_COUNT, 2, VF_ENTRY_COUNT, ..] = table else {
            return Err(NvStatus::NOT_SUPPORTED);
        };
        if count == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let records_end = ROM_HEADER_BYTES + usize::from(count) * ROM_PROGRAM_BYTES;
        let records = table
            .get(ROM_HEADER_BYTES..records_end)
            .ok_or_else(invalid)?
            .as_chunks::<ROM_PROGRAM_BYTES>()
            .0;
        for record in records {
            if record[0] & 0x0f > SLAVE
                || clock_source(record[0]) > FLL
                || record[5..ROM_SLAVES_OFFSET].iter().any(|&byte| byte != 0)
            {
                return Err(NvStatus::NOT_SUPPORTED);
            }
        }
        Ok(Self { records })
    }

    pub fn validate_vfe(&self, vfe: &ClockVfe<'_>) -> Result<(), NvStatus> {
        for record in self.records {
            let index = record[ROM_VFE_INDEX_OFFSET];
            if record[0] & 0x0f != SLAVE && index != u8::MAX && !vfe.has_equation(index) {
                return Err(NvStatus::NOT_SUPPORTED);
            }
        }
        Ok(())
    }

    pub fn slave_ratio(&self, program: u8, domain: u8) -> Option<u8> {
        let record = self.records.get(usize::from(program))?;
        if record[0] & 0x0f != MASTER_RATIO {
            return None;
        }
        record[ROM_SLAVES_OFFSET..ROM_VFE_INDEX_OFFSET]
            .as_chunks::<3>()
            .0
            .iter()
            .find(|entry| entry[0] == domain && entry[1] != 0)
            .map(|entry| entry[1])
    }

    /// Visit V/F point ranges in their PMU allocation order. The class 0x05
    /// group must use the same order, including the ranges allocated by FLL.
    pub fn visit_vf_programs(
        &self,
        domains: &ClockDomains<'_>,
        fll_point_count: u8,
        mut visitor: impl FnMut(VfProgram) -> Result<(), NvStatus>,
    ) -> Result<(), NvStatus> {
        let mut next = 0u16;
        let mut visited = [0u8; SLOT_COUNT.div_ceil(8)];
        for domain in domains.domains() {
            let Some((first, last)) = domain.program_range else {
                continue;
            };
            if first > last || usize::from(last) >= self.records.len() {
                return Err(invalid());
            }
            if domain.master_index.is_some() {
                continue;
            }
            let mut previous_max = 0u16;
            for program_index in first..=last {
                let index = usize::from(program_index);
                let record = self.records.get(index).ok_or_else(invalid)?;
                let bit = 1 << (index % 8);
                if record[0] & 0x0f == SLAVE || visited[index / 8] & bit != 0 {
                    return Err(NvStatus::NOT_SUPPORTED);
                }
                visited[index / 8] |= bit;

                let max_mhz = u16::from_le_bytes([record[1], record[2]]);
                let lower_bound = previous_max;
                previous_max = max_mhz;
                if record[ROM_VFE_INDEX_OFFSET] == u8::MAX {
                    continue;
                }
                let source = clock_source(record[0]);
                let (point_source, count) = if source == FLL {
                    (VfSource::FllVoltage, u16::from(fll_point_count))
                } else {
                    let step_mhz = if source == PLL { record[4] } else { 0 };
                    let count = if step_mhz == 0 {
                        1
                    } else {
                        let span = max_mhz
                            .checked_sub(lower_bound)
                            .and_then(|span| span.checked_sub(1))
                            .ok_or(NvStatus::NOT_SUPPORTED)?;
                        1 + span / u16::from(step_mhz)
                    };
                    (VfSource::Frequency { max_mhz, step_mhz }, count)
                };
                if count == 0 || usize::from(next) + usize::from(count) > VF_POINT_CAPACITY {
                    return Err(NvStatus::NOT_SUPPORTED);
                }
                visitor(VfProgram {
                    program_index,
                    first: next,
                    last: next + count - 1,
                    source: point_source,
                })?;
                next += count;
            }
        }
        Ok(())
    }

    pub fn serialize_group(
        &self,
        domains: &ClockDomains<'_>,
        fll_point_count: u8,
        out: &mut [u8],
    ) -> Result<(), NvStatus> {
        if out.len() != GROUP_BYTES {
            return Err(invalid());
        }
        let zero = core::hint::black_box(0);
        for byte in out.iter_mut() {
            *byte = core::hint::black_box(zero);
        }

        out[0] = CLASS;
        out[1] = u8::MAX;
        out[2] = CLASS;
        write_u16(out, 4, self.records.len() as u16);
        out[0x28] = SLAVE_COUNT;
        out[0x29] = VF_ENTRY_COUNT;
        for (index, record) in self.records.iter().enumerate() {
            out[8 + index / 8] |= 1 << (index % 8);
            let start = HEADER_BYTES + index * PROGRAM_BYTES;
            let row = &mut out[start..start + PROGRAM_BYTES];
            let usage = record[0] & 0x0f;
            row[0] = match usage {
                MASTER_RATIO => 3,
                MASTER_TABLE => 4,
                _ => 1,
            };
            row[6] = clock_source(record[0]);
            row[8] = record[1];
            row[9] = record[2];
            if row[6] == PLL {
                row[0x0a] = record[3];
                row[0x0b] = record[4];
            }
            if usage == SLAVE {
                continue;
            }
            row[0x0d] = record[0] >> 7;
            row[0x0e] = record[ROM_VFE_INDEX_OFFSET];
            // The firmware consumes a byte-sized VFE index and two aligned
            // 16-bit V/F point indices. Byte 0x0f is alignment padding.
            write_u16(row, 0x10, u16::MAX);
            write_u16(row, 0x12, u16::MAX);
            for (slot, entry) in record[ROM_SLAVES_OFFSET..ROM_VFE_INDEX_OFFSET]
                .as_chunks::<3>()
                .0
                .iter()
                .enumerate()
            {
                if usage == MASTER_RATIO {
                    let offset = 0x5d + slot * 2;
                    row[offset] = entry[0];
                    row[offset + 1] = entry[1];
                } else {
                    let offset = 0x5e + slot * 4;
                    row[offset] = entry[0];
                    write_u16(
                        row,
                        offset + 2,
                        u16::from_le_bytes([entry[1], entry[2]]) & 0x3fff,
                    );
                }
            }
        }

        self.visit_vf_programs(domains, fll_point_count, |program| {
            let start = HEADER_BYTES + usize::from(program.program_index) * PROGRAM_BYTES;
            write_u16(out, start + 0x10, program.first);
            write_u16(out, start + 0x12, program.last);
            Ok(())
        })
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    fn vf_point_allocator_uses_the_class_05_capacity() {
        let mut rom = [0u8; 0x100];
        let bit = 0x20;
        let header = &mut rom[bit..bit + 12];
        header.copy_from_slice(&[0xff, 0xb8, b'B', b'I', b'T', 0, 0, 1, 12, 6, 1, 0]);
        header[11] = 0u8.wrapping_sub(header.iter().fold(0u8, |sum, &b| sum.wrapping_add(b)));
        rom[bit + 12..bit + 18].copy_from_slice(&[b'C', 2, 16, 0, 0x50, 0]);
        rom[0x58..0x5c].copy_from_slice(&0x80u32.to_le_bytes());
        rom[0x80..0x87].copy_from_slice(&[0x10, 7, 9, 9, 2, 0, 0]);
        for (record, (usage, program)) in rom[0x87..0xd8].as_chunks_mut::<9>().0.iter_mut().zip([
            (1, 0),
            (2, 0),
            (1, 1),
            (2, 0),
            (2, 0),
            (0, 0),
            (0, 0),
            (1, 2),
            (2, 0),
        ]) {
            record[0] = usage;
            record[1] = program;
            record[2] = program;
        }
        let domains = ClockDomains::from_rom(&rom).unwrap();
        let mut records = [[0; ROM_PROGRAM_BYTES]; 3];
        records[0][4] = 1;
        records[1][ROM_VFE_INDEX_OFFSET] = u8::MAX;

        for (first_count, second_count, expected) in [
            (256u16, 1u16, Ok(())),
            (2047, 1, Ok(())),
            (2047, 2, Err(NvStatus::NOT_SUPPORTED)),
        ] {
            records[0][1..3].copy_from_slice(&first_count.to_le_bytes());
            records[2][1..3].copy_from_slice(&second_count.to_le_bytes());
            records[2][4] = 1;
            let mut next = 0;
            let actual =
                ClockPrograms { records: &records }.visit_vf_programs(&domains, 1, |program| {
                    assert_eq!(program.first, next);
                    next = program.last + 1;
                    Ok(())
                });
            assert_eq!(actual, expected);
            if actual.is_ok() {
                assert_eq!(next, first_count + second_count);
            }
        }
    }

    #[test]
    #[ignore = "requires the GP107 board ROM and a PMU capture from NVIDIA's driver"]
    fn gp107_clock_programs_match_stock() {
        let rom = std::fs::read(std::env::var_os("GP107_BOARD_ROM").unwrap()).unwrap();
        let dir = std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let capture = std::fs::read(dir.join("group_0d_02_07f3f0.bin")).unwrap();
        let fll_capture = std::fs::read(dir.join("group_0d_04_07ebc0.bin")).unwrap();
        let programs = ClockPrograms::from_rom(&rom).unwrap();
        let domains = ClockDomains::from_rom(&rom).unwrap();
        let mut output = std::vec![0u8; GROUP_BYTES];
        programs
            .serialize_group(&domains, fll_capture[0x18], &mut output)
            .unwrap();
        assert_eq!(output.len(), capture.len());
        for (offset, (&actual, stock)) in output.iter().zip(capture).enumerate() {
            if offset >= HEADER_BYTES {
                let within_row = (offset - HEADER_BYTES) % PROGRAM_BYTES;
                let row_type = output[offset - within_row];
                let master_padding = matches!(row_type, 3 | 4) && within_row == 0x0f;
                let table_padding =
                    row_type == 4 && matches!(within_row, 0x5f | 0x63 | 0x67 | 0x6b);
                if master_padding || table_padding {
                    assert_eq!(actual, 0, "CLK class 0x02 padding offset {offset:#x}");
                    continue;
                }
            }
            assert_eq!(actual, stock, "CLK class 0x02 offset {offset:#x}");
        }
    }
}
