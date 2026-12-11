//! Pascal clock domains for the legacy CLK unit's class 0x01 group.
//!
//! _nv013024rm reads the BIT C v2 domain table. Its HAL index selects the
//! domain identities and capabilities, while _nv050980rm groups the domains
//! for performance policy and _nv020305rm serializes the board object group.

use super::{pmu_pmgr::write_boardobjgrp_e32_header, rom_bit};
use nv_rs_abi::NvStatus;

const CLASS: u8 = 0x01;
const CLOCKS_POINTER: usize = 8;
const HEADER_BYTES: usize = 0x70;
const DOMAIN_BYTES: usize = 0x190;
pub const GROUP_BYTES: usize = HEADER_BYTES + 32 * DOMAIN_BYTES;

const MEMORY_DOMAIN: u8 = 0x05;
const LOGIC_RAIL_MASK: u32 = 1;

#[derive(Clone, Copy)]
struct DomainHal {
    internal_id: u8,
    api_mask: u32,
    noise_aware: bool,
    has_aux_clock: bool,
}

/// VBIOS clocks table HAL 2, in slot order. The public masks translate the
/// HAL identities using _nv021164rm.
const HAL: [DomainHal; 9] = [
    DomainHal {
        internal_id: 0x0d,
        api_mask: 0x001000,
        noise_aware: true,
        has_aux_clock: true,
    },
    DomainHal {
        internal_id: 0x0e,
        api_mask: 0x004000,
        noise_aware: true,
        has_aux_clock: false,
    },
    DomainHal {
        internal_id: 0x05,
        api_mask: 0x000010,
        noise_aware: false,
        has_aux_clock: true,
    },
    DomainHal {
        internal_id: 0x0f,
        api_mask: 0x008000,
        noise_aware: true,
        has_aux_clock: false,
    },
    DomainHal {
        internal_id: 0x10,
        api_mask: 0x010000,
        noise_aware: false,
        has_aux_clock: false,
    },
    DomainHal {
        internal_id: 0x14,
        api_mask: 0x100000,
        noise_aware: false,
        has_aux_clock: false,
    },
    DomainHal {
        internal_id: 0x13,
        api_mask: 0x080000,
        noise_aware: false,
        has_aux_clock: false,
    },
    DomainHal {
        internal_id: 0x07,
        api_mask: 0x000040,
        noise_aware: false,
        has_aux_clock: false,
    },
    DomainHal {
        internal_id: 0x1a,
        api_mask: 0x200000,
        noise_aware: false,
        has_aux_clock: false,
    },
];

const FIXED: u8 = 0;
const MASTER: u8 = 1;
const SLAVE: u8 = 2;
const EXPECTED_USAGE: [u8; HAL.len()] = [
    MASTER, SLAVE, MASTER, SLAVE, SLAVE, FIXED, FIXED, MASTER, SLAVE,
];

#[derive(Clone, Copy)]
pub struct ClockDomain {
    pub index: u8,
    pub internal_id: u8,
    pub api_mask: u32,
    pub program_range: Option<(u8, u8)>,
    pub master_index: Option<u8>,
}

pub struct ClockDomains<'a> {
    records: &'a [[u8; 9]; HAL.len()],
    sampling_period_ms: u16,
}

fn invalid() -> NvStatus {
    NvStatus::INVALID_ARGUMENT
}

fn write_u32(out: &mut [u8], offset: usize, value: u32) {
    for (byte, value) in out[offset..offset + 4].iter_mut().zip(value.to_le_bytes()) {
        *byte = core::hint::black_box(value);
    }
}

impl<'a> ClockDomains<'a> {
    /// Parse the GP107 single-rail clock topology used by the legacy PMU.
    pub fn from_rom(rom: &'a [u8]) -> Result<Self, NvStatus> {
        let bit = rom_bit::locate(rom, 0).map_err(|_| invalid())?;
        if bit.status != NvStatus::OK {
            return Err(bit.status);
        }
        let token = rom_bit::find_bit_token(rom, bit.offset, rom_bit::BitTokenId::Clock)?
            .filter(|token| token.data_version == 2)
            .ok_or(NvStatus::NOT_SUPPORTED)?;
        let start = token.data_ptr as usize;
        let token = rom
            .get(start..start.saturating_add(usize::from(token.data_size)))
            .ok_or_else(invalid)?;
        let pointer: [u8; 4] = token
            .get(CLOCKS_POINTER..CLOCKS_POINTER + 4)
            .ok_or_else(invalid)?
            .try_into()
            .map_err(|_| invalid())?;
        let address = u32::from_le_bytes(pointer) as usize;
        let table = rom
            .get(address..)
            .filter(|_| address != 0)
            .ok_or_else(invalid)?;
        let &[0x10, 7, 9, count, 2, sample_lo, sample_hi, ..] = table else {
            return Err(NvStatus::NOT_SUPPORTED);
        };
        if usize::from(count) != HAL.len() {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let data = table.get(7..7 + 9 * HAL.len()).ok_or_else(invalid)?;
        let records: &[[u8; 9]; HAL.len()] =
            data.as_chunks::<9>().0.try_into().map_err(|_| invalid())?;
        for (record, usage) in records.iter().zip(EXPECTED_USAGE) {
            if record[0] & 0x1f != usage
                || (usage != FIXED && record[1] > record[2])
                || (usage == SLAVE
                    && EXPECTED_USAGE.get(usize::from(record[3] & 0x0f)) != Some(&MASTER))
            {
                return Err(NvStatus::NOT_SUPPORTED);
            }
        }
        Ok(Self {
            records,
            sampling_period_ms: u16::from_le_bytes([sample_lo, sample_hi]),
        })
    }

    pub fn domains(&self) -> impl Iterator<Item = ClockDomain> + '_ {
        self.records
            .iter()
            .zip(HAL)
            .enumerate()
            .map(|(index, (record, hal))| {
                let usage = record[0] & 0x1f;
                ClockDomain {
                    index: index as u8,
                    internal_id: hal.internal_id,
                    api_mask: hal.api_mask,
                    program_range: (usage != FIXED).then_some((record[1], record[2])),
                    master_index: (usage == SLAVE).then_some(record[3] & 0x0f),
                }
            })
    }

    pub fn programmable_mask(&self) -> u32 {
        self.domains()
            .filter(|domain| domain.program_range.is_some())
            .fold(0, |mask, domain| mask | (1 << domain.index))
    }

    /// Write the class 0x01 packet to caller-provided storage.
    pub fn serialize_group(&self, out: &mut [u8]) -> Result<(), NvStatus> {
        if out.len() != GROUP_BYTES {
            return Err(invalid());
        }
        let zero = core::hint::black_box(0);
        for byte in out.iter_mut() {
            *byte = core::hint::black_box(zero);
        }

        let slots = self.records.len();
        write_boardobjgrp_e32_header(out, CLASS, slots as u8, (1 << slots) - 1);
        out[1] = u8::MAX;
        write_u32(out, 0x0c, self.programmable_mask());
        let [sample_lo, sample_hi] = self.sampling_period_ms.to_le_bytes();
        out[0x14] = sample_lo;
        out[0x15] = sample_hi;
        out[0x1a] = u8::MAX;
        out[0x1b] = u8::MAX;
        out[0x1c] = 0x31;
        out[0x1f] = 1; // Enforce VF curve monotonicity.
        out[0x20] = 1; // Enforce VF curve smoothing.
        out[0x24] = 1; // One voltage rail.
        for (target, index) in out[0x50..0x60].iter_mut().zip(
            HAL.iter()
                .enumerate()
                .filter(|(_, hal)| hal.has_aux_clock)
                .map(|(index, _)| index as u8)
                .chain(core::iter::repeat(u8::MAX)),
        ) {
            *target = core::hint::black_box(index);
        }

        // NVIDIA's performance policy reserves group 0 for MCLK and
        // numbers the other masters from 1 before assigning their slaves.
        let mut groups = [0; HAL.len()];
        let mut next_group = 1;
        let mut slave_masks = [0; HAL.len()];
        for domain in self.domains() {
            let index = usize::from(domain.index);
            if let Some(master) = domain.master_index {
                slave_masks[usize::from(master)] |= 1 << domain.index;
            } else if domain.program_range.is_some() && domain.internal_id != MEMORY_DOMAIN {
                groups[index] = next_group;
                next_group += 1;
            }
        }

        for (domain, record) in self.domains().zip(self.records) {
            let index = usize::from(domain.index);
            let start = HEADER_BYTES + index * DOMAIN_BYTES;
            let row = &mut out[start..start + DOMAIN_BYTES];
            let hal = HAL[index];
            write_u32(row, 4, u32::from(domain.internal_id));
            write_u32(row, 8, domain.api_mask);
            row[0x0c] = u8::from(hal.noise_aware);
            let Some((first, last)) = domain.program_range else {
                row[0] = 3;
                row[0x14] = record[3];
                row[0x15] = record[4];
                continue;
            };
            write_u32(row, 0x18, LOGIC_RAIL_MASK);
            row[0x1c] = first;
            row[0x1d] = last;
            row[0x1e] = u8::from(hal.noise_aware) & (record[8] & 1);
            row[0x54] = record[7] & 0x0f;
            row[0x55] = if hal.noise_aware {
                record[7] >> 4
            } else {
                u8::MAX
            };
            if let Some(master) = domain.master_index {
                row[0] = 6;
                row[0x0d] = groups[usize::from(master)];
                row[0x59] = master;
            } else {
                row[0] = 5;
                row[0x0d] = groups[index];
                // Two signed 16-bit factory overclock delta limits.
                let limits = u32::from_le_bytes([record[3], record[4], record[5], record[6]]);
                write_u32(row, 0x28, limits);
                write_u32(row, 0x5c, slave_masks[index]);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    #[ignore = "requires the GP107 board ROM and a PMU capture from NVIDIA's driver"]
    fn gp107_clock_domains_match_stock() {
        let rom = std::fs::read(std::env::var_os("GP107_BOARD_ROM").unwrap()).unwrap();
        let dir = std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let capture = std::fs::read(dir.join("group_0d_01_079d30.bin")).unwrap();
        let domains = ClockDomains::from_rom(&rom).unwrap();
        assert_eq!(domains.programmable_mask(), 0x19f);
        let mut output = std::vec![0u8; GROUP_BYTES];
        domains.serialize_group(&mut output).unwrap();
        assert_eq!(output.len(), capture.len());
        for (offset, (actual, stock)) in output.into_iter().zip(capture).enumerate() {
            assert_eq!(actual, stock, "CLK class 0x01 offset {offset:#x}");
        }
    }
}
