//! GP107 performance bounds and power base-clock requests from BIT P v2.

use super::{gp107_voltage, rom_bit};
use nv_rs_abi::NvStatus;

const CLOCK_DOMAINS: usize = 8;
const DOMAIN_SLOTS: usize = CLOCK_DOMAINS + 1;
const PSTATE_HEADER_BYTES: usize = 10;
const PSTATE_BASE_BYTES: usize = 3;
const CLOCK_BYTES: usize = 6;
const PSTATE_BYTES: usize = PSTATE_BASE_BYTES + DOMAIN_SLOTS * CLOCK_BYTES;
const BASE_CLOCK_POINTER: usize = 0x38;
const BASE_CLOCK_HEADER_BYTES: usize = 0x12;
const BASE_CLOCK_SLOTS: usize = 4;
const BASE_CLOCK_SLOT_BYTES: usize = 10;
const BASE_CLOCK_RECORD_BYTES: usize = 1 + BASE_CLOCK_SLOTS * BASE_CLOCK_SLOT_BYTES;
const FREQUENCY_MASK: u32 = 0x3fff;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ClockBounds {
    pub nominal_mhz: u16,
    pub min_mhz: u16,
    pub max_mhz: u16,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PcieBounds {
    pub nominal: u16,
    pub min: u16,
    pub max: u16,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Pstate {
    pub id: u8,
    pub clocks: [ClockBounds; CLOCK_DOMAINS],
    /// The last GP107 domain stores a PCIe rate code instead of MHz.
    pub pcie: PcieBounds,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BoostClock {
    pub pstate_id: u8,
    pub frequency_mhz: u32,
}

pub struct ClockPstates<'a> {
    records: &'a [[u8; PSTATE_BYTES]],
    boost_record: &'a [u8; BASE_CLOCK_RECORD_BYTES],
    initial_id: u8,
}

fn invalid() -> NvStatus {
    NvStatus::INVALID_ARGUMENT
}

fn table<'a>(rom: &'a [u8], power: &[u8], pointer: usize) -> Result<&'a [u8], NvStatus> {
    let address = power.get(pointer..pointer + 4).ok_or_else(invalid)?;
    let address = u32::from_le_bytes(address.try_into().map_err(|_| invalid())?) as usize;
    rom.get(address..)
        .filter(|_| address != 0)
        .ok_or_else(invalid)
}

fn decode_bounds(record: &[u8; PSTATE_BYTES], domain: usize) -> (u16, u16, u16) {
    let offset = PSTATE_BASE_BYTES + domain * CLOCK_BYTES;
    let nominal = u16::from_le_bytes([record[offset], record[offset + 1]]);
    let limits = u32::from_le_bytes([
        record[offset + 2],
        record[offset + 3],
        record[offset + 4],
        record[offset + 5],
    ]);
    (
        nominal & FREQUENCY_MASK as u16,
        (limits & FREQUENCY_MASK) as u16,
        ((limits >> 14) & FREQUENCY_MASK) as u16,
    )
}

impl<'a> ClockPstates<'a> {
    pub fn from_rom(rom: &'a [u8]) -> Result<Self, NvStatus> {
        let bit = rom_bit::locate(rom, 0).map_err(|_| invalid())?;
        if bit.status != NvStatus::OK {
            return Err(bit.status);
        }
        let power = gp107_voltage::token_v2(rom, bit.offset, rom_bit::BitTokenId::Perf)?;
        let pstates = table(rom, power, 0)?;
        let &[0x50, 10, 3, count, 6, 9, _, initial_level, ..] = pstates else {
            return Err(NvStatus::NOT_SUPPORTED);
        };
        let last = PSTATE_HEADER_BYTES + usize::from(count) * PSTATE_BYTES;
        let records = pstates
            .get(PSTATE_HEADER_BYTES..last)
            .ok_or_else(invalid)?
            .as_chunks::<PSTATE_BYTES>()
            .0;
        let mut levels = 0u16;
        for record in records.iter().filter(|record| record[0] != u8::MAX) {
            let bit = 1u16
                .checked_shl(u32::from(record[0]))
                .filter(|bit| levels & bit == 0)
                .ok_or_else(invalid)?;
            levels |= bit;
            for domain in 0..DOMAIN_SLOTS {
                let (nominal, min, max) = decode_bounds(record, domain);
                if min > nominal || nominal > max {
                    return Err(invalid());
                }
            }
        }
        if levels & 1u16.checked_shl(u32::from(initial_level)).unwrap_or(0) == 0 {
            return Err(invalid());
        }

        let base = table(rom, power, BASE_CLOCK_POINTER)?;
        let &[0x20, 0x12, 1, count, 4, 10, boost_index, ..] = base else {
            return Err(NvStatus::NOT_SUPPORTED);
        };
        let last = BASE_CLOCK_HEADER_BYTES + usize::from(count) * BASE_CLOCK_RECORD_BYTES;
        let boost_record = base
            .get(BASE_CLOCK_HEADER_BYTES..last)
            .ok_or_else(invalid)?
            .as_chunks::<BASE_CLOCK_RECORD_BYTES>()
            .0
            .get(usize::from(boost_index))
            .ok_or_else(invalid)?;
        if levels & 1u16.checked_shl(u32::from(boost_record[0])).unwrap_or(0) == 0 {
            return Err(invalid());
        }

        Ok(Self {
            records,
            boost_record,
            initial_id: 0xf - initial_level,
        })
    }

    pub fn initial_id(&self) -> u8 {
        self.initial_id
    }

    /// The performance engine indexes the enabled states in ROM order.
    pub fn highest_target(&self) -> u32 {
        self.records
            .iter()
            .filter(|record| record[0] != u8::MAX)
            .count() as u32
            - 1
    }

    pub fn state_by_id(&self, id: u8) -> Option<Pstate> {
        let level = 0xfu8.checked_sub(id)?;
        let index = self.records.iter().position(|record| record[0] == level)?;
        self.state(index as u8)
    }

    /// Index the original table, whose reserved rows still occupy a slot.
    pub fn state(&self, rom_index: u8) -> Option<Pstate> {
        let record = self.records.get(usize::from(rom_index))?;
        if record[0] == u8::MAX {
            return None;
        }
        let (nominal, min, max) = decode_bounds(record, CLOCK_DOMAINS);
        Some(Pstate {
            id: 0xf - record[0],
            clocks: core::array::from_fn(|domain| {
                let (nominal_mhz, min_mhz, max_mhz) = decode_bounds(record, domain);
                ClockBounds {
                    nominal_mhz,
                    min_mhz,
                    max_mhz,
                }
            }),
            pcie: PcieBounds { nominal, min, max },
        })
    }

    /// Return the requested base clock in a slot of the selected boost row.
    pub fn boost_clock(&self, clock_slot: usize) -> Option<BoostClock> {
        if clock_slot >= BASE_CLOCK_SLOTS {
            return None;
        }
        let offset = 1 + clock_slot * BASE_CLOCK_SLOT_BYTES + 2;
        let value = u16::from_le_bytes([self.boost_record[offset], self.boost_record[offset + 1]]);
        (value != 0).then_some(BoostClock {
            pstate_id: 0xf - self.boost_record[0],
            frequency_mhz: u32::from(value) * 4,
        })
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    #[ignore = "requires the board ROM and a transition descriptor log from NVIDIA's driver"]
    fn stock_board_pstate_clock_bounds() {
        let rom = std::fs::read(std::env::var_os("GP107_BOARD_ROM").unwrap()).unwrap();
        let capture =
            std::fs::read_to_string(std::env::var_os("GP107_STOCK_CLOCK_DESCRIPTORS").unwrap())
                .unwrap();
        let pstates = ClockPstates::from_rom(&rom).unwrap();
        assert_eq!(pstates.highest_target(), 3);
        let mut phases = capture.split("clock apply target=").skip(1);
        let mut next_phase = || {
            let phase = phases.next().unwrap();
            let mut words = phase
                .lines()
                .skip(1)
                .filter_map(|line| line.split_once(':'))
                .flat_map(|(_, data)| data.split_whitespace())
                .map(|word| u32::from_str_radix(word.trim_start_matches("0x"), 16).unwrap());
            let index = u8::try_from(words.next().unwrap()).unwrap();
            let _ = words.next().unwrap();
            let _ = words.next().unwrap();
            assert_eq!(words.next(), Some(0x1ff));
            let frequencies: [u32; CLOCK_DOMAINS] = core::array::from_fn(|_| words.next().unwrap());
            (index, frequencies, words.next().unwrap())
        };

        let (boot_index, boot_khz, boot_pcie) = next_phase();
        let boot = pstates.state(boot_index).unwrap();
        assert_eq!(boot.id, 8);
        assert_eq!(boot.id, pstates.initial_id());
        assert_eq!(
            boot.clocks.map(|clock| u32::from(clock.min_mhz) * 1000),
            boot_khz
        );
        assert_eq!(u32::from(boot.pcie.min), boot_pcie);

        let (active_index, active_khz, active_pcie) = next_phase();
        let active = pstates.state(active_index).unwrap();
        assert_eq!(active.id, 0);
        assert_eq!(active.clocks[0].max_mhz, 3088);
        assert_eq!(
            u32::from(active.clocks[2].nominal_mhz) * 1000,
            active_khz[2]
        );
        assert_eq!(u32::from(active.clocks[7].max_mhz) * 1000, active_khz[7]);
        assert_eq!(u32::from(active.pcie.nominal), active_pcie);

        let (reset_index, reset_khz, reset_pcie) = next_phase();
        assert_eq!(reset_index, boot_index);
        assert_eq!(
            boot.clocks.map(|clock| u32::from(clock.nominal_mhz) * 1000),
            reset_khz,
        );
        assert_eq!(u32::from(boot.pcie.nominal), reset_pcie);
        assert!(pstates.state(3).is_none());
        assert!(pstates.state(6).is_none());
        assert_eq!(
            pstates.boost_clock(0),
            Some(BoostClock {
                pstate_id: active.id,
                frequency_mhz: 2428,
            }),
        );
        assert_eq!(pstates.boost_clock(1), None);
    }
}
