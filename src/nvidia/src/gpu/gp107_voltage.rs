//! Pascal voltage groups derived from the board VBIOS.
//!
//! The GP107 PMU uses the class 0x13 E32 device group at 0x1e4b50.
//! _nv000275rm reads the BIT P v2 device table and _nv051645rm calculates
//! each PWM period from the selected clock source. The PMU-facing record
//! has a different layout from the host object and the GV100 serializer.

use super::{pmu_pmgr::write_boardobjgrp_e32_header, rom_bit};
use nv_rs_abi::NvStatus;

const CLASS_DEVICE: u8 = 0x13;
const CLASS_RAIL: u8 = 0x12;
const CLASS_POLICY: u8 = 0x14;
const RAIL_POINTER: usize = 0x68;
const DEVICE_POINTER: usize = 0x6c;
const POLICY_POINTER: usize = 0x70;
const DEVICES_OFFSET: usize = 0x10;
const DEVICE_BYTES: usize = 0x40;
pub const DEVICE_GROUP_BYTES: usize = DEVICES_OFFSET + 32 * DEVICE_BYTES;
pub const RAIL_GROUP_BYTES: usize = 0x20 + 32 * 0x50;
pub const POLICY_GROUP_BYTES: usize = 0x10 + 32 * 0x20;
pub const GROUP_BYTES: usize = DEVICE_GROUP_BYTES + RAIL_GROUP_BYTES + POLICY_GROUP_BYTES;

fn invalid() -> NvStatus {
    NvStatus::INVALID_ARGUMENT
}

pub(super) fn token_v2(rom: &[u8], bit: u32, id: rom_bit::BitTokenId) -> Result<&[u8], NvStatus> {
    let token = rom_bit::find_bit_token(rom, bit, id)?
        .filter(|token| token.data_version == 2)
        .ok_or(NvStatus::NOT_SUPPORTED)?;
    let start = token.data_ptr as usize;
    rom.get(start..start.saturating_add(usize::from(token.data_size)))
        .ok_or_else(invalid)
}

pub(super) fn table_v10<'a>(
    rom: &'a [u8],
    power: &[u8],
    pointer: usize,
    min_header: usize,
    min_record: usize,
) -> Result<(&'a [u8], &'a [u8], usize), NvStatus> {
    let address = u32::from_le_bytes(
        power
            .get(pointer..pointer + 4)
            .ok_or_else(invalid)?
            .try_into()
            .map_err(|_| invalid())?,
    ) as usize;
    let data = rom
        .get(address..)
        .filter(|_| address != 0)
        .ok_or_else(invalid)?;
    let &[0x10, header, stride, count, ..] = data else {
        return Err(NvStatus::NOT_SUPPORTED);
    };
    let (header, stride, count) = (usize::from(header), usize::from(stride), usize::from(count));
    if header < min_header || stride < min_record || count == 0 || count > 32 {
        return Err(invalid());
    }
    let end = header + stride * count;
    Ok((
        data.get(..header).ok_or_else(invalid)?,
        data.get(header..end).ok_or_else(invalid)?,
        stride,
    ))
}

fn le24(field: &[u8]) -> u32 {
    u32::from_le_bytes([field[0], field[1], field[2], 0])
}

fn word(row: &mut [u8], offset: usize, value: u32) {
    for (byte, source) in row[offset..offset + 4].iter_mut().zip(value.to_le_bytes()) {
        *byte = core::hint::black_box(source);
    }
}

fn e32_header(out: &mut [u8], class: u8, mask: u32) {
    let slots = (32 - mask.leading_zeros()) as u8;
    write_boardobjgrp_e32_header(out, class, slots, mask);
    out[1] = 0xff;
}

fn has_thermal_vid_pwm(rom: &[u8]) -> Result<bool, NvStatus> {
    let dcb = rom.get(0x36..0x38).ok_or_else(invalid)?;
    let dcb = usize::from(u16::from_le_bytes([dcb[0], dcb[1]]));
    let header = rom.get(dcb..dcb + 12).ok_or_else(invalid)?;
    if header[0] != 0x41 || header[1] < 12 || header[6..10] != [0xcb, 0xbd, 0xdc, 0x4e] {
        return Ok(false);
    }
    let gpio = usize::from(u16::from_le_bytes([header[10], header[11]]));
    let table = rom.get(gpio..).filter(|_| gpio != 0).ok_or_else(invalid)?;
    let &[0x41, header, count, 5, ..] = table else {
        return Ok(false);
    };
    let start = usize::from(header);
    let rows = table
        .get(start..start + 5 * usize::from(count))
        .ok_or_else(invalid)?;
    if header < 6 {
        return Ok(false);
    }
    // GP107 uses the GPIO fallback. _nv059995rm converts DCB tag 0x81
    // to the internal VID selector 0x78. Pin 0 with the PWM_1 mux is
    // the board wiring that selects the thermal VID PWM source.
    let mut vid = rows.as_chunks::<5>().0.iter().filter(|row| row[1] == 0x81);
    Ok(vid
        .next()
        .is_some_and(|row| row[0] & 0x7f == 0 && row[2] == 0x5d && row[3] & 0x80 != 0)
        && vid.next().is_none())
}

fn pwm_device(record: &[u8], row: &mut [u8]) -> Result<(), NvStatus> {
    // Logic rail, direct VID sources and positive PWM slopes. Other rail
    // types and external GPIO selection require their own board providers.
    if record[0] != 2 || record[1] != 0 || record[7] != 0xff || record[15] != 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let (source, source_hz) = match record[11] {
        0 => (4, 108_000_000u32),
        1 => (14, 27_000_000),
        2 => (16, 27_000_000),
        _ => return Err(NvStatus::NOT_SUPPORTED),
    };
    let requested_hz = le24(&record[4..7]);
    let period = source_hz
        .checked_div(requested_hz)
        .filter(|n| *n != 0)
        .ok_or_else(invalid)?;
    let delay = u32::from(u16::from_le_bytes([record[2], record[3]]));
    let min_uv = le24(&record[8..11]);
    let max_uv = le24(&record[12..15]);
    let base_uv = le24(&record[16..19]);
    let scale_uv = u32::from_le_bytes(record[20..24].try_into().map_err(|_| invalid())?);
    if min_uv == 0
        || min_uv > base_uv
        || base_uv > max_uv
        || scale_uv == 0
        || scale_uv > max_uv - base_uv
        || record[19] > 1
    {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let step_uv = scale_uv / period;
    if step_uv == 0 {
        return Err(invalid());
    }
    row[0] = 3;
    word(row, 0x08, delay);
    word(row, 0x0c, min_uv);
    word(row, 0x10, max_uv);
    word(row, 0x14, step_uv);
    word(row, 0x1c, period);
    word(row, 0x20, base_uv);
    word(row, 0x24, scale_uv);
    word(row, 0x28, source);
    row[0x2c] = 0xff;
    word(row, 0x30, u32::MAX);
    Ok(())
}

struct RailDevices {
    normal: u8,
    attached: u32,
}

fn serialize_devices(rom: &[u8], power: &[u8], out: &mut [u8]) -> Result<RailDevices, NvStatus> {
    let (_, records, stride) = table_v10(rom, power, DEVICE_POINTER, 4, 24)?;
    if stride != 24 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let mut mask = 0u32;
    let mut indices = [u8::MAX; 3];
    for (index, record) in records.chunks_exact(stride).enumerate() {
        if record[0] == 0 {
            continue;
        }
        let start = DEVICES_OFFSET + index * DEVICE_BYTES;
        pwm_device(record, &mut out[start..start + DEVICE_BYTES])?;
        let slot = &mut indices[usize::from(record[11])];
        if *slot != u8::MAX {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        *slot = index as u8;
        mask |= 1 << index;
    }
    let [normal, _, boot] = indices;
    if normal == u8::MAX {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    e32_header(out, CLASS_DEVICE, mask);
    Ok(RailDevices {
        normal,
        attached: mask & !1u32.checked_shl(u32::from(boot)).unwrap_or(0),
    })
}

fn programmable_clocks(rom: &[u8], bit: u32) -> Result<u32, NvStatus> {
    let token = token_v2(rom, bit, rom_bit::BitTokenId::Clock)?;
    let (_, records, stride) = table_v10(rom, token, 8, 7, 9)?;
    if stride != 9 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let mut mask = 0;
    for (index, record) in records.chunks_exact(stride).enumerate() {
        match record[0] {
            0 => {}
            1 | 2 => mask |= 1 << index,
            _ => return Err(NvStatus::NOT_SUPPORTED),
        }
    }
    if mask == 0 {
        Err(NvStatus::NOT_SUPPORTED)
    } else {
        Ok(mask)
    }
}

fn serialize_rail(
    rom: &[u8],
    power: &[u8],
    devices: RailDevices,
    clocks: u32,
    out: &mut [u8],
) -> Result<(), NvStatus> {
    let (header, record, stride) = table_v10(rom, power, RAIL_POINTER, 5, 11)?;
    if record.len() != 11 || stride != 11 || header[4] != 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    e32_header(out, CLASS_RAIL, 1);
    word(out, 0x10, 1);
    let row = &mut out[0x20..0x70];
    row[0] = 2;
    for (offset, selector) in [4, 5, 6, 9, 10].into_iter().enumerate() {
        let value = record[selector];
        row[6 + 2 * offset] = value;
        if value == u8::MAX {
            row[7 + 2 * offset] = u8::MAX;
        }
    }
    row[0x10] = devices.normal;
    row[0x11] = devices.normal;
    row[0x12] = u8::MAX;
    row[0x13] = u8::MAX;
    // The legacy PMU rail serializer retains the operation-2 device
    // association in the mask and leaves the two optional indices unset.
    word(row, 0x18, devices.attached);
    word(row, 0x1c, clocks);
    row[0x3d] = 1; // LOGIC
    word(row, 0x46, u32::MAX);
    Ok(())
}

fn serialize_policy(rom: &[u8], power: &[u8], out: &mut [u8]) -> Result<(), NvStatus> {
    let (header, record, stride) = table_v10(rom, power, POLICY_POINTER, 5, 9)?;
    // One single-rail policy for LOGIC. The PERF core policy selects slot 0.
    if record.len() != 9 || stride != 9 || header[4] != 0 || record[..2] != [1, 0] {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    e32_header(out, CLASS_POLICY, 1);
    out[0x10] = 1;
    Ok(())
}

/// Serialize the legacy device, rail and policy groups for a single LOGIC
/// rail with the GP107 thermal VID GPIO wiring.
pub fn serialize_groups(rom: &[u8], out: &mut [u8]) -> Result<(), NvStatus> {
    if out.len() != GROUP_BYTES {
        return Err(invalid());
    }
    if !has_thermal_vid_pwm(rom)? {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let bit = rom_bit::locate(rom, 0).map_err(|_| invalid())?;
    if bit.status != NvStatus::OK {
        return Err(bit.status);
    }
    let power = token_v2(rom, bit.offset, rom_bit::BitTokenId::Perf)?;
    let clocks = programmable_clocks(rom, bit.offset)?;
    let zero = core::hint::black_box(0);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    let (device, rest) = out.split_at_mut(DEVICE_GROUP_BYTES);
    let (rail, policy) = rest.split_at_mut(RAIL_GROUP_BYTES);
    let devices = serialize_devices(rom, power, device)?;
    serialize_rail(rom, power, devices, clocks, rail)?;
    serialize_policy(rom, power, policy)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    #[ignore = "requires the GP107 board ROM and its stock PMU capture"]
    fn gp107_vbios_groups_match_stock() {
        let rom = std::fs::read(std::env::var("GP107_BOARD_ROM").unwrap()).unwrap();
        let dir = std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let mut output = [0u8; GROUP_BYTES];
        assert_eq!(serialize_groups(&rom, &mut output), Ok(()));
        let (devices, rest) = output.split_at(DEVICE_GROUP_BYTES);
        let (rail, policy) = rest.split_at(RAIL_GROUP_BYTES);
        for (name, output) in [
            ("group_0e_13_1e4b50.bin", devices),
            ("group_0e_12_1e5770.bin", rail),
            ("group_0e_14_1e5360.bin", policy),
        ] {
            let capture = std::fs::read(dir.join(name)).unwrap();
            assert_eq!(output.len(), capture.len());
            for (offset, (actual, stock)) in output.iter().zip(capture).enumerate() {
                assert_eq!(*actual, stock, "{name} at {offset:#x}");
            }
        }
    }
}
