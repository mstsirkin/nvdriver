//! Legacy PERF temperature input for the GP107 voltage-frequency curve.

use super::rom_bit;
use nv_rs_abi::NvStatus;

const DEVICE_POINTER: usize = 0x14;
const CHANNEL_POINTER: usize = 0x48;
const VBIOS_DEVICE_BYTES: usize = 3;
const VBIOS_CHANNEL_BYTES: usize = 5;
const DEVICE_HEADER_BYTES: usize = 0x10;
const CHANNEL_HEADER_BYTES: usize = 0x30;
const DEVICE_BYTES: usize = 0x20;
const CHANNEL_BYTES: usize = 0x30;
pub const DEVICE_GROUP_BYTES: usize = DEVICE_HEADER_BYTES + 32 * DEVICE_BYTES;
pub const CHANNEL_GROUP_BYTES: usize = CHANNEL_HEADER_BYTES + 255 * CHANNEL_BYTES;

const DISABLED: u8 = 0;
const GPU_DEVICE: u8 = 1;
const DEVICE_CHANNEL: u8 = 1;
const SCALE_ONE: u16 = 1 << 8;

pub struct ClockThermal<'a> {
    devices: &'a [[u8; VBIOS_DEVICE_BYTES]],
    channels: &'a [[u8; VBIOS_CHANNEL_BYTES]],
}

fn invalid() -> NvStatus {
    NvStatus::INVALID_ARGUMENT
}

fn thermal_table<'a>(rom: &'a [u8], token: &[u8], pointer: usize) -> Result<&'a [u8], NvStatus> {
    let p = token.get(pointer..pointer + 4).ok_or_else(invalid)?;
    let offset = u32::from_le_bytes([p[0], p[1], p[2], p[3]]) as usize;
    rom.get(offset..)
        .filter(|_| offset != 0)
        .ok_or_else(invalid)
}

fn write_bytes(out: &mut [u8], offset: usize, bytes: &[u8]) {
    for (dst, &src) in out[offset..offset + bytes.len()].iter_mut().zip(bytes) {
        *dst = core::hint::black_box(src);
    }
}

fn initialize(out: &mut [u8], kind: u8, class: u8, slots: u8) {
    let zero = core::hint::black_box(0);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    out[0] = kind;
    out[1] = 1;
    out[2] = class;
    out[4] = slots;
}

impl<'a> ClockThermal<'a> {
    pub fn from_rom(rom: &'a [u8]) -> Result<Self, NvStatus> {
        let bit = rom_bit::locate(rom, 0).map_err(|_| invalid())?;
        if bit.status != NvStatus::OK {
            return Err(bit.status);
        }
        let token = rom_bit::find_bit_token(rom, bit.offset, rom_bit::BitTokenId::Perf)?
            .filter(|token| token.data_version == 2)
            .ok_or(NvStatus::NOT_SUPPORTED)?;
        let start = token.data_ptr as usize;
        let token = rom
            .get(start..start.saturating_add(usize::from(token.data_size)))
            .ok_or_else(invalid)?;
        let device_table = thermal_table(rom, token, DEVICE_POINTER)?;
        let channel_table = thermal_table(rom, token, CHANNEL_POINTER)?;
        let &[0x10, 4, 3, device_count, ..] = device_table else {
            return Err(NvStatus::NOT_SUPPORTED);
        };
        let &[0x10, 9, 5, channel_count, ..] = channel_table else {
            return Err(NvStatus::NOT_SUPPORTED);
        };
        if device_count == 0 || device_count > 32 || channel_count == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let devices = device_table
            .get(4..4 + usize::from(device_count) * VBIOS_DEVICE_BYTES)
            .ok_or_else(invalid)?
            .as_chunks::<VBIOS_DEVICE_BYTES>()
            .0;
        let channels = channel_table
            .get(9..9 + usize::from(channel_count) * VBIOS_CHANNEL_BYTES)
            .ok_or_else(invalid)?
            .as_chunks::<VBIOS_CHANNEL_BYTES>()
            .0;
        if devices[0] != [GPU_DEVICE, 0, 0]
            || devices[1..].iter().any(|row| row[0] != DISABLED)
            || channels[0][0] != DEVICE_CHANNEL
        {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        for row in channels.iter().filter(|row| row[0] != DISABLED) {
            let &[DEVICE_CHANNEL, 0, provider @ 0..=3, sensor, flags] = row else {
                return Err(NvStatus::NOT_SUPPORTED);
            };
            if sensor > 0x0f || flags & 0x3f != 1 {
                return Err(NvStatus::NOT_SUPPORTED);
            }
            // The direct GPU provider selected by the device channel owns the
            // limits and calibration. Only this VBIOS channel format is used.
            if provider != sensor {
                return Err(NvStatus::NOT_SUPPORTED);
            }
        }
        Ok(Self { devices, channels })
    }

    pub fn serialize_devices(&self, out: &mut [u8]) -> Result<(), NvStatus> {
        if out.len() != DEVICE_GROUP_BYTES {
            return Err(invalid());
        }
        initialize(out, 1, 0x22, 1);
        out[8] = 1;
        out[DEVICE_HEADER_BYTES] = self.devices[0][0];
        // The stride-three VBIOS entry has no extended GPU device fields.
        // NVIDIA's parser leaves those fields uninitialized, and the
        // firmware's type-one constructor consumes only the base object.
        Ok(())
    }

    pub fn serialize_channels(&self, out: &mut [u8]) -> Result<(), NvStatus> {
        if out.len() != CHANNEL_GROUP_BYTES {
            return Err(invalid());
        }
        let slots = self
            .channels
            .iter()
            .rposition(|row| row[0] != DISABLED)
            .ok_or(NvStatus::NOT_SUPPORTED)?
            + 1;
        initialize(out, 2, 0x23, slots as u8);
        for (index, channel) in self.channels.iter().enumerate() {
            if channel[0] == DISABLED {
                continue;
            }
            out[8 + index / 8] |= 1 << (index % 8);
            let start = CHANNEL_HEADER_BYTES + index * CHANNEL_BYTES;
            let row = &mut out[start..start + CHANNEL_BYTES];
            let provider = channel[2];
            row[0] = DEVICE_CHANNEL;
            row[4] = 1; // Apply the channel scale and offset.
            write_bytes(row, 6, &SCALE_ONE.to_le_bytes());
            row[0x0a] = 1; // Clamp to the provider's physical range.
                           // GP107's GPU temperature HAL supplies one range for the
                           // aggregate provider and the signed sensor range for the others.
            let (min, max) = if provider == 0 {
                (-40i32 * 256, 135i32 * 256)
            } else {
                (-256i32 * 256, 256i32 * 256 - 8)
            };
            write_bytes(row, 0x0c, &min.to_le_bytes());
            write_bytes(row, 0x10, &max.to_le_bytes());
            row[0x1c] = channel[3];
            row[0x24] = channel[1];
            row[0x25] = provider;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    #[ignore = "requires the GP107 board ROM and a PMU capture from NVIDIA's drivers"]
    fn gp107_clock_thermal_matches_stock() {
        let rom = std::fs::read(std::env::var_os("GP107_BOARD_ROM").unwrap()).unwrap();
        let dir = std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let thermal = ClockThermal::from_rom(&rom).unwrap();
        let mut devices = std::vec![0; DEVICE_GROUP_BYTES];
        let mut channels = std::vec![0; CHANNEL_GROUP_BYTES];
        thermal.serialize_devices(&mut devices).unwrap();
        thermal.serialize_channels(&mut channels).unwrap();
        let stock_devices = std::fs::read(dir.join("group_14_22_03c4b0.bin")).unwrap();
        assert_eq!(devices.len(), stock_devices.len());
        for (offset, (actual, stock)) in devices.into_iter().zip(stock_devices).enumerate() {
            // The native GPU serializer writes the old ROM's uninitialized
            // extended fields at 6..9 and 0xa..0x18 in its one device row.
            let row = offset.wrapping_sub(DEVICE_HEADER_BYTES);
            if matches!(row, 6..=8 | 0x0a..=0x17) {
                assert_eq!(actual, 0, "THERM class 0x22 unused offset {offset:#x}");
                continue;
            }
            assert_eq!(actual, stock, "THERM class 0x22 offset {offset:#x}");
        }
        let stock_channels = std::fs::read(dir.join("group_14_23_0394b0.bin")).unwrap();
        assert_eq!(channels.len(), stock_channels.len());
        for (offset, (actual, stock)) in channels.into_iter().zip(stock_channels).enumerate() {
            assert_eq!(actual, stock, "THERM class 0x23 offset {offset:#x}");
        }
    }
}
