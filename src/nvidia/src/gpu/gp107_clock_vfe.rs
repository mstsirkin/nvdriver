//! GP107 voltage-frequency equations and variables for the legacy PERF unit.

use super::rom_bit;
use nv_rs_abi::NvStatus;

const VFE_HEADER_BYTES: usize = 7;
const VBIOS_VARIABLE_BYTES: usize = 0x19;
const VBIOS_EQUATION_BYTES: usize = 0x18;
const MAX_VARIABLES: usize = 9;
const MAX_EQUATIONS: usize = 0x96;
const CVB_POINTER: usize = 0x20;

const VARIABLE_HEADER_BYTES: usize = 0x30;
const VARIABLE_BYTES: usize = 0x1e0;
pub const VARIABLE_GROUP_BYTES: usize = VARIABLE_HEADER_BYTES + 255 * VARIABLE_BYTES;
const EQUATION_HEADER_BYTES: usize = 0x110;
const EQUATION_BYTES: usize = 0x90;
pub const EQUATION_GROUP_BYTES: usize = EQUATION_HEADER_BYTES + 2048 * EQUATION_BYTES;

const DISABLED: u8 = 0;
const FREQUENCY: u8 = 1;
const VOLTAGE: u8 = 2;
const TEMPERATURE: u8 = 3;
const FUSE: u8 = 4;
const PRODUCT: u8 = 5;
const SUM: u8 = 6;

const QUADRATIC: u8 = 1;
const MINMAX: u8 = 2;
const COMPARE: u8 = 3;
const INVALID_INDEX: u8 = u8::MAX;
const RESOLVED: u16 = 1 << 15;

type Variable = [u8; VBIOS_VARIABLE_BYTES];
type Equation = [u8; VBIOS_EQUATION_BYTES];

pub struct ClockVfe<'a> {
    variables: &'a [Variable],
    equations: &'a [Equation],
    fields: &'a [[u8; 3]],
    field_registers: &'a [[u8; 13]],
    polling_period_ms: u8,
}

fn invalid() -> NvStatus {
    NvStatus::INVALID_ARGUMENT
}

fn unsupported() -> NvStatus {
    NvStatus::NOT_SUPPORTED
}

fn token_bytes(
    rom: &[u8],
    bit: u32,
    id: rom_bit::BitTokenId,
    version: u8,
) -> Result<&[u8], NvStatus> {
    let entry = rom_bit::find_bit_token(rom, bit, id)?
        .filter(|token| token.data_version == version)
        .ok_or_else(unsupported)?;
    let start = entry.data_ptr as usize;
    rom.get(start..start.saturating_add(usize::from(entry.data_size)))
        .ok_or_else(invalid)
}

fn table(rom: &[u8], address: usize) -> Result<&[u8], NvStatus> {
    rom.get(address..)
        .filter(|_| address != 0)
        .ok_or_else(invalid)
}

fn field_rows<const ROW_BYTES: usize>(
    rom: &[u8],
    address: u16,
) -> Result<&[[u8; ROW_BYTES]], NvStatus> {
    let table = table(rom, usize::from(address))?;
    let &[0x10, stride, count, ..] = table else {
        return Err(unsupported());
    };
    if usize::from(stride) != ROW_BYTES {
        return Err(unsupported());
    }
    let end = 3 + usize::from(count) * ROW_BYTES;
    Ok(table
        .get(3..end)
        .ok_or_else(invalid)?
        .as_chunks::<ROW_BYTES>()
        .0)
}

fn write_bytes(out: &mut [u8], offset: usize, bytes: &[u8]) {
    for (dst, &src) in out[offset..offset + bytes.len()].iter_mut().zip(bytes) {
        *dst = core::hint::black_box(src);
    }
}

fn init_group(out: &mut [u8], header_type: u8, class: u8, slots: u16) {
    let zero = core::hint::black_box(0);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    out[0] = header_type;
    out[1] = u8::MAX;
    out[2] = class;
    write_bytes(out, 4, &slots.to_le_bytes());
}

fn equation_active(equation: &Equation) -> bool {
    matches!(equation[0], QUADRATIC | MINMAX | COMPARE)
}

fn branch_equations(equation: &Equation) -> Option<[u8; 2]> {
    match equation[0] {
        MINMAX => Some([equation[0x0b], equation[0x0c]]),
        COMPARE => Some([equation[0x0f], equation[0x10]]),
        _ => None,
    }
}

impl<'a> ClockVfe<'a> {
    pub fn from_rom(rom: &'a [u8]) -> Result<Self, NvStatus> {
        let bit = rom_bit::locate(rom, 0).map_err(|_| invalid())?;
        if bit.status != NvStatus::OK {
            return Err(bit.status);
        }
        let performance = token_bytes(rom, bit.offset, rom_bit::BitTokenId::Perf, 2)?;
        let pointer = performance
            .get(CVB_POINTER..CVB_POINTER + 4)
            .ok_or_else(invalid)?
            .try_into()
            .map_err(|_| invalid())?;
        let table = table(rom, u32::from_le_bytes(pointer) as usize)?;
        let &[0x30, 7, 0x19, variables, 0x18, equations, polling_period_ms, ..] = table else {
            return Err(unsupported());
        };
        let variables = usize::from(variables);
        let equations = usize::from(equations);
        if variables == 0
            || variables > MAX_VARIABLES
            || equations == 0
            || equations > MAX_EQUATIONS
        {
            return Err(unsupported());
        }
        let equation_start = VFE_HEADER_BYTES + variables * VBIOS_VARIABLE_BYTES;
        let end = equation_start + equations * VBIOS_EQUATION_BYTES;
        let variables = table[VFE_HEADER_BYTES..]
            .get(..equation_start - VFE_HEADER_BYTES)
            .ok_or_else(invalid)?
            .as_chunks::<VBIOS_VARIABLE_BYTES>()
            .0;
        let equations = table
            .get(equation_start..end)
            .ok_or_else(invalid)?
            .as_chunks::<VBIOS_EQUATION_BYTES>()
            .0;
        if variables.iter().any(|row| row[0] > SUM) || equations.iter().any(|row| row[0] > 5) {
            return Err(unsupported());
        }
        let virtual_tables = token_bytes(rom, bit.offset, rom_bit::BitTokenId::Virtual, 1)?;
        let &[fields_lo, fields_hi, regs_lo, regs_hi, ..] = virtual_tables else {
            return Err(invalid());
        };
        Ok(Self {
            variables,
            equations,
            fields: field_rows(rom, u16::from_le_bytes([fields_lo, fields_hi]))?,
            field_registers: field_rows(rom, u16::from_le_bytes([regs_lo, regs_hi]))?,
            polling_period_ms,
        })
    }

    pub(super) fn has_equation(&self, index: u8) -> bool {
        self.equations
            .get(usize::from(index))
            .is_some_and(equation_active)
    }

    pub fn serialize_equations(&self, out: &mut [u8]) -> Result<(), NvStatus> {
        if out.len() != EQUATION_GROUP_BYTES {
            return Err(invalid());
        }
        let slots = self
            .equations
            .iter()
            .rposition(equation_active)
            .ok_or_else(unsupported)?
            + 1;
        init_group(out, 5, 0x1a, slots as u16);
        for (index, equation) in self.equations.iter().enumerate() {
            let kind = match equation[0] {
                QUADRATIC => 3,
                MINMAX => 2,
                COMPARE => 1,
                _ => continue,
            };
            out[8 + index / 8] |= 1 << (index % 8);
            let start = EQUATION_HEADER_BYTES + index * EQUATION_BYTES;
            let row = &mut out[start..start + EQUATION_BYTES];
            row[0] = kind;
            row[4] = equation[1];
            row[6] = equation[2];
            row[7] = if equation[2] == INVALID_INDEX {
                u8::MAX
            } else {
                0
            };
            row[8] = equation[0x17] & 0xf;
            write_bytes(row, 0x0c, &equation[3..0x0b]);
            if let Some([first, second]) = branch_equations(equation) {
                row[0x1a] = first;
                row[0x1c] = second;
                if equation[0] == MINMAX {
                    row[0x18] = equation[0x0d] & 1;
                } else {
                    row[0x18] = equation[0x11] & 7;
                    write_bytes(row, 0x20, &equation[0x0b..0x0f]);
                }
            } else {
                write_bytes(row, 0x18, &equation[0x0b..0x17]);
            }
        }
        Ok(())
    }

    pub fn serialize_variables(&self, out: &mut [u8]) -> Result<(), NvStatus> {
        if out.len() != VARIABLE_GROUP_BYTES {
            return Err(invalid());
        }
        let slots = self
            .variables
            .iter()
            .rposition(|row| row[0] != DISABLED)
            .ok_or_else(unsupported)?
            + 1;
        init_group(out, 2, 0x19, slots as u16);
        out[0x28] = self.polling_period_ms;
        for (index, variable) in self.variables.iter().enumerate() {
            let kind = match variable[0] {
                FREQUENCY => 5,
                VOLTAGE => 9,
                TEMPERATURE => 8,
                FUSE => 7,
                PRODUCT => 2,
                SUM => 3,
                _ => continue,
            };
            out[8 + index / 8] |= 1 << (index % 8);
            let row = variable_row(out, index);
            row[0] = kind;
            write_bytes(row, 4, &variable[1..9]);
            match variable[0] {
                TEMPERATURE => {
                    row[0x13c] = variable[9];
                    let hysteresis_positive = u32::from(variable[10]) << 5;
                    let hysteresis_negative = u32::from(variable[11]) << 5;
                    write_bytes(row, 0x140, &hysteresis_positive.to_le_bytes());
                    write_bytes(row, 0x144, &hysteresis_negative.to_le_bytes());
                    write_bytes(row, 0x14c, &0x9600u32.to_le_bytes());
                }
                FUSE => self.serialize_fuse(variable, row)?,
                PRODUCT | SUM => {
                    row[0x130] = variable[9];
                    row[0x131] = variable[10];
                }
                _ => {}
            }
        }
        self.write_dependency_masks(out)
    }

    fn serialize_fuse(&self, variable: &Variable, row: &mut [u8]) -> Result<(), NvStatus> {
        let field_id = variable[9];
        let version_id = variable[10];
        let flags = variable[12];
        if field_id == version_id || flags & !7 != 0 || matches!(version_id, 0 | u8::MAX) {
            return Err(unsupported());
        }
        // The PMU reads these fuse descriptors itself and applies the ROM's
        // scale and offset after checking the fuse version.
        row[0x14c] = (flags >> 1) & 1;
        row[0x144] = row[0x14c]; // Default value signedness.
        row[0x14d] = variable[11];
        row[0x14e] = (flags >> 2) & 1;
        row[0x14f] = 1; // Version check enabled.
        row[0x151] = flags & 1;
        write_bytes(row, 0x148, &variable[0x0d..0x11]);
        write_bytes(row, 0x154, &variable[0x11..0x19]);
        row[0x15c] = field_id;
        row[0x15d] = version_id;
        self.serialize_field(field_id, row, 0x160)?;
        self.serialize_field(version_id, row, 0x1a0)
    }

    fn serialize_field(&self, id: u8, row: &mut [u8], offset: usize) -> Result<(), NvStatus> {
        let mut segments = self.fields.iter().filter(|field| field[0] == id);
        let field = segments.next().ok_or_else(unsupported)?;
        if segments.next().is_some() {
            return Err(unsupported());
        }
        let bits = u16::from_le_bytes([field[1], field[2]]);
        let register_index = usize::from((bits >> 10) & 0xf);
        let register = self
            .field_registers
            .get(register_index)
            .ok_or_else(invalid)?;
        let low = (bits & 0x1f) as u8;
        let high = ((bits >> 5) & 0x1f) as u8;
        // This GP107 BIOS uses one direct dword register segment per field.
        if register[0] >> 3 != 6 || low > high {
            return Err(unsupported());
        }
        row[offset] = 1; // Segment count.
        row[offset + 4] = 1; // Direct register descriptor.
        row[offset + 8] = low;
        row[offset + 9] = high;
        write_bytes(row, offset + 0x0c, &register[1..5]);
        Ok(())
    }

    fn write_dependency_masks(&self, out: &mut [u8]) -> Result<(), NvStatus> {
        let mut leaves = [0u16; MAX_VARIABLES];
        for (index, variable) in self.variables.iter().enumerate() {
            let mask = match variable[0] {
                DISABLED => continue,
                PRODUCT | SUM => {
                    let earlier = &leaves[..index];
                    let first = *earlier
                        .get(usize::from(variable[9]))
                        .ok_or_else(unsupported)?;
                    let second = *earlier
                        .get(usize::from(variable[10]))
                        .ok_or_else(unsupported)?;
                    if first == 0 || second == 0 {
                        return Err(unsupported());
                    }
                    first | second
                }
                _ => 1 << index,
            };
            leaves[index] = mask;
            for leaf in 0..self.variables.len() {
                if mask & (1 << leaf) != 0 {
                    variable_row(out, leaf)[0x0c + index / 8] |= 1 << (index % 8);
                }
            }
        }

        // Resolve each complete equation chain before using it as a branch.
        // A pass with pending nodes and no changes indicates a bad reference
        // or a cycle. The ROM table limits keep this storage off the heap.
        // Keep kernel codegen from adding an out-of-line memset relocation.
        let mut chains = [core::hint::black_box(0u16); MAX_EQUATIONS];
        loop {
            let mut pending = false;
            let mut progress = false;
            for (index, equation) in self.equations.iter().enumerate() {
                if !equation_active(equation) || chains[index] != 0 {
                    continue;
                }
                if let Some(mut mask) = equation_dependencies(equation, &leaves, &chains)? {
                    if equation[2] != INVALID_INDEX {
                        let next = chains[usize::from(equation[2])];
                        if next == 0 {
                            pending = true;
                            continue;
                        }
                        mask |= next;
                    }
                    chains[index] = mask | RESOLVED;
                    progress = true;
                } else {
                    pending = true;
                }
            }
            if !pending {
                break;
            }
            if !progress {
                return Err(unsupported());
            }
        }
        for (index, equation) in self.equations.iter().enumerate() {
            if !equation_active(equation) {
                continue;
            }
            // The root's next equation tracks its own dependencies. Compare
            // and min/max nodes include complete chains for both branches.
            let mask =
                equation_dependencies(equation, &leaves, &chains)?.ok_or_else(unsupported)?;
            for leaf in 0..self.variables.len() {
                if mask & (1 << leaf) != 0 {
                    variable_row(out, leaf)[0x2c + index / 8] |= 1 << (index % 8);
                }
            }
        }
        Ok(())
    }
}

fn equation_dependencies(
    equation: &Equation,
    leaves: &[u16; MAX_VARIABLES],
    chains: &[u16; MAX_EQUATIONS],
) -> Result<Option<u16>, NvStatus> {
    if equation[2] != INVALID_INDEX && usize::from(equation[2]) >= chains.len() {
        return Err(unsupported());
    }
    let mut mask = 0;
    if equation[0] != MINMAX {
        mask = *leaves
            .get(usize::from(equation[1]))
            .ok_or_else(unsupported)?;
        if mask == 0 {
            return Err(unsupported());
        }
    }
    if let Some([first, second]) = branch_equations(equation) {
        let first = *chains.get(usize::from(first)).ok_or_else(unsupported)?;
        let second = *chains.get(usize::from(second)).ok_or_else(unsupported)?;
        if first == 0 || second == 0 {
            return Ok(None);
        }
        mask |= first | second;
    }
    Ok(Some(mask & !RESOLVED))
}

fn variable_row(out: &mut [u8], index: usize) -> &mut [u8] {
    let start = VARIABLE_HEADER_BYTES + index * VARIABLE_BYTES;
    &mut out[start..start + VARIABLE_BYTES]
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::gpu::gp107_clock_programs::ClockPrograms;

    #[test]
    #[ignore = "requires the GP107 board ROM and a PMU capture from NVIDIA's drivers"]
    fn gp107_clock_vfe_matches_stock() {
        let mut rom = std::fs::read(std::env::var_os("GP107_BOARD_ROM").unwrap()).unwrap();
        let dir = std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let vfe = ClockVfe::from_rom(&rom).unwrap();
        let programs = ClockPrograms::from_rom(&rom).unwrap();
        assert_eq!(programs.validate_vfe(&vfe), Ok(()));
        let mut equations = std::vec![0u8; EQUATION_GROUP_BYTES];
        let mut variables = std::vec![0u8; VARIABLE_GROUP_BYTES];
        vfe.serialize_equations(&mut equations).unwrap();
        vfe.serialize_variables(&mut variables).unwrap();
        for (class, output, file) in [
            (0x19, variables, "group_13_19_1a23b0.bin"),
            (0x1a, equations, "group_13_1a_15a2a0.bin"),
        ] {
            let capture = std::fs::read(dir.join(file)).unwrap();
            assert_eq!(output.len(), capture.len());
            for (offset, (actual, stock)) in output.into_iter().zip(capture).enumerate() {
                assert_eq!(actual, stock, "PERF class {class:#x} offset {offset:#x}");
            }
        }

        let bit = rom_bit::locate(&rom, 0).unwrap();
        let perf = token_bytes(&rom, bit.offset, rom_bit::BitTokenId::Perf, 2).unwrap();
        let cvb =
            u32::from_le_bytes(perf[CVB_POINTER..CVB_POINTER + 4].try_into().unwrap()) as usize;
        let equations = cvb + VFE_HEADER_BYTES + usize::from(rom[cvb + 3]) * VBIOS_VARIABLE_BYTES;
        // The P2000's boost clock program uses equation 8. Kind 4 is omitted.
        rom[equations + 8 * VBIOS_EQUATION_BYTES] = 4;
        let vfe = ClockVfe::from_rom(&rom).unwrap();
        let programs = ClockPrograms::from_rom(&rom).unwrap();
        assert!(vfe.has_equation(9));
        assert_eq!(programs.validate_vfe(&vfe), Err(NvStatus::NOT_SUPPORTED));
    }
}
