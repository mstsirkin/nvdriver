extern crate std;

use super::{write_pmu_entry, Error, PmuFirmware};
use crate::gpu::firmware_pack::Pack;
use crate::gpu::firmware_unpack::{unpack, Limits, Workspace};
use std::env;
use std::fs;
use std::vec;

const PMU_CURSOR: u32 = 0x56e00;
const PMU_INDEX: usize = 4;
const WPR_BASE: u64 = 0x1_2000_0000;
// Captured at the stock GP107 PMU at boost acquire.
const HWCFG: u32 = 0x400e_0100;

fn word(slice: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(slice[offset..offset + 4].try_into().unwrap())
}

fn qword(slice: &[u8], offset: usize) -> u64 {
    u64::from_le_bytes(slice[offset..offset + 8].try_into().unwrap())
}

fn words(slice: &[u8], count: usize) -> impl Iterator<Item = u32> + '_ {
    (0..count).map(|index| word(slice, index * 4))
}

#[test]
#[ignore = "requires the GP107 PMU pack from a local NVIDIA installation"]
fn pmu_entry_installed_stock_pack() {
    let path = env::var_os("GP107_PMU_FIRMWARE_PACK").expect("set GP107_PMU_FIRMWARE_PACK");
    let bytes = fs::read(path).expect("read GP107 stock PMU pack");
    let pack = Pack::parse(&bytes).expect("parse GP107 stock PMU pack");
    let mut workspace = Workspace::new();
    let mut decode = |record: crate::gpu::firmware_pack::Record<'_>| {
        let mut result = vec![0; record.header.decoded_size as usize];
        let limits = Limits {
            max_output: 0x49500,
            max_blocks: 2048,
            max_symbols: 1_000_000,
        };
        let decoded = unpack(
            record.header,
            record.stored,
            &mut result,
            &mut workspace,
            limits,
        )
        .expect("unpack signed PMU asset");
        assert_eq!(decoded.bytes(), result.len());
        result
    };
    let layout = decode(pack.tagged(0x1143768, 0x12).unwrap());
    let image = decode(pack.tagged(0x1143768, 0x23).unwrap());
    let signature = decode(pack.descriptor(0x114b120).unwrap());
    let input = PmuFirmware {
        layout: &layout,
        image: &image,
        signature: &signature,
    };

    let mut output = vec![0x5a; 0xd8000];
    let actual = write_pmu_entry(input, PMU_CURSOR, PMU_INDEX, WPR_BASE, HWCFG, &mut output)
        .expect("serialize measured GP107 PMU entry placement");
    assert_eq!(actual.lsb_offset, 0x56e00);
    assert_eq!(actual.image_offset, 0x57000);
    assert_eq!(actual.bootloader_data_offset, 0xa0500);
    assert_eq!(actual.next_offset, 0xa0600);
    assert!(words(&output[24 * PMU_INDEX..], 6).eq([0, 0x56e00, 7, 0, 2, 1]));
    assert!(output[..24 * PMU_INDEX].iter().all(|byte| *byte == 0x5a));
    assert!(output[24 * (PMU_INDEX + 1)..0x56e00]
        .iter()
        .all(|byte| *byte == 0x5a));
    assert_eq!(&output[0x56e00..0x56ec0], &signature);
    assert!(words(&output[0x56ec0..], 12).eq([
        0x57000, 0x31300, 0x18200, 0x100, 0x5e00, 0xa0500, 0x100, 0x100, 0x3880, 0x31300, 0x2a10, 4
    ]));
    assert_eq!(&output[0x57000..0xa0500], &image);
    let boot = &output[0xa0500..0xa0554];
    assert_eq!(word(boot, 0x20), 0);
    assert_eq!(qword(boot, 0x24), WPR_BASE + 0x57100);
    assert_eq!(word(boot, 0x2c), 0);
    assert_eq!(word(boot, 0x30), 0x3880);
    assert_eq!(word(boot, 0x3c), 0);
    assert_eq!(qword(boot, 0x40), WPR_BASE + 0x88300);
    assert_eq!(word(boot, 0x48), 0x2a10);
    assert_eq!(word(boot, 0x4c), 1);
    assert_eq!(word(boot, 0x50), 0xffd0);
    assert!(output[0xa0554..].iter().all(|byte| *byte == 0x5a));

    assert_eq!(
        write_pmu_entry(input, PMU_CURSOR, PMU_INDEX, WPR_BASE, 0, &mut output),
        Err(Error::Placement)
    );
    assert_eq!(
        write_pmu_entry(
            input,
            PMU_CURSOR,
            PMU_INDEX,
            WPR_BASE,
            HWCFG,
            &mut output[..0xa05ff]
        ),
        Err(Error::Output)
    );
    assert_eq!(
        write_pmu_entry(
            input,
            PMU_CURSOR,
            PMU_INDEX,
            WPR_BASE + 1,
            HWCFG,
            &mut output
        ),
        Err(Error::Placement)
    );
}

#[test]
fn pmu_entry_rejects_truncated_layout() {
    let input = PmuFirmware {
        layout: &[],
        image: &[],
        signature: &[],
    };
    assert_eq!(
        write_pmu_entry(input, PMU_CURSOR, PMU_INDEX, WPR_BASE, HWCFG, &mut []),
        Err(Error::Firmware)
    );
}
