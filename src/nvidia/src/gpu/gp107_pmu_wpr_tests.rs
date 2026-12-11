extern crate std;

use super::{
    compose_pmu_clients, compose_with_pmu, write_pmu_entry, AuxiliaryWprClients, Error,
    GraphicsFirmware, PmuFirmware, PmuWprClients, Sec2Firmware,
};
use crate::gpu::firmware_pack::{Pack, Record};
use crate::gpu::firmware_unpack::{unpack, Limits, Workspace};
use std::env;
use std::fs;
use std::path::Path;
#[path = "../../tests/support/gp107_firmware_file.rs"]
mod firmware_file;
use std::vec;
use std::vec::Vec;

const PMU_CURSOR: u32 = 0x56e00;
const PMU_INDEX: usize = 4;
const WPR_BASE: u64 = 0x1_2000_0000;
// Captured from the GP107 PMU when NVIDIA's driver acquired boost.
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

fn decode(record: Record<'_>, workspace: &mut Workspace) -> Vec<u8> {
    let mut result = vec![0; record.header.decoded_size as usize];
    let limits = Limits {
        max_output: 0x49500,
        max_blocks: 2048,
        max_symbols: 1_000_000,
    };
    let decoded = unpack(record.header, record.stored, &mut result, workspace, limits)
        .expect("unpack signed firmware");
    assert_eq!(decoded.bytes(), result.len());
    result
}

fn stock_pack_bytes() -> Vec<u8> {
    let path = env::var_os("GP107_PMU_FIRMWARE_PACK").expect("set GP107_PMU_FIRMWARE_PACK");
    fs::read(path).expect("read NVIDIA GP107 firmware pack")
}

#[test]
fn sec2_requires_executable_application_code() {
    let mut descriptor = [0; 132];
    let mut signature = [0; 192];
    signature[72..76].copy_from_slice(&super::FALCON_SEC2.to_le_bytes());
    signature[76..80].copy_from_slice(&1u32.to_le_bytes());
    for (offset, value) in [(0, 132u32), (84, 256), (96, 256)] {
        descriptor[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
    }
    let image = [0; 512];
    let bootloader_only = Sec2Firmware {
        descriptor: &descriptor,
        signature: &signature,
        image: &image[..256],
    };
    assert!(matches!(super::sec2(bootloader_only), Err(Error::Firmware)));

    for offset in [100, 120, 124] {
        descriptor[offset..offset + 4].copy_from_slice(&256u32.to_le_bytes());
    }
    assert!(super::sec2(Sec2Firmware {
        descriptor: &descriptor,
        signature: &signature,
        image: &image,
    })
    .is_ok());
}

#[test]
#[ignore = "requires the GP107 PMU pack from a local NVIDIA installation"]
fn pmu_entry_installed_stock_pack() {
    let bytes = stock_pack_bytes();
    let pack = Pack::parse(&bytes).expect("parse NVIDIA GP107 PMU pack");
    let mut workspace = Workspace::new();
    let mut decode = |record| decode(record, &mut workspace);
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

fn graphics_assets(falcon: &str) -> [Vec<u8>; 4] {
    ["bl", "inst", "data", "sig"].map(|part| {
        let firmware = Path::new("nvidia/gp107/gr").join(std::format!("{falcon}_{part}.bin"));
        firmware_file::read(&firmware)
    })
}

fn graphics(assets: &[Vec<u8>; 4]) -> GraphicsFirmware<'_> {
    GraphicsFirmware {
        bootloader: &assets[0],
        instructions: &assets[1],
        data: &assets[2],
        signature: &assets[3],
    }
}

#[test]
#[ignore = "requires the NVIDIA GP107 PMU/SEC2 pack and installed GPU firmware"]
fn pmu_entry_composes_with_matching_sec2() {
    let bytes = stock_pack_bytes();
    let pack = Pack::parse(&bytes).expect("parse NVIDIA GP107 firmware pack");
    let mut workspace = Workspace::new();
    let mut decode = |record| decode(record, &mut workspace);
    let pmu = [0x114f680, 0x114f698, 0x114b120].map(|id| decode(pack.descriptor(id).unwrap()));
    let sec2 = [0x1153b08, 0x1153af0, 0x1153b20].map(|id| decode(pack.descriptor(id).unwrap()));
    let input = PmuWprClients {
        pmu: PmuFirmware {
            layout: &pmu[0],
            image: &pmu[1],
            signature: &pmu[2],
        },
        sec2: Sec2Firmware {
            descriptor: &sec2[0],
            image: &sec2[1],
            signature: &sec2[2],
        },
        pmu_hwcfg: HWCFG,
        sec2_hwcfg: 0x2042_0100,
    };
    let fecs = graphics_assets("fecs");
    let gpccs = graphics_assets("gpccs");
    let mut shadow = vec![0xcc; 0xc0000];
    assert_eq!(
        compose_with_pmu(
            graphics(&fecs),
            graphics(&gpccs),
            input,
            WPR_BASE,
            &mut shadow
        ),
        Ok(0xc0000)
    );
    assert_eq!(
        [0, 24, 48, 72, 96].map(|off| word(&shadow, off)),
        [3, 2, 0, 7, u32::MAX]
    );
    assert_eq!([36, 60, 84].map(|off| word(&shadow, off)), [1, 0, 1]);
    // NVIDIA's firmware uses different DMA contexts and DMEM argument offsets for the two Falcons.
    for (header, payload, dma, args) in [(48, &pmu[1], 0, 0xffd0), (72, &sec2[1], 6, 0xff88)] {
        let lsb = word(&shadow, header + 4) as usize;
        let image = word(&shadow, lsb + 0xc0) as usize;
        let descriptor = word(&shadow, lsb + 0xd4) as usize;
        assert_eq!(&shadow[image..image + payload.len()], payload);
        assert_eq!(word(&shadow, descriptor + 0x20), dma);
        assert_eq!(word(&shadow, descriptor + 0x4c), 1);
        assert_eq!(word(&shadow, descriptor + 0x50), args);
    }
    let mut mismatched = input;
    mismatched.sec2.signature = &[];
    assert_eq!(
        compose_with_pmu(
            graphics(&fecs),
            graphics(&gpccs),
            mismatched,
            WPR_BASE,
            &mut shadow
        ),
        Err(Error::Firmware)
    );
    if pack.descriptor(0x114c290).is_some() {
        let dpu = [0x114c290, 0x114c278, 0x1147a60].map(|id| decode(pack.descriptor(id).unwrap()));
        let nvdec =
            [0x1147190, 0x11471c0, 0x11475f8].map(|id| decode(pack.descriptor(id).unwrap()));
        let auxiliary = AuxiliaryWprClients {
            dpu: PmuFirmware {
                layout: &dpu[0],
                image: &dpu[1],
                signature: &dpu[2],
            },
            nvdec_segments: &nvdec[0],
            nvdec_image: &nvdec[1],
            nvdec_signature: &nvdec[2],
            dpu_hwcfg: 0xc000,
        };
        shadow.resize(0x10_0000, 0xcc);
        assert_eq!(
            compose_pmu_clients(
                graphics(&fecs),
                graphics(&gpccs),
                input,
                Some(&auxiliary),
                WPR_BASE,
                &mut shadow,
            ),
            Ok(0x10_0000)
        );
        // The installed Linux GR images have shorter code sections than the
        // images from NVIDIA's driver. The following Falcon image starts still match.
        for (index, (id, lsb, image, descriptor)) in [
            (4, 0x300, 0x1000, 0x38e00),
            (3, 0x39300, 0x3a000, 0x3dc00),
            (2, 0x3dd00, 0x3e000, 0x44600),
            (1, 0x44700, 0x45000, 0x56d00),
            (0, 0x56e00, 0x57000, 0xa0500),
            (7, 0xa0600, 0xa1000, 0xd7100),
        ]
        .into_iter()
        .enumerate()
        {
            assert_eq!(word(&shadow, 24 * index), id);
            assert_eq!(word(&shadow, 24 * index + 4), lsb);
            assert_eq!(word(&shadow, lsb as usize + 0xc0), image);
            assert_eq!(word(&shadow, lsb as usize + 0xd4), descriptor);
        }
        assert_eq!(word(&shadow, 6 * 24), u32::MAX);
        assert_eq!(&shadow[0x1000..0x39300], &nvdec[1]);
        assert_eq!(&shadow[0x45000..0x56d00], &dpu[1]);
        let boot = &shadow[0x56d00..0x56d54];
        assert_eq!(qword(boot, 0x24), WPR_BASE + 0x45100);
        assert_eq!(qword(boot, 0x40), WPR_BASE + 0x51000);
        assert_eq!(word(boot, 0x50), 0x5fe0);
    }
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
