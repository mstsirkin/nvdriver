use nv_rs_core::gpu::gp107_wpr::{self, Error, GraphicsFirmware, Sec2Firmware};
use std::path::Path;

#[path = "support/gp107_firmware_file.rs"]
mod firmware_file;

fn firmware(name: &str) -> Vec<u8> {
    firmware_file::read(&Path::new("nvidia/gp107").join(format!("{name}.bin")))
}

fn signature(assets: &[Vec<u8>; 4]) -> GraphicsFirmware<'_> {
    GraphicsFirmware {
        bootloader: &assets[0],
        instructions: &assets[1],
        data: &assets[2],
        signature: &assets[3],
    }
}

fn fields(data: &[u8], offset: usize, expected: &[u32]) {
    let got: Vec<_> = expected
        .iter()
        .enumerate()
        .map(|(i, _)| {
            let start = offset + i * 4;
            u32::from_le_bytes(data[start..start + 4].try_into().unwrap())
        })
        .collect();
    assert_eq!(got, expected, "at {offset:#x}");
}

#[test]
#[ignore = "requires installed GP107 firmware"]
fn installed_firmware_builds_a_gp107_shadow_image() {
    let fecs = ["gr/fecs_bl", "gr/fecs_inst", "gr/fecs_data", "gr/fecs_sig"].map(firmware);
    let gpccs = [
        "gr/gpccs_bl",
        "gr/gpccs_inst",
        "gr/gpccs_data",
        "gr/gpccs_sig",
    ]
    .map(firmware);
    let sec2 = ["sec2/desc-1", "sec2/image-1", "sec2/sig-1"].map(firmware);
    let controller = Sec2Firmware {
        descriptor: &sec2[0],
        image: &sec2[1],
        signature: &sec2[2],
    };
    let mut image = vec![0xcc; 0x40000];
    let base = 0xf8000000;
    let size = gp107_wpr::compose(
        signature(&fecs),
        signature(&gpccs),
        controller,
        base,
        &mut image,
    )
    .unwrap();
    assert_eq!(size, 0x40000);
    fields(&image, 0x00, &[2, 0x300, 7, 1, 2, 1]);
    fields(&image, 0x18, &[3, 0x7700, 7, 1, 2, 1]);
    fields(&image, 0x30, &[7, 0xbd00, 7, 0, 1, 1]);
    fields(&image, 0x48, &[u32::MAX]);

    // Read placement independently from the hardware headers, then check that
    // the original signed payload runs and aligned descriptor fields agree.
    for (index, (assets, start_tag)) in [(&fecs, 0x5c00), (&gpccs, 0x3400)].into_iter().enumerate()
    {
        let lsb =
            u32::from_le_bytes(image[index * 24 + 4..index * 24 + 8].try_into().unwrap()) as usize;
        assert_eq!(&image[lsb..lsb + 192], assets[3]);
        let tail = lsb + 192;
        let img = u32::from_le_bytes(image[tail..tail + 4].try_into().unwrap()) as usize;
        let code = assets[1].len().next_multiple_of(256);
        let data = assets[2].len().next_multiple_of(256);
        let descriptor = img + 256 + code + data;
        fields(
            &image,
            tail,
            &[
                img as u32,
                (256 + code) as u32,
                data as u32,
                256,
                start_tag,
                descriptor as u32,
                256,
                256,
                code as u32,
                (256 + code) as u32,
                data as u32,
                if index == 1 { 8 } else { 0 },
            ],
        );
        fields(
            &image,
            descriptor + 32,
            &[0, base as u32 + img as u32 + 256, 0, 0, code as u32],
        );
        assert_eq!(&image[img..img + 256], &assets[0][64..320]);
        assert_eq!(&image[img + 256..img + 256 + assets[1].len()], assets[1]);
        assert_eq!(
            &image[img + 256 + code..img + 256 + code + assets[2].len()],
            assets[2]
        );
    }
    // Place the same signed boot code after a prefix in the firmware data section.
    let mut relocated = fecs.clone();
    let bl = &mut relocated[0];
    let desc = u32::from_le_bytes(bl[12..16].try_into().unwrap()) as usize;
    let start = u32::from_le_bytes(bl[16..20].try_into().unwrap()) as usize;
    bl.copy_within(start..start + 256, start + 256);
    bl[start..start + 256].fill(0xcc);
    bl[desc + 8..desc + 12].copy_from_slice(&256u32.to_le_bytes());
    let mut rebuilt = vec![0xcc; image.len()];
    gp107_wpr::compose(
        signature(&relocated),
        signature(&gpccs),
        controller,
        base,
        &mut rebuilt,
    )
    .unwrap();
    assert!(
        image == rebuilt,
        "firmware code offset must select the signed boot instructions"
    );
    relocated[0][desc + 8..desc + 12].copy_from_slice(&512u32.to_le_bytes());
    assert_eq!(
        gp107_wpr::compose(
            signature(&relocated),
            signature(&gpccs),
            controller,
            base,
            &mut rebuilt
        ),
        Err(Error::Firmware)
    );

    let sec2_lsb = u32::from_le_bytes(image[0x34..0x38].try_into().unwrap()) as usize;
    let sec2_tail = sec2_lsb + 192;
    let sec2_image =
        u32::from_le_bytes(image[sec2_tail..sec2_tail + 4].try_into().unwrap()) as usize;
    let sec2_desc = sec2_image + sec2[1].len();
    assert_eq!(&image[sec2_lsb..sec2_lsb + 192], sec2[2]);
    assert_eq!(&image[sec2_image..sec2_desc], sec2[1]);
    fields(
        &image,
        sec2_tail,
        &[
            sec2_image as u32,
            0x5500,
            0x15700,
            0x200,
            0xfd00,
            sec2_desc as u32,
            256,
            0x700,
            0x21b0,
            0x5500,
            0x5474,
            0,
        ],
    );
    fields(
        &image,
        sec2_desc + 32,
        &[
            6,
            base as u32 + sec2_image as u32 + 0x200,
            0,
            0x500,
            0x21b0,
            0,
            0,
            0x500,
            base as u32 + sec2_image as u32 + 0x5500,
            0,
            0x5474,
            1,
            0x1000000,
        ],
    );
    let mut empty_loader = sec2[0].clone();
    empty_loader[84..88].fill(0);
    assert_eq!(
        gp107_wpr::compose(
            signature(&fecs),
            signature(&gpccs),
            Sec2Firmware {
                descriptor: &empty_loader,
                ..controller
            },
            base,
            &mut image
        ),
        Err(Error::Firmware)
    );
    assert_eq!(
        gp107_wpr::compose(
            signature(&gpccs),
            signature(&fecs),
            controller,
            base,
            &mut image
        ),
        Err(Error::Firmware)
    );
    assert_eq!(
        gp107_wpr::compose(
            signature(&fecs),
            signature(&gpccs),
            Sec2Firmware {
                image: &sec2[1][..30],
                ..controller
            },
            base,
            &mut image
        ),
        Err(Error::Firmware)
    );
    assert_eq!(
        gp107_wpr::compose(
            signature(&fecs),
            signature(&gpccs),
            controller,
            base + 1,
            &mut image
        ),
        Err(Error::Placement)
    );
    assert_eq!(
        gp107_wpr::compose(
            signature(&fecs),
            signature(&gpccs),
            controller,
            base,
            &mut image[..64]
        ),
        Err(Error::Output)
    );
}

#[test]
#[ignore = "requires installed GP107 firmware"]
fn installed_acr_image_uses_the_correct_segments_and_regions() {
    use nv_rs_core::gpu::gp107_acr::{AcrFirmware, Error};
    let load = firmware("acr/ucode_load");
    let boot = firmware("acr/bl");
    let acr = AcrFirmware::parse(&load, &boot).unwrap();
    assert_eq!(acr.non_secure_code(), 0..0x100);
    assert_eq!(acr.secure_code(), 0x100..0x2900);
    assert_eq!(acr.dmem(), 0x2900..0x3900);
    assert_eq!(acr.boot_address, 0xfd00);
    assert_eq!(acr.bootloader, &boot[0x200..0x400]);
    let mut output = vec![0u8; acr.image_size()];
    acr.prepare_load(0xf7fc0000, 0xf8000000, 0x40000, false, &mut output)
        .unwrap();
    fields(
        &output,
        0x2900 + 0x210,
        &[1, 0, 0, 2, 0xf80000, 0xf80400, 1, 0xf, 0xc, 2, 0xf7fc00],
    );
    assert_eq!(&output[0x3820..0x3830], &load[0x130..0x140]);
    acr.prepare_load(0xf7fc0000, 0xf8000000, 0x40000, true, &mut output)
        .unwrap();
    assert_eq!(&output[0x3820..0x3830], &load[0x120..0x130]);
    assert_eq!(
        acr.prepare_load(0xf7fc0000, 0xf8000010, 0x40000, false, &mut output),
        Err(Error::Region)
    );
    assert_eq!(
        acr.prepare_load(0xf7fc0000, 0xf8000000, 0x40000, false, &mut output[..64]),
        Err(Error::Output)
    );
    assert!(AcrFirmware::parse(&load[..0x200], &boot).is_err());
    let mut descriptor = [0xcc; 76];
    acr.boot_descriptor(0x10000, &mut descriptor).unwrap();
    fields(&descriptor, 0, &[0; 8]);
    fields(
        &descriptor,
        32,
        &[
            1, 0x10000, 0, 0, 0x100, 0x100, 0x2800, 0, 0x12900, 0, 0x1000,
        ],
    );
    assert_eq!(
        acr.boot_descriptor(0x10001, &mut descriptor),
        Err(Error::Placement)
    );

    let unload_blob = firmware("acr/ucode_unload");
    let unload_boot = firmware("acr/unload_bl");
    let unload = AcrFirmware::parse(&unload_blob, &unload_boot).unwrap();
    assert_eq!(unload.image_size(), 0xb00);
    let mut output = vec![0u8; unload.image_size()];
    unload.prepare_unload(false, &mut output).unwrap();
    let mut debug_output = vec![0u8; unload.image_size()];
    unload.prepare_unload(true, &mut debug_output).unwrap();
    // The signed unload container places its debug and production signatures
    // at 0x120 and 0x130, with one patch at offset 0xa00 in the image.
    assert_eq!(&output[0xa00..0xa10], &unload_blob[0x130..0x140]);
    assert_eq!(&debug_output[0xa00..0xa10], &unload_blob[0x120..0x130]);
    assert_eq!(
        unload.prepare_unload(false, &mut output[..64]),
        Err(Error::Output)
    );
    println!("GP107 signed ACR load and unload images and boot descriptor validated");
}
