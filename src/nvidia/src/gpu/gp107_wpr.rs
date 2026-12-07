// SPDX-License-Identifier: MIT
//
// GP107 protected-memory image layout reference: Linux v6.8 Nouveau
// nvkm/subdev/acr/gp102.c, nvkm/subdev/acr/lsfw.c,
// nvkm/engine/gr/gm200.c, and nvkm/engine/sec2/gp102.c.
// Copyright 2015 Red Hat Inc.
// Copyright 2019 Red Hat Inc.
// Copyright (c) 2017, NVIDIA CORPORATION. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a
// copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included
// in all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
// OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
// ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
// OTHER DEALINGS IN THE SOFTWARE.

use super::lsf_entry::{BootstrapOwner, Entry, Loader, Placement, Policy, Segments};
use super::lsf_image::Signature;
use super::pmu_ls_start::ARGUMENT_BYTES;
use super::wpr_blob::{
    dmem_bytes, BOOT_DESCRIPTOR_BYTES, FALCON_FECS, FALCON_GPCCS, FALCON_NVDEC, FALCON_PMU,
    FALCON_SEC2, LSB_HEADER_BYTES, WPR_HEADER_BYTES,
};

const FIRST_LSB: u32 = 0x300;
const FALCON_DPU: u32 = 1;
const WPR_ALIGNMENT: u32 = 0x4_0000;
const SEC2_EMEM_ARGUMENT: u32 = 0x100_0000;
const SEC2_UCODE_DMA: u32 = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Firmware,
    Placement,
    Output,
}

#[derive(Clone, Copy)]
pub struct GraphicsFirmware<'a> {
    pub bootloader: &'a [u8],
    pub instructions: &'a [u8],
    pub data: &'a [u8],
    pub signature: &'a [u8],
}

#[derive(Clone, Copy)]
pub struct Sec2Firmware<'a> {
    pub descriptor: &'a [u8],
    pub image: &'a [u8],
    pub signature: &'a [u8],
}

/// The Falcon 0 records selected from the GP107 PMU firmware pack.
#[derive(Clone, Copy)]
pub struct PmuFirmware<'a> {
    pub layout: &'a [u8],
    pub image: &'a [u8],
    pub signature: &'a [u8],
}

/// The version-matched controllers and their Falcon HWCFG register values.
#[derive(Clone, Copy)]
pub struct PmuWprClients<'a> {
    pub pmu: PmuFirmware<'a>,
    pub sec2: Sec2Firmware<'a>,
    pub pmu_hwcfg: u32,
    pub sec2_hwcfg: u32,
}

/// Additional signed clients used with NVIDIA's GP107 PMU ACR task.
pub struct AuxiliaryWprClients<'a> {
    pub dpu: PmuFirmware<'a>,
    pub nvdec_segments: &'a [u8],
    pub nvdec_image: &'a [u8],
    pub nvdec_signature: &'a [u8],
    pub dpu_hwcfg: u32,
}

struct Client<'a> {
    signature: Signature<'a>,
    loader: Loader,
    parts: [&'a [u8]; 3],
    image_bytes: u32,
}

#[derive(Clone, Copy)]
struct Bootstrap {
    lazy: bool,
    dma_context: u32,
    arguments: Option<u32>,
}

const GRAPHICS_BOOT: Bootstrap = Bootstrap {
    lazy: true,
    dma_context: 0,
    arguments: None,
};

const AUXILIARY_POLICY: Policy = Policy {
    bootstrap_owner: BootstrapOwner::Seven,
    falcon_3a2: true,
    owner_513: false,
};

fn aligned(value: u32, alignment: u32) -> Result<u32, Error> {
    Ok(value.checked_add(alignment - 1).ok_or(Error::Placement)? & !(alignment - 1))
}

fn word(input: &[u8], offset: usize) -> Result<u32, Error> {
    let field = input
        .get(offset..offset.checked_add(4).ok_or(Error::Firmware)?)
        .ok_or(Error::Firmware)?;
    Ok(u32::from_le_bytes(
        field.try_into().map_err(|_| Error::Firmware)?,
    ))
}

fn signed_for(signature: &[u8], id: u32) -> Result<Signature<'_>, Error> {
    let parsed = Signature::parse(signature).map_err(|_| Error::Firmware)?;
    if parsed.falcon_id() != id || parsed.supports_versioning() == 0 {
        return Err(Error::Firmware);
    }
    Ok(parsed)
}

#[inline(always)]
fn graphics(input: GraphicsFirmware<'_>, id: u32) -> Result<Client<'_>, Error> {
    let descriptor = word(input.bootloader, 12)? as usize;
    let image_start = word(input.bootloader, 16)? as usize;
    let Some(descriptor) = input
        .bootloader
        .get(descriptor..)
        .and_then(|bytes| bytes.get(..24))
    else {
        return Err(Error::Firmware);
    };
    let bootloader_size = aligned(word(descriptor, 12)?, 256)?;
    let code_offset = word(descriptor, 8)?;
    let available = word(input.bootloader, 20)?;
    if bootloader_size == 0
        || code_offset
            .checked_add(bootloader_size)
            .ok_or(Error::Firmware)?
            > available
        || input.instructions.is_empty()
        || input.data.is_empty()
    {
        return Err(Error::Firmware);
    }
    let code_start = image_start
        .checked_add(code_offset as usize)
        .ok_or(Error::Firmware)?;
    let bootloader_end = code_start
        .checked_add(bootloader_size as usize)
        .ok_or(Error::Firmware)?;
    let bootloader = input
        .bootloader
        .get(code_start..bootloader_end)
        .ok_or(Error::Firmware)?;
    let bootloader_imem_offset = word(descriptor, 0)?
        .checked_mul(256)
        .ok_or(Error::Firmware)?;
    let code_size = aligned(
        u32::try_from(input.instructions.len()).map_err(|_| Error::Firmware)?,
        256,
    )?;
    let data_size = aligned(
        u32::try_from(input.data.len()).map_err(|_| Error::Firmware)?,
        256,
    )?;
    let app_size = code_size.checked_add(data_size).ok_or(Error::Firmware)?;
    Ok(Client {
        signature: signed_for(input.signature, id)?,
        loader: Loader {
            bootloader_size,
            bootloader_imem_offset,
            app_start: bootloader_size,
            app_size,
            app_entry: 0,
            code_offset: 0,
            code_size,
            data_offset: code_size,
            data_size,
        },
        parts: [bootloader, input.instructions, input.data],
        image_bytes: bootloader_size
            .checked_add(app_size)
            .ok_or(Error::Firmware)?,
    })
}

#[inline(always)]
fn sec2(input: Sec2Firmware<'_>) -> Result<Client<'_>, Error> {
    let desc = input.descriptor;
    if desc.len() != word(desc, 0)? as usize || word(desc, 80)? != 0 {
        return Err(Error::Firmware);
    }
    let loader = Loader {
        bootloader_size: aligned(word(desc, 84)?, 256)?,
        bootloader_imem_offset: word(desc, 88)?,
        app_start: word(desc, 96)?,
        app_size: aligned(word(desc, 100)?, 256)?,
        app_entry: word(desc, 108)?,
        code_offset: word(desc, 116)?,
        code_size: word(desc, 120)?,
        data_offset: word(desc, 124)?,
        data_size: word(desc, 128)?,
    };
    let image_bytes = loader
        .app_start
        .checked_add(loader.app_size)
        .ok_or(Error::Firmware)?;
    let code_end = loader
        .code_offset
        .checked_add(loader.code_size)
        .ok_or(Error::Firmware)?;
    let data_end = loader
        .data_offset
        .checked_add(loader.data_size)
        .ok_or(Error::Firmware)?;
    if image_bytes as usize != input.image.len()
        || loader.app_start < loader.bootloader_size
        || (loader.app_start | loader.code_offset | loader.data_offset) & 255 != 0
        || code_end > loader.data_offset
        || data_end > loader.app_size
    {
        return Err(Error::Firmware);
    }
    Ok(Client {
        signature: signed_for(input.signature, FALCON_SEC2)?,
        loader,
        parts: [input.image, &[], &[]],
        image_bytes,
    })
}

fn next_entry(cursor: u32, bytes: u32) -> Result<u32, Error> {
    let lsb = aligned(cursor, 256)?;
    let image = aligned(lsb.checked_add(240).ok_or(Error::Placement)?, 4096)?;
    let end = image.checked_add(bytes).ok_or(Error::Placement)?;
    aligned(end, 256)?.checked_add(256).ok_or(Error::Placement)
}

#[inline(never)]
fn write_entry(
    client: &Client<'_>,
    cursor: u32,
    index: usize,
    wpr_address: u64,
    output: &mut [u8],
    boot: Bootstrap,
) -> Result<u32, Error> {
    let mut entry = Entry::from_loader(
        client.signature,
        client.loader,
        client.image_bytes,
        Policy {
            bootstrap_owner: BootstrapOwner::Seven,
            falcon_3a2: boot.lazy,
            owner_513: false,
        },
    );
    let placement = entry.place(cursor).map_err(|_| Error::Placement)?;
    let (table, records) = output.split_at_mut(placement.lsb_offset as usize);
    entry
        .write_headers(&mut table[index * 24..], records, true)
        .map_err(|_| Error::Placement)?;
    let img = placement.image_offset as usize;
    let code = img + (client.loader.app_start + client.loader.code_offset) as usize;
    let data = img + (client.loader.app_start + client.loader.data_offset) as usize;
    for (offset, payload) in [img, code, data].into_iter().zip(client.parts.iter()) {
        for (byte, source) in output[offset..offset + payload.len()]
            .iter_mut()
            .zip(payload.iter())
        {
            *byte = core::hint::black_box(*source);
        }
    }
    entry
        .write_boot_descriptor(
            wpr_address,
            boot.dma_context,
            boot.arguments,
            &mut output[placement.bootloader_data_offset as usize..],
        )
        .map_err(|_| Error::Placement)?;
    Ok(placement.next_offset)
}

// Keep the descriptor parser and each serialization in a separate frame:
// the kernel target cannot use aggregate stack copies via memcpy.
#[inline(never)]
fn inspect_graphics(input: GraphicsFirmware<'_>, id: u32) -> Result<u32, Error> {
    Ok(graphics(input, id)?.image_bytes)
}
#[inline(never)]
fn inspect_sec2(input: Sec2Firmware<'_>) -> Result<u32, Error> {
    Ok(sec2(input)?.image_bytes)
}
#[inline(never)]
fn write_graphics(
    input: GraphicsFirmware<'_>,
    id: u32,
    cursor: u32,
    index: usize,
    wpr_address: u64,
    output: &mut [u8],
) -> Result<u32, Error> {
    write_entry(
        &graphics(input, id)?,
        cursor,
        index,
        wpr_address,
        output,
        GRAPHICS_BOOT,
    )
}
#[inline(never)]
fn write_sec2(
    input: Sec2Firmware<'_>,
    cursor: u32,
    index: usize,
    wpr_address: u64,
    output: &mut [u8],
    boot: Bootstrap,
) -> Result<u32, Error> {
    let client = sec2(input)?;
    if boot
        .arguments
        .is_some_and(|offset| offset < client.loader.data_size)
    {
        return Err(Error::Placement);
    }
    write_entry(&client, cursor, index, wpr_address, output, boot)
}

/// Builds the signed GP107 shadow image for a caller-provided final WPR
/// address. The returned size is one region; the paired shadow and protected
/// regions each occupy that many bytes. Signature verification belongs to ACR.
pub fn compose(
    fecs: GraphicsFirmware<'_>,
    gpccs: GraphicsFirmware<'_>,
    controller: Sec2Firmware<'_>,
    wpr_address: u64,
    output: &mut [u8],
) -> Result<u32, Error> {
    if wpr_address & u64::from(WPR_ALIGNMENT - 1) != 0 {
        return Err(Error::Placement);
    }
    let next = next_entry(FIRST_LSB, inspect_graphics(fecs, FALCON_FECS)?)?;
    let next = next_entry(next, inspect_graphics(gpccs, FALCON_GPCCS)?)?;
    let next = next_entry(next, inspect_sec2(controller)?)?;
    let region = aligned(next, WPR_ALIGNMENT)?;
    wpr_address
        .checked_add(u64::from(region))
        .ok_or(Error::Placement)?;
    let output = output.get_mut(..region as usize).ok_or(Error::Output)?;
    for byte in output.iter_mut() {
        *byte = core::hint::black_box(0);
    }
    let next = write_graphics(fecs, FALCON_FECS, FIRST_LSB, 0, wpr_address, output)?;
    let next = write_graphics(gpccs, FALCON_GPCCS, next, 1, wpr_address, output)?;
    write_sec2(
        controller,
        next,
        2,
        wpr_address,
        output,
        Bootstrap {
            lazy: false,
            dma_context: SEC2_UCODE_DMA,
            arguments: Some(SEC2_EMEM_ARGUMENT),
        },
    )?;
    output[3 * 24..3 * 24 + 4].copy_from_slice(&u32::MAX.to_le_bytes());
    Ok(region)
}

/// Build the GP107 protected layout with graphics and NVIDIA's PMU/SEC2
/// firmware pair, in the order of those clients in NVIDIA's WPR table.
/// Producing this shadow image does not authenticate or start any Falcon.
pub fn compose_with_pmu(
    fecs: GraphicsFirmware<'_>,
    gpccs: GraphicsFirmware<'_>,
    controllers: PmuWprClients<'_>,
    wpr_address: u64,
    output: &mut [u8],
) -> Result<u32, Error> {
    compose_pmu_clients(fecs, gpccs, controllers, None, wpr_address, output)
}

/// Compose NVIDIA's complete GP107 WPR list, including NVDEC and DPU.
pub fn compose_pmu_clients(
    fecs: GraphicsFirmware<'_>,
    gpccs: GraphicsFirmware<'_>,
    controllers: PmuWprClients<'_>,
    auxiliary: Option<&AuxiliaryWprClients<'_>>,
    wpr_address: u64,
    output: &mut [u8],
) -> Result<u32, Error> {
    const SEC2_ARGUMENT_BYTES: u32 = 0x78;
    if wpr_address & u64::from(WPR_ALIGNMENT - 1) != 0 {
        return Err(Error::Placement);
    }
    if signed_for(controllers.pmu.signature, FALCON_PMU)?.version() != 2
        || signed_for(controllers.sec2.signature, FALCON_SEC2)?.version() != 2
    {
        return Err(Error::Firmware);
    }
    let sec2_arguments = dmem_bytes(controllers.sec2_hwcfg)
        .checked_sub(SEC2_ARGUMENT_BYTES)
        .ok_or(Error::Placement)?;
    let pmu_bytes = u32::try_from(controllers.pmu.image.len()).map_err(|_| Error::Firmware)?;
    let (first_graphics, graphics_index, pmu_index) = if let Some(auxiliary) = auxiliary {
        (
            nvdec_entry(auxiliary)?
                .place(FIRST_LSB)
                .map_err(|_| Error::Placement)?
                .next_offset,
            1,
            4,
        )
    } else {
        (FIRST_LSB, 0, 2)
    };
    let next = next_entry(first_graphics, inspect_graphics(gpccs, FALCON_GPCCS)?)?;
    let next = next_entry(next, inspect_graphics(fecs, FALCON_FECS)?)?;
    let next = if let Some(auxiliary) = auxiliary {
        let bytes = u32::try_from(auxiliary.dpu.image.len()).map_err(|_| Error::Firmware)?;
        next_entry(next, bytes)?
    } else {
        next
    };
    let next = next_entry(next, pmu_bytes)?;
    let next = next_entry(next, inspect_sec2(controllers.sec2)?)?;
    let region = aligned(next, WPR_ALIGNMENT)?;
    wpr_address
        .checked_add(u64::from(region))
        .ok_or(Error::Placement)?;
    let output = output.get_mut(..region as usize).ok_or(Error::Output)?;
    for byte in output.iter_mut() {
        *byte = core::hint::black_box(0);
    }
    if let Some(auxiliary) = auxiliary {
        write_nvdec(auxiliary, output)?;
    }
    let next = write_graphics(
        gpccs,
        FALCON_GPCCS,
        first_graphics,
        graphics_index,
        wpr_address,
        output,
    )?;
    let next = write_graphics(
        fecs,
        FALCON_FECS,
        next,
        graphics_index + 1,
        wpr_address,
        output,
    )?;
    let next = if let Some(auxiliary) = auxiliary {
        write_dpu(auxiliary, next, pmu_index - 1, wpr_address, output)?
    } else {
        next
    };
    let pmu = write_pmu_entry(
        controllers.pmu,
        next,
        pmu_index,
        wpr_address,
        controllers.pmu_hwcfg,
        output,
    )?;
    write_sec2(
        controllers.sec2,
        pmu.next_offset,
        pmu_index + 1,
        wpr_address,
        output,
        Bootstrap {
            lazy: true,
            dma_context: SEC2_UCODE_DMA,
            arguments: Some(sec2_arguments),
        },
    )?;
    let terminator = (pmu_index + 2) * WPR_HEADER_BYTES;
    output[terminator..terminator + 4].copy_from_slice(&u32::MAX.to_le_bytes());
    Ok(region)
}

#[inline(always)]
fn nvdec_entry<'a>(firmware: &AuxiliaryWprClients<'a>) -> Result<Entry<'a>, Error> {
    let segments = Segments::parse(firmware.nvdec_segments).map_err(|_| Error::Firmware)?;
    let bytes = u32::try_from(firmware.nvdec_image.len()).map_err(|_| Error::Firmware)?;
    if bytes == 0
        || segments
            .ucode_size
            .checked_add(segments.data_size)
            .is_none_or(|end| end > bytes)
        || segments
            .bootloader_data_offset
            .checked_add(segments.bootloader_data_size)
            .is_none_or(|end| end > bytes)
    {
        return Err(Error::Firmware);
    }
    Ok(Entry::from_segments(
        signed_for(firmware.nvdec_signature, FALCON_NVDEC)?,
        segments,
        bytes,
        AUXILIARY_POLICY,
    ))
}

#[inline(never)]
fn write_nvdec(firmware: &AuxiliaryWprClients<'_>, output: &mut [u8]) -> Result<(), Error> {
    let mut entry = nvdec_entry(firmware)?;
    let placement = entry.place(FIRST_LSB).map_err(|_| Error::Placement)?;
    let (table, records) = output.split_at_mut(placement.lsb_offset as usize);
    entry
        .write_headers(table, records, true)
        .map_err(|_| Error::Placement)?;
    let image = &mut output[placement.image_offset as usize..placement.next_offset as usize];
    for (byte, source) in image.iter_mut().zip(firmware.nvdec_image) {
        *byte = core::hint::black_box(*source);
    }
    Ok(())
}

#[inline(never)]
fn write_dpu(
    firmware: &AuxiliaryWprClients<'_>,
    cursor: u32,
    index: usize,
    wpr: u64,
    output: &mut [u8],
) -> Result<u32, Error> {
    if firmware.dpu.layout.len() != 0x294 || word(firmware.dpu.layout, 8)? != 4 {
        return Err(Error::Firmware);
    }
    let client = monolithic(firmware.dpu, FALCON_DPU)?;
    let arguments = dmem_bytes(firmware.dpu_hwcfg)
        .checked_sub(0x20)
        .filter(|offset| *offset >= client.loader.data_size)
        .ok_or(Error::Placement)?;
    write_entry(
        &client,
        cursor,
        index,
        wpr,
        output,
        Bootstrap {
            lazy: true,
            dma_context: 0,
            arguments: Some(arguments),
        },
    )
}

/// Serialize a GP107 Falcon 0 record at the caller's WPR table index and
/// placement cursor. The caller provides the protected GPU base and the
/// Falcon configuration word read from PMU register 0x10a108. Other records,
/// the terminator, region allocation and authentication belong to the caller.
pub fn write_pmu_entry(
    firmware: PmuFirmware<'_>,
    cursor: u32,
    index: usize,
    protected_base: u64,
    hwcfg: u32,
    output: &mut [u8],
) -> Result<Placement, Error> {
    // _nv028614rm selects the version-4, single-image layout on GP107.
    if firmware.layout.len() != 0x3ac || word(firmware.layout, 8)? != 4 {
        return Err(Error::Firmware);
    }
    let client = monolithic(firmware, FALCON_PMU)?;
    let Client {
        signature,
        loader,
        image_bytes,
        ..
    } = client;
    // _nv052146rm sets argv to the end of Falcon DMEM minus its 48-byte block.
    let arguments = dmem_bytes(hwcfg)
        .checked_sub(ARGUMENT_BYTES as u32)
        .filter(|offset| *offset >= loader.data_size)
        .ok_or(Error::Placement)?;
    let mut entry = Entry::from_loader(
        signature,
        loader,
        image_bytes,
        Policy {
            bootstrap_owner: BootstrapOwner::Seven,
            falcon_3a2: false,
            owner_513: false,
        },
    );
    let placement = entry.place(cursor).map_err(|_| Error::Placement)?;
    if protected_base & 255 != 0
        || protected_base
            .checked_add(u64::from(placement.next_offset))
            .is_none()
    {
        return Err(Error::Placement);
    }
    let header_start = index.checked_mul(WPR_HEADER_BYTES).ok_or(Error::Output)?;
    let header_end = header_start
        .checked_add(WPR_HEADER_BYTES)
        .ok_or(Error::Output)?;
    let lsb = placement.lsb_offset as usize;
    if header_end > lsb || placement.next_offset as usize > output.len() {
        return Err(Error::Output);
    }

    let (headers, records) = output.split_at_mut(lsb);
    entry
        .write_headers(
            &mut headers[header_start..header_end],
            &mut records[..LSB_HEADER_BYTES],
            true,
        )
        .map_err(|_| Error::Output)?;
    let boot_start = placement.bootloader_data_offset as usize;
    entry
        .write_boot_descriptor(
            protected_base,
            0,
            Some(arguments),
            &mut output[boot_start..boot_start + BOOT_DESCRIPTOR_BYTES],
        )
        .map_err(|_| Error::Placement)?;
    let image_start = placement.image_offset as usize;
    for (destination, source) in output[image_start..image_start + firmware.image.len()]
        .iter_mut()
        .zip(firmware.image)
    {
        *destination = core::hint::black_box(*source);
    }
    Ok(placement)
}

#[inline(always)]
fn monolithic(firmware: PmuFirmware<'_>, id: u32) -> Result<Client<'_>, Error> {
    let signature = signed_for(firmware.signature, id)?;
    let loader = Loader::parse(firmware.layout).map_err(|_| Error::Firmware)?;
    let image_bytes = u32::try_from(firmware.image.len()).map_err(|_| Error::Firmware)?;
    let app_end = loader
        .app_start
        .checked_add(loader.app_size)
        .ok_or(Error::Firmware)?;
    let code_end = loader
        .code_offset
        .checked_add(loader.code_size)
        .ok_or(Error::Firmware)?;
    let data_end = loader
        .data_offset
        .checked_add(loader.data_size)
        .ok_or(Error::Firmware)?;
    if app_end != image_bytes
        || (loader.app_start | loader.code_offset | loader.data_offset | image_bytes) & 255 != 0
        || loader.bootloader_size == 0
        || loader.bootloader_size > loader.app_start
        || loader.code_size == 0
        || loader.data_size == 0
        || code_end > loader.data_offset
        || data_end > loader.app_size
    {
        return Err(Error::Firmware);
    }
    Ok(Client {
        signature,
        loader,
        image_bytes,
        parts: [firmware.image, &[], &[]],
    })
}

#[cfg(test)]
#[path = "gp107_pmu_wpr_tests.rs"]
mod pmu_tests;
