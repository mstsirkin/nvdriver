// SPDX-License-Identifier: MIT
//! Decode the GP107 HS ACR firmware format and prepare a local load image.
//! Format references: Linux v6.8 Nouveau include/nvfw/{acr,fw,hs}.h,
//! nvkm/falcon/fw.c and nvkm/subdev/acr/gp102.c. This module writes host buffers.

use core::ops::Range;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    Firmware,
    Region,
    Placement,
    Output,
}

pub struct AcrFirmware<'a> {
    pub bootloader: &'a [u8],
    pub boot_address: u32,
    non_secure_code: Range<u32>,
    secure_code: Range<u32>,
    dmem: Range<u32>,
    image: &'a [u8],
    signature_offset: usize,
    production: &'a [u8],
    debug: &'a [u8],
    stock_load: bool,
}

/// Raw GP107 OBJACR+0x1f0 assets from NVIDIA driver 580.178.04 bundle 0x1143150.
/// The separate SEC2 bootloader is identical in NVIDIA's tagged bundle and
/// the installed GP107 Linux firmware container.
pub struct StockLoad<'a> {
    pub image: &'a [u8],
    pub layout: &'a [u8],
    pub production: &'a [u8],
    pub debug: &'a [u8],
    pub patch_location: &'a [u8],
    pub patch_index: &'a [u8],
}

struct Container<'a> {
    header: &'a [u8],
    image: &'a [u8],
}

fn u32_at(data: &[u8], offset: usize) -> Result<u32, Error> {
    let bytes = slice(data, offset, 4)?;
    Ok(u32::from_le_bytes(
        bytes.try_into().map_err(|_| Error::Firmware)?,
    ))
}

fn slice(data: &[u8], at: usize, size: usize) -> Result<&[u8], Error> {
    data.get(at..at.checked_add(size).ok_or(Error::Firmware)?)
        .ok_or(Error::Firmware)
}

fn container(data: &[u8], header_len: usize) -> Result<Container<'_>, Error> {
    if u32_at(data, 0)? != 0x10de
        || u32_at(data, 4)? != 1
        || u32_at(data, 8)? as usize != data.len()
    {
        return Err(Error::Firmware);
    }
    Ok(Container {
        header: slice(data, u32_at(data, 12)? as usize, header_len)?,
        image: slice(data, u32_at(data, 16)? as usize, u32_at(data, 20)? as usize)?,
    })
}

fn segment(start: u32, len: u32, image_len: usize) -> Result<Range<u32>, Error> {
    let end = start.checked_add(len).ok_or(Error::Firmware)?;
    if len == 0 || end as usize > image_len {
        return Err(Error::Firmware);
    }
    Ok(start..end)
}

fn parse_bootloader(data: &[u8]) -> Result<(&[u8], u32), Error> {
    let boot = container(data, 24)?;
    let address = u32_at(boot.header, 0)?
        .checked_mul(256)
        .ok_or(Error::Firmware)?;
    let code = slice(
        boot.image,
        u32_at(boot.header, 8)? as usize,
        u32_at(boot.header, 12)? as usize,
    )?;
    Ok((code, address))
}

impl<'a> AcrFirmware<'a> {
    pub fn parse(ucode: &'a [u8], bootloader: &'a [u8]) -> Result<Self, Error> {
        let (bootloader, boot_address) = parse_bootloader(bootloader)?;
        let code = container(ucode, 32)?;
        let load = slice(
            ucode,
            u32_at(code.header, 24)? as usize,
            u32_at(code.header, 28)? as usize,
        )?;
        let apps = u32_at(load, 16)? as usize;
        if apps != 1 || u32_at(code.header, 4)? != 16 || u32_at(code.header, 12)? != 16 {
            return Err(Error::Firmware);
        }
        let non_secure_code = segment(u32_at(load, 0)?, u32_at(load, 4)?, code.image.len())?;
        let secure_code = segment(u32_at(load, 20)?, u32_at(load, 24)?, code.image.len())?;
        let dmem = segment(u32_at(load, 8)?, u32_at(load, 12)?, code.image.len())?;
        let signature = |offset| {
            let index = u32_at(ucode, u32_at(code.header, 20)? as usize)?;
            let base = u32_at(code.header, offset)?
                .checked_add(index)
                .ok_or(Error::Firmware)?;
            slice(ucode, base as usize, 16)
        };
        let signature_offset = u32_at(ucode, u32_at(code.header, 16)? as usize)? as usize;
        if signature_offset < dmem.start as usize
            || signature_offset.checked_add(16).ok_or(Error::Firmware)? > dmem.end as usize
        {
            return Err(Error::Firmware);
        }
        Ok(Self {
            bootloader,
            boot_address,
            non_secure_code,
            secure_code,
            dmem,
            image: code.image,
            signature_offset,
            production: signature(8)?,
            debug: signature(0)?,
            stock_load: false,
        })
    }

    /// Decode NVIDIA's raw tagged high-security image with the shared GP107 Linux
    /// SEC2 bootloader container. Region and signature preparation then use
    /// the same code as the legacy Linux image.
    #[inline(never)]
    pub fn parse_stock_load(load: &StockLoad<'a>, bootloader: &'a [u8]) -> Result<Self, Error> {
        if load.layout.len() != 36
            || load.production.len() != 16
            || load.debug.len() != 16
            || load.patch_location.len() != 4
            || load.patch_index.len() != 4
            || u32_at(load.layout, 16)? != 1
            || u32_at(load.patch_index, 0)? != 0
        {
            return Err(Error::Firmware);
        }
        let part = |offset, length| {
            segment(
                u32_at(load.layout, offset)?,
                u32_at(load.layout, length)?,
                load.image.len(),
            )
        };
        let non_secure_code = part(0, 4)?;
        let secure_code = part(20, 24)?;
        let dmem = part(8, 12)?;
        let signature_offset = u32_at(load.patch_location, 0)? as usize;
        if signature_offset < dmem.start as usize
            || signature_offset.checked_add(16).ok_or(Error::Firmware)? > dmem.end as usize
        {
            return Err(Error::Firmware);
        }
        let (bootloader, boot_address) = parse_bootloader(bootloader)?;
        Ok(Self {
            bootloader,
            boot_address,
            non_secure_code,
            secure_code,
            dmem,
            image: load.image,
            signature_offset,
            production: load.production,
            debug: load.debug,
            stock_load: true,
        })
    }

    pub fn non_secure_code(&self) -> Range<u32> {
        self.non_secure_code.clone()
    }

    pub fn secure_code(&self) -> Range<u32> {
        self.secure_code.clone()
    }

    pub fn dmem(&self) -> Range<u32> {
        self.dmem.clone()
    }

    pub fn image_size(&self) -> usize {
        self.image.len()
    }

    /// Prepares the ACR *load* image with the actual GPU addresses. The region
    /// descriptor belongs to writable firmware data. No payload is executed
    /// until a hardware backend binds and starts the bootloader.
    pub fn prepare_load(
        &self,
        shadow: u64,
        protected: u64,
        size: u32,
        debug_device: bool,
        output: &mut [u8],
    ) -> Result<(), Error> {
        const ALIGNMENT: u64 = 0x40000;
        let end = protected
            .checked_add(u64::from(size))
            .ok_or(Error::Region)?;
        if size == 0
            || (shadow | protected | u64::from(size)) & (ALIGNMENT - 1) != 0
            || shadow.checked_add(u64::from(size)) != Some(protected)
            || end >> 8 > u64::from(u32::MAX)
        {
            return Err(Error::Region);
        }
        let offset = self.dmem.start as usize;
        let descriptor_end = offset.checked_add(0x23c).ok_or(Error::Firmware)?;
        if descriptor_end > self.dmem.end as usize {
            return Err(Error::Firmware);
        }
        let fields = [
            (0x210, 1),
            (0x21c, 2),
            (0x220, (protected >> 8) as u32),
            (0x224, (end >> 8) as u32),
            (0x228, 1),
            (0x22c, if self.stock_load { 0xc } else { 0xf }),
            (0x230, 0xc),
            (0x234, 2),
            (0x238, (shadow >> 8) as u32),
        ];
        let signature_end = self.signature_offset + self.production.len();
        if fields.iter().any(|&(field, _)| {
            let start = offset + field;
            self.signature_offset < start + 4 && start < signature_end
        }) {
            return Err(Error::Firmware);
        }
        let output = self.copy_signed_image(debug_device, output)?;
        let descriptor = &mut output[offset..descriptor_end];
        for (offset, value) in fields {
            descriptor[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
        Ok(())
    }
    /// Copies an unmodified ACR unload payload and installs its selected signature.
    pub fn prepare_unload(&self, debug_device: bool, output: &mut [u8]) -> Result<(), Error> {
        self.copy_signed_image(debug_device, output).map(|_| ())
    }

    fn copy_signed_image<'b>(
        &self,
        debug_device: bool,
        output: &'b mut [u8],
    ) -> Result<&'b mut [u8], Error> {
        let output = output.get_mut(..self.image.len()).ok_or(Error::Output)?;
        for (byte, source) in output.iter_mut().zip(self.image.iter()) {
            *byte = core::hint::black_box(*source);
        }
        let signature = if debug_device {
            self.debug
        } else {
            self.production
        };
        for (byte, source) in output[self.signature_offset..self.signature_offset + signature.len()]
            .iter_mut()
            .zip(signature.iter())
        {
            *byte = core::hint::black_box(*source);
        }
        Ok(output)
    }

    pub const fn boot_descriptor_bytes(&self) -> usize {
        if self.stock_load {
            0x54
        } else {
            0x4c
        }
    }

    /// Packed v1 Falcon bootloader DMEM record, interpreted by the signed
    /// bootloader. The two DMA addresses use the bound GPU virtual address space.
    pub fn boot_descriptor(&self, image_address: u64, output: &mut [u8]) -> Result<(), Error> {
        if output.len() != self.boot_descriptor_bytes() {
            return Err(Error::Output);
        }
        if image_address & 0xff != 0 {
            return Err(Error::Placement);
        }
        let data_address = image_address
            .checked_add(u64::from(self.dmem.start))
            .ok_or(Error::Placement)?;
        let secure_offset = self
            .secure_code
            .start
            .checked_next_multiple_of(0x100)
            .ok_or(Error::Firmware)?;
        let secure_size = self.secure_code.end - self.secure_code.start;
        // The boot descriptor uses the rounded offset with the original byte
        // count. The ROM range check alone does not cover that encoded span.
        if secure_offset
            .checked_add(secure_size)
            .is_none_or(|end| end as usize > self.image_size())
        {
            return Err(Error::Firmware);
        }
        for word in output.as_chunks_mut::<4>().0 {
            word.copy_from_slice(&core::hint::black_box(0u32).to_le_bytes());
        }
        for (offset, value) in [
            (32, 1),
            (36, image_address as u32),
            (40, (image_address >> 32) as u32),
            (44, self.non_secure_code.start),
            (48, self.non_secure_code.end - self.non_secure_code.start),
            (52, secure_offset),
            (56, secure_size),
            (64, data_address as u32),
            (68, (data_address >> 32) as u32),
            (72, self.dmem.end - self.dmem.start),
        ] {
            output[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
        Ok(())
    }
}

/// The two graphics processors GP107 asks SEC2 to bootstrap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GraphicsFalcon {
    Fecs,
    Gpccs,
}

impl GraphicsFalcon {
    fn id(self) -> u32 {
        match self {
            Self::Fecs => 2,
            Self::Gpccs => 3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootstrapReplyError {
    UnexpectedReply,
    Firmware(u32),
}

/// The GP107 SEC2 queue owns the lifetime of this sequence ID. The command
/// requests a reset and an interrupt on completion. Wire format reference:
/// Nouveau Linux v6.8 include/nvfw/sec2.h and nvkm/falcon/cmdq.c.
pub fn bootstrap_command(falcon: GraphicsFalcon, sequence: u8) -> [u8; 16] {
    let mut command = [0; 16];
    command[..4].copy_from_slice(&[8, 16, 3, sequence]);
    command[12..].copy_from_slice(&falcon.id().to_le_bytes());
    command
}

/// A reply is accepted only for the outstanding sequence and requested Falcon.
pub fn check_bootstrap_reply(
    reply: &[u8],
    falcon: GraphicsFalcon,
    sequence: u8,
) -> Result<(), BootstrapReplyError> {
    let bad = BootstrapReplyError::UnexpectedReply;
    if reply.len() != 16
        || reply[0] != 8
        || reply[1] != 16
        || reply[3] != sequence
        || reply[4] != 0
        || u32_at(reply, 12).map_err(|_| bad)? != falcon.id()
    {
        return Err(bad);
    }
    match u32_at(reply, 8).map_err(|_| bad)? {
        0 => Ok(()),
        status => Err(BootstrapReplyError::Firmware(status)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gp107_sec2_checks_falcon_sequence_and_status() {
        for (falcon, id) in [(GraphicsFalcon::Fecs, 2), (GraphicsFalcon::Gpccs, 3)] {
            assert_eq!(
                bootstrap_command(falcon, 11),
                [8, 16, 3, 11, 0, 0, 0, 0, 0, 0, 0, 0, id, 0, 0, 0]
            );
            let mut reply = [8, 16, 0, 11, 0, 0, 0, 0, 0, 0, 0, 0, id, 0, 0, 0];
            assert_eq!(check_bootstrap_reply(&reply, falcon, 11), Ok(()));
            assert_eq!(
                check_bootstrap_reply(&reply, falcon, 12),
                Err(BootstrapReplyError::UnexpectedReply)
            );
            reply[8] = 5;
            assert_eq!(
                check_bootstrap_reply(&reply, falcon, 11),
                Err(BootstrapReplyError::Firmware(5))
            );
            reply[12] ^= 1;
            assert_eq!(
                check_bootstrap_reply(&reply, falcon, 11),
                Err(BootstrapReplyError::UnexpectedReply)
            );
        }
    }
}

#[cfg(test)]
mod load_signature_tests {
    use super::*;

    #[test]
    fn load_rejects_a_signature_slot_that_overlaps_descriptor_fields() {
        let image = [0; 0x400];
        let signature = [0x5a; 16];
        let mut output = [0xff; 0x400];
        let mut firmware = AcrFirmware {
            bootloader: &[],
            boot_address: 0,
            non_secure_code: 0..4,
            secure_code: 4..8,
            dmem: 0x100..0x400,
            image: &image,
            signature_offset: 0x310,
            production: &signature,
            debug: &signature,
            stock_load: false,
        };
        for stock_load in [false, true] {
            firmware.stock_load = stock_load;
            firmware.signature_offset = 0x310;
            assert_eq!(
                firmware.prepare_load(0x40000, 0x80000, 0x40000, false, &mut output),
                Err(Error::Firmware)
            );
            firmware.signature_offset = 0x180;
            assert_eq!(
                firmware.prepare_load(0x40000, 0x80000, 0x40000, false, &mut output),
                Ok(())
            );
            assert_eq!(output[0x180..0x190], signature);
        }
    }
}
