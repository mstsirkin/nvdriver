//! Legacy PMU command storage allocated in firmware-provided DMEM.
//! The command owner serializes allocation, publication and reply processing.
use nv_rs_abi::NvStatus;

const BLOCK_BYTES: u32 = 32;
const BLOCK_COUNT: usize = 128;
const INVALID_STATE: NvStatus = NvStatus(0x40);
const INVALID_ARGUMENT: NvStatus = NvStatus(0x1f);
const REGION_TOO_SMALL: NvStatus = NvStatus(0x1a);

pub struct CommandMemory {
    base: u32,
    block_count: usize,
    largest_run: usize,
    occupied: u128,
    starts: u128,
}

#[derive(Debug, PartialEq, Eq)]
pub enum Allocation {
    Allocated {
        offset: u32,
    },
    /// The original wait callback reports 0x51 and requests another poll.
    Pending,
    Rejected(NvStatus),
}

impl CommandMemory {
    /// Original _nv052004rm. Only complete 32-byte blocks inside the
    /// firmware-provided range can be allocated.
    pub fn new(offset: u32, bytes: u32) -> Result<Self, NvStatus> {
        let base = offset.wrapping_add(BLOCK_BYTES - 1) & !(BLOCK_BYTES - 1);
        let end = offset.wrapping_add(bytes) & !(BLOCK_BYTES - 1);
        let span = end.wrapping_sub(base);
        let block_count = (span / BLOCK_BYTES) as usize;
        if block_count > BLOCK_COUNT {
            return Err(REGION_TOO_SMALL);
        }
        Ok(Self {
            base,
            block_count,
            largest_run: block_count,
            occupied: 0,
            starts: 0,
        })
    }

    /// The FBQ command header can address only the first 64 KiB of DMEM.
    pub(super) fn fits_fbq_address(&self) -> bool {
        self.base <= (u32::from(u16::MAX) + 1) - self.block_count as u32 * BLOCK_BYTES
    }

    pub fn largest_free_bytes(&self) -> u32 {
        self.largest_run as u32 * BLOCK_BYTES
    }

    /// Original _nv055426rm. The selected run must be retained until
    /// firmware consumption is confirmed or publication is proven absent.
    pub fn allocate(&mut self, bytes: u16) -> Allocation {
        let needed = u32::from(bytes).div_ceil(BLOCK_BYTES) as usize;
        if needed == 0 {
            return Allocation::Rejected(INVALID_ARGUMENT);
        }
        if needed > self.block_count {
            return Allocation::Rejected(REGION_TOO_SMALL);
        }
        if needed > self.largest_run {
            return Allocation::Pending;
        }
        let mut run = 0;
        for index in 0..self.block_count {
            run = if self.occupied & (1 << index) == 0 {
                run + 1
            } else {
                0
            };
            if run == needed {
                let start = index + 1 - needed;
                self.occupied |= (u128::MAX >> (BLOCK_COUNT - needed)) << start;
                self.starts |= 1 << start;
                self.refresh_largest_run();
                return Allocation::Allocated {
                    offset: self.base.wrapping_add(start as u32 * BLOCK_BYTES),
                };
            }
        }
        Allocation::Rejected(INVALID_STATE)
    }

    /// Check the reserved blocks at this command's exact start. Adjacent
    /// allocations remain independent even when all the blocks are occupied.
    pub fn contains_command(&self, offset: u32, bytes: usize) -> bool {
        let distance = offset.wrapping_sub(self.base);
        let start = (distance / BLOCK_BYTES) as usize;
        let needed = bytes.div_ceil(BLOCK_BYTES as usize);
        if !distance.is_multiple_of(BLOCK_BYTES)
            || start >= self.block_count
            || needed == 0
            || needed > self.block_count - start
        {
            return false;
        }
        let first = 1 << start;
        let span = (u128::MAX >> (BLOCK_COUNT - needed)) << start;
        self.starts & span == first && self.occupied & span == span
    }

    /// Original _nv052002rm. Only the owning command start can release a
    /// reservation, so a continuation block or duplicate reply is rejected.
    /// Callers must match the reply to a live command before releasing it.
    pub fn release(&mut self, offset: u32) -> Result<(), NvStatus> {
        let distance = offset.wrapping_sub(self.base);
        let start = (distance / BLOCK_BYTES) as usize;
        if !distance.is_multiple_of(BLOCK_BYTES)
            || start >= self.block_count
            || self.starts & (1 << start) == 0
        {
            return Err(INVALID_STATE);
        }
        self.starts &= !(1 << start);
        for index in start..self.block_count {
            let bit = 1 << index;
            if self.occupied & bit == 0 || self.starts & bit != 0 {
                break;
            }
            self.occupied &= !bit;
        }
        self.refresh_largest_run();
        Ok(())
    }

    fn refresh_largest_run(&mut self) {
        let mut run = 0;
        self.largest_run = 0;
        for index in 0..self.block_count {
            run = if self.occupied & (1 << index) == 0 {
                run + 1
            } else {
                0
            };
            self.largest_run = self.largest_run.max(run);
        }
    }
}

#[cfg(test)]
#[path = "pmu_command_memory_tests.rs"]
mod tests;
