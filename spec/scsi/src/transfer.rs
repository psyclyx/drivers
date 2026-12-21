//! Checked ordinary reads and writes across transports.
//!
//! Combine a fixed-block capacity with the device's maximum transfer
//! length from Block Limits VPD. The transport supplies the largest
//! byte count it can represent in one command. All address, length
//! and alignment checks precede the first command.
//!
//! Linux `drivers/scsi/sd.c` uses `sd_read_capacity`,
//! `sd_setup_read_write_cmnd` and `sd_revalidate_disk` to select the
//! CDB width and combine the target and host limits. This subset always
//! uses at least a ten-byte CDB. No protection tuples are included.
use crate::{Capacity, Command};

/// Direction of an ordinary block transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation {
    /// From medium to host.
    Read,
    /// From host to medium.
    Write,
}

/// Target constraints learned during discovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// Number and size of logical blocks.
    pub capacity: Capacity,
    /// Maximum transfer length in logical blocks. Zero if not
    /// reported, including a missing Block Limits page.
    pub maximum: u32,
}

/// Request rejected before issuing any I/O.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Unsupported logical block length.
    BlockLength(u32),
    /// Empty or fractional number of logical blocks.
    Length,
    /// At least one requested LBA is beyond the medium.
    Range,
    /// The transport cannot carry a single logical block.
    Transport,
}

/// A sequence of nonempty, adjacent commands in increasing LBA order.
/// Every command is individually bounded by the host and device limits.
/// Iteration does not imply successful completion.
#[derive(Debug, Clone)]
pub struct Plan {
    lba: u64,
    remaining: u64,
    maximum: u32,
    block_len: u32,
    large: bool,
    operation: Operation,
    fua: bool,
}

impl Limits {
    /// Validate the complete request. `bytes` and `transport` are byte
    /// counts. `lba` is a logical block address. The caller selects FUA
    /// after checking that the device supports it.
    #[inline]
    pub fn plan(
        self,
        operation: Operation,
        lba: u64,
        bytes: u64,
        transport: u32,
        fua: bool,
    ) -> Result<Plan, Error> {
        let Capacity { blocks, block_len } = self.capacity;
        if !self.capacity.block_len_supported() {
            return Err(Error::BlockLength(block_len));
        }
        if bytes == 0 || bytes & u64::from(block_len - 1) != 0 {
            return Err(Error::Length);
        }
        let shift = block_len.trailing_zeros();
        let remaining = bytes >> shift;
        if remaining > blocks.saturating_sub(lba) {
            return Err(Error::Range);
        }
        let mut maximum = transport >> shift;
        if maximum == 0 {
            return Err(Error::Transport);
        }
        if self.maximum != 0 {
            maximum = maximum.min(self.maximum);
        }
        // linux: sd_read_capacity and SD_DEF_XFER_BLOCKS in sd.h.
        let large = blocks > u64::from(u32::MAX);
        if !large {
            maximum = maximum.min(u32::from(u16::MAX));
        }
        Ok(Plan {
            lba,
            remaining,
            maximum,
            block_len,
            large,
            operation,
            fua,
        })
    }
}

impl Plan {
    /// Logical blocks still to encode.
    #[must_use]
    pub const fn remaining(&self) -> u64 {
        self.remaining
    }
}

impl Iterator for Plan {
    type Item = Command;

    #[inline]
    fn next(&mut self) -> Option<Command> {
        if self.remaining == 0 {
            return None;
        }
        let n = self.remaining.min(u64::from(self.maximum)) as u32;
        let lba = self.lba;
        self.remaining -= u64::from(n);
        self.lba += u64::from(n);
        let fua = self.fua;
        let len = self.block_len;
        Some(match (self.operation, self.large) {
            (Operation::Read, false) => Command::read10(lba as u32, n as u16, fua, len),
            (Operation::Write, false) => Command::write10(lba as u32, n as u16, fua, len),
            (Operation::Read, true) => Command::read16(lba, n, fua, len),
            (Operation::Write, true) => Command::write16(lba, n, fua, len),
        })
    }
}

impl core::iter::FusedIterator for Plan {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Direction, opcode};
    use proptest::prelude::*;

    proptest! {
        #![proptest_config(ProptestConfig{failure_persistence: None, ..ProptestConfig::default()})]
        #[test]
        fn validates_whole_span_before_encoding(
            blocks in prop_oneof![any::<u64>(),0u64..65537,Just(u64::MAX)],
            block_len in prop_oneof![any::<u32>(),(9u32..=12u32).prop_map(|n| 1u32 << n)],
            lba in prop_oneof![any::<u64>(),0u64..65537,u64::MAX-32..=u64::MAX],
            bytes in prop_oneof![any::<u64>(),(0u64..65537).prop_map(|n| n*4096),Just(0)],
            transport in prop_oneof![any::<u32>(),0u32..8193],
        ) {
            let limits=Limits{capacity:Capacity{blocks,block_len},maximum:0};
            let block=u128::from(block_len);
            let ok=matches!(block_len,512|1024|2048|4096)
                && bytes>0 && u128::from(bytes)%block==0
                && u128::from(lba)*block+u128::from(bytes) <= u128::from(blocks)*block
                && transport>=block_len;
            prop_assert_eq!(limits.plan(Operation::Read,lba,bytes,transport,false).is_ok(),ok);
        }

        #[test]
        fn commands_cover_only_the_requested_blocks(
            block_shift in 9u32..=12,
            span in 1u64..257,
            small in any::<bool>(),
            origin in any::<u64>(),
            max_bytes in 4096u32..150_000,
            maximum in prop_oneof![0u32..65,Just(0)],
            write in any::<bool>(),
            fua in any::<bool>(),
        ) {
            let block_len = 1u32 << block_shift;
            let blocks = if small {u64::from(u32::MAX)} else {u64::MAX};
            let start = origin%(blocks-span+1);
            let limits=Limits{capacity:Capacity{blocks,block_len},maximum};
            let op=if write {Operation::Write} else {Operation::Read};
            let mut plan=limits.plan(op,start,span*u64::from(block_len),max_bytes,fua).unwrap();
            let mut left=span;
            let mut current=start;
            while left>0 {
                prop_assert_eq!(plan.remaining(),left);
                let command=plan.next().unwrap();
                let mut n=(max_bytes/block_len).min(left as u32);
                if maximum!=0 {n=n.min(maximum);}
                prop_assert!(n>0);
                let c=command.cdb;
                let expected = match (write,small) {
                    (true,true)=>opcode::WRITE_10,(true,false)=>opcode::WRITE_16,
                    (false,true)=>opcode::READ_10,(false,false)=>opcode::READ_16,
                };
                prop_assert_eq!(c.opcode(),expected);
                prop_assert_eq!(c.lba(),Some(current));
                prop_assert_eq!(c.blocks(),Some(n));
                prop_assert_eq!(c.fua(),fua);
                prop_assert_eq!(command.direction,if write{Direction::Out}else{Direction::In});
                prop_assert_eq!(command.data_len,n*block_len);
                left-=u64::from(n);
                current+=u64::from(n);
            }
            prop_assert!(plan.next().is_none());
            prop_assert_eq!(plan.remaining(),0);
        }
    }

    #[test]
    fn cdb_boundaries_and_last_block() {
        for blocks in [u64::from(u32::MAX), 1u64 << 32, u64::MAX] {
            let limits = Limits {
                capacity: Capacity {
                    blocks,
                    block_len: 512,
                },
                maximum: 0,
            };
            let mut p = limits
                .plan(
                    Operation::Read,
                    blocks - 65536,
                    65536 * 512,
                    u32::MAX,
                    false,
                )
                .unwrap();
            let n = p.next().unwrap().cdb.blocks().unwrap();
            if blocks == u64::from(u32::MAX) {
                assert_eq!(n, 65535);
                assert_eq!(p.next().unwrap().cdb.blocks(), Some(1));
            } else {
                assert_eq!(n, 65536);
            }
            assert!(p.next().is_none());
            assert_eq!(
                limits
                    .plan(Operation::Write, blocks - 1, 1024, 512, true)
                    .unwrap_err(),
                Error::Range
            );
        }
    }
}
