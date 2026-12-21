//! Staged, serialized boot and maintenance reads and writes. The
//! synchronous queue API remains available for directly mapped DMA.
//! linux: drivers/scsi/sd.c `sd_setup_read_write_cmnd`,
//! drivers/scsi/ufs/ufshcd.c `ufshcd_map_sg`.
use super::{Disk, MAX_SEGMENTS, ScsiQueue, Slot, chunk_size};
use crate::{Controller, Fault, Quirks, Result};
use hw::{DmaBuffer, Hal, Mmio};
use scsi::transfer::Operation;

/// The caller's data for a staged transfer. Extent is the slice length.
pub enum Data<'a> {
    /// Copy into each successful destination range only on a complete
    /// READ response.
    Read(&'a mut [u8]),
    /// Copy each source range into the staging buffer before issue.
    Write(&'a [u8]),
}

/// One contiguous request on an ordinary LU.
pub struct Transfer<'a> {
    /// First logical block.
    pub lba: u64,
    /// Request Force Unit Access on each command if supported.
    pub fua: bool,
    /// A nonempty integer number of logical blocks.
    pub data: Data<'a>,
}

fn ceiling(quirks: Quirks, entries: u16, bytes: usize) -> u32 {
    let count = usize::from(entries).min(MAX_SEGMENTS) as u32;
    (count * chunk_size(quirks)).min(u32::try_from(bytes).unwrap_or(u32::MAX))
}

impl<D: DmaBuffer> Slot<D> {
    /// Bytes confirmed by complete commands in the most recent
    /// [`transfer`](Self::transfer), including an interrupted transfer.
    /// An unconfirmed write may still have changed media.
    #[must_use]
    pub const fn confirmed(&self) -> usize {
        self.confirmed
    }

    /// Use a disk from [`probe_io`](Self::probe_io). Preflight all
    /// block, capacity and write protection bounds.
    /// Then stage unencrypted I/O a command at a time. Use separate
    /// storage for other outstanding commands. Do not access or drop
    /// the DMA slot until its tag has completed or been retired after
    /// recovery. A cancelled request retains the completed prefix in
    /// [`confirmed`](Self::confirmed). No write is retried. Reprobe on
    /// unit attention or any change of LU configuration.
    pub async fn transfer<M: Mmio, P, Q: ScsiQueue, H: Hal + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &H,
        q: &mut Q,
        disk: &Disk,
        mut request: Transfer<'_>,
    ) -> Result<()> {
        self.confirmed = 0;
        let (op, bytes) = match &request.data {
            Data::Read(dst) => (Operation::Read, dst.len()),
            Data::Write(src) => (Operation::Write, src.len()),
        };
        let max = ceiling(c.quirks(), q.limits().0, self.buffer.len());
        let plan = disk.plan(op, request.lba, bytes as u64, max, request.fua)?;
        self.check(c, 0)?;
        for cmd in plan {
            let end = self.confirmed + cmd.data_len as usize;
            let span = self.confirmed..end;
            if let Data::Write(src) = &request.data {
                self.buffer.write_bytes(0, &src[span.clone()]);
            }
            let n = self.run(c, h, q, disk.unit().unit_index, cmd, 0).await?;
            if n != cmd.data_len {
                return Err(Fault::ServiceResponse.into());
            }
            if let Data::Read(dst) = &mut request.data {
                self.buffer.read_bytes(0, &mut dst[span]);
            }
            self.confirmed = end;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #![proptest_config(ProptestConfig{failure_persistence:None,..ProptestConfig::default()})]
        #[test]
        fn transport_ceiling_uses_whole_prdt_budget(
            entries in prop_oneof![0u16..40,any::<u16>()],
            bytes in prop_oneof![0usize..100_000,any::<usize>()],
            exynos in any::<bool>()
        ){
            let q=if exynos{Quirks::EXYNOS}else{Quirks::NONE};
            let per=if exynos{4096}else{262_144};
            let expected=bytes.min(usize::from(entries).min(32)*per);
            prop_assert_eq!(ceiling(q,entries,bytes) as usize,expected);
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn staged_transfer_cannot_overrun_prdt() {
    let entries: u16 = kani::any();
    let bytes: usize = kani::any();
    let exynos: bool = kani::any();
    let q = if exynos { Quirks::EXYNOS } else { Quirks::NONE };
    let n = ceiling(q, entries, bytes) as usize;
    let per = if exynos { 4096 } else { 262_144 };
    let slots = usize::from(entries).min(MAX_SEGMENTS);
    assert_eq!(n, bytes.min(slots * per));
}
