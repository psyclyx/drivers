//! NAL queue management. Firmware records are in two 128-entry rings
//! with cumulative 32-bit counters. Reserve an extra unmapped-to-firmware
//! entry for burst overfetch on each allocation. See mfc_core_nal_q.c.
use crate::{
    Error, Fault, Invalid, Result,
    nal::{self, Entry},
    regs as r,
    session::Pending,
    submit::Prepared,
};
use hw::{Barrier, DescRing, DmaBuffer, Fence, Mmio, bytes::DmaBytes, ring::ConstShift};

/// Firmware ring allocations, each [`nal::BUFFER`] bytes or larger.
pub struct QueueBuffers<D> {
    /// Host to firmware records.
    pub input: D,
    /// Firmware to host completions.
    pub output: D,
}

/// Software counters. Distances are wrapping differences.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Counts {
    /// Total requests published since queue start.
    pub posted: u32,
    /// Total responses consumed by the driver.
    pub retired: u32,
}
impl Counts {
    /// Number of live NAL commands.
    #[inline]
    pub const fn outstanding(self) -> u32 {
        self.posted.wrapping_sub(self.retired)
    }
    /// Byte offset of the next unread response.
    #[inline]
    pub const fn offset(self) -> usize {
        (self.retired % nal::SLOTS) as usize * nal::ENTRY
    }
    /// Check that the device has not produced more replies than there
    /// are outstanding requests, even across counter wrap.
    #[inline]
    pub const fn available(self, produced: u32) -> Option<u32> {
        let n = produced.wrapping_sub(self.retired);
        if n <= self.outstanding() && self.outstanding() <= nal::SLOTS {
            Some(n)
        } else {
            None
        }
    }
}

#[derive(Clone, Copy)]
struct Active {
    command: u32,
    decode: bool,
    number: u32,
    job: Pending,
}

pub(crate) struct Engine<D, const N: usize> {
    input: DescRing<D, ConstShift<9>>,
    output: D,
    active: [Option<Active>; N],
    pub(crate) counts: Counts,
}
impl<D: DmaBuffer, const N: usize> Engine<D, N> {
    pub(crate) fn new(q: QueueBuffers<D>) -> Result<Self> {
        Ok(Self {
            input: DescRing::new(q.input, nal::SLOTS, ConstShift, 512)
                .map_err(|_| Invalid::Ring)?,
            output: q.output,
            active: [None; N],
            counts: Counts::default(),
        })
    }
    pub(crate) fn into_buffers(self) -> QueueBuffers<D> {
        QueueBuffers {
            input: self.input.into_buffer(),
            output: self.output,
        }
    }
    pub(crate) fn reset(&mut self) {
        self.input.reset();
        self.counts = Counts::default();
        self.active.fill(None);
    }

    pub(crate) fn start<B: Barrier + ?Sized>(&mut self, b: &B, m: &impl Mmio) {
        self.reset();
        self.input.buffer_mut().zero(0, nal::BUFFER);
        self.output.zero(0, nal::BUFFER);
        self.input.buffer().sync_for_device(0, nal::BUFFER);
        self.output.sync_for_device(0, nal::BUFFER);
        b.fence(Fence::DmaWrite);
        m.write(r::NAL_QUEUE_INPUT_COUNT, 0);
        m.write(r::NAL_QUEUE_OUTPUT_COUNT, 0);
        m.write(r::NAL_QUEUE_INPUT_EXE_COUNT, 0);
        m.write(r::NAL_QUEUE_INFO, 0);
        m.write(r::NAL_QUEUE_INPUT_ADDR, self.input.bus_addr().0 as u32);
        m.write(r::NAL_QUEUE_INPUT_SIZE, nal::SIZE);
        m.write(r::NAL_QUEUE_OUTPUT_ADDR, self.output.bus_addr().0 as u32);
        m.write(r::NAL_QUEUE_OUTPUT_SIZE, nal::SIZE);
    }

    #[inline]
    pub(crate) fn room(&self, m: &impl Mmio) -> Result<u32> {
        if self.input.is_full() || self.counts.outstanding() >= N as u32 {
            return Err(Invalid::Full.into());
        }
        let executed = counter(m, r::NAL_QUEUE_INPUT_EXE_COUNT)?;
        let gap = self.counts.posted.wrapping_sub(executed);
        if gap > nal::SLOTS {
            return Err(Fault::Ring(executed).into());
        }
        if gap == nal::SLOTS {
            return Err(Invalid::Full.into());
        }
        Ok(self.counts.posted)
    }

    #[inline]
    pub(crate) fn post<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        m: &impl Mmio,
        p: &Prepared,
    ) -> Result<()> {
        let slot = self
            .active
            .iter_mut()
            .find(|v| v.is_none())
            .ok_or(Invalid::Full)?;
        let w = &p.packet.0;
        let requested = Active {
            command: w[nal::COMMAND_ID],
            number: w[nal::INSTANCE_ID],
            decode: w[nal::START_CODE] == nal::DECODER,
            job: p.job,
        };
        self.input.push(&p.packet.bytes()).ok_or(Invalid::Full)?;
        *slot = Some(requested);
        self.counts.posted = self.counts.posted.wrapping_add(1);
        self.input
            .ring_doorbell_with(b, || m.write(r::NAL_QUEUE_INPUT_COUNT, self.counts.posted));
        Ok(())
    }

    #[inline]
    pub(crate) fn take<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        m: &impl Mmio,
    ) -> Result<Option<(Pending, Entry)>> {
        let count = counter(m, r::NAL_QUEUE_OUTPUT_COUNT)?;
        let available = self.counts.available(count).ok_or(Fault::Ring(count))?;
        if available == 0 {
            return Ok(None);
        }
        let offset = self.counts.offset();
        b.fence(Fence::DmaRead);
        self.output.sync_for_cpu(offset, nal::ENTRY);
        let entry = Entry::read(&DmaBytes(&self.output), offset)?;
        let cmd = entry.0[nal::COMMAND_ID];
        let index = self
            .active
            .iter()
            .position(|a| a.is_some_and(|a| a.command == cmd))
            .ok_or(Fault::Ring(cmd))?;
        let expected = self.active[index].ok_or(Fault::Ring(cmd))?;
        // Different contexts can finish out of order. Within one
        // context we apply DPB masks and tags strictly in issue order.
        if !entry.matches(expected.decode, cmd, expected.number)
            || self
                .active
                .iter()
                .flatten()
                .any(|a| a.number == expected.number && a.job.token.0 < expected.job.token.0)
        {
            return Err(Fault::Ring(cmd).into());
        }
        self.input.pop().ok_or(Fault::Ring(cmd))?;
        self.active[index] = None;
        self.counts.retired = self.counts.retired.wrapping_add(1);
        self.output.sync_for_device(offset, nal::ENTRY);
        Ok(Some((expected.job, entry)))
    }

    pub(crate) fn pending(&self) -> impl Iterator<Item = Pending> + '_ {
        self.active.iter().flatten().map(|a| a.job)
    }
    pub(crate) fn reclaim(&self) {
        self.input.buffer().sync_for_cpu(0, nal::BUFFER);
        self.output.sync_for_cpu(0, nal::BUFFER);
    }
}

// A cumulative count of 0xffff_ffff is legal.
fn counter(m: &impl Mmio, reg: hw::Reg<u32>) -> Result<u32> {
    let v = m.read(reg);
    if v == u32::MAX && m.read(r::RISC2HOST_INT) == u32::MAX {
        return Err(Error::Gone);
    }
    Ok(v)
}
