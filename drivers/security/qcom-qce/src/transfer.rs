//! Paired scatter lists, command lists and result ownership.
//! linux: qce50.c, _qce_sps_add_sg_data and _qce_sps_transfer.
use crate::{
    Config, Detected, Invalid, Port, Result, command, regs as r,
    request::{Job, Layout, Operation},
    wire::{self, BURST, MAX_PACKET, RESULT_BYTES, WORKSPACE},
};
use dma::bam::{self, COMMAND_BYTES, Command, Descriptor, Flags, Pipe};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio, Reg, Segment};
/// Maximum fragments per pipe, linux: QCE_MAX_NUM_DSCR.
pub const MAX_DESCRIPTORS: usize = 512;
/// Descriptor scratch and workspace requirements.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// Calculated operation geometry.
    pub layout: Layout,
    /// Consumer descriptors, including command elements.
    pub consumer: usize,
    /// Producer descriptors, including result buffers.
    pub producer: usize,
    /// Extra null command for the 5.3.0 CCM status erratum.
    pub delayed: bool,
}
impl Requirements {
    /// Number of entries in temporary descriptor storage.
    pub const fn descriptors(&self) -> usize {
        self.consumer.saturating_add(self.producer)
    }
}
fn measure(parts: &[Segment]) -> Result<(u32, usize)> {
    if parts.is_empty() {
        return Ok((0, 0));
    }
    if parts.len() > MAX_DESCRIPTORS {
        return Err(Invalid::Capacity.into());
    }
    let n = bam::scatter_len(parts, MAX_PACKET).map_err(|_| Invalid::Segments)?;
    if n > MAX_DESCRIPTORS {
        return Err(Invalid::Capacity.into());
    }
    let mut bytes = 0u32;
    for (i, s) in parts.iter().enumerate() {
        if parts[..i].iter().any(|other| overlap(*s, *other)) {
            return Err(Invalid::Overlap.into());
        }
        bytes = bytes.checked_add(s.len).ok_or(Invalid::Length)?;
    }
    Ok((bytes, n))
}
const fn overlap(a: Segment, b: Segment) -> bool {
    a.addr.0 < b.end() && b.addr.0 < a.end()
}
// Matching logical offsets allow in-place operations even across
// different scatter-list boundaries. Reject all shifted aliases.
fn compatible(src: &[Segment], dst: &[Segment]) -> Result<()> {
    let mut read = 0u64;
    for &a in src {
        let mut write = 0u64;
        for &b in dst {
            if overlap(a, b) && a.addr.0 + write != b.addr.0 + read {
                return Err(Invalid::Overlap.into());
            }
            write += u64::from(b.len);
        }
        read += u64::from(a.len);
    }
    Ok(())
}
impl Job<'_> {
    /// Validate all caller payload mappings except the private workspace.
    /// An in-place prefix is allowed at matching byte offsets.
    pub fn requirements(self, cfg: &Config, device: Detected) -> Result<Requirements> {
        let (input, mut consumer) = measure(self.input)?;
        let (output, mut producer) = measure(self.output)?;
        let layout = self.operation.layout(cfg, device, input)?;
        if layout.output != output {
            return Err(Invalid::Length.into());
        }
        compatible(self.input, self.output)?;
        let commands = matches!(cfg.port, Port::Bam { .. });
        let delayed = commands && self.operation.ccm_decrypt() && device.delayed_mac();
        let prefix = usize::from(layout.associated).div_ceil(usize::from(MAX_PACKET));
        consumer += prefix + 2 * usize::from(commands) + 2 * usize::from(delayed);
        if input == 0 && prefix == 0 {
            consumer += 1;
        }
        producer += prefix + usize::from(layout.padding != 0) + 1 + 2 * usize::from(delayed);
        if consumer > MAX_DESCRIPTORS || producer > MAX_DESCRIPTORS {
            return Err(Invalid::Capacity.into());
        }
        Ok(Requirements {
            layout,
            consumer,
            producer,
            delayed,
        })
    }
    pub(crate) fn check_workspace(self, d: &impl DmaBuffer, n: usize) -> Result<()> {
        check_buffer(d, n)?;
        let workspace = Segment::new(d.bus_addr(), n as u32);
        if self
            .input
            .iter()
            .chain(self.output)
            .any(|s| overlap(*s, workspace))
        {
            return Err(Invalid::Overlap.into());
        }
        Ok(())
    }
}
pub(crate) fn check_buffer(d: &impl DmaBuffer, n: usize) -> Result<()> {
    let base = d.bus_addr();
    if d.len() < n
        || !base.is_aligned(wire::ALIGNMENT)
        || base.0 >= wire::LIMIT
        || n as u64 > wire::LIMIT - base.0
    {
        return Err(Invalid::Workspace.into());
    }
    Ok(())
}
struct List<'a> {
    entries: &'a mut [Descriptor],
    base: BusAddr,
    n: usize,
}
impl<'a> List<'a> {
    fn new(entries: &'a mut [Descriptor], base: BusAddr) -> Self {
        Self {
            entries,
            base,
            n: 0,
        }
    }
    fn internal(&mut self, at: usize, len: usize, flags: Flags) -> Result<()> {
        let segment = Segment::new(self.base.offset(at as u64), len as u32);
        if flags.contains(Flags::CMD) {
            let item = self.entries.get_mut(self.n).ok_or(Invalid::Capacity)?;
            *item = Descriptor::new(segment, flags);
            self.n += 1;
        } else if len != 0 {
            self.data(&[segment], flags)?;
        }
        Ok(())
    }
    fn data(&mut self, sg: &[Segment], end: Flags) -> Result<()> {
        if !sg.is_empty() {
            self.n += bam::scatter(sg, MAX_PACKET, end, &mut self.entries[self.n..])
                .map_err(|_| Invalid::Capacity)?;
        }
        Ok(())
    }
    fn finish(self) -> Result<()> {
        if self.n != self.entries.len() {
            return Err(Invalid::Capacity.into());
        }
        Ok(())
    }
}
fn write(d: &mut impl DmaBuffer, base: u32, at: usize, reg: Reg<u32>, value: u32) {
    let cmd = Command::write(base + reg.offset as u32, value, u32::MAX);
    d.write_bytes(at, &cmd.encode());
}
fn commands(
    d: &mut impl DmaBuffer,
    base: u32,
    cfg: &Config,
    id: Detected,
    op: Operation<'_>,
    req: Requirements,
) -> Result<usize> {
    let mut bytes = 0;
    let base = base & id.command_mask();
    command::program(cfg.pair, cfg.key_index, op, req.layout, |r, v| {
        if bytes < wire::UNLOCK {
            write(d, base, bytes, r, v);
        }
        bytes += COMMAND_BYTES;
    })?;
    if bytes > wire::UNLOCK {
        return Err(Invalid::Capacity.into());
    }
    let (reg, value) = if id.auto_shutdown() {
        (r::CRYPTO_PWR_CTRL, r::CRYPTO_AUTO_SHUTDOWN_EN)
    } else {
        (r::CRYPTO_CONFIG_REG, r::CRYPTO_CONFIG_RESET)
    };
    write(d, base, wire::UNLOCK, reg, value);
    if req.delayed {
        let mut pos = wire::NULL;
        command::null(|r, v| {
            write(d, base, pos, r, v);
            pos += COMMAND_BYTES;
        });
        debug_assert_eq!(pos, wire::ZERO);
    }
    Ok(bytes)
}
/// All lengths and aliases have already been checked. Scrub the
/// workspace on return if this function fails.
pub(crate) fn build(
    d: &mut impl DmaBuffer,
    cfg: &Config,
    id: Detected,
    job: Job<'_>,
    req: Requirements,
    scratch: &mut [Descriptor],
) -> Result<()> {
    let layout = req.layout;
    let parts = scratch
        .get_mut(..req.descriptors())
        .ok_or(Invalid::Capacity)?;
    let (src, dst) = parts.split_at_mut(req.consumer);
    let mut input = List::new(src, d.bus_addr());
    let mut output = List::new(dst, d.bus_addr());
    d.zero(0, layout.workspace);
    // A missing result must never look like success.
    d.write_u32_le(wire::RESULT + 96, u32::MAX);
    if req.delayed {
        d.write_u32_le(wire::NULL_RESULT + 96, u32::MAX);
    }
    if let Port::Bam { base } = cfg.port {
        let n = commands(d, base, cfg, id, job.operation, req)?;
        input.internal(0, n, Flags::CMD | Flags::LOCK)?;
    }
    let end = Flags::EOT | Flags::NWD;
    if let Operation::Ccm(c) = job.operation
        && layout.associated != 0
    {
        let (header, n) = wire::prefix(c.associated.len() as u16);
        d.write_bytes(WORKSPACE, &header[..n]);
        d.write_bytes(WORKSPACE + n, c.associated);
        let len = usize::from(layout.associated);
        input.internal(
            WORKSPACE,
            len,
            if layout.input == 0 { end } else { Flags::NONE },
        )?;
        output.internal(
            WORKSPACE + wire::stride(layout.associated),
            len,
            Flags::NONE,
        )?;
    }
    if layout.input == 0 && layout.associated == 0 {
        input.internal(wire::ZERO, BURST, end)?;
    } else {
        input.data(job.input, end)?;
    }
    output.data(job.output, Flags::NONE)?;
    output.internal(wire::PAD, usize::from(layout.padding), Flags::NONE)?;
    output.internal(
        wire::RESULT,
        RESULT_BYTES,
        if req.delayed { Flags::NONE } else { Flags::INT },
    )?;
    if req.delayed {
        input.internal(wire::NULL, 2 * BURST, Flags::CMD)?;
        input.internal(wire::ZERO, BURST, end)?;
        output.internal(wire::NULL_PAD, BURST, Flags::NONE)?;
        output.internal(wire::NULL_RESULT, RESULT_BYTES, Flags::INT)?;
    }
    if matches!(cfg.port, Port::Bam { .. }) {
        input.internal(wire::UNLOCK, COMMAND_BYTES, Flags::CMD | Flags::UNLOCK)?;
    }
    input.finish()?;
    output.finish()?;
    d.sync_for_device(0, layout.workspace);
    Ok(())
}
pub(crate) fn direct(
    m: &impl Mmio,
    b: &(impl Barrier + ?Sized),
    cfg: &Config,
    job: Job<'_>,
    layout: Layout,
) -> Result<()> {
    command::program(
        cfg.pair,
        cfg.key_index,
        job.operation,
        layout,
        |reg, value| {
            if reg == r::CRYPTO_GOPROC_REG || reg == r::CRYPTO_GOPROC_QC_KEY_REG {
                b.fence(Fence::DmaWrite);
            }
            m.write(reg, value);
            if reg == r::CRYPTO_CONFIG_REG {
                b.fence(Fence::Full);
            }
        },
    )
}
pub(crate) fn space(engine: &impl bam::Engine, req: Requirements) -> Result<()> {
    if engine.free(Pipe::Consumer) < req.consumer || engine.free(Pipe::Producer) < req.producer {
        return Err(Invalid::Capacity.into());
    }
    Ok(())
}
