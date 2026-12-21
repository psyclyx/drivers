//! Resolve the peer-visible SMQ tables on the simulated bus.
use super::{Fault, Invocation, Model, ModelConfig, Process, Protocol, SESSION};
use fastrpc::{Argument, COUNTERS, CRCS, Descriptor, Layout, RELEASES, Scalars};
use hw::{BusAddr, Kind};
use sim::Ctx;
/// Argument records and original payloads as seen by the DSP.
#[derive(Debug)]
pub struct Request {
    /// Host message.
    pub message: Invocation,
    /// Checked argument table.
    pub records: Vec<Descriptor>,
    /// Inputs by argument index. Outputs start empty.
    pub inputs: Vec<Vec<u8>>,
    addresses: Vec<Option<BusAddr>>,
    metadata: BusAddr,
    layout: Layout,
}
impl Request {
    /// Scalar method number.
    pub fn method(&self) -> u32 {
        self.message.scalars.get(Scalars::METHOD)
    }
    pub(super) fn process(&self, client: u32) -> Process {
        (client, self.message.thread & SESSION != 0)
    }
    pub(super) fn decode(cx: &Ctx, message: Invocation, cfg: ModelConfig) -> Result<Self, Kind> {
        let layout = Layout::new(cfg.protocol, message.scalars);
        let metadata = BusAddr(
            cfg.space
                .untag(message.payload)
                .map_err(|_| Kind::Invalid)?,
        );
        let mut bytes = vec![0; layout.metadata()];
        cx.read(metadata, &mut bytes);
        let mut records = Vec::new();
        let mut inputs = Vec::new();
        let mut addresses = Vec::new();
        for i in 0..message.scalars.count() {
            let class = message.scalars.class(i).ok_or(Kind::Invalid)?;
            let record = layout.read(&bytes[..], i).map_err(|_| Kind::Invalid)?;
            let address = record
                .page()
                .map(|p| {
                    cfg.space
                        .untag(p)
                        .map(|addr| BusAddr(addr + record.argument().offset()))
                })
                .transpose()
                .map_err(|_| Kind::Invalid)?;
            let mut payload = Vec::new();
            if let Some(addr) = address
                && !class.output()
            {
                let n = usize::try_from(record.argument().size()).map_err(|_| Kind::Invalid)?;
                payload.resize(n, 0);
                cx.read(addr, &mut payload);
            }
            records.push(record);
            inputs.push(payload);
            addresses.push(address);
        }
        Ok(Self {
            message,
            records,
            inputs,
            addresses,
            metadata,
            layout,
        })
    }
    fn field(&self, offset: usize) -> BusAddr {
        BusAddr(self.metadata.0 + offset as u64)
    }
    /// Write exactly one caller-declared result buffer, after the inputs.
    pub fn output(&self, cx: &mut Ctx, value: &[u8]) -> Result<(), i32> {
        let i = self.message.scalars.get(Scalars::INPUTS) as usize;
        let Some(Some(addr)) = self.addresses.get(i) else {
            return Err(-1);
        };
        if self.records[i].argument().size() != value.len() as u64 {
            return Err(-1);
        }
        cx.write(*addr, value);
        Ok(())
    }
    pub(super) fn echo(&self, cx: &mut Ctx) {
        let mut source = self
            .inputs
            .iter()
            .flatten()
            .copied()
            .chain(core::iter::repeat(0));
        for (i, address) in self.addresses.iter().enumerate() {
            if let Some(addr) = address
                && self.message.scalars.class(i).unwrap().output()
            {
                let n = self.records[i].argument().size() as usize;
                let value: Vec<_> = source.by_ref().take(n).collect();
                cx.write(*addr, &value);
            }
        }
    }
    pub(super) fn poll(&self, cx: &mut Ctx, profile: Protocol) {
        cx.write_u32_le(self.field(self.layout.poll()), profile.poll_word());
    }
    pub(super) fn finish(&self, cx: &mut Ctx, model: &mut Model, fault: Option<Fault>) {
        let mut list = core::mem::take(&mut model.releases);
        if !model.config.retain {
            for record in &self.records {
                if let Argument::Handle { fd, .. } = record.argument() {
                    let descriptor = u64::from(fd.cast_unsigned());
                    if !list.contains(&descriptor) {
                        list.push(descriptor);
                    }
                }
            }
        }
        match fault {
            Some(Fault::Argument) => cx.write_u64_le(self.metadata, u64::MAX),
            Some(Fault::Page) => {
                if let Some(pos) = self.layout.offsets(0) {
                    cx.write_u32_le(self.field(pos.list), 3);
                }
            }
            Some(Fault::Release) => list.push(u64::MAX),
            Some(Fault::Duplicate) => list.push(list.first().copied().unwrap_or(u64::MAX)),
            _ => (),
        }
        for (i, &fd) in list.iter().take(RELEASES).enumerate() {
            cx.write_u64_le(self.field(self.layout.releases() + 8 * i), fd);
        }
        // Recognizable synthetic statistics for offset checks.
        for i in 0..self.records.len().min(CRCS) {
            cx.write_u32_le(
                self.field(self.layout.crcs() + 4 * i),
                0x1010_0000 + i as u32,
            );
        }
        if let Some(offset) = self.layout.counters() {
            for i in 0..COUNTERS {
                cx.write_u64_le(self.field(offset + 8 * i), 0x8001_2000_0000 + i as u64);
            }
        }
    }
}
