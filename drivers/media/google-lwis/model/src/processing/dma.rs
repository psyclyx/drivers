//! Decode direct addresses and caller-defined indirect words, then
//! access the declared byte spans through the simulated bus.
use super::{
    Binding, BusAddr, Ctx, Error, Model, ModelConfig, Native, Register, Result, Role, SIZE, WINDOWS,
};

pub(super) enum Output {
    Unassigned,
    Bytes(Vec<u8>),
    Forward(usize),
}
pub(super) struct Data {
    pub(super) mapped: crate::Apertures,
    pub(super) addresses: Vec<Option<BusAddr>>,
    pub(super) read: Vec<Option<Vec<u8>>>,
    pub(super) write: Vec<Output>,
    packet: Option<usize>,
}
impl Data {
    pub(super) fn new(cfg: &ModelConfig) -> Result<Self> {
        let n = cfg.operands.len();
        let mut packet = None;
        let mut left = cfg.limit;
        for (i, op) in cfg.operands.iter().enumerate() {
            left = left.checked_sub(op.bytes).ok_or(Error::Config)?;
            if op.bytes == 0 {
                return Err(Error::Config);
            }
            if op.role == Role::Command
                && (!matches!(op.binding, Binding::Direct(_)) || packet.replace(i).is_some())
            {
                return Err(Error::Config);
            }
        }
        if cfg.stage.command() != packet.is_some() {
            return Err(Error::Config);
        }
        Ok(Self {
            mapped: crate::Apertures::default(),
            addresses: vec![None; n],
            read: vec![None; n],
            write: (0..n).map(|_| Output::Unassigned).collect(),
            packet,
        })
    }
}

impl Model {
    fn resolve(&self, binding: Binding) -> Result<BusAddr> {
        let read = |r: Register| {
            if r.width != Native::W32
                || usize::from(r.block) >= WINDOWS
                || !r.offset.is_multiple_of(4)
                || r.offset >= SIZE
            {
                return Err(Error::Config);
            }
            Ok(self.word(usize::from(r.block) * SIZE + r.offset))
        };
        let indirect = |at: usize| -> Result<u32> {
            let packet = self
                .data
                .packet
                .and_then(|i| self.input(i))
                .ok_or(Error::Packet)?;
            let word = packet
                .get(at..)
                .and_then(|tail| tail.first_chunk::<4>())
                .ok_or(Error::Packet)?;
            Ok(u32::from_le_bytes(*word))
        };
        let (lo, hi, shift) = match binding {
            Binding::Direct(p) => (read(p.low)?, p.high.map(read).transpose()?, p.shift),
            Binding::Indirect(p) => (indirect(p.low)?, p.high.map(indirect).transpose()?, p.shift),
        };
        let word = u64::from(lo) | (u64::from(hi.unwrap_or_default()) << 32);
        if shift >= 32 || word > (u64::MAX >> shift) {
            return Err(Error::Address);
        }
        Ok(BusAddr(word << shift))
    }

    fn address_operand(&mut self, i: usize) -> Result<BusAddr> {
        let op = self.cfg.operands[i];
        let addr = self.resolve(op.binding)?;
        let before = addr.0;
        let last = before
            .checked_add(op.bytes as u64 - 1)
            .ok_or(Error::Address)?;
        if !self.data.mapped.contains(before, op.bytes as u64) {
            return Err(Error::Address);
        }
        for (j, p) in self.data.addresses.iter().enumerate() {
            if let Some(a) = p
                && before <= a.0 + (self.cfg.operands[j].bytes - 1) as u64
                && a.0 <= last
            {
                return Err(Error::Address);
            }
        }
        self.data.addresses[i] = Some(addr);
        Ok(addr)
    }

    pub(super) fn fetch(&mut self, cx: &mut Ctx) -> Result<()> {
        self.data.addresses.fill(None);
        self.data.read.fill(None);
        if let Some(i) = self.data.packet {
            let addr = self.address_operand(i)?;
            let mut bytes = vec![0; self.cfg.operands[i].bytes];
            cx.try_read(addr, &mut bytes).map_err(|_| Error::Address)?;
            self.data.read[i] = Some(bytes);
        }
        Ok(())
    }

    pub(super) fn transfer(&mut self, cx: &mut Ctx) -> Result<()> {
        for i in 0..self.cfg.operands.len() {
            let op = self.cfg.operands[i];
            if op.role == Role::Command {
                continue;
            }
            let addr = self.address_operand(i)?;
            if op.role == Role::Input {
                let mut bytes = vec![0; op.bytes];
                cx.try_read(addr, &mut bytes).map_err(|_| Error::Address)?;
                self.data.read[i] = Some(bytes);
            } else if matches!(self.data.write[i], Output::Unassigned) {
                return Err(Error::Payload);
            }
        }
        for (i, target) in self.data.write.iter().enumerate() {
            let bytes = match target {
                Output::Unassigned => continue,
                Output::Bytes(output) => output.as_slice(),
                Output::Forward(src) => self.input(*src).ok_or(Error::Payload)?,
            };
            let address = self.data.addresses[i].ok_or(Error::Address)?;
            cx.try_write(address, bytes).map_err(|_| Error::Address)?;
        }
        Ok(())
    }
}
