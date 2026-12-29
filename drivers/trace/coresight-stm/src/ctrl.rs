//! STM control plane and write-only stimulus path.
use crate::{
    Caps, Config, Fault, Invalid, Metadata, Packet, Port, Producer, Result, Wait,
    error::access,
    regs::{
        BUSY, CONTROL, ENABLE, STMHEBSR, STMHEER, STMHEMCR, STMHETER, STMSPER, STMSPFEAT2R,
        STMSPSCR, STMSPTRIGCSR, STMSYNCR, STMTCSR,
    },
    wire,
};
use coresight::{Component, checked, read, regs::DEVID};
use hw::{AmbaId, Barrier, Diag, Field, Hal, Mmio, Reg, lifecycle::enter, wait};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Control and stimulus mappings supplied.
    Attached,
    /// Programming the source.
    Starting,
    /// Stimulus allowed.
    Running,
    /// Waiting for queued writes.
    Draining,
    /// Keep clocks enabled and retry stop.
    Failed,
    /// Disabled and released.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Draining => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// System Trace Macrocell with separate control and stimulus mappings.
pub struct Controller<M, P> {
    block: Component<M>,
    ports: P,
    cfg: Config,
    count: u32,
    width: u8,
    state: State,
    owned: bool,
}
impl<M: Mmio, P: Mmio> Controller<M, P> {
    /// Attach a control page and the first `cfg.mapped_ports` stimulus ports.
    pub fn new(m: M, ports: P, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            block: Component::new(m),
            ports,
            cfg,
            count: 0,
            width: 4,
            state: State::Attached,
            owned: false,
        })
    }
    /// Source lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current settings, including the software-visible enable mask.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Read the component and stimulus characteristics.
    pub fn identify(&self) -> Result<Caps> {
        let m = self.block.regs();
        let id = match self.cfg.identity {
            Some(id) => id,
            None => AmbaId::identify(m)?,
        };
        Caps::decode(
            id,
            read(m, DEVID).map_err(access)?,
            read(m, STMSPFEAT2R).map_err(access)?,
        )
    }
    /// Claim the component and start a new trace session.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Caps> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        let result = self.open(h);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    fn open(&mut self, h: &(impl Barrier + ?Sized)) -> Result<Caps> {
        let caps = self.identify()?;
        self.count = caps.ports.min(self.cfg.mapped_ports);
        self.width = if self.cfg.native64 { caps.width } else { 4 };
        self.block.claim(h).map_err(access)?;
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        if read(m, STMTCSR).map_err(access)? & (ENABLE | BUSY) != 0 {
            return Err(Fault::Busy.into());
        }
        self.owned = true;
        if let Some(e) = self.cfg.events {
            mask(m, STMHEBSR, e.bank)?;
            mask(m, STMHETER, e.triggers)?;
            mask(m, STMHEER, e.enable)?;
            checked(m, STMHEMCR, 5, 5).map_err(access)?;
        }
        // linux: stm_port_enable_hw, stm_enable_hw. With no port selection
        // each STMSPER bit applies to the same lane across all port groups.
        checked(m, STMSPTRIGCSR, 0x10, 0x10).map_err(access)?;
        checked(m, STMSPSCR, 0, u32::MAX).map_err(access)?;
        mask(m, STMSPER, self.cfg.enabled)?;
        checked(m, STMSYNCR, 0xfff, 0xfff).map_err(access)?;
        checked(m, STMTCSR, self.cfg.control(), CONTROL).map_err(access)?;
        g.verify().map_err(access)?;
        Ok(Caps {
            ports: self.count,
            width: self.width,
        })
    }
    fn verify(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.block.verify().map_err(access)?;
        let value = read(self.block.regs(), STMTCSR).map_err(access)?;
        if value & CONTROL != self.cfg.control() {
            return Err(Fault::Context.into());
        }
        Ok(())
    }
    /// Change the repeated 32-port enable mask with producers quiesced.
    pub fn ports(&mut self, h: &(impl Barrier + Diag + ?Sized), enabled: u32) -> Result<()> {
        self.verify()?;
        let result = (|| {
            let g = self.block.access(h).map_err(access)?;
            mask(g.regs(), STMSPER, enabled)?;
            g.verify().map_err(access)
        })();
        if result.is_ok() {
            self.cfg.enabled = enabled;
        } else {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    fn check(&self, port: Port) -> Result<()> {
        self.verify()?;
        port.validate(self.count, self.cfg.enabled)
    }
    /// Send one data fragment, flag or trigger. Returns bytes sent,
    /// including one byte for a flag or trigger. A failed write-only
    /// transaction cannot be retried without risking duplicate packets.
    pub fn packet(&self, port: Port, packet: Packet, data: &[u8]) -> Result<usize> {
        self.check(port)?;
        let off = port.offset(packet);
        let n = match packet {
            Packet::Data { .. } => {
                let n = wire::width(data.len(), self.width);
                if n == 0 {
                    return Err(Invalid::Size.into());
                }
                emit(&self.ports, off, &data[..n]);
                n
            }
            Packet::Flag { .. } | Packet::Trigger { .. } => {
                self.ports.write8(off, 0);
                1
            }
        };
        self.block.verify().map_err(access)?;
        Ok(n)
    }
    /// Linux basic STM protocol. Timestamp the first fragment and
    /// finish the message with one untimestamped flag.
    pub fn basic(&self, port: Port, data: &[u8]) -> Result<()> {
        self.check(port)?;
        if data.is_empty() {
            return Err(Invalid::Size.into());
        }
        let mut at = 0;
        while at < data.len() {
            let n = wire::width(data.len() - at, self.width);
            let offset = port.offset(Packet::Data {
                timestamped: at == 0,
                marked: false,
            });
            emit(&self.ports, offset, &data[at..at + n]);
            at += n;
        }
        self.ports
            .write8(port.offset(Packet::Flag { timestamped: false }), 0);
        self.block.verify().map_err(access)
    }
    /// Write one record in version 0.3 of the format, for the decoders of
    /// SM8850. linux: ost_write in drivers/hwtracing/stm/p_ost.c.
    pub fn frame(&self, port: Port, producer: Producer<'_>, data: &[u8]) -> Result<()> {
        self.check(port)?;
        if data.is_empty() {
            return Err(Invalid::Size.into());
        }
        let place = |marked| {
            port.offset(Packet::Data {
                timestamped: false,
                marked,
            })
        };
        let token = wire::header(producer.entity(), 0);
        self.ports.write32(place(true), u32::from_le_bytes(token));
        let metadata = producer.bytes();
        for mut rest in [metadata.as_ref().map_or(&[][..], |b| &b[..]), data] {
            while !rest.is_empty() {
                let (now, later) = rest.split_at(wire::width(rest.len(), self.width));
                emit(&self.ports, place(false), now);
                rest = later;
            }
        }
        self.ports
            .write8(port.offset(Packet::Flag { timestamped: true }), 0);
        self.block.verify().map_err(access)
    }
    /// Send a Linux Open System Trace record. Uses a marked simple
    /// header, version 0.2 metadata and a timestamped flag. linux: __stm_trace.
    pub fn ost(
        &self,
        port: Port,
        entity: u8,
        protocol: u8,
        metadata: &Metadata,
        data: &[u8],
    ) -> Result<()> {
        self.check(port)?;
        if data.is_empty() {
            return Err(Invalid::Size.into());
        }
        let marked = port.offset(Packet::Data {
            timestamped: false,
            marked: true,
        });
        let payload = port.offset(Packet::Data {
            timestamped: false,
            marked: false,
        });
        let flag = port.offset(Packet::Flag { timestamped: true });
        self.ports
            .write32(marked, u32::from_le_bytes(wire::header(entity, protocol)));
        for mut remaining in [&metadata.bytes()[..], data] {
            while !remaining.is_empty() {
                let n = wire::width(remaining.len(), 4);
                emit(&self.ports, payload, &remaining[..n]);
                remaining = &remaining[n..];
            }
        }
        self.ports.write32(flag, 0);
        self.block.verify().map_err(access)
    }
    /// Disable ports, drain in-flight trace and release the claim.
    /// Retry after timeout or cancellation without removing clocks.
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        enter(h, &mut self.state, State::Draining);
        let result = self.close(h).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
    async fn close(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.owned {
            {
                let g = self.block.access(h).map_err(access)?;
                let m = g.regs();
                let value = read(m, STMTCSR).map_err(access)?;
                checked(m, STMTCSR, value & !ENABLE, ENABLE).map_err(access)?;
                mask(m, STMSPER, 0)?;
                checked(m, STMSPTRIGCSR, 0, 0x10).map_err(access)?;
                if self.cfg.events.is_some() {
                    checked(m, STMHEMCR, 0, 5).map_err(access)?;
                    mask(m, STMHEER, 0)?;
                    mask(m, STMHETER, 0)?;
                }
                g.verify().map_err(access)?;
            }
            wait::bit(
                h,
                Wait::Idle,
                self.block.regs(),
                STMTCSR,
                Field::bit(23),
                false,
                self.cfg.idle,
            )
            .await?;
            self.owned = false;
        }
        self.block.release(h).map_err(access)
    }
}
// These registers have a valid all-ones setting. Check presence via
// STMTCSR if the readback differs, and verify the claim before return.
fn mask(m: &impl Mmio, r: Reg<u32>, v: u32) -> Result<()> {
    m.write(r, v);
    if m.read(r) != v {
        read(m, STMTCSR).map_err(access)?;
        return Err(Fault::Context.into());
    }
    Ok(())
}
fn emit(m: &impl Mmio, off: usize, bytes: &[u8]) {
    if let Some(word) = bytes.first_chunk::<8>() {
        m.write64(off, u64::from_le_bytes(*word));
    } else if let Some(word) = bytes.first_chunk::<4>() {
        m.write32(off, u32::from_le_bytes(*word));
    } else if let Some(word) = bytes.first_chunk::<2>() {
        m.write16(off, u16::from_le_bytes(*word));
    } else if let Some(&byte) = bytes.first() {
        m.write8(off, byte);
    }
}
