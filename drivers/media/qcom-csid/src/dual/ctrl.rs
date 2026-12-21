//! Linux `cam_tfe_mgr_csid_change_halt_mode`, `cam_tfe_mgr_csid_stop_hw`
//! and `cam_tfe_mgr_cmd_get_sof_timestamp`. The slave follows the
//! master through boundary halts. Immediate halts detach it first.

use super::Split;
use crate::{
    Config, Controller as Engine, Counters, Error, Halt, Invalid, Mark, Path, Paths, Result, State,
    Timestamp, ctrl::read, regs as r,
};
use csi2::PacketId;
use hw::{Diag, Mmio, Sleep};

/// Own both pixel paths and coordinate the master's hardware commands.
pub struct Controller<M> {
    pub(super) pair: [Engine<M>; 2],
    pub(super) epoch: u64,
}

impl<M: Mmio> Controller<M> {
    /// Check the receiver and both packet routes before accessing hardware.
    /// The order is left (master), right (slave).
    pub fn new([l, r]: [M; 2], source: &Config, packet: PacketId, split: Split) -> Result<Self> {
        let [left, right] = split.routes(source, packet)?;
        Ok(Self {
            pair: [Engine::new(l, left)?, Engine::new(r, right)?],
            epoch: 0,
        })
    }
    /// Observed lifecycle state in left, right order.
    #[must_use]
    pub const fn states(&self) -> [State; 2] {
        [self.pair[0].state(), self.pair[1].state()]
    }
    /// The two register-ready route configurations.
    #[must_use]
    pub const fn configs(&self) -> [&Config; 2] {
        [self.pair[0].config(), self.pair[1].config()]
    }
    /// Number of tolerated receiver errors on each side.
    #[must_use]
    pub const fn errors(&self) -> [u16; 2] {
        [self.pair[0].errors(), self.pair[1].errors()]
    }

    pub(super) fn require(&self, state: State) -> Result<()> {
        let current = self.states();
        if current.contains(&State::Gone) {
            Err(Error::Gone)
        } else if current == [state; 2] {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    pub(super) fn fail(&mut self, h: &(impl Diag + ?Sized), e: Error) -> Error {
        // A missing aperture is already tagged Gone by its local owner.
        // Quiet the other one even if its own IRQ was clean.
        for side in &mut self.pair {
            if matches!(
                side.state(),
                State::Ready | State::Running | State::Halting | State::Resetting
            ) {
                side.fail(
                    h,
                    if e == Error::Gone {
                        Invalid::Pair.into()
                    } else {
                        e
                    },
                );
            }
        }
        e
    }

    /// Reset and program both receivers with no forwarding enabled.
    pub async fn configure(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let states = self.states();
        if states.contains(&State::Gone) {
            return Err(Error::Gone);
        }
        if states
            .iter()
            .any(|s| matches!(s, State::Running | State::Halting | State::Resetting))
        {
            return Err(Invalid::State.into());
        }
        for i in [1, 0] {
            self.pair[i]
                .configure(h)
                .await
                .map_err(|e| self.fail(h, e))?;
        }
        Ok(())
    }

    // The command field can self-clear. Only compare the readable
    // halt mode and master selection, retained across frame boundaries.
    fn verify(peer: &mut Engine<M>, h: &(impl Diag + ?Sized), mode: u32) -> Result<()> {
        let observed = read(&peer.regs, r::PATH_CTRL).map_err(|e| peer.fail(h, e))?;
        if observed & 0x3c != mode & 0x3c {
            return Err(peer.fail(
                h,
                crate::Fault::Readback {
                    offset: r::PATH_CTRL.offset,
                    observed,
                }
                .into(),
            ));
        }
        Ok(())
    }
    /// Arm the slave before sending the master's frame-boundary resume.
    /// The sensor and both write buses must already be configured.
    pub fn resume(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.require(State::Ready)?;
        self.epoch = self.epoch.checked_add(1).ok_or(Invalid::State)?;
        for i in [1, 0] {
            self.pair[i]
                .resume(h, Paths::IPP)
                .map_err(|e| self.fail(h, e))?;
            let mode = self.pair[i].plan().program(Path::Ipp)?.mode.control();
            Self::verify(&mut self.pair[i], h, mode).map_err(|e| self.fail(h, e))?;
        }
        Ok(())
    }
    /// Prepare and resume both paths.
    pub async fn start(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.configure(h).await?;
        self.resume(h)
    }

    fn detach(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        let peer = &mut self.pair[1];
        peer.regs.write(Path::Ipp.irq(r::PATH_IRQ_MASK), 0);
        let control = read(&peer.regs, r::PATH_CTRL).map_err(|e| peer.fail(h, e))?;
        peer.regs.write(r::PATH_CTRL, control & !0xc);
        Self::verify(peer, h, control & !0xc)
    }
    /// Halt the master, then require halt status from the slave. Abort
    /// first switches the slave to internal halt mode, so loss of master
    /// sync cannot strand the slave. Call [Self::resume] to restart.
    pub async fn halt(&mut self, h: &(impl Sleep + Diag + ?Sized), how: Halt) -> Result<()> {
        self.require(State::Running)?;
        if how == Halt::Immediate {
            self.detach(h).map_err(|e| self.fail(h, e))?;
        }
        for i in [0, 1] {
            self.pair[i]
                .halt(h, Paths::IPP, how)
                .await
                .map_err(|e| self.fail(h, e))?;
        }
        Ok(())
    }

    /// Read the authoritative left IPP timestamp. A torn counter timeout
    /// leaves forwarding active. Removal disables the surviving peer.
    pub async fn timestamp(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        mark: Mark,
    ) -> Result<Timestamp> {
        self.require(State::Running)?;
        match self.pair[0].timestamp(h, Path::Ipp, mark).await {
            Err(Error::Gone) => Err(self.fail(h, Error::Gone)),
            other => other,
        }
    }
    /// Sample both receiver packet and checksum counters.
    pub fn counters(&mut self, h: &(impl Diag + ?Sized)) -> Result<[Counters; 2]> {
        self.require(State::Running)?;
        let a = self.pair[0].counters(h);
        let b = self.pair[1].counters(h);
        Ok([
            a.map_err(|e| self.fail(h, e))?,
            b.map_err(|e| self.fail(h, e))?,
        ])
    }

    /// Stop and reset both paths. Try both resets even when one fails.
    /// End external traffic and drain interrupt readers before stopping.
    pub async fn stop(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let halt = if self.states() == [State::Running; 2] {
            self.halt(h, Halt::Immediate).await
        } else {
            Ok(())
        };
        let a = self.pair[0].stop(h).await;
        let b = self.pair[1].stop(h).await;
        if a == Err(Error::Gone) || b == Err(Error::Gone) {
            return Err(Error::Gone);
        }
        halt.and(a).and(b)
    }
}
