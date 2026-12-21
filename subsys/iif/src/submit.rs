//! Atomic reference registration and completion accounting.
use crate::{Failure, Fence, Invalid, Ip, Kind, Manager, Progress, Result, Sample};
use hw::{Barrier, BusAddr, DmaBuffer};

/// Signal ownership at command completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Completion {
    /// The processor has updated its own output table entries.
    Device,
    /// An application-processor command has completed.
    Host(Option<Failure>),
    /// A failed producer has stopped all accesses to these entries.
    /// The host is now responsible for any missing error signals.
    Quiesced(Failure),
}

/// A non-clonable command reference set. `K` is the combined maximum
/// number of inputs and outputs for this command class.
#[derive(Debug)]
#[must_use = "retain this token until completion or withdrawal"]
pub struct Submission<const K: usize> {
    tables: [BusAddr; 2],
    ip: Ip,
    fences: [Fence; K],
    inputs: usize,
    total: usize,
    active: bool,
}
impl<const K: usize> Submission<K> {
    /// Processor issuing the command.
    pub const fn ip(&self) -> Ip {
        self.ip
    }
    /// Wait fences in submission order.
    pub fn inputs(&self) -> &[Fence] {
        &self.fences[..self.inputs]
    }
    /// Signal fences in submission order.
    pub fn outputs(&self) -> &[Fence] {
        &self.fences[self.inputs..self.total]
    }
    /// True while references remain outstanding.
    pub const fn active(&self) -> bool {
        self.active
    }
}

impl<W: DmaBuffer, S: DmaBuffer, const N: usize> Manager<W, S, N> {
    /// Inspect whether all input producers have submitted. This is
    /// optional and distinct from observing actual completion.
    pub fn producers_submitted(&self, inputs: &[Fence]) -> Result<bool> {
        let mut ready = true;
        for &f in inputs {
            ready &= self.state(f)?.unsubmitted() == 0;
        }
        Ok(ready)
    }
    /// Validate a batch without publishing any wait bits or references.
    /// An input or output ID must not appear twice in one command.
    pub fn validate(&self, ip: Ip, inputs: &[Fence], outputs: &[Fence]) -> Result<()> {
        for (i, &f) in inputs.iter().enumerate() {
            let e = self.entry(f)?;
            if inputs[..i].contains(&f) {
                return Err(Invalid::Duplicate.into());
            }
            if e.waiters[ip as usize] == u16::MAX {
                return Err(Invalid::Capacity.into());
            }
        }
        for (i, &f) in outputs.iter().enumerate() {
            let s = self.state(f)?;
            if inputs.contains(&f) || outputs[..i].contains(&f) {
                return Err(Invalid::Duplicate.into());
            }
            if s.definition.producer != ip || s.unsubmitted() == 0 {
                return Err(Invalid::Producer.into());
            }
        }
        Ok(())
    }
    /// Register all references immediately before publishing a command.
    /// The embedding holds the relevant power references beforehand.
    /// Use [Self::withdraw] only if publication is known not to have occurred.
    pub fn submit<const K: usize>(
        &mut self,
        b: &(impl Barrier + ?Sized),
        ip: Ip,
        inputs: &[Fence],
        outputs: &[Fence],
    ) -> Result<Submission<K>> {
        if inputs.len() > K || outputs.len() > K - inputs.len() {
            return Err(Invalid::Capacity.into());
        }
        self.validate(ip, inputs, outputs)?;
        let total = inputs.len() + outputs.len();
        let mut fences = [Fence::EMPTY; K];
        fences[..inputs.len()].copy_from_slice(inputs);
        fences[inputs.len()..total].copy_from_slice(outputs);
        for &f in inputs {
            let e = self.entry_mut(f)?;
            e.waiters[ip as usize] += 1;
            e.state.active |= ip.mask();
            if !e.state.definition.waiters.contains(ip.mask()) {
                e.state.definition.waiters |= ip.mask();
                let mask = e.state.definition.waiters;
                self.tables.waiting(f.id(), mask);
            }
        }
        for &f in outputs {
            self.entry_mut(f)?.state.submitted += 1;
        }
        if !inputs.is_empty() {
            b.fence(hw::Fence::DmaWrite);
        }
        Ok(Submission {
            tables: self.tables.identity(),
            ip,
            fences,
            inputs: inputs.len(),
            total,
            active: true,
        })
    }

    fn check<const K: usize>(&self, batch: &Submission<K>) -> Result<()> {
        if !batch.active || batch.tables != self.tables.identity() {
            return Err(Invalid::Token.into());
        }
        for &f in batch.inputs() {
            if self.entry(f)?.waiters[batch.ip as usize] == 0 {
                return Err(Invalid::Token.into());
            }
        }
        for &f in batch.outputs() {
            let s = self.state(f)?;
            if s.definition.producer != batch.ip || s.outstanding() == 0 {
                return Err(Invalid::Token.into());
            }
        }
        Ok(())
    }
    fn done<const K: usize>(&mut self, batch: &mut Submission<K>) -> Result<()> {
        for &f in batch.inputs() {
            let e = self.entry_mut(f)?;
            e.waiters[batch.ip as usize] -= 1;
            if e.waiters[batch.ip as usize] == 0 {
                e.state.active = e.state.active.without(batch.ip.mask());
            }
        }
        batch.active = false;
        Ok(())
    }

    /// Roll back a rejected command before the processor sees it.
    /// Hardware wait bits remain registered until retirement. They may
    /// be shared by another submission which has already been observed.
    pub fn withdraw<const K: usize>(&mut self, batch: &mut Submission<K>) -> Result<()> {
        self.check(batch)?;
        for &f in batch.outputs() {
            self.entry_mut(f)?.state.submitted -= 1;
        }
        self.done(batch)
    }

    /// Finish a submitted command. This first validates all output
    /// signals. On an error the software references stay live for retry.
    /// A successful reusable producer simply releases its reference.
    /// Timeline progression is independent of producer completion.
    pub fn finish<const K: usize>(
        &mut self,
        b: &(impl Barrier + ?Sized),
        batch: &mut Submission<K>,
        completion: Completion,
    ) -> Result<()> {
        self.check(batch)?;
        match (completion, batch.ip) {
            (Completion::Host(_), Ip::Host) | (Completion::Quiesced(_), _) => {}
            (Completion::Host(_), _) | (Completion::Device, Ip::Host) => {
                return Err(Invalid::Producer.into());
            }
            _ => {}
        }
        for &f in batch.outputs() {
            let sample = self.refresh(b, f)?;
            let s = self.state(f)?;
            if let Progress::Remaining(n) = sample.progress {
                let observed = s.definition.signalers - n;
                if completion == Completion::Device && observed <= s.completed {
                    return Err(Invalid::Pending.into());
                }
                if matches!(completion, Completion::Host(_)) && n == 0 {
                    return Err(Invalid::Producer.into());
                }
            }
        }
        for &f in batch.outputs() {
            let state = self.state(f)?;
            let value = match completion {
                Completion::Device => None,
                Completion::Host(error) => match state.definition.kind {
                    Kind::Single => Some(state.sample.step(Kind::Single, error)?),
                    Kind::Reusable { .. } => error.map(|cause| Sample {
                        progress: state.sample.progress,
                        error: state.sample.error.or(Some(cause)),
                    }),
                },
                Completion::Quiesced(cause) => match state.sample.progress {
                    Progress::Remaining(n) if state.definition.signalers - n <= state.completed => {
                        Some(state.sample.step(Kind::Single, Some(cause))?)
                    }
                    Progress::Remaining(_) => None,
                    Progress::Timeline(_) => Some(Sample {
                        progress: state.sample.progress,
                        error: state.sample.error.or(Some(cause)),
                    }),
                },
            };
            if let Some(v) = value {
                self.tables.publish(b, f.id(), v);
                self.entry_mut(f)?.observe(v, true);
            }
            self.entry_mut(f)?.state.completed += 1;
        }
        self.done(batch)
    }
}
