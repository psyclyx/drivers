//! Linux `gsa_core.c` KDN commands. The shared page stays reserved
//! through interrupted replies. A reset or consumed response clears its
//! sensitive span before reuse.
use super::{Controller, Error, Invalid, Result, State, wire};
use gsa::kdn::{Operation, Service, Slot, Update};
use hw::{DmaBuffer, Hal, Mmio};

impl<M: Mmio, B: DmaBuffer> Controller<M, B> {
    pub(super) fn wipe_kdn(&mut self) {
        let n = self.sensitive;
        if n != 0 {
            // The mailbox receive fence or an external reset has
            // returned ownership of the staging area to the CPU.
            self.buffer.sync_for_cpu(0, n);
            self.buffer.zero(0, n);
            self.buffer.sync_for_device(0, n);
            self.sensitive = 0;
        }
    }

    fn issue_key(
        &mut self,
        h: &(impl Hal + ?Sized),
        slot: Option<Slot>,
        input: &[u8],
    ) -> Result<()> {
        let args = wire::kdn_data(self.buffer.bus_addr().0, input.len(), slot)?;
        let n = args[2] as usize;
        if n != 0 {
            self.stage(input, n)?;
            self.sensitive = n;
        }
        let cmd = if slot.is_some() {
            wire::KDN_PROGRAM
        } else {
            wire::KDN_DERIVE
        };
        if let Err(e) = self.issue(h, cmd, &args) {
            self.wipe_kdn();
            return Err(e);
        }
        Ok(())
    }
}

impl<M: Mmio, B: DmaBuffer> Service for Controller<M, B> {
    type Error = Error;

    async fn kdn<H: Hal + ?Sized>(&mut self, h: &H, op: Operation<'_>) -> Result<()> {
        // linux: gsa_mbox.c is_data_xfer(). Mode and restore use only
        // mailbox words. A zero-length slot eviction is still PROGRAM.
        self.ready(matches!(op, Operation::Update(_) | Operation::Derive(..)))?;
        let mut output = None;
        match op {
            Operation::Configure => self.issue(h, wire::KDN_MODE, &[2, 0])?,
            Operation::Restore => self.issue(h, wire::KDN_RESTORE, &[])?,
            Operation::Update(Update::Program(slot, bytes)) => {
                self.issue_key(h, Some(slot), bytes.bytes())?;
            }
            Operation::Update(Update::Evict(slot)) => self.issue_key(h, Some(slot), &[])?,
            Operation::Derive(bytes, out) => {
                self.issue_key(h, None, bytes.bytes())?;
                output = Some(out);
            }
        }
        let reply = self.complete(h).await;
        if reply.is_ok()
            && let Some(out) = output
        {
            self.read(h, out);
        }
        if self.state == State::Ready {
            self.wipe_kdn();
        }
        reply.map(|_| ())
    }

    fn kdn_pending(&self) -> bool {
        self.state == State::Pending
            && matches!(
                self.cmd,
                wire::KDN_DERIVE | wire::KDN_PROGRAM | wire::KDN_RESTORE | wire::KDN_MODE
            )
    }

    async fn finish_kdn<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !self.kdn_pending() {
            return Err(Invalid::State.into());
        }
        self.recover(h).await
    }
}
