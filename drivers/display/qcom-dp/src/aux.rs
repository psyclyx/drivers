//! AUX channel: native transactions and EDID blocks.
//!
//! linux: dp_aux.c. Completion is read from the interrupt status, so the
//! interrupt line stays masked.
use crate::{
    Controller, Error, Fault, Invalid, Result, Wait,
    ctrl::{change, read},
    phy,
    regs::{DP_AUX_CTRL, DP_AUX_DATA, DP_AUX_TRANS_CTRL, DP_INTR_STATUS},
};
use dp::aux::{Command, MAX_PAYLOAD, Request};
use dp_aux::{Aux, Data, Message, Window};
use fb::Edid;
use hw::{Diag, Mmio, Sleep, wait};

/// Why a transaction brought no data. linux: dp_aux_native_handler and
/// dp_aux_i2c_handler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AuxFault {
    /// The sink refused the address.
    Address,
    /// No reply on the wire.
    Silent,
    /// The sink refused or asked for more time.
    Refused,
    /// The PHY saw a damaged reply.
    Damaged,
    /// The completion carries no known cause.
    Unknown(u32),
}

/// Completion bits of DP_INTR_STATUS. Each has an acknowledge bit above it
/// and an enable bit above that. linux: DP_INTERRUPT_STATUS1.
pub const EVENTS: u32 = DONE
    | WRONG_ADDRESS
    | TIMEOUT
    | NACK_DEFER
    | WRONG_COUNT
    | I2C_NACK
    | I2C_DEFER
    | PLL_UNLOCKED
    | PHY_ERROR;
const DONE: u32 = 1 << 3;
const WRONG_ADDRESS: u32 = 1 << 6;
const TIMEOUT: u32 = 1 << 9;
const NACK_DEFER: u32 = 1 << 12;
const WRONG_COUNT: u32 = 1 << 15;
const I2C_NACK: u32 = 1 << 18;
const I2C_DEFER: u32 = 1 << 21;
const PLL_UNLOCKED: u32 = 1 << 24;
const PHY_ERROR: u32 = 1 << 27;

/// Outcome of a completion, or `None` while the engine still works.
#[must_use]
pub const fn outcome(status: u32, native: bool) -> Option<core::result::Result<(), AuxFault>> {
    let status = status & EVENTS & !PLL_UNLOCKED;
    if status == 0 {
        return None;
    }
    let refused = if native {
        NACK_DEFER
    } else {
        NACK_DEFER | I2C_NACK | I2C_DEFER
    };
    Some(if status & PHY_ERROR != 0 {
        Err(AuxFault::Damaged)
    } else if status & refused != 0 {
        Err(AuxFault::Refused)
    } else if status & DONE != 0 {
        Ok(())
    } else if status & WRONG_ADDRESS != 0 {
        Err(AuxFault::Address)
    } else if status & TIMEOUT != 0 {
        Err(AuxFault::Silent)
    } else {
        Err(AuxFault::Unknown(status))
    })
}
/// The four command bytes. linux: dp_aux_write.
#[must_use]
pub const fn header(q: Request) -> [u8; 4] {
    let [_, high, middle, low] = q.address().to_be_bytes();
    let read = if q.command().read() { 0x10 } else { 0 };
    [high & 15 | read, middle, low, q.count().saturating_sub(1)]
}
enum Payload<'a> {
    Read(&'a mut [u8]),
    Write(&'a [u8]),
}

impl<M: Mmio, P: Mmio> Controller<M, P> {
    /// Reset the AUX engine. linux: dp_catalog_aux_reset.
    pub(crate) async fn aux_reset(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        change(&self.m, DP_AUX_CTRL, 2, 2)?;
        read(&self.m, DP_AUX_CTRL)?;
        wait::delay(h, self.cfg.timeouts.reset).await;
        change(&self.m, DP_AUX_CTRL, 2, 0)?;
        self.busy = false;
        Ok(())
    }
    async fn issue(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        command: Command,
        address: u32,
        payload: Payload<'_>,
    ) -> Result<()> {
        if self.busy {
            self.aux_reset(h).await?;
        }
        let r = self.exchange(h, command, address, payload).await;
        if matches!(r, Err(Error::Device(_) | Error::Timeout { .. })) {
            self.aux_reset(h).await?;
        }
        r
    }
    // linux: dp_aux_write, dp_aux_cmd_fifo_tx and dp_aux_cmd_fifo_rx.
    async fn exchange(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        command: Command,
        address: u32,
        payload: Payload<'_>,
    ) -> Result<()> {
        let (len, out): (usize, &[u8]) = match &payload {
            Payload::Read(b) => (b.len(), &[]),
            Payload::Write(b) => (b.len(), b),
        };
        let q = Request::new(command, address, len).map_err(|_| Invalid::Message)?;
        let native = command.native();
        let m = &self.m;
        // Bit 31 returns the FIFO to its start.
        let mut first = 1 << 31;
        for b in header(q).iter().chain(out) {
            m.write(DP_AUX_DATA, u32::from(*b) << 8 | first);
            first = 0;
        }
        m.write(DP_AUX_TRANS_CTRL, 0);
        phy::clear(&self.p)?;
        m.write(DP_INTR_STATUS, EVENTS << 1 | EVENTS << 2);
        self.busy = true;
        // I2C, start, and the segments that stay open after a write.
        let kind = match (native, command.read()) {
            (true, _) => 1 << 9,
            (false, true) => 1 << 8 | 1 << 9 | 1 << 10,
            (false, false) => 1 << 8 | 1 << 9 | 1 << 10 | 1 << 11,
        };
        m.write(DP_AUX_TRANS_CTRL, kind);
        wait::until(h, Wait::Aux, self.cfg.timeouts.aux, || {
            match read(m, DP_INTR_STATUS) {
                Ok(v) => outcome(v, native).map(|r| r.map_err(|e| Error::Device(Fault::Aux(e)))),
                Err(e) => Some(Err(e)),
            }
        })
        .await??;
        m.write(DP_INTR_STATUS, EVENTS << 1 | EVENTS << 2);
        self.busy = false;
        if let Payload::Read(dst) = payload {
            change(m, DP_AUX_TRANS_CTRL, 1 << 9, 0)?;
            m.write(DP_AUX_DATA, 1 << 31 | 1);
            // The first word repeats the reply command.
            read(m, DP_AUX_DATA)?;
            for b in dst {
                *b = (read(m, DP_AUX_DATA)? >> 8) as u8;
            }
        }
        Ok(())
    }
    /// Repeat refused or damaged transactions.
    /// linux: drm_dp_dpcd_access and drm_dp_i2c_do_msg.
    async fn repeat(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        command: Command,
        address: u32,
        mut payload: Payload<'_>,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let mut left = if command.native() { t.attempts } else { t.ddc };
        loop {
            let lent = match &mut payload {
                Payload::Read(b) => Payload::Read(b),
                Payload::Write(b) => Payload::Write(b),
            };
            let r = self.issue(h, command, address, lent).await;
            left = left.saturating_sub(1);
            if left == 0 || !matches!(r, Err(Error::Device(Fault::Aux(_)))) {
                return r;
            }
            wait::delay(h, t.retry).await;
        }
    }
    /// Read a DPCD range. Earlier parts may have arrived when a later one
    /// fails.
    pub async fn dpcd_read(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        address: u32,
        dst: &mut [u8],
    ) -> Result<()> {
        self.check_aux()?;
        Window::linear(address)
            .read(self, h, dst)
            .await
            .map_err(cause)
    }
    /// Write a DPCD range.
    pub async fn dpcd_write(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        address: u32,
        src: &[u8],
    ) -> Result<()> {
        self.check_aux()?;
        Window::linear(address)
            .write(self, h, src)
            .await
            .map_err(cause)
    }
    pub(crate) async fn byte(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        address: u32,
    ) -> Result<u8> {
        let mut b = [0];
        self.dpcd_read(h, address, &mut b).await?;
        Ok(b[0])
    }
    async fn edid_once(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        block: u8,
        dst: &mut [u8; 128],
    ) -> Result<()> {
        // The engine ends every read with STOP, so each part needs its
        // segment and offset. linux: dp_aux_transfer_helper.
        for (i, part) in dst.chunks_mut(MAX_PAYLOAD).enumerate() {
            let offset = (block & 1) * 128 + (i * MAX_PAYLOAD) as u8;
            if block > 1 {
                let segment = [block / 2];
                self.repeat(h, Command::WriteMot, 0x30, Payload::Write(&segment))
                    .await?;
            }
            self.repeat(h, Command::WriteMot, 0x50, Payload::Write(&[offset]))
                .await?;
            self.repeat(h, Command::Read, 0x50, Payload::Read(part))
                .await?;
        }
        Ok(())
    }
    /// Read and check one EDID block of the sink. Decode block 0 with
    /// [`Edid::new`].
    pub async fn read_edid(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        block: u8,
        dst: &mut [u8; 128],
    ) -> Result<()> {
        self.check_aux()?;
        self.edid_once(h, block, dst).await?;
        if (block == 0 && Edid::new(&dst[..]).is_err()) || fb::edid::block_sum(&dst[..], 0) != 0 {
            return Err(Fault::Edid(block).into());
        }
        Ok(())
    }
}
fn cause(e: dp_aux::Error<Error>) -> Error {
    match e {
        dp_aux::Error::Invalid(_) => Invalid::Message.into(),
        dp_aux::Error::Transport { cause, .. } => cause,
    }
}
impl<M: Mmio, P: Mmio> Aux for Controller<M, P> {
    type Error = Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(&mut self, h: &H, msg: Message<'_>) -> Result<()> {
        self.check_aux()?;
        let address = msg.request().address();
        match msg.into_data() {
            Data::Read(b) => {
                self.repeat(h, Command::NativeRead, address, Payload::Read(b))
                    .await
            }
            Data::Write(b) => {
                self.repeat(h, Command::NativeWrite, address, Payload::Write(b))
                    .await
            }
        }
    }
}
