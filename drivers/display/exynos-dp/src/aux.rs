//! DisplayPort AUX transport, including a seven-bit [`i2c::I2c`] adapter.
//!
//! The hardware automatically handles AUX DEFER. Native chunks and
//! complete EDID reads have software retries. A generic I²C write may
//! have side effects and is issued just once.
use crate::{
    Controller, Edid, Error, Fault, Invalid, Result, Unsupported, Wait,
    ctrl::{change, data, read},
    regs as r,
};
use dp::aux::{Command, MAX_PAYLOAD, Request};
use dp_aux::{Aux, Data, Message, Window};
use hw::{Diag, Mmio, Reg, Sleep, wait};
use i2c::{Adapter, Addr, Buf, Func, I2c, Msg};

pub(crate) fn write_words(m: &impl Mmio, reg: Reg<u32>, src: &[u8]) {
    for (i, chunk) in src.chunks(4).enumerate() {
        let mut word = [0u8; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        m.write(reg.at(i, 4), u32::from_le_bytes(word));
    }
}
/// Check an entire DPCD transfer before the first chunk reaches the wire.
#[must_use]
pub fn valid_range(address: u32, count: usize) -> bool {
    Window::linear(address).validate(count).is_ok()
}
/// Hardware request register. Address-only messages use AUX_ADDRESS_ONLY.
#[must_use]
pub fn header(q: Request) -> r::Message {
    r::Message(0)
        .with(r::Message::COMMAND, q.command() as u32)
        .with(r::Message::ADDRESS, q.address())
        .with(r::Message::LENGTH, u32::from(q.count().saturating_sub(1)))
}

impl<M: Mmio> Controller<M> {
    async fn drain(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.pending {
            wait::bit(
                h,
                Wait::Aux,
                &self.m,
                r::AUX_START,
                r::Start::GO,
                false,
                self.cfg.timeouts.aux,
            )
            .await?;
            self.pending = false;
        }
        Ok(())
    }
    // linux: dp_reg_do_aux_transaction, dp_reg_check_aux_monitors.
    // The grant and timing monitor fields vary from one transaction to
    // the next. Only CMD_STATUS and monitor 2 identify failed requests.
    async fn issue(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        cmd: Command,
        address: u32,
        payload: Buf<'_>,
    ) -> Result<()> {
        let len = match &payload {
            Buf::Write(s) => s.len(),
            Buf::Read(d) => d.len(),
        };
        let q = Request::new(cmd, address, len).map_err(|_| Invalid::Message)?;
        let m = &self.m;
        m.write(r::AUX_CLEAR, 1);
        change(m, r::AUX_COMMAND, |v| v.with(r::Defer::ENABLE, 1))?;
        m.write(r::AUX_ADDRESS_ONLY, u32::from(len == 0));
        m.write(r::AUX_REQUEST, header(q));
        if let Buf::Write(s) = payload {
            write_words(m, r::AUX_TX, s);
        }
        if !cmd.native() {
            self.mot = cmd.mot().then_some((address, cmd.read()));
        }
        self.pending = true;
        m.write(r::AUX_START, r::Start(1));
        self.drain(h).await?;
        let m = &self.m;
        if len == 0 {
            m.write(r::AUX_ADDRESS_ONLY, 0);
        }
        let monitor = read(m, r::AUX_MONITOR)?;
        let error = read(m, r::AUX_ERROR)?;
        let status = monitor.get(r::Monitor::STATUS).to_le_bytes()[0];
        if status != 0 || error != 0 {
            let t = self.cfg.timeouts;
            wait::delay(h, if status == 2 { t.reply } else { t.retry }).await;
            return Err(Fault::Aux {
                status,
                monitor: monitor.0,
                error,
            }
            .into());
        }
        if let Buf::Read(dst) = payload {
            for (i, chunk) in dst.chunks_mut(4).enumerate() {
                let v = data(m, r::AUX_RX.at(i, 4))?;
                chunk.copy_from_slice(&v.to_le_bytes()[..chunk.len()]);
            }
            // A non-all-ones final status closes the data read even if
            // every dword of the payload was legitimately 0xffff_ffff.
            read(m, r::AUX_MONITOR)?;
        }
        Ok(())
    }
    pub(crate) async fn finish_aux(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.drain(h).await?;
        if let Some((addr, read)) = self.mot {
            let cmd = if read { Command::Read } else { Command::Write };
            self.issue(h, cmd, addr, Buf::Write(&[])).await?;
        }
        Ok(())
    }
    // linux: dp_reg_read_dpcd and dp_reg_write_dpcd.
    async fn native(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        addr: u32,
        mut data: Buf<'_>,
    ) -> Result<()> {
        let mut left = self.cfg.timeouts.attempts;
        loop {
            let r = match &mut data {
                Buf::Write(s) => {
                    self.issue(h, Command::NativeWrite, addr, Buf::Write(s))
                        .await
                }
                Buf::Read(d) => self.issue(h, Command::NativeRead, addr, Buf::Read(d)).await,
            };
            left -= 1;
            if left == 0 || !matches!(r, Err(Error::Device(Fault::Aux { .. }))) {
                return r;
            }
        }
    }
    /// Read a contiguous, nonempty DPCD range. Earlier chunks may have
    /// completed when a later chunk fails.
    pub async fn dpcd_read(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        addr: u32,
        dst: &mut [u8],
    ) -> Result<()> {
        self.check_aux()?;
        Window::linear(addr)
            .read(self, h, dst)
            .await
            .map_err(transport)
    }
    /// Write a contiguous, nonempty DPCD range.
    pub async fn dpcd_write(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        addr: u32,
        src: &[u8],
    ) -> Result<()> {
        self.check_aux()?;
        Window::linear(addr)
            .write(self, h, src)
            .await
            .map_err(transport)
    }
    pub(crate) async fn byte(&mut self, h: &(impl Sleep + Diag + ?Sized), addr: u32) -> Result<u8> {
        let mut value = [0];
        self.dpcd_read(h, addr, &mut value).await?;
        Ok(value[0])
    }
    async fn i2c_msg(&mut self, h: &(impl Sleep + Diag + ?Sized), msg: &mut Msg<'_>) -> Result<()> {
        let addr = u32::from(msg.addr.raw());
        let cmd = if msg.is_read() {
            Command::ReadMot
        } else {
            Command::WriteMot
        };
        if msg.is_empty() {
            return self.issue(h, cmd, addr, Buf::Write(&[])).await;
        }
        match &mut msg.buf {
            Buf::Write(src) => {
                for chunk in src.chunks(MAX_PAYLOAD) {
                    self.issue(h, cmd, addr, Buf::Write(chunk)).await?;
                }
            }
            Buf::Read(dst) => {
                for chunk in dst.chunks_mut(MAX_PAYLOAD) {
                    self.issue(h, cmd, addr, Buf::Read(chunk)).await?;
                }
            }
        }
        Ok(())
    }
    // linux: dp_hw_read_edid. Legacy DDC sinks may NAK the segment
    // pointer at offset zero. Accept that only for the first segment.
    async fn edid_once(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        block: u8,
        dst: &mut [u8; 128],
    ) -> Result<()> {
        self.finish_aux(h).await?;
        match self
            .issue(h, Command::WriteMot, 0x30, Buf::Write(&[block / 2]))
            .await
        {
            Err(Error::Device(Fault::Aux {
                status: 1 | 7 | 8, ..
            })) if block < 2 => {}
            r => r?,
        }
        self.issue(h, Command::WriteMot, 0x50, Buf::Write(&[(block & 1) * 128]))
            .await?;
        self.i2c_msg(h, &mut Msg::read(Addr::new(0x50), dst))
            .await?;
        self.finish_aux(h).await?;
        if (block == 0 && Edid::new(&dst[..]).is_err()) || fb::edid::block_sum(&dst[..], 0) != 0 {
            return Err(Fault::Edid(block).into());
        }
        Ok(())
    }
    /// Read and validate one E-DDC block, including extensions past 256
    /// bytes. Parse the base block with [`Edid::new`] to obtain the
    /// preferred mode and extension count.
    pub async fn read_edid(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        block: u8,
        dst: &mut [u8; 128],
    ) -> Result<()> {
        self.check_aux()?;
        let mut left = self.cfg.timeouts.attempts;
        loop {
            let r = self.edid_once(h, block, dst).await;
            if !matches!(r, Err(Error::Device(Fault::Aux { .. } | Fault::Edid(_)))) {
                return r;
            }
            // linux: dp_hw_read_edid. Keep the first transfer error and
            // close a retained I²C bus before retrying the full block.
            self.finish_aux(h).await?;
            left -= 1;
            if left == 0 {
                return r;
            }
        }
    }
}
fn transport(e: dp_aux::Error<Error>) -> Error {
    match e {
        dp_aux::Error::Invalid(_) => Invalid::Message.into(),
        dp_aux::Error::Transport { cause, .. } => cause,
    }
}
impl<M: Mmio> Aux for Controller<M> {
    type Error = Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(&mut self, h: &H, msg: Message<'_>) -> Result<()> {
        self.check_aux()?;
        self.finish_aux(h).await?;
        let address = msg.request().address();
        let data = match msg.into_data() {
            Data::Read(dst) => Buf::Read(dst),
            Data::Write(src) => Buf::Write(src),
        };
        self.native(h, address, data).await
    }
}

impl<M: Mmio> Adapter for Controller<M> {
    type Error = Error;
    fn functionality(&self) -> Func {
        Func::I2C
    }
}
impl<M: Mmio> I2c for Controller<M> {
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [Msg<'_>],
    ) -> Result<()> {
        self.check_aux()?;
        if msgs.is_empty() || msgs.iter().any(|m| !m.addr.is_valid()) {
            return Err(Invalid::Message.into());
        }
        if msgs
            .iter()
            .any(|m| m.addr.is_ten_bit() || !m.flags.is_empty())
        {
            return Err(Unsupported::Message.into());
        }
        self.finish_aux(h).await?;
        for msg in msgs {
            if let Err(e) = self.i2c_msg(h, msg).await {
                if matches!(e, Error::Device(Fault::Aux { .. })) {
                    // linux: drm_dp_i2c_xfer finishes even a failed
                    // sequence with an address-only STOP.
                    let close = self.finish_aux(h).await;
                    hw::ignore(h, Wait::Release, close);
                }
                return Err(e);
            }
        }
        self.finish_aux(h).await
    }
}
