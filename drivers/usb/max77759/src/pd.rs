//! TCPCI hidden receive and transmit buffers, alerts and resets.
//! linux: google_tcpci_shim_pd_transmit, process_tx, process_rx.
use crate::{
    Bc, Controller, Error, Invalid, Result, State, Wait,
    error::bus,
    regs::{
        ALARMS, ALERT, ALERT_EXTENDED, EXTENDED, FAULT, FAULT_STATUS, HARD_RESET, OVERFLOW, RX,
        RX_BYTE_CNT, TRANSMIT, TX, TX_BYTE_CNT, VBUS_SINK_DISCONNECT_THRESH, VENDOR, VENDOR_ALERT,
    },
};
use hw::{Diag, Sleep, lifecycle::enter, wait::Paced};
use i2c::I2c;
use usb_pd::{Completion, Frame, MAX_MESSAGE, Message, Reset, Revision, Sop};

/// One outbound TCPCI operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tx {
    /// Framed control, data or extended message.
    Message(Frame),
    /// Hard or cable reset using the negotiated revision.
    Signal(Reset, Revision),
    /// BIST carrier mode 2.
    Carrier,
}
impl Tx {
    /// TRANSMIT type and retry count.
    pub const fn control(self) -> u8 {
        match self {
            Self::Message(f) => f.target as u8 | f.message.header().roles.revision.retries() << 4,
            Self::Signal(reset, rev) => {
                rev.retries() << 4 | if matches!(reset, Reset::Hard) { 5 } else { 6 }
            }
            Self::Carrier => 7,
        }
    }
}
/// A copied packet or framing fault. Malformed frames also release the
/// hardware token. A failed bus transaction leaves it in the controller.
pub type Packet = usb_pd::Result<Frame>;
/// First-level alerts and their associated latched data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Snapshot of ALERT.
    pub bits: u16,
    /// Extended interrupt flags.
    pub extended: u8,
    /// Latched fault bits.
    pub fault: u8,
    /// Vendor alerts.
    pub vendor: u16,
    /// Charger state associated with a BC interrupt.
    pub bc: Option<Bc>,
    /// Receive window contents when present.
    pub rx: Option<Packet>,
    /// Completion for the active transmission.
    pub tx: Option<Completion>,
}
impl Irq {
    /// Configuration channel change.
    pub const fn cc(self) -> bool {
        self.bits & 1 != 0
    }
    /// POWER_STATUS or extended status changed.
    pub const fn power(self) -> bool {
        self.bits & 0x2002 != 0
    }
    /// VBUS disconnected.
    pub const fn disconnect(self) -> bool {
        self.bits & 0x800 != 0
    }
    /// VBUS alarm crossed.
    pub const fn alarm(self) -> bool {
        self.bits & ALARMS != 0
    }
    /// RX data lost.
    pub const fn overflow(self) -> bool {
        self.bits & OVERFLOW != 0
    }
    /// Fast role swap.
    pub const fn fast_swap(self) -> bool {
        self.extended & 1 != 0
    }
    /// Hard reset received, or TX_SUCCESS and TX_FAILED asserted
    /// together after sending a hard reset.
    pub const fn hard_reset(self) -> bool {
        self.bits & HARD_RESET != 0 || self.bits & 0x50 == 0x50
    }
}
/// Resolve the transmit result of one ALERT snapshot.
pub const fn completion(bits: u16) -> Option<Completion> {
    if bits & HARD_RESET != 0 {
        Some(Completion::Discarded)
    } else if bits & 0x40 != 0 {
        Some(Completion::Sent)
    } else if bits & 0x20 != 0 {
        Some(Completion::Discarded)
    } else if bits & 0x10 != 0 {
        Some(Completion::Failed)
    } else {
        None
    }
}
/// Decode RX_BYTE_CNT followed by the SOP tag and complete message.
pub fn decode(bytes: &[u8]) -> Packet {
    let &[count, sop, ref data @ ..] = bytes else {
        return Err(usb_pd::Error::Length);
    };
    if usize::from(count) != data.len() + 1 {
        return Err(usb_pd::Error::Length);
    }
    Ok(Frame {
        target: Sop::decode(sop)?,
        message: Message::parse(data)?,
    })
}
impl Controller {
    /// Read this window from its start twice. Individual data registers
    /// are hidden behind RX_BYTE_CNT on Maxim silicon.
    async fn packet<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Packet> {
        let mut bytes = [0; MAX_MESSAGE + 2];
        self.c
            .write_read(b, h, &[RX_BYTE_CNT], &mut bytes[..2])
            .await
            .map_err(bus)?;
        let count = usize::from(bytes[0]);
        if !(3..=MAX_MESSAGE + 1).contains(&count) {
            return Ok(Err(usb_pd::Error::Length));
        }
        self.c
            .write_read(b, h, &[RX_BYTE_CNT], &mut bytes[..=count])
            .await
            .map_err(bus)?;
        Ok(decode(&bytes[..=count]))
    }
    /// Load count and packet in one write and trigger the transmitter.
    /// Process pending receive and terminal alerts before sending.
    pub async fn submit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        tx: Tx,
    ) -> Result<()> {
        self.idle()?;
        let pending = self.word(b, h, ALERT).await?;
        if pending & (TX | HARD_RESET) != 0 || pending & RX != 0 && matches!(tx, Tx::Message(_)) {
            return Err(Error::Invalid(Invalid::Receive));
        }
        let mut buf = [0; MAX_MESSAGE + 2];
        buf[0] = TX_BYTE_CNT;
        let n = if let Tx::Message(f) = tx {
            let bytes = f.message.bytes();
            buf[2..2 + bytes.len()].copy_from_slice(bytes);
            bytes.len()
        } else {
            2
        };
        buf[1] = n as u8;
        self.c.send(b, h, &buf[..n + 2]).await.map_err(bus)?;
        self.pending = true;
        if let Err(e) = self.write(b, h, TRANSMIT, tx.control()).await {
            self.pending = false;
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        Ok(())
    }
    /// Read dependent status before W1C. Clear overflow with the RX
    /// token, including the overflow-only case. No retry on malformed PD.
    /// For a [protected external output](crate::boost), also call at the
    /// recheck deadline and inspect [`Self::boost_state`] even on an empty IRQ.
    /// linux: _max77759_irq_locked.
    pub async fn take_irq<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Irq> {
        self.active()?;
        let bits = self.word(b, h, ALERT).await?;
        let mut irq = Irq {
            bits,
            extended: 0,
            fault: 0,
            vendor: 0,
            bc: None,
            rx: None,
            tx: None,
        };
        self.monitor_boost(b, h, irq.power()).await?;
        if bits == 0 {
            return Ok(irq);
        }
        if bits & EXTENDED != 0 {
            irq.extended = self.read(b, h, ALERT_EXTENDED).await?;
        }
        if bits & FAULT != 0 {
            irq.fault = self.read(b, h, FAULT_STATUS).await?;
        }
        if bits & VENDOR != 0 {
            irq.vendor = self.word(b, h, VENDOR_ALERT).await?;
            if irq.vendor & 0x3f != 0 {
                irq.bc = Some(self.bc(b, h).await?);
            }
        }
        if bits & RX != 0 && bits & HARD_RESET == 0 {
            irq.rx = Some(self.packet(b, h).await?);
        }
        if self.pending {
            irq.tx = completion(bits);
        }
        if irq.extended != 0 {
            self.write(b, h, ALERT_EXTENDED, irq.extended).await?;
        }
        if irq.fault != 0 {
            self.write(b, h, FAULT_STATUS, irq.fault).await?;
        }
        if irq.vendor != 0 {
            self.write_word(b, h, VENDOR_ALERT, irq.vendor).await?;
        }
        let ack = if irq.overflow() { bits | RX } else { bits };
        self.write_word(b, h, ALERT, ack).await?;
        if irq.tx.is_some() {
            self.pending = false;
        }
        if irq.hard_reset() {
            self.write_word(b, h, VBUS_SINK_DISCONNECT_THRESH, 0)
                .await?;
            self.init(b, h, false).await?;
        }
        Ok(irq)
    }
    /// Poll only the ALERT word until TX finishes or a hard reset
    /// preempts the transmission. Return simultaneous events as well.
    pub async fn send<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        tx: Tx,
    ) -> Result<Irq> {
        self.submit(b, h, tx).await?;
        let mut wait = Paced::start(h, Wait::Transmit, self.cfg.timeouts.transmit);
        loop {
            let bits = self.word(b, h, ALERT).await?;
            if completion(bits).is_some() {
                wait.ready(());
                break;
            }
            if let Err(e) = wait.not_yet(bits).await {
                self.pending = false;
                enter(h, &mut self.state, State::Failed);
                return Err(e.into());
            }
        }
        self.take_irq(b, h).await
    }
}
