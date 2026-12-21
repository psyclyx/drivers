//! SPMI PD PHY model with independent receive and transmit windows.
#![forbid(unsafe_code)]
use hw::error::Kind;
use qcom_pdphy::{
    Config, Irq, Timeouts, Tx,
    regs::{
        EN_CONTROL, FRAME_FILTER, RX_ACKNOWLEDGE, RX_BUFFER, RX_SIZE, RX_STATUS, TX_BUFFER_HDR,
        TX_CONTROL, TX_SIZE,
    },
};
use spmi::{Data, Peripheral};
use spmi_model::{Interrupts, Target, TargetBus};
use usb_pd::{Completion, Frame, Header, Message, Reset, Revision, Roles, Sop, data};

/// Example peripheral.
pub const PAGE: Peripheral = Peripheral::new(7, 0x3e).unwrap();
/// Arbiter mapping.
pub const PAGES: [Peripheral; 1] = [PAGE];
/// Example configuration.
pub const CONFIG: Config = Config {
    page: PAGE,
    timeouts: Timeouts::LINUX,
};
/// Starting roles.
pub const SINK: Roles = Roles {
    source: false,
    host: false,
    revision: Revision::R2,
};
/// Sample packet spanning all four payload transfers.
pub fn packet() -> Frame {
    let header = Header {
        kind: data::VDM,
        id: 1,
        roles: SINK,
    };
    let message = Message::data(header, &[0x1234_5678, 0, 1, 2, 3, 4, 5]).unwrap();
    Frame {
        target: Sop::Partner,
        message,
    }
}
/// Peripheral with controllable collisions and completions.
pub struct Phy {
    /// Backing bytes.
    pub regs: [u8; 256],
    /// Successful send starts, before completion.
    pub tx: Vec<Tx>,
    /// Simulated partner response.
    pub outcome: Option<Completion>,
    /// Optional interactive PD source.
    pub partner: Option<charger_model::Partner>,
    /// Receive a packet while programming TX_SIZE.
    pub race: Option<Frame>,
    /// Fail once on the specified register.
    pub fault: Option<u8>,
    irq: Interrupts,
}
impl Default for Phy {
    fn default() -> Self {
        Self {
            regs: [0; 256],
            tx: Vec::new(),
            outcome: Some(Completion::Sent),
            race: None,
            partner: None,
            fault: None,
            irq: Interrupts::new(),
        }
    }
}
impl Phy {
    /// Offer a packet through the frame filter.
    pub fn receive(&mut self, f: Frame) -> bool {
        if self.regs[EN_CONTROL as usize] & 1 == 0
            || self.regs[FRAME_FILTER as usize] & f.target.bit() == 0
        {
            return false;
        }
        if self.regs[RX_ACKNOWLEDGE as usize] != 0 {
            self.irq.latch(0x40);
            return false;
        }
        let bytes = f.message.bytes();
        let start = RX_BUFFER as usize;
        self.regs[start..start + bytes.len()].copy_from_slice(bytes);
        self.regs[RX_SIZE as usize] = (bytes.len() - 1) as u8;
        self.regs[RX_STATUS as usize] = f.target as u8;
        self.regs[RX_ACKNOWLEDGE as usize] = 1;
        self.irq.latch(8);
        true
    }
    /// Inject an incoming hard reset.
    pub fn reset(&mut self) {
        if self.regs[EN_CONTROL as usize] & 1 != 0 && self.regs[FRAME_FILTER as usize] & 0x20 != 0 {
            self.regs[RX_STATUS as usize] = 0;
            self.irq.latch(2);
        }
    }
    fn advance(&mut self) {
        if self.regs[EN_CONTROL as usize] & 1 != 0
            && self.regs[FRAME_FILTER as usize] & 1 != 0
            && self.regs[RX_ACKNOWLEDGE as usize] == 0
            && let Some(f) = self.partner.as_mut().and_then(|p| p.replies.pop_front())
        {
            assert!(self.receive(f));
        }
    }
    /// Read and acknowledge latched interrupt lines.
    pub fn take_irq(&mut self) -> Irq {
        self.advance();
        Irq(self.irq.take())
    }
    fn launch(&mut self, v: u8) -> Result<(), Kind> {
        if self.regs[EN_CONTROL as usize] != 1 {
            return Err(Kind::Device);
        }
        if v & 2 != 0 {
            self.tx.push(Tx::Signal(if v & 4 != 0 {
                Reset::Cable
            } else {
                Reset::Hard
            }));
            if self.outcome.is_some() {
                self.irq.latch(1);
            }
            return Ok(());
        }
        let target = Sop::decode((v >> 2) & 7).map_err(|_| Kind::Invalid)?;
        let len = usize::from(self.regs[TX_SIZE as usize]) + 1;
        let base = TX_BUFFER_HDR as usize;
        let bytes = self.regs.get(base..base + len).ok_or(Kind::Device)?;
        let message = Message::parse(bytes).map_err(|_| Kind::Device)?;
        let f = Frame { target, message };
        self.tx.push(Tx::Message(f));
        if self.outcome == Some(Completion::Sent)
            && let Some(p) = &mut self.partner
        {
            p.receive(f);
        }
        self.irq.latch(match self.outcome {
            None => 0,
            Some(Completion::Sent) => 4,
            Some(Completion::Failed) => 0x10,
            Some(Completion::Discarded) => 0x20,
        });
        Ok(())
    }
}
impl Target for Phy {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if self.fault == Some(offset) {
            self.fault = None;
            return Err(Kind::Device);
        }
        if (spmi::irq::RT_STS..=spmi::irq::PENDING_STS).contains(&offset) {
            return self.irq.transfer(offset, data);
        }
        let base = usize::from(offset);
        let bytes = self
            .regs
            .get_mut(base..base + data.len())
            .ok_or(Kind::Invalid)?;
        match data {
            Data::Read(dst) => dst.copy_from_slice(bytes),
            Data::Write(src) => {
                bytes.copy_from_slice(src);
                match offset {
                    TX_SIZE if let Some(f) = self.race.take() => {
                        self.receive(f);
                    }
                    TX_CONTROL if src[0] & 3 != 0 => {
                        self.launch(src[0])?;
                        self.advance();
                    }
                    RX_ACKNOWLEDGE if src[0] == 0 => self.advance(),
                    EN_CONTROL if src[0] == 0 => {
                        self.irq.take();
                        self.regs[RX_ACKNOWLEDGE as usize] = 0;
                    }
                    _ => {}
                }
            }
        }
        Ok(())
    }
    fn pending(&self) -> u8 {
        self.irq.pending()
    }
}
/// Model attached to the example page.
pub fn bus() -> TargetBus {
    TargetBus::default().with(PAGE, Phy::default())
}
