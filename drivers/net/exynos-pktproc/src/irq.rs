//! Per-queue separated MSI and shared CPIF interrupt snapshots.
//!
//! linux: modem_ctrl_s5100.c request_pcie_int and link_rx_pktproc.c.
//! The caller reserves the firmware-selected vector for each queue.
//! Those vectors are independent of the endpoint's ordinary MSI range.
//! A root-port handler acknowledges the hardware and retains the mask
//! until the worker drains the posted slots. Keep each allocation unique
//! for the lifetime of this owner. Synchronize handlers before stopping.

use crate::{Controller, Invalid, Result, State};
use cpif::{Flags, pktproc::MAX_RX};
use hw::{Barrier, BusAddr, DmaBuffer, MsiMsg};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Epoch {
    base: BusAddr,
    generation: u64,
}
/// Immutable queue mask from an acknowledged MSI or CPIF notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub struct Irq {
    owner: Epoch,
    queues: u8,
}
impl Irq {
    /// Bit i requests a cursor check of receive queue i.
    pub const fn queues(self) -> u8 {
        self.queues
    }
}
/// Handler-side route table. It never accesses modem memory or the root
/// interrupt controller. Keep one immutable binding through the epoch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IrqHandle {
    owner: Epoch,
    count: u8,
    exclusive: bool,
    routes: [MsiMsg; MAX_RX as usize],
}
impl IrqHandle {
    fn new(owner: Epoch, count: u8, exclusive: bool, messages: &[MsiMsg]) -> Result<Self> {
        if count == 0
            || count > MAX_RX
            || messages.len() != if exclusive { usize::from(count) } else { 0 }
        {
            return Err(Invalid::Route.into());
        }
        let mut routes = [MsiMsg::default(); MAX_RX as usize];
        for (i, &m) in messages.iter().enumerate() {
            if m.address & 3 != 0 || messages[..i].contains(&m) {
                return Err(Invalid::Route.into());
            }
            routes[i] = m;
        }
        Ok(Self {
            owner,
            count,
            exclusive,
            routes,
        })
    }
    /// Match one complete MSI message. Leave messages owned by another
    /// endpoint or the ordinary CPIF control vectors to their handlers.
    pub fn take_irq(&self, message: MsiMsg) -> Option<Irq> {
        if !self.exclusive {
            return None;
        }
        self.routes[..usize::from(self.count)]
            .iter()
            .position(|&m| m == message)
            .map(|i| Irq {
                owner: self.owner,
                queues: 1 << i,
            })
    }
    /// A shared SEND_RAW may cover both the legacy raw lane and any
    /// receive queue. The legacy owner must also process these flags.
    pub fn shared(&self, flags: Flags) -> Option<Irq> {
        (!self.exclusive && flags.contains(Flags::SEND_RAW)).then_some(Irq {
            owner: self.owner,
            queues: (1 << self.count) - 1,
        })
    }
}
impl<D: DmaBuffer> Controller<D> {
    fn epoch(&self) -> Epoch {
        Epoch {
            base: self.mem.bus_addr(),
            generation: self.generation,
        }
    }
    /// Snapshot the allocation while masked. Supply one distinct MSI
    /// per receive queue in index order for dedicated interrupts, or an
    /// empty slice for the shared SEND_RAW indication. Queue arrivals
    /// before activation can be captured and processed after start.
    pub fn irq_handle(&self, messages: &[MsiMsg]) -> Result<IrqHandle> {
        if !matches!(self.state(), State::Armed | State::Running) {
            return Err(Invalid::State.into());
        }
        let rx = self.config.rx.ok_or(Invalid::Layout)?;
        IrqHandle::new(self.epoch(), rx.queues, rx.exclusive, messages)
    }
    /// Observe only the signalled cursors. Return a mask of queues with
    /// work. A stale snapshot never reads a new generation's DMA memory.
    /// Drain to budget, retaining the work if necessary. Unmask the source
    /// and recheck these cursors to cover arrivals during service.
    pub fn on_irq(&mut self, h: &(impl Barrier + ?Sized), irq: Irq) -> Result<u8> {
        self.running()?;
        if irq.owner != self.epoch() {
            return Err(Invalid::State.into());
        }
        let mut ready = 0;
        for queue in 0..MAX_RX {
            let bit = 1 << queue;
            if irq.queues & bit != 0 && self.available(h, queue)? != 0 {
                ready |= bit;
            }
        }
        Ok(ready)
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(6)]
fn separated_messages_select_one_bank() {
    let base: u32 = kani::any();
    let messages = [0, 1, 2, 3].map(|index| MsiMsg {
        address: 4096,
        data: base ^ index,
    });
    let owner = Epoch {
        base: BusAddr(0),
        generation: 1,
    };
    let handle = IrqHandle::new(owner, 4, true, &messages).unwrap();
    let event = MsiMsg {
        address: kani::any(),
        data: kani::any(),
    };
    if let Some(irq) = handle.take_irq(event) {
        assert!(irq.queues().is_power_of_two());
        assert_eq!(messages[irq.queues().trailing_zeros() as usize], event);
    } else {
        assert!(!messages.contains(&event));
    }
}
