//! The remote processors of the SM8850.
//! linux: canoe_adsp_resource and its siblings in qcom_q6v5_pas.c,
//! spss_resource_init in qcom_spss.c
use crate::{Config, Handover, Lines, Setup, Timeouts};
use hw::{Bound, time::ms};
use scm::service::Pas;

/// The constants of one processor. SMEM items without an owner are global.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Subsystem {
    /// Name in the load state message.
    pub name: &'static str,
    /// PAS ID of the main image.
    pub pas: Pas,
    /// PAS ID of the device tree image that starts first.
    pub tree: Option<Pas>,
    /// SMEM item with the crash reason as text.
    pub reason: Option<u16>,
    /// SMEM item of [`Subsystem::host`] with the call stack as text.
    pub stack: Option<u16>,
    /// SMEM host. Its hardware lock is broken after a shutdown, see
    /// `qcom_smem::Controller::bust`.
    pub host: Option<u16>,
    /// Entry in the minidump table.
    pub minidump: Option<u16>,
    /// Instance of the shutdown service on QRTR.
    pub control: Option<u8>,
    /// Inputs in the `slave-kernel` entry. The watchdog has its own IRQ.
    pub inputs: Lines,
    /// Stop request in the `master-kernel` entry.
    pub stop: u32,
    /// Ping request in the `master-kernel` entry.
    pub ping: u32,
    decrypt: bool,
    early: bool,
}

const INPUTS: Lines = Lines {
    ready: 1 << 1,
    handover: 1 << 2,
    fatal: 1,
    watchdog: 0,
    stop_ack: 1 << 3,
    shutdown_ack: 1 << 7,
    dump_disabled: 0,
    pong: 0,
};

impl Subsystem {
    /// Audio and sensor processor.
    pub const ADSP: Self = Self {
        name: "adsp",
        pas: Pas(1),
        tree: Some(Pas(0x24)),
        reason: Some(423),
        stack: Some(660),
        host: Some(2),
        minidump: Some(5),
        control: Some(0x14),
        inputs: INPUTS,
        stop: 1,
        ping: 0,
        decrypt: false,
        early: false,
    };
    /// Compute processor.
    pub const CDSP: Self = Self {
        name: "cdsp",
        pas: Pas(18),
        tree: Some(Pas(0x25)),
        reason: Some(601),
        host: Some(5),
        minidump: Some(7),
        control: Some(0x17),
        ..Self::ADSP
    };
    /// Modem. Its metadata has to lie below 4 GiB. Two more regions, the
    /// third and fourth of the node, belong to VM 15 alone from before the
    /// start until after the shutdown (`scm::memory::assign`).
    pub const MODEM: Self = Self {
        name: "modem",
        pas: Pas(4),
        tree: Some(Pas(0x26)),
        reason: Some(421),
        stack: None,
        host: None,
        minidump: Some(3),
        control: Some(0x12),
        decrypt: true,
        ..Self::ADSP
    };
    /// Power and charging processor. The bootloader starts it, so it is
    /// attached to first and only booted after a crash.
    pub const SOCCP: Self = Self {
        name: "soccp",
        pas: Pas(51),
        tree: Some(Pas(0x41)),
        reason: Some(656),
        stack: None,
        host: None,
        minidump: Some(24),
        control: None,
        inputs: Lines {
            shutdown_ack: 0,
            pong: 1 << 9,
            ..INPUTS
        },
        ping: 1 << 8,
        early: true,
        ..Self::ADSP
    };
    /// Secure processor. Signals through [`Spss`](crate::Spss).
    pub const SPSS: Self = Self {
        name: "spss",
        pas: Pas(14),
        tree: None,
        reason: None,
        stack: None,
        host: None,
        minidump: None,
        control: None,
        inputs: Lines {
            ready: 0,
            handover: 0,
            fatal: 0,
            stop_ack: 0,
            shutdown_ack: 0,
            ..INPUTS
        },
        stop: 0,
        ping: 0,
        decrypt: false,
        early: false,
    };

    /// linux: qcom_q6v5_wait_for_start, qcom_q6v5_request_stop
    const TIMEOUTS: Timeouts = Timeouts {
        ready: Bound::new(ms(5000), ms(1)),
        stop: Bound::new(ms(5000), ms(1)),
        ..Timeouts::LINUX
    };

    /// Settings for the main image.
    #[must_use]
    pub const fn config(self) -> Config {
        Config {
            setup: Setup::Relocated,
            stop: self.stop != 0,
            handover: if self.inputs.handover == 0 {
                Handover::Ready
            } else {
                Handover::Interrupt
            },
            timeouts: Self::TIMEOUTS,
            // linux: adsp_shutdown_poll_decrypt
            decrypt: if self.decrypt {
                Some(Bound::new(ms(20_000), ms(100)))
            } else {
                None
            },
            // linux: ping_subsystem
            pong: if self.early {
                Some(Bound::new(ms(500), ms(1)))
            } else {
                None
            },
            ..Config::processor(self.pas)
        }
    }
    /// Settings for the device tree image.
    #[must_use]
    pub const fn tree(self) -> Option<Config> {
        match self.tree {
            Some(pas) => Some(Config {
                setup: Setup::Relocated,
                ..Config::firmware(pas)
            }),
            None => None,
        }
    }
    /// Tell the always-on processor whether this one is up. A message to
    /// its QMP mailbox, padded with zeros, which the power votes of a
    /// platform send with [`Vote::Active`](crate::Vote::Active). The SoCCP
    /// has none.
    /// linux: q6v5_load_state_toggle, qcom_rproc_toggle_load_state
    #[must_use]
    pub fn load_state(self, on: bool) -> Option<[u8; 64]> {
        if self.early {
            return None;
        }
        let mut out = [0; 64];
        let parts = [
            "{class: image, res: load_state, name: ",
            self.name,
            ", val: ",
            if on { "on}" } else { "off}" },
        ];
        let text = parts.iter().flat_map(|p| p.bytes());
        for (o, b) in out.iter_mut().zip(text) {
            *o = b;
        }
        Some(out)
    }
}
