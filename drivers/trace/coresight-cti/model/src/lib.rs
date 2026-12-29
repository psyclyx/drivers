//! Cross-trigger component with programmable matrix gates and IRQ latches.
#![forbid(unsafe_code)]
use coresight_cti::regs::{Bank, EXTENDED_BANK, STANDARD_BANK};
use coresight_model::{Management, ModelConfig as ManagementConfig};
use hw::AmbaId;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Hardware and external connections.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Identity and power-on claim state.
    pub management: ManagementConfig,
    /// Trigger outputs connected to interrupt inputs.
    pub latched: u32,
    /// Registers of the extended interface, with 128 triggers.
    pub extended: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            management: ManagementConfig {
                pid: AmbaId(0x000b_b966),
                kind: 0x14,
                devid: [0x40800, 0, 0],
                ..ManagementConfig::default()
            },
            latched: 0,
            extended: false,
        }
    }
}
/// Fault injection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Reset claims and all CTI state.
    PowerLoss,
    /// Ownership or access event.
    Management(coresight_model::Fault),
    /// Discard a register change.
    Ignore(usize),
    /// Mark control enabled by a previous user.
    Busy,
    /// Channels a previous user left connected to one trigger output.
    Stale(u8, u16),
}

/// One CTI. Connect the outgoing matrix mask to another CTI's `matrix`
/// input to simulate cross-component propagation.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    /// Shared management register implementation.
    pub block: Management,
    enabled: bool,
    levels: u32,
    gate: u32,
    incoming: u32,
    inputs: u32,
    pending: u32,
    pulses: u32,
    pulse_channels: u32,
    in_map: [u32; 128],
    out_map: [u32; 128],
    ignore: Option<usize>,
}
impl Model {
    /// Reset state with all channels allowed to propagate.
    pub const fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(4096),
            cfg,
            block: Management::new(cfg.management),
            enabled: false,
            levels: 0,
            gate: 0xffff,
            incoming: 0,
            inputs: 0,
            pending: 0,
            pulses: 0,
            pulse_channels: 0,
            in_map: [0; 128],
            out_map: [0; 128],
            ignore: None,
        }
    }
    /// Construction parameters.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Change hardware state.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::PowerLoss => *self = Self::new(self.cfg),
            Fault::Management(e) => self.block.inject(e),
            Fault::Busy => self.enabled = true,
            Fault::Stale(t, channels) => self.out_map[usize::from(t)] = u32::from(channels),
            Fault::Ignore(off) => self.ignore = Some(off),
        }
    }
    /// Remove the component.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Global trigger enable.
    pub const fn enabled(&self) -> bool {
        self.enabled
    }
    /// Set external input levels.
    pub fn triggers(&mut self, mask: u32) {
        self.inputs = mask;
        self.refresh();
    }
    /// Set incoming matrix channels.
    pub fn matrix(&mut self, mask: u16) {
        self.incoming = u32::from(mask);
        self.refresh();
    }
    /// Capture and clear software-generated local output pulses.
    pub fn take_pulses(&mut self) -> u32 {
        core::mem::take(&mut self.pulses)
    }
    /// Capture and clear pulses transmitted over the matrix.
    pub fn take_matrix_pulses(&mut self) -> u16 {
        core::mem::take(&mut self.pulse_channels) as u16
    }
    /// Latched interrupt output bits.
    pub const fn pending(&self) -> u32 {
        self.pending
    }
    /// Channels connected to one trigger output, whatever its number.
    pub fn output(&self, trigger: u8) -> u16 {
        self.out_map[usize::from(trigger)] as u16
    }
    const fn bank(&self) -> Bank {
        if self.cfg.extended {
            EXTENDED_BANK
        } else {
            STANDARD_BANK
        }
    }
    // Trigger number of a route register, true for an output.
    fn route(&self, o: usize) -> Option<(bool, usize)> {
        let count = if self.cfg.extended { 128 } else { 32 };
        [(false, self.bank().input), (true, self.bank().output)]
            .into_iter()
            .find(|(_, r)| (r.offset..r.offset + 4 * count).contains(&o))
            .map(|(out, r)| (out, (o - r.offset) / 4))
    }
    fn local(&self) -> u32 {
        if !self.enabled {
            return 0;
        }
        let mut levels = self.levels;
        let mut input = self.inputs;
        while input != 0 {
            levels |= self.in_map[input.trailing_zeros() as usize];
            input &= input - 1;
        }
        levels
    }
    fn outputs(&self, channels: u32) -> u32 {
        if !self.enabled {
            return 0;
        }
        let mut levels = 0;
        for (i, m) in self.out_map[..32].iter().enumerate() {
            if channels & m != 0 {
                levels |= 1 << i;
            }
        }
        levels
    }
    fn current(&self) -> u32 {
        self.outputs(self.local() | self.incoming)
    }
    fn refresh(&mut self) {
        self.pending |= self.current() & self.cfg.latched;
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if let Some(v) = self.block.read(o) {
            return v;
        }
        let bank = self.bank();
        if o == bank.control.offset {
            u32::from(self.enabled)
        } else if o == bank.gate.offset {
            self.gate
        } else if o == bank.set.offset {
            self.levels
        } else if o == bank.triggers_in.offset {
            self.inputs
        } else if o == bank.triggers_out.offset {
            self.current() | self.pending
        } else if o == bank.channels_in.offset {
            self.incoming
        } else if o == bank.channels_out.offset {
            self.local() & self.gate
        } else {
            match self.route(o) {
                Some((false, t)) => self.in_map[t],
                Some((true, t)) => self.out_map[t],
                None => 0,
            }
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.block.write(o, v) {
            return;
        }
        if self.ignore == Some(o) {
            self.ignore = None;
            return;
        }
        let bank = self.bank();
        if o == bank.control.offset {
            self.enabled = v & 1 != 0;
        } else if o == bank.gate.offset {
            self.gate = v;
        } else if o == bank.acknowledge.offset {
            self.pending &= !v;
        } else if o == bank.set.offset {
            self.levels |= v;
        } else if o == bank.clear.offset {
            self.levels &= !v;
        } else if o == bank.pulse.offset && self.enabled {
            let output = self.outputs(v);
            self.pulses |= output;
            self.pending |= output & self.cfg.latched;
            self.pulse_channels |= v & self.gate;
        } else if let Some((out, t)) = self.route(o) {
            if out {
                self.out_map[t] = v;
            } else {
                self.in_map[t] = v;
            }
        }
        self.refresh();
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && (self.pending != 0)
    }
}
