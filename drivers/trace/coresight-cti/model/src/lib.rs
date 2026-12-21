//! Cross-trigger component with programmable matrix gates and IRQ latches.
#![forbid(unsafe_code)]
use coresight_cti::regs::{
    CTIAPPCLEAR, CTIAPPPULSE, CTIAPPSET, CTICHINSTATUS, CTICHOUTSTATUS, CTICONTROL, CTIGATE,
    CTIINEN, CTIINTACK, CTIOUTEN, CTITRIGINSTATUS, CTITRIGOUTSTATUS,
};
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
    in_map: [u32; 32],
    out_map: [u32; 32],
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
            in_map: [0; 32],
            out_map: [0; 32],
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
        for (i, m) in self.out_map.iter().enumerate() {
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
        if o == CTICONTROL.offset {
            u32::from(self.enabled)
        } else if o == CTIGATE.offset {
            self.gate
        } else if o == CTIAPPSET.offset {
            self.levels
        } else if o == CTITRIGINSTATUS.offset {
            self.inputs
        } else if o == CTITRIGOUTSTATUS.offset {
            self.current() | self.pending
        } else if o == CTICHINSTATUS.offset {
            self.incoming
        } else if o == CTICHOUTSTATUS.offset {
            self.local() & self.gate
        } else if (CTIINEN.offset..CTIINEN.offset + 128).contains(&o) {
            self.in_map[(o - CTIINEN.offset) / 4]
        } else if (CTIOUTEN.offset..CTIOUTEN.offset + 128).contains(&o) {
            self.out_map[(o - CTIOUTEN.offset) / 4]
        } else {
            0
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
        if o == CTICONTROL.offset {
            self.enabled = v & 1 != 0;
        } else if o == CTIGATE.offset {
            self.gate = v;
        } else if o == CTIINTACK.offset {
            self.pending &= !v;
        } else if o == CTIAPPSET.offset {
            self.levels |= v;
        } else if o == CTIAPPCLEAR.offset {
            self.levels &= !v;
        } else if o == CTIAPPPULSE.offset && self.enabled {
            let output = self.outputs(v);
            self.pulses |= output;
            self.pending |= output & self.cfg.latched;
            self.pulse_channels |= v & self.gate;
        } else if (CTIINEN.offset..CTIINEN.offset + 128).contains(&o) {
            self.in_map[(o - CTIINEN.offset) / 4] = v;
        } else if (CTIOUTEN.offset..CTIOUTEN.offset + 128).contains(&o) {
            self.out_map[(o - CTIOUTEN.offset) / 4] = v;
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
