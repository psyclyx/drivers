//! Five simulated LPASS regions. The optional clock provider checks
//! resource ownership on each access and GFMUX switch. The model tracks
//! directional clock gates, microphone and interpolator state, LUT
//! writes, coefficient RAM and reset sequences.
#![forbid(unsafe_code)]
use bolero::{
    Bank, Channel, Decimator, Iir, Version, Windows,
    regs::{
        PATH, RX_BASE, RX_CLK_RST_CTRL_FS_CNT_CONTROL, RX_CLK_RST_CTRL_SWR_CONTROL,
        RX_RX0_RX_PATH_CTL, RX_RX0_RX_PATH_MIX_CTL, RX_RX0_RX_VOL_CTL, RX_RX0_RX_VOL_MIX_CTL,
        RX_SIDETONE_IIR0_IIR_COEF_B1_CTL, RX_SIDETONE_IIR0_IIR_COEF_B2_CTL,
        RX_TOP_HPHL_COMP_WR_LSB, RX_TOP_HPHL_COMP_WR_MSB, TX_CLK_RST_CTRL_SWR_CONTROL,
        TX0_TX_PATH_CTL, TX0_TX_VOL_CTL, VA_BASE, VA_CLK_RST_CTRL_SWR_CONTROL,
        VA_TOP_CSR_CORE_ID_0, VA_TOP_CSR_DMIC_CFG, VA_TX0_TX_PATH_CTL, VA_TX0_TX_VOL_CTL,
        WSA2_CLK_RST_CTRL_SWR_CONTROL,
    },
};
use hw::{Diag, Kind, Mmio, Reg, Sleep, Window};
use lpass_clock::{Clock, Mask, Provider};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
/// Virtual location of the independent GFMUX mapping.
pub const MUX_BASE: usize = 0x4000;
/// Virtual location of the second speaker macro.
pub const HAPTIC_BASE: usize = 0x5000;
/// The second speaker macro's mapping.
pub fn haptics<M: Mmio>(io: M) -> Window<M> {
    Window::new(io, HAPTIC_BASE)
}
/// Split a simulated register region into the four mappings.
pub fn windows<M: Mmio + Clone>(io: M) -> Windows<Window<M>> {
    Windows {
        tx: Window::new(io.clone(), 0),
        rx: Window::new(io.clone(), RX_BASE),
        va: Window::new(io.clone(), VA_BASE),
        rx_mux: Some(Window::new(io, MUX_BASE)),
    }
}
/// Simulated synthesis and power requirements.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// ID bytes, also used to emulate an unknown version.
    pub id: [u8; 2],
    /// Third ID byte, the revision.
    pub revision: u8,
    /// Required hardware votes. Empty permits an independent provider.
    pub required: Mask,
    /// Reject a source switch unless both inputs are live.
    pub check_mux: bool,
}
impl ModelConfig {
    const fn version(self) -> Version {
        match (self.id, self.revision >> 4) {
            ([2, _], 8) => Version::V2p8,
            ([2, _], _) => Version::V2p1,
            _ => Version::V2p0,
        }
    }
    /// Use a known chip with both hardware resources and strict mux checks.
    pub fn new(version: Version) -> Self {
        Self {
            id: match version {
                Version::V2p0 => [1, 15],
                Version::V2p1 => [2, 14],
                Version::V2p8 => [2, 15],
            },
            revision: match version {
                Version::V2p0 => 0,
                Version::V2p1 => 0x10,
                Version::V2p8 => 0x80,
            },
            required: Mask::MACRO | Mask::AUDIO,
            check_mux: true,
        }
    }
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self::new(Version::V2p1)
    }
}
/// Fault injection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Ignore receive source changes.
    Mux,
    /// Discard writes to one logical byte register.
    Drop(usize),
    /// AHB accesses read all ones.
    Offline,
}
/// Path state decoded directly from register contents.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Path {
    /// Master gate.
    pub enabled: bool,
    /// Local mute.
    pub mute: bool,
    /// Sample rate field.
    pub rate: u8,
    /// Volume, in signed device units.
    pub gain: i8,
}
/// Register file and physical state.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    fault: Option<Fault>,
    clocks: Mask,
    values: Vec<u8>,
    coefficients: [[u8; 128]; 2],
    /// Most recent complete compander data, left and right.
    pub curves: [Vec<u16>; 2],
    /// Number of reset assertions for TX, RX and VA SoundWire hosts.
    pub resets: [u32; 3],
    /// Number of reset assertions for the haptic SoundWire host.
    pub haptic_resets: u32,
    /// Number of all-ones responses due to missing hardware votes.
    pub unpowered: u32,
    /// Rejected mux changes with one input clock off.
    pub glitches: u32,
}
impl Model {
    /// Construct the model in reset.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut model = Self {
            cfg,
            presence: Presence::new(HAPTIC_BASE + 0x8c),
            fault: None,
            clocks: Mask::NONE,
            values: vec![0; HAPTIC_BASE / 4 + 0x23],
            coefficients: [[0; 128]; 2],
            curves: [Vec::new(), Vec::new()],
            resets: [0; 3],
            haptic_resets: 0,
            unpowered: 0,
            glitches: 0,
        };
        model.reset();
        model
    }
    /// Original model configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject or clear a fault.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Supply clock state from a separate provider.
    pub fn clocks(&mut self, active: Mask) {
        self.clocks = active;
    }
    /// Reset all programmable values without clearing failure history.
    pub fn reset(&mut self) {
        self.values.fill(0);
        self.coefficients = [[0; 128]; 2];
        self.curves.iter_mut().for_each(Vec::clear);
        for (i, &v) in self.cfg.id.iter().enumerate() {
            self.values[VA_TOP_CSR_CORE_ID_0.at(i, 4).offset / 4] = v;
        }
        self.values[VA_TOP_CSR_CORE_ID_0.at(2, 4).offset / 4] = self.cfg.revision;
        self.values[VA_TOP_CSR_DMIC_CFG.offset / 4] = 0x80;
        self.values[RX_CLK_RST_CTRL_FS_CNT_CONTROL.offset / 4] = 2;
        self.clocks = Mask::NONE;
    }
    /// Inspect a logical codec register.
    pub fn value(&self, r: Reg<u32>) -> u8 {
        self.values[r.offset / 4]
    }
    /// True when the receive core is selected.
    pub fn native(&self) -> bool {
        self.values[MUX_BASE / 4] & 1 != 0
    }
    fn path(&self, control: Reg<u32>, gain: Reg<u32>) -> Path {
        let ctl = self.value(control);
        Path {
            enabled: ctl & 0x20 != 0,
            mute: ctl & 0x10 != 0,
            rate: ctl & 15,
            gain: self.value(gain).cast_signed(),
        }
    }
    /// Capture path.
    pub fn capture(&self, path: Decimator) -> Path {
        let i = usize::from(path.index);
        let (c, v) = match path.bank {
            Bank::Tx => (TX0_TX_PATH_CTL, TX0_TX_VOL_CTL),
            Bank::Va => (VA_TX0_TX_PATH_CTL, VA_TX0_TX_VOL_CTL),
        };
        self.path(c.at(i, PATH), v.at(i, PATH))
    }
    /// Main or secondary receive path.
    pub fn playback(&self, channel: Channel, mix: bool) -> Path {
        let (i, path) = (channel as usize, self.cfg.version().interpolator());
        let (c, v) = if mix {
            (RX_RX0_RX_PATH_MIX_CTL, RX_RX0_RX_VOL_MIX_CTL)
        } else {
            (RX_RX0_RX_PATH_CTL, RX_RX0_RX_VOL_CTL)
        };
        self.path(c.at(i, path), v.at(i, path))
    }
    /// Raw sidetone RAM.
    pub fn coefficients(&self, id: Iir) -> &[u8; 128] {
        &self.coefficients[id as usize]
    }
    fn present(&mut self) -> bool {
        if !self.clocks.contains(self.cfg.required) {
            self.unpowered += 1;
            return false;
        }
        self.fault != Some(Fault::Offline)
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if !self.present() {
            return u32::MAX;
        }
        for i in 0..2 {
            if off == RX_SIDETONE_IIR0_IIR_COEF_B2_CTL.at(i, PATH).offset {
                let address = self.value(RX_SIDETONE_IIR0_IIR_COEF_B1_CTL.at(i, PATH)) & 0x7f;
                return u32::from(self.coefficients[i][usize::from(address)]);
            }
        }
        u32::from(self.values[off / 4])
    }
    fn write_dword(&mut self, _: &mut Ctx, off: usize, v: u32) {
        if !self.present() || self.fault == Some(Fault::Drop(off)) {
            return;
        }
        if off == MUX_BASE {
            if self.fault == Some(Fault::Mux) {
                return;
            }
            let other = match self.cfg.version() {
                Version::V2p8 => Mask::RX_TX,
                _ => Mask::TX,
            };
            if self.cfg.check_mux && !self.clocks.contains(other | Mask::RX) {
                self.glitches += 1;
                return;
            }
        }
        let host = HAPTIC_BASE + WSA2_CLK_RST_CTRL_SWR_CONTROL.offset;
        if off >= HAPTIC_BASE && !self.clocks.contains(Mask::WSA2_TX) {
            self.unpowered += 1;
            return;
        }
        if off == host && self.values[off / 4] & 2 == 0 && v & 2 != 0 {
            self.haptic_resets += 1;
        }
        for (i, r) in [
            TX_CLK_RST_CTRL_SWR_CONTROL,
            RX_CLK_RST_CTRL_SWR_CONTROL,
            VA_CLK_RST_CTRL_SWR_CONTROL,
        ]
        .iter()
        .enumerate()
        {
            if r.offset == off && self.value(*r) & 2 == 0 && v & 2 != 0 {
                self.resets[i] += 1;
            }
        }
        for i in 0..2 {
            if off == RX_SIDETONE_IIR0_IIR_COEF_B2_CTL.at(i, PATH).offset {
                let r = RX_SIDETONE_IIR0_IIR_COEF_B1_CTL.at(i, PATH);
                let address = self.value(r) & 127;
                self.coefficients[i][usize::from(address)] = v as u8;
                self.values[r.offset / 4] = (address + 1) & 127;
            }
            if off == RX_TOP_HPHL_COMP_WR_MSB.at(i, 0x14).offset {
                let lo = self.value(RX_TOP_HPHL_COMP_WR_LSB.at(i, 0x14));
                if self.curves[i].len() == 25 {
                    self.curves[i].clear();
                }
                self.curves[i].push(u16::from_le_bytes([lo, v as u8]));
            }
        }
        self.values[off / 4] = v as u8;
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
}
/// Connect the simulated LPASS provider to the register model.
pub struct Supply<'a, P = lpass_clock_model::Model> {
    sim: &'a Sim<Model>,
    /// Backing gate and hardware-vote provider.
    pub provider: P,
    active: Mask,
}
impl<'a> Supply<'a> {
    /// Bind a clock source with no active votes.
    pub fn new(sim: &'a Sim<Model>, cfg: lpass_clock_model::ModelConfig) -> Self {
        Self::with_provider(sim, lpass_clock_model::Model::new(cfg), Mask::NONE)
    }
    /// Simulate a complete remote subsystem reset.
    pub fn restart(&mut self) {
        self.provider.restart();
        self.active = Mask::NONE;
        self.sim.with_device(|d, _| d.reset());
    }
}
impl<'a, P> Supply<'a, P> {
    /// Bind an independent provider to an existing register model. On
    /// reborrow, pass the committed hardware mask from the same manager.
    pub fn with_provider(sim: &'a Sim<Model>, provider: P, active: Mask) -> Self {
        sim.with_device(|m, _| m.clocks(active));
        Self {
            sim,
            provider,
            active,
        }
    }
    /// Last accepted physical clock state.
    pub const fn active(&self) -> Mask {
        self.active
    }
}
impl<P: Provider> Provider for Supply<'_, P> {
    fn current<H: Diag + ?Sized>(&mut self, h: &H, physical: Mask) -> bool {
        self.active == physical && self.provider.current(h, physical)
    }
    async fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        clock: Clock,
        enable: bool,
    ) -> Result<(), Kind> {
        self.provider.gate(h, clock, enable).await?;
        self.active = if enable {
            self.active.with(clock.mask())
        } else {
            self.active.without(clock.mask())
        };
        self.sim.with_device(|m, _| m.clocks(self.active));
        Ok(())
    }
}
