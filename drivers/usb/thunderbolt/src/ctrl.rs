//! The NHI: configuration, the host-interface lifecycle, ring programming
//! and interrupts (Linux `nhi.c`, `pci.c`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::for_pci`] | `nhi_ids[]`, `nhi_pci_check_quirks()` |
//! | [`Controller::new`] | `nhi_probe()` up to the first write (`REG_CAPS`) |
//! | [`Controller::init_pci`] | `icl_nhi_resume()`: `icl_nhi_force_power()`, `icl_nhi_set_ltr()` |
//! | [`Controller::reset`] | `nhi_reset()`, then `nhi_disable_interrupts()` |
//! | [`Controller::start_ring`] / [`stop_ring`](Controller::stop_ring) | `tb_ring_start()` / `tb_ring_stop()` with `ring_interrupt_active()` |
//! | [`Controller::mask_ring`] | `__ring_interrupt_mask()`, `tb_ring_poll_complete()` |
//! | [`Controller::mailbox`] / [`mailbox_mode`](Controller::mailbox_mode) | `nhi_mailbox_cmd()` / `nhi_mailbox_mode()` |
//! | [`Controller::shutdown`] / [`fini_pci`](Controller::fini_pci) | `nhi_shutdown()` / `icl_nhi_shutdown()` |
//! | [`IrqHandle::take_irq`] | `nhi_interrupt_work()` (MSI), `ring_clear_msix()` (MSI-X) |

use core::time::Duration;

use hw::pci::ConfigMmio;
use hw::time::{ms, us};
use hw::{Barrier, Bound, Diag, DmaBuffer, Fence, Mmio, PciConfig, PciKey, Reg, Sleep};
use hw::{lifecycle, log, wait};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::quirks::{self, Board, Ops, Quirks};
use crate::regs::{
    Caps, DmaMisc, InmailCmd, MAX_HOPS, OutmailCmd, REG_CAPS, REG_CAPS_VERSION_2, REG_DMA_MISC,
    REG_INMAIL_CMD, REG_INMAIL_DATA, REG_INT_THROTTLING_RATE, REG_INT_VEC_ALLOC_BASE,
    REG_OUTMAIL_CMD, REG_RESET, REG_RING_INT_CLEAR, REG_RING_INTERRUPT_BASE,
    REG_RING_INTERRUPT_MASK_CLEAR_BASE, REG_RING_NOTIFY_BASE, REG_RX_OPTIONS_BASE,
    REG_RX_OPTIONS_MASK, REG_RX_RING_BASE, REG_RX_RING_BASE_HI, REG_RX_RING_IDX, REG_RX_RING_SIZE,
    REG_TX_OPTIONS_BASE, REG_TX_OPTIONS_TS, REG_TX_RING_BASE, REG_TX_RING_BASE_HI, REG_TX_RING_IDX,
    REG_TX_RING_SIZE, Reset, RingFlags, RxRingIdx, RxRingSize, TxRingIdx, vsec,
};
use crate::ring::{Dir, Ring, interrupt_index, interrupt_regs, ivr_slot, notify_regs, throttle};
use crate::wire::ctl::FRAME_SIZE;
use crate::wire::usb4::Allowed;

/// Every bounded wait and fixed delay, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// The pause after writing `REG_RESET.HRR` before polling it
    /// (`nhi_reset()`: `msleep(100)`).
    pub host_reset_settle: Duration,
    /// `REG_RESET.HRR` to clear (`nhi_reset()`: 500 ms, `usleep_range(10, 20)`).
    pub host_reset: Bound,
    /// A firmware mailbox command (`NHI_MAILBOX_TIMEOUT`, 500 ms,
    /// `usleep_range(10, 20)`).
    pub mailbox: Bound,
    /// `VS_CAP_9.FW_READY` after forcing power (`icl_nhi_force_power()`:
    /// 350 tries, `usleep_range(3000, 3100)`).
    pub fw_ready: Bound,
    /// A control-channel answer (`TB_TIMEOUT`, 100 ms per attempt). The
    /// poll is not Linux's (its RX ring interrupts); a caller with
    /// interrupts wakes the sleeping future early.
    pub ctl: Bound,
    /// The pause before retrying a timed-out request (`usleep_range(10, 100)`).
    pub ctl_retry: Duration,
    /// How often, while waiting for an answer, `REG_CAPS` is read to notice
    /// a vanished NHI before the full timeout. Not Linux's (it only learns
    /// from timeouts); one MMIO read per interval.
    pub fatal_check: Duration,
    /// A router status bit (`tb_switch_wait_for_bit()`: 500 ms,
    /// `usleep_range(50, 100)`).
    pub router_bit: Bound,
    /// A router operation (`usb4_native_switch_op()`: 500 ms).
    pub router_op: Bound,
    /// A lane adapter's link (`tb_wait_for_port()`: 10 tries 100 ms apart).
    pub port_up: Bound,
    /// The downstream-port-reset pulse (`usb4_port_reset()`: `fsleep(10000)`).
    pub port_reset: Duration,
    /// A path-table entry to drain (`TB_PORT_PENDING_TIMEOUT`, 500 ms,
    /// `usleep_range(10, 20)`).
    pub hop_drain: Bound,
    /// `ADP_USB3_CS_1.HCA` (`usb4_usb3_port_cm_request()`: 1500 ms,
    /// `USB4_PORT_DELAY` 50 µs).
    pub usb3_ack: Bound,
    /// PCIe LTSSM to reach Detect (`tb_pci_port_ltssm_state_detect()`:
    /// 500 ms, `fsleep(50)`).
    pub ltssm: Bound,
    /// A link to reach a width after lane bonding
    /// (`tb_port_wait_for_link_width(.., 100)`, `usleep_range(1000, 2000)`).
    pub link_width: Bound,
    /// A new router's TMU to take the posted time
    /// (`tb_switch_tmu_post_time()`: 100 tries, `usleep_range(5, 10)`).
    pub post_time: Bound,
    /// The DP OUT CM handshake (`tb_dp_cm_handshake(.., 3000)`,
    /// `usleep_range(100, 150)`).
    pub dp_handshake: Bound,
    /// A DP IN to clear `ADP_DP_CS_8.DR` after an allocation
    /// (`usb4_dp_port_wait_and_clear_cm_ack(.., 500)`, `usleep_range(50, 100)`).
    pub dp_cm_ack: Bound,
    /// How long a new DP tunnel waits for the graphics driver to read the
    /// DPRX capabilities before it is torn down (`dprx_timeout`,
    /// `TB_DPRX_TIMEOUT`, 12 s). Measured across [`Domain::process`]
    /// calls, not waited inside one.
    ///
    /// [`Domain::process`]: crate::Domain::process
    pub dprx: Duration,
    /// How soon to call [`Domain::process`] again while a DP tunnel waits
    /// for its DPRX read (`TB_DPRX_POLL_DELAY`, 50 ms).
    ///
    /// [`Domain::process`]: crate::Domain::process
    pub dprx_poll: Duration,
    /// A Titan Ridge PCIe bridge write through the plug events capability
    /// (`tb_switch_wait_for_bit(.., 100)`).
    pub pcie_bridge: Bound,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        host_reset_settle: ms(100),
        host_reset: Bound::new(ms(500), us(20)),
        mailbox: Bound::new(ms(500), us(20)),
        fw_ready: Bound::new(ms(1050), ms(3)),
        ctl: Bound::new(ms(100), us(50)),
        ctl_retry: us(100),
        fatal_check: ms(10),
        router_bit: Bound::new(ms(500), us(100)),
        router_op: Bound::new(ms(500), us(100)),
        port_up: Bound::new(ms(1000), ms(100)),
        port_reset: ms(10),
        hop_drain: Bound::new(ms(500), us(20)),
        usb3_ack: Bound::new(ms(1500), us(50)),
        ltssm: Bound::new(ms(500), us(50)),
        link_width: Bound::new(ms(100), ms(2)),
        post_time: Bound::new(ms(1), us(10)),
        dp_handshake: Bound::new(ms(3000), us(150)),
        dp_cm_ack: Bound::new(ms(500), us(100)),
        dprx: ms(12_000),
        dprx_poll: ms(50),
        pcie_bridge: Bound::new(ms(100), us(100)),
    };
}

/// Linux's retry counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Attempts at a configuration read or write that times out
    /// (`TB_CTL_RETRIES`); each carries its attempt number as the packet
    /// sequence number.
    pub ctl: u8,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self { ctl: 4 };
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The `nhi_ids[]` row.
    pub board: Board,
    /// Host interface quirks.
    pub quirks: Quirks,
    /// Reset the host router at start (the `host_reset` module parameter,
    /// default true). Without it the CM scans for what boot firmware
    /// left connected instead of resetting it.
    pub host_reset: bool,
    /// Which tunnels the platform allows (`tb_acpi_may_tunnel_*()`).
    pub allowed: Allowed,
    /// The domain's index (`tb->index`): the CM ID written to DP IN
    /// adapters in bandwidth allocation mode. 0 for the first domain.
    pub domain_index: u8,
    /// The wait bounds.
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
}

impl Config {
    /// Linux's configuration for a PCI function: its `nhi_ids[]` row,
    /// `nhi_pci_check_quirks()`, everything allowed, [`Timeouts::LINUX`].
    /// `None` if Linux would not bind the function.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        Some(Self {
            board: quirks::board_for(key)?,
            quirks: quirks::quirks_for(key.id),
            host_reset: true,
            allowed: Allowed::ALL,
            domain_index: 0,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        })
    }
}

/// Where the host interface is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed: `REG_CAPS` read, nothing written.
    New,
    /// Reset (if the router supports it) with every ring interrupt masked
    /// and cleared.
    Reset,
    /// At least one ring running.
    Running,
    /// Shut down: interrupts off (`nhi_shutdown()`).
    Stopped,
    /// The NHI vanished.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Reset => Reset,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// What the driver learnt from the hardware (never configuration).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// Hops (rings per direction) the NHI has (`REG_CAPS`).
    pub hop_count: u16,
    /// `REG_CAPS_VERSION`.
    pub version: u8,
    /// Whether [`Controller::reset`] reset the host router (version 2
    /// and later, with [`Config::host_reset`]).
    pub host_reset: bool,
}

/// How a ring is started (the `flags`, `e2e_tx_hop`, masks and
/// throttling of `tb_ring_alloc_*()`/`tb_ring_throttling()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RingOptions {
    /// `RING_FLAG_FRAME`: frame mode (4096-byte frames, hardware CRC);
    /// otherwise raw mode with 256-byte frames (the control channel).
    pub frame: bool,
    /// `RING_FLAG_E2E`: end-to-end flow control; for an RX ring, the TX
    /// HopID its credits go to.
    pub e2e: Option<u16>,
    /// The MSI-X vector the ring's interrupt is routed to, or `None` for
    /// MSI/polling (Linux `ring->irq <= 0`).
    pub vector: Option<u8>,
    /// Interrupt throttling interval in ns (MSI-X only).
    pub interval_ns: u32,
    /// RX SOF mask (`sof_mask`; the control channel uses `0xffff`).
    pub sof_mask: u16,
    /// RX EOF mask (`eof_mask`).
    pub eof_mask: u16,
}

impl RingOptions {
    /// The control channel's rings (`tb_ctl_alloc()`: raw mode, all
    /// SOF/EOF bits accepted).
    pub const CTL: Self = Self {
        frame: false,
        e2e: None,
        vector: None,
        interval_ns: 0,
        sof_mask: 0xffff,
        eof_mask: 0xffff,
    };
}

/// Firmware operation mode (`enum nhi_fw_mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwMode {
    /// `NHI_FW_SAFE_MODE`.
    Safe,
    /// `NHI_FW_AUTH_MODE`.
    Auth,
    /// `NHI_FW_EP_MODE`.
    Endpoint,
    /// `NHI_FW_CM_MODE`.
    ConnectionManager,
    /// Another value.
    Other(u8),
}

/// `enum nhi_mailbox_cmd`.
pub mod mailbox_cmd {
    /// `NHI_MAILBOX_SAVE_DEVS`.
    pub const SAVE_DEVS: u8 = 0x05;
    /// `NHI_MAILBOX_DISCONNECT_PCIE_PATHS`.
    pub const DISCONNECT_PCIE_PATHS: u8 = 0x06;
    /// `NHI_MAILBOX_DRV_UNLOADS`.
    pub const DRV_UNLOADS: u8 = 0x07;
    /// `NHI_MAILBOX_DISCONNECT_PA`.
    pub const DISCONNECT_PA: u8 = 0x10;
    /// `NHI_MAILBOX_DISCONNECT_PB`.
    pub const DISCONNECT_PB: u8 = 0x11;
    /// `NHI_MAILBOX_ALLOW_ALL_DEVS`.
    pub const ALLOW_ALL_DEVS: u8 = 0x23;
}

/// Words of interrupt-enable shadow: enough for the largest `REG_CAPS`
/// hop count (1023 hops, `RING_INTERRUPT_REG_COUNT`).
const MASK_WORDS: usize = 64;

/// The NHI: register handle, configuration, the interrupt-enable shadow
/// (`nhi->interrupt_mask`), and which hops have rings.
#[derive(Debug)]
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    detected: Detected,
    mask: [u32; MASK_WORDS],
    tx_used: u64,
    rx_used: u64,
    state: State,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `REG_CAPS` for the hop count and version (Linux
    /// `nhi_probe()`). Writes nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let caps: Caps = regs.read(REG_CAPS);
        if caps.is_all_ones() {
            return Err(Error::Gone);
        }
        let hop_count = caps.get(Caps::HOP_COUNT) as u16;
        if hop_count == 0 {
            return Err(Invalid::Hop(0).into());
        }
        Ok(Self {
            regs,
            cfg,
            detected: Detected {
                hop_count,
                version: caps.get(Caps::VERSION) as u8,
                host_reset: false,
            },
            mask: [0; MASK_WORDS],
            tx_used: 0,
            rx_used: 0,
            state: State::New,
        })
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// What was read from the hardware.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The register handle.
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// A second register handle, for a ring or the control channel.
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// Hops usable for rings here (`min(hop_count, MAX_HOPS)`).
    #[must_use]
    pub fn usable_hops(&self) -> u16 {
        self.detected.hop_count.min(MAX_HOPS as u16)
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        if matches!(e, Error::Gone) {
            lifecycle::enter(hal, &mut self.state, State::Failed);
        }
        e
    }

    /// What Linux does to configuration space at probe and resume for the
    /// [`Ops::Icl`] controllers (`icl_nhi_resume()`): force power on with
    /// the DMA delay Linux programs, wait for `VS_CAP_9.FW_READY`, then
    /// copy the maximum LTR into both LTR fields. Nothing for other
    /// boards.
    pub async fn init_pci<H, C>(&mut self, hal: &H, cfg: &C) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        C: PciConfig,
    {
        if self.cfg.board.ops != Ops::Icl {
            return Ok(());
        }
        // linux: icl_nhi_force_power(nhi, true)
        let v = cfg.read32(vsec::VS_CAP_22);
        if v == !0 {
            return Err(self.fail(hal, Error::Gone));
        }
        let v = (v & !vsec::VS_CAP_22_DMA_DELAY_MASK)
            | vsec::VS_CAP_22_DMA_DELAY
            | vsec::VS_CAP_22_FORCE_POWER;
        cfg.write32(vsec::VS_CAP_22, v);
        let view = ConfigMmio::new(cfg);
        let fw_ready: Reg<u32> = Reg::new(vsec::VS_CAP_9 as usize);
        let r = wait::bit(
            hal,
            Wait::FwReady,
            &view,
            fw_ready,
            hw::Field::bit(31),
            true,
            self.cfg.timeouts.fw_ready,
        )
        .await;
        if let Err(w) = r {
            return Err(self.fail(hal, w.into()));
        }
        // linux: icl_nhi_set_ltr()
        let max_ltr = cfg.read32(vsec::VS_CAP_16) & 0xffff;
        cfg.write32(vsec::VS_CAP_15, max_ltr << 16 | max_ltr);
        Ok(())
    }

    /// The configuration-space half of `icl_nhi_shutdown()`: drop the
    /// forced power. Nothing for other boards.
    pub fn fini_pci<C: PciConfig>(&self, cfg: &C) {
        if self.cfg.board.ops != Ops::Icl {
            return;
        }
        let v = cfg.read32(vsec::VS_CAP_22);
        if v != !0 {
            cfg.write32(vsec::VS_CAP_22, v & !vsec::VS_CAP_22_FORCE_POWER);
        }
    }

    /// Reset the host router if it is version 2 or later and
    /// [`Config::host_reset`] allows (`nhi_reset()`), then mask and clear
    /// every ring interrupt "in case someone left them on"
    /// (`nhi_disable_interrupts()`). A reset that does not finish is a
    /// warning, as in Linux; a vanished NHI is `Gone`.
    pub async fn reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let caps: Caps = self.regs.read(REG_CAPS);
        if caps.is_all_ones() {
            return Err(self.fail(hal, Error::Gone));
        }
        self.detected.host_reset = false;
        if caps.get(Caps::VERSION) >= REG_CAPS_VERSION_2 && self.cfg.host_reset {
            self.regs.write(REG_RESET, Reset(0).with(Reset::HRR, 1));
            // linux: msleep(100)
            hal.sleep(self.cfg.timeouts.host_reset_settle).await;
            let r = wait::bit(
                hal,
                Wait::HostReset,
                &self.regs,
                REG_RESET,
                Reset::HRR,
                false,
                self.cfg.timeouts.host_reset,
            )
            .await;
            match r {
                Ok(_) => {
                    log!(hal, Warn, "host router reset successful");
                    self.detected.host_reset = true;
                }
                Err(hw::Waited::Gone { .. }) => return Err(self.fail(hal, Error::Gone)),
                // linux: dev_warn(.., "timeout resetting host router")
                Err(w) => hw::ignore(hal, Wait::HostReset, Err::<(), Error>(w.into())),
            }
        }
        self.disable_interrupts();
        self.tx_used = 0;
        self.rx_used = 0;
        lifecycle::enter(hal, &mut self.state, State::Reset);
        Ok(())
    }

    /// `nhi_mask_interrupt()`: clear `mask` in shadow word `reg`; with
    /// `AUTO_CLEAR_INT` write the shadow, else write the bits to the
    /// mask-clear register.
    fn mask_bits(&mut self, mask: u32, reg: usize) {
        self.mask[reg] &= !mask;
        if self.cfg.quirks.contains(Quirks::AUTO_CLEAR_INT) {
            self.regs
                .write(REG_RING_INTERRUPT_BASE.at(reg, 4), self.mask[reg]);
        } else {
            self.regs
                .write(REG_RING_INTERRUPT_MASK_CLEAR_BASE.at(reg, 4), mask);
        }
    }

    /// `nhi_unmask_interrupt()`.
    fn unmask_bits(&mut self, mask: u32, reg: usize) {
        self.mask[reg] |= mask;
        self.regs
            .write(REG_RING_INTERRUPT_BASE.at(reg, 4), self.mask[reg]);
    }

    /// `nhi_disable_interrupts()`: mask every ring interrupt, then clear
    /// every notify bit (by reading, with `AUTO_CLEAR_INT`; by writing
    /// ones otherwise).
    fn disable_interrupts(&mut self) {
        let hops = self.detected.hop_count;
        for i in 0..interrupt_regs(hops).min(MASK_WORDS) {
            self.mask_bits(!0, i);
        }
        for i in 0..notify_regs(hops) {
            if self.cfg.quirks.contains(Quirks::AUTO_CLEAR_INT) {
                let _ack: u32 = self.regs.read(REG_RING_NOTIFY_BASE.at(i, 4));
            } else {
                self.regs.write(REG_RING_INT_CLEAR.at(i, 4), !0);
            }
        }
    }

    /// Start `ring` (`tb_ring_start()`): zero its descriptors and fence
    /// them, program its base, size (and for RX the frame size and
    /// SOF/EOF masks), then its flags (`RING_FLAG_ENABLE`, `RAW` unless
    /// frame mode, end-to-end flow control), then its interrupt
    /// (`ring_interrupt_active()`): for an MSI-X vector the auto-clear
    /// policy, the vector allocation and the throttling rate, then the
    /// enable bit.
    pub fn start_ring<B, D>(
        &mut self,
        b: &B,
        ring: &mut Ring<M, D>,
        opts: RingOptions,
    ) -> Result<()>
    where
        B: Barrier + Diag + ?Sized,
        D: DmaBuffer,
    {
        if matches!(self.state, State::New | State::Stopped | State::Failed) {
            return Err(Invalid::State.into());
        }
        let hop = ring.hop();
        if hop >= self.usable_hops() {
            return Err(Invalid::Hop(hop).into());
        }
        let used = match ring.dir() {
            Dir::Tx => &mut self.tx_used,
            Dir::Rx => &mut self.rx_used,
        };
        if *used & (1 << hop) != 0 {
            return Err(Invalid::HopBusy(hop).into());
        }
        *used |= 1 << hop;

        ring.reset();
        // The zeroed descriptors are device memory: order them before the
        // ring registers, as writel() does.
        b.fence(Fence::DmaWrite);

        let h = hop as usize;
        let (frame_size, mut flags) = if opts.frame {
            // "Means 4096"
            (0, RingFlags(0).with(RingFlags::ENABLE, 1))
        } else {
            (
                FRAME_SIZE as u32,
                RingFlags(0)
                    .with(RingFlags::ENABLE, 1)
                    .with(RingFlags::RAW, 1),
            )
        };
        let base = ring.bus_addr().0;
        match ring.dir() {
            Dir::Tx => {
                self.regs.write(REG_TX_RING_BASE.at(h, 16), base as u32);
                self.regs
                    .write(REG_TX_RING_BASE_HI.at(h, 16), (base >> 32) as u32);
                self.regs.write(REG_TX_RING_SIZE.at(h, 16), ring.size());
                self.regs.write(REG_TX_OPTIONS_TS.at(h, 32), 0);
                self.regs.write(REG_TX_OPTIONS_BASE.at(h, 32), flags);
            }
            Dir::Rx => {
                self.regs.write(REG_RX_RING_BASE.at(h, 16), base as u32);
                self.regs
                    .write(REG_RX_RING_BASE_HI.at(h, 16), (base >> 32) as u32);
                self.regs.write(
                    REG_RX_RING_SIZE.at(h, 16),
                    RxRingSize(0)
                        .with(RxRingSize::SIZE, ring.size())
                        .with(RxRingSize::FRAME_SIZE, frame_size),
                );
                self.regs.write(
                    REG_RX_OPTIONS_MASK.at(h, 32),
                    u32::from(opts.sof_mask) << 16 | u32::from(opts.eof_mask),
                );
                self.regs.write(REG_RX_OPTIONS_BASE.at(h, 32), flags);
            }
        }

        // linux: "Now that the ring valid bit is set we can configure E2E
        // if enabled for the ring."
        if let Some(e2e) = opts.e2e {
            let mut tx_hop = e2e;
            if self.cfg.quirks.contains(Quirks::E2E) && ring.dir() == Dir::Rx {
                // nhi_alloc_hop(): "quirking E2E TX HopID" to the reserved one
                tx_hop = 1;
            }
            if ring.dir() == Dir::Rx {
                flags = flags.with(RingFlags::E2E_HOP, u32::from(tx_hop));
            }
            flags = flags.with(RingFlags::E2E_FLOW_CONTROL, 1);
            match ring.dir() {
                Dir::Tx => self.regs.write(REG_TX_OPTIONS_BASE.at(h, 32), flags),
                Dir::Rx => self.regs.write(REG_RX_OPTIONS_BASE.at(h, 32), flags),
            }
        }

        if ring.interrupts() {
            self.interrupt_active(ring.hop(), ring.dir(), opts, true)?;
        }
        if self.state != State::Running {
            lifecycle::enter(b, &mut self.state, State::Running);
        }
        Ok(())
    }

    /// `ring_interrupt_active()`.
    fn interrupt_active(
        &mut self,
        hop: u16,
        dir: Dir,
        opts: RingOptions,
        active: bool,
    ) -> Result<()> {
        let index = interrupt_index(hop, dir, self.detected.hop_count);
        let reg = (index / 32) as usize;
        let bit = 1u32 << (index % 32);
        if let Some(vector) = opts.vector {
            // "Intel routers support a bit that isn't part of the USB4
            // spec to ask the hardware to clear interrupt status bits
            // automatically ... Other routers explicitly disable
            // auto-clear."
            let misc: DmaMisc = self.regs.read(REG_DMA_MISC);
            if misc.is_all_ones() {
                return Err(Error::Gone);
            }
            let auto = if self.cfg.quirks.contains(Quirks::AUTO_CLEAR_INT) {
                DmaMisc::INT_AUTO_CLEAR
            } else {
                DmaMisc::DISABLE_AUTO_CLEAR
            };
            if !misc.is_set(auto) {
                self.regs.write(REG_DMA_MISC, misc.with(auto, 1));
            }
            let (ivr_reg, shift) = ivr_slot(index);
            let ivr_at = REG_INT_VEC_ALLOC_BASE.at(ivr_reg, 4);
            let mut ivr: u32 = self.regs.read(ivr_at);
            if ivr == !0 {
                return Err(Error::Gone);
            }
            ivr &= !(0xf << shift);
            if active {
                ivr |= u32::from(vector & 0xf) << shift;
            }
            self.regs.write(ivr_at, ivr);
            self.regs.write(
                REG_INT_THROTTLING_RATE.at(usize::from(vector & 0xf), 4),
                throttle(opts.interval_ns),
            );
        }
        if reg < MASK_WORDS {
            if active {
                self.unmask_bits(bit, reg);
            } else {
                self.mask_bits(bit, reg);
            }
        }
        Ok(())
    }

    /// Stop `ring` (`tb_ring_stop()`): its interrupt off, flags, base,
    /// index and size cleared, its indices back to zero. The caller then
    /// reaps nothing more: posted descriptors are abandoned (Linux cancels
    /// their frames).
    pub fn stop_ring<D: DmaBuffer>(
        &mut self,
        ring: &mut Ring<M, D>,
        opts: RingOptions,
    ) -> Result<()> {
        let hop = ring.hop();
        let used = match ring.dir() {
            Dir::Tx => &mut self.tx_used,
            Dir::Rx => &mut self.rx_used,
        };
        if hop as usize >= 64 || *used & (1 << hop) == 0 {
            return Err(Invalid::State.into());
        }
        *used &= !(1 << hop);
        if ring.interrupts() {
            self.interrupt_active(hop, ring.dir(), opts, false)?;
        }
        let h = hop as usize;
        match ring.dir() {
            Dir::Tx => {
                self.regs.write(REG_TX_OPTIONS_BASE.at(h, 32), RingFlags(0));
                self.regs.write(REG_TX_RING_BASE.at(h, 16), 0);
                self.regs.write(REG_TX_RING_BASE_HI.at(h, 16), 0);
                self.regs.write(REG_TX_RING_IDX.at(h, 16), TxRingIdx(0));
                self.regs.write(REG_TX_RING_SIZE.at(h, 16), 0);
            }
            Dir::Rx => {
                self.regs.write(REG_RX_OPTIONS_BASE.at(h, 32), RingFlags(0));
                self.regs.write(REG_RX_RING_BASE.at(h, 16), 0);
                self.regs.write(REG_RX_RING_BASE_HI.at(h, 16), 0);
                self.regs.write(REG_RX_RING_IDX.at(h, 16), RxRingIdx(0));
                self.regs.write(REG_RX_RING_SIZE.at(h, 16), RxRingSize(0));
            }
        }
        ring.rewind();
        Ok(())
    }

    /// Mask (`true`) or unmask a running ring's interrupt while its owner
    /// polls it (`__ring_interrupt_mask()`; unmasking is
    /// `tb_ring_poll_complete()`).
    pub fn mask_ring<D: DmaBuffer>(&mut self, ring: &Ring<M, D>, mask: bool) {
        let index = interrupt_index(ring.hop(), ring.dir(), self.detected.hop_count);
        let (reg, bit) = ((index / 32) as usize, 1u32 << (index % 32));
        if reg >= MASK_WORDS {
            return;
        }
        if mask {
            self.mask_bits(bit, reg);
        } else {
            self.unmask_bits(bit, reg);
        }
    }

    /// The interrupt-enable shadow word `reg` (`nhi->interrupt_mask`).
    #[must_use]
    pub fn interrupt_mask(&self, reg: usize) -> u32 {
        self.mask.get(reg).copied().unwrap_or(0)
    }

    /// The handle an interrupt context uses.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            hop_count: self.detected.hop_count,
            auto_clear: self.cfg.quirks.contains(Quirks::AUTO_CLEAR_INT),
        }
    }

    /// Send a firmware mailbox command (`nhi_mailbox_cmd()`): data, then
    /// the command with `OP_REQUEST`, then wait for the firmware to clear
    /// it; `REG_INMAIL_ERROR` is [`Fault::Mailbox`].
    pub async fn mailbox<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        cmd: u8,
        data: u32,
    ) -> Result<()> {
        self.regs.write(REG_INMAIL_DATA, data);
        let v: InmailCmd = self.regs.read(REG_INMAIL_CMD);
        if v.is_all_ones() {
            return Err(self.fail(hal, Error::Gone));
        }
        let v = v
            .without(InmailCmd::CMD)
            .without(InmailCmd::ERROR)
            .with(InmailCmd::OP_REQUEST, 1)
            .with(InmailCmd::CMD, u32::from(cmd));
        self.regs.write(REG_INMAIL_CMD, v);
        let r = wait::bit(
            hal,
            Wait::Mailbox { cmd },
            &self.regs,
            REG_INMAIL_CMD,
            InmailCmd::OP_REQUEST,
            false,
            self.cfg.timeouts.mailbox,
        )
        .await;
        let v = match r {
            Ok(v) => v,
            Err(w) => return Err(self.fail(hal, w.into())),
        };
        if v.is_set(InmailCmd::ERROR) {
            return Err(Fault::Mailbox { cmd }.into());
        }
        Ok(())
    }

    /// The firmware's operation mode (`nhi_mailbox_mode()`), or `Gone`.
    pub fn mailbox_mode(&self) -> Result<FwMode> {
        let v: OutmailCmd = self.regs.read(REG_OUTMAIL_CMD);
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(match v.get(OutmailCmd::OPMODE) {
            0 => FwMode::Safe,
            1 => FwMode::Auth,
            2 => FwMode::Endpoint,
            3 => FwMode::ConnectionManager,
            m => FwMode::Other(m as u8),
        })
    }

    /// Fail unless the software connection manager can run here (the
    /// firmware is not in connection-manager mode).
    pub fn require_software_cm(&self) -> Result<()> {
        match self.mailbox_mode()? {
            FwMode::ConnectionManager => Err(Unsupported::FirmwareCm.into()),
            _ => Ok(()),
        }
    }

    /// `nhi_shutdown()`: every ring interrupt masked and cleared. Rings
    /// should have been stopped first.
    pub fn shutdown<H: Diag + ?Sized>(&mut self, hal: &H) {
        if self.tx_used | self.rx_used != 0 {
            log!(
                hal,
                Warn,
                "rings still active at shutdown (tx {:#x}, rx {:#x})",
                self.tx_used,
                self.rx_used
            );
        }
        self.disable_interrupts();
        lifecycle::enter(hal, &mut self.state, State::Stopped);
    }

    /// Is the NHI still there (`REG_CAPS` not all ones)? One read.
    #[must_use]
    pub fn is_present(&self) -> bool {
        let caps: Caps = self.regs.read(REG_CAPS);
        !caps.is_all_ones()
    }
}

/// The interrupt context's handle: a register handle and what it needs to
/// decode the notify registers, fixed at attach.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    hop_count: u16,
    auto_clear: bool,
}

/// Which rings an interrupt was for (hops below 64).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// TX rings with completions, one bit per hop.
    pub tx: u64,
    /// RX rings with completions.
    pub rx: u64,
    /// RX rings that overflowed (Linux: "RX overflow for ring").
    pub overflow: u64,
    /// A notify register read all ones: the NHI is gone.
    pub gone: bool,
}

impl Irq {
    /// Did ring `hop`/`dir` interrupt?
    #[must_use]
    pub const fn has(&self, hop: u16, dir: Dir) -> bool {
        if hop >= 64 {
            return false;
        }
        match dir {
            Dir::Tx => self.tx & (1 << hop) != 0,
            Dir::Rx => self.rx & (1 << hop) != 0,
        }
    }
}

impl<M: Mmio> IrqHandle<M> {
    /// The single-vector (MSI) handler's read (`nhi_interrupt_work()`):
    /// every notify register, in order ("New interrupts are fired only
    /// after ALL registers have been read"), decoded into the rings that
    /// have work. The owners of those rings poll them.
    pub fn take_irq(&self) -> Irq {
        let mut irq = Irq::default();
        let hops = u32::from(self.hop_count);
        let mut value = 0u32;
        for bit in 0..3 * hops {
            if bit % 32 == 0 {
                value = self
                    .regs
                    .read(REG_RING_NOTIFY_BASE.at((bit / 32) as usize, 4));
                if value == !0 {
                    irq.gone = true;
                }
            }
            if value & (1 << (bit % 32)) == 0 {
                continue;
            }
            let (kind, hop) = (bit / hops, bit % hops);
            if hop >= 64 {
                continue;
            }
            match kind {
                0 => irq.tx |= 1 << hop,
                1 => irq.rx |= 1 << hop,
                _ => irq.overflow |= 1 << hop,
            }
        }
        irq
    }

    /// The per-ring MSI-X handler's acknowledgement (`ring_clear_msix()`):
    /// with auto-clear nothing; otherwise write the ring's bit to
    /// `REG_RING_INT_CLEAR` (RX bits at `4 * (hop_count / 32)`, Linux's
    /// layout).
    pub fn take_ring_irq(&self, hop: u16, dir: Dir) {
        if self.auto_clear {
            return;
        }
        let bit = 1u32 << (interrupt_index(hop, dir, self.hop_count) & 31);
        let reg = match dir {
            Dir::Tx => 0,
            Dir::Rx => usize::from(self.hop_count / 32),
        };
        self.regs.write(REG_RING_INT_CLEAR.at(reg, 4), bit);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;

    #[test]
    fn config_follows_the_table() {
        let c = Config::for_pci(PciKey::new(PciId::new(0x8086, 0x9a1b))).unwrap();
        assert_eq!(c.board.ops, Ops::Icl);
        assert!(c.quirks.contains(Quirks::AUTO_CLEAR_INT));
        assert!(c.host_reset);
        assert_eq!(c.retries.ctl, 4);
        assert_eq!(
            Config::for_pci(PciKey::new(PciId::new(0x1234, 0x5678))),
            None
        );
    }
}
