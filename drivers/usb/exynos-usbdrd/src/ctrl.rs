//! Resource sequencing and joint USB / DP lifecycle.
use crate::{
    Display, Error, EusbTune, Fault, Invalid, Orientation, Reference, Result, Revision, UsbTune,
    Wait, Wake,
};
use core::time::Duration;
use hw::{
    Bound, Hal, Instant, Mmio, Reg,
    bits::Register,
    lifecycle::{Votes, enter},
    mmio::Access,
    time::{ms, us},
};

/// Independent mappings, all beginning at the corresponding block base.
#[derive(Debug, Clone, Copy)]
pub struct Windows<M> {
    /// USB block control and remote wake assistance.
    pub blk: M,
    /// eUSB2 transceiver configuration.
    pub eusb: M,
    /// eUSB2 PHY debug registers.
    pub debug: M,
    /// Synopsys USB and DisplayPort controls.
    pub combo: M,
    /// Type-C crossbar adapter.
    pub tca: M,
    /// DWC3 global mapping, including the link LCSR bank.
    pub link: M,
}

/// Requests to the external resource owner. Enable removes isolation or
/// enables the named consumer. A successful release drops just this vote.
/// The provider handles shared power domains and optional gates. Return
/// true when the change is complete and false if it failed without effect.
/// After cancellation reconcile an unfinished request before the next
/// call. An interrupted enable or disable is followed by a disable, even
/// if the original request had no effect. Handle this idempotently.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resource {
    /// Activate or disable the eUSB2 repeater. Include its power-on delay.
    Repeater,
    /// UTMI PMU, including optional oscillator buffer and PLL bits.
    Utmi,
    /// Functional and reference clocks.
    Clocks,
    /// Optional PHY user clock mux after UTMI initialization.
    ClockMux,
    /// Combo PMU isolation.
    Pipe,
}

/// How a silicon revision acknowledges writes to the SRAM window.
/// linux: `phy-exynos-snps-usbdp.c` update_fw_to_sram.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ack {
    /// Wait for each write acknowledgement, as on v8.0.0.
    Required,
    /// SRAM writes do not raise ACK, as on v8.0.1.
    Posted,
}
/// One external patch word for the parallel control register port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Word {
    /// CR address, in register units.
    pub address: u16,
    /// Payload word.
    pub data: u16,
}
/// Boot source for the shared USB/DP controller.
#[derive(Debug, Clone, Copy)]
pub enum Boot<'a> {
    /// Bypass external loading.
    Rom,
    /// Load a revision-appropriate program supplied and authenticated by
    /// the caller before starting the internal state machines.
    Ram {
        /// Ordered program.
        patch: &'a [Word],
        /// Revision-specific write acknowledgement.
        ack: Ack,
    },
}
/// TCPC multiplexer request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Mux {
    /// Lanes disconnected.
    None = 0,
    /// SuperSpeed only.
    Usb = 1,
    /// Four DisplayPort lanes.
    Dp = 2,
    /// SuperSpeed plus two DisplayPort lanes.
    UsbDp = 3,
}

/// Fixed delays and bounded waits.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Each side of the forced Q-channel activity toggle.
    pub qact: Duration,
    /// Link reset pulse.
    pub reset: Duration,
    /// Time from IDDQ release to eUSB PHY reset release.
    pub iddq: Duration,
    /// Additional eUSB REXT calibration.
    pub rext: Duration,
    /// Time to UTMI clock availability.
    pub utmi: Duration,
    /// eUSB ESE1 transmission or shutdown settling time.
    pub ese1: Duration,
    /// SRAM control setup.
    pub sram_setup: Duration,
    /// Combo reset hold time after orientation selection.
    pub combo_reset: Duration,
    /// Parallel port clock half-period.
    pub edge: Duration,
    /// ACK low and ACK high handshakes.
    pub cr: Bound,
    /// SRAM readiness before and after the external load.
    pub sram: Bound,
    /// Receiver calibration ready.
    pub rx: Bound,
    /// USB mode request.
    pub crossbar: Bound,
    /// Guard interval preceding a DP mode request.
    pub display_guard: Duration,
    /// DP mode request.
    pub display: Bound,
    /// DP TX update handshakes.
    pub tx: Bound,
    /// HS wake retention handoffs.
    pub retention: Bound,
    /// Final HS wake completion.
    pub wake: Bound,
    /// Minimum retention setup time after unmasking.
    pub arm: Duration,
}
impl Timeouts {
    /// linux: `exynos-usb-blkcon.c`, `phy-exynos-eusb.c`,
    /// `phy-exynos-snps-usbdp.c` and `cal_9865/dp_reg.c`. CR port
    /// idle and SRAM load completion are additionally bounded here.
    pub const LINUX: Self = Self {
        qact: us(500),
        reset: us(10),
        iddq: us(10),
        rext: us(10),
        utmi: us(1028),
        ese1: us(2500),
        sram_setup: us(10),
        combo_reset: us(20),
        edge: us(1),
        cr: Bound::new(us(20), Duration::ZERO),
        sram: Bound::new(ms(210), us(1)),
        rx: Bound::new(ms(100), ms(1)),
        crossbar: Bound::new(ms(1), us(1)),
        display_guard: ms(1),
        display: Bound::new(ms(2500), ms(1)),
        tx: Bound::new(ms(2), us(10)),
        retention: Bound::new(ms(300), us(30)),
        wake: Bound::new(ms(30), us(30)),
        arm: us(100),
    };
    fn valid(self) -> bool {
        (self.cr.is_paced() || !self.edge.is_zero())
            && (self.sram.is_paced() || !self.edge.is_zero())
            && [
                self.rx,
                self.crossbar,
                self.display,
                self.tx,
                self.retention,
                self.wake,
            ]
            .into_iter()
            .all(Bound::is_paced)
    }
}

/// Physical clock, analogue tuning and firmware choices for one instance.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// eUSB implementation.
    pub revision: Revision,
    /// External reference frequency.
    pub reference: Reference,
    /// Combo PHY boot source.
    pub boot: Boot<'a>,
    /// Ordered eUSB settings.
    pub eusb: &'a [EusbTune],
    /// Ordered USB 3 settings.
    pub usb: &'a [UsbTune],
    /// Timing configuration.
    pub timeouts: Timeouts,
}
impl<'a> Config<'a> {
    /// Use Linux timings with no external calibration overrides.
    #[must_use]
    pub const fn new(revision: Revision, reference: Reference, boot: Boot<'a>) -> Self {
        Self {
            revision,
            reference,
            boot,
            eusb: &[],
            usb: &[],
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Power and ownership state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No registers accessed.
    Attached,
    /// Power and reset sequence in progress.
    Reset,
    /// USB, DP or retention settings are being changed.
    Configuring,
    /// At least the eUSB2 transceiver is active.
    Running,
    /// Remote wake assistance armed.
    Suspended,
    /// Resource votes released.
    Stopped,
    /// Stop before attempting another configuration.
    Failed,
}
hw::staged! {State{
    Attached=>Attached,Reset=>Reset,Configuring=>Configured,
    Running=>Running,Suspended=>Stopped,Stopped=>Stopped,Failed=>Failed,
}}

/// Exclusive owner of both transceivers and all crossbar operations.
pub struct Controller<'a, M> {
    pub(crate) m: Windows<M>,
    pub(crate) cfg: Config<'a>,
    pub(crate) state: State,
    votes: Votes,
    pub(crate) port: Orientation,
    utmi_live: bool,
    pub(crate) link_reset: Option<Instant>,
    pub(crate) eusb_ready: Option<Instant>,
    pub(crate) wake_cycle: u64,
    pub(crate) pipe: bool,
    pub(crate) mux: Mux,
    pub(crate) display: Option<Display>,
    pub(crate) display_active: bool,
    pub(crate) saved_cr: [u16; 10],
    pub(crate) saved_interrupts: Option<crate::regs::tca::Interrupt>,
    pub(crate) wake: Wake,
    pub(crate) firmware: Option<u16>,
}

#[inline]
pub(crate) fn read<T: Access + Register<Raw = u32>>(m: &impl Mmio, r: Reg<T>) -> Result<T> {
    let v = m.read(r);
    if v.is_all_ones() {
        Err(Error::Gone)
    } else {
        Ok(v)
    }
}
#[inline]
pub(crate) fn change<T: Access + Register<Raw = u32>>(
    m: &impl Mmio,
    r: Reg<T>,
    f: impl FnOnce(T) -> T,
) -> Result<()> {
    m.write(r, f(read(m, r)?));
    Ok(())
}
// Flush a posted write and compare only the stable fields we own.
pub(crate) fn latch<T: Access + Register<Raw = u32>>(
    m: &impl Mmio,
    r: Reg<T>,
    mask: u32,
    f: impl FnOnce(T) -> T,
) -> Result<()> {
    let v = f(read(m, r)?);
    m.write(r, v);
    verify(m, r, mask, v.raw())
}
pub(crate) fn verify<T: Access + Register<Raw = u32>>(
    m: &impl Mmio,
    r: Reg<T>,
    mask: u32,
    wanted: u32,
) -> Result<()> {
    let got = read(m, r)?.raw();
    if (got ^ wanted) & mask != 0 {
        return Err(Fault::Readback {
            offset: r.offset,
            wanted,
            got,
        }
        .into());
    }
    Ok(())
}

impl<'a, M: Mmio> Controller<'a, M> {
    /// Check the complete configuration before touching hardware.
    pub fn new(m: Windows<M>, cfg: Config<'a>) -> Result<Self> {
        if !cfg.timeouts.valid() {
            return Err(Invalid::Poll.into());
        }
        if matches!(cfg.boot, Boot::Ram { patch: [], .. }) {
            return Err(Invalid::Patch.into());
        }
        if cfg.eusb.iter().any(|e| {
            e.apply(crate::regs::eusb::Tx(0), crate::regs::eusb::Rx(0))
                .is_none()
        }) || cfg.usb.iter().any(|s| !s.valid())
        {
            return Err(Invalid::Tune.into());
        }
        Ok(Self {
            m,
            cfg,
            state: State::Attached,
            votes: Votes::new(),
            port: Orientation::Cc1,
            utmi_live: false,
            link_reset: None,
            eusb_ready: None,
            wake_cycle: 0,
            pipe: false,
            mux: Mux::None,
            display: None,
            display_active: false,
            saved_cr: [0; 10],
            saved_interrupts: None,
            wake: Wake::NONE,
            firmware: None,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last completed crossbar request.
    pub const fn mux(&self) -> Mux {
        self.mux
    }
    /// Firmware identifier sampled after combo PHY boot.
    pub const fn firmware_id(&self) -> Option<u16> {
        self.firmware
    }
    /// Return all mappings after shutdown.
    pub fn into_inner(self) -> Windows<M> {
        self.m
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    pub(crate) fn finish(&mut self, h: &(impl hw::Diag + ?Sized), r: Result<()>) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    async fn vote(
        &mut self,
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        r: Resource,
        enable: bool,
    ) -> Result<()> {
        if !self
            .votes
            .set(r as u8, enable, async || set(r, enable).await)
            .await
        {
            return Err(Fault::Resource {
                resource: r,
                enable,
            }
            .into());
        }
        Ok(())
    }
    // linux: phy-exynos-usbdrd-eusb.c exynos_usbdrd_utmi_init.
    async fn start_inner(
        &mut self,
        h: &(impl Hal + ?Sized),
        pipe: bool,
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        for r in [Resource::Repeater, Resource::Utmi, Resource::Clocks] {
            self.vote(set, r, true).await?;
        }
        self.utmi_live = true;
        self.init_link(h).await?;
        self.init_eusb(h).await?;
        self.vote(set, Resource::ClockMux, true).await?;
        enter(h, &mut self.state, State::Configuring);
        if pipe {
            self.pipe_on(h, set).await?;
        } else {
            self.detach()?;
        }
        Ok(())
    }
    /// Bring up eUSB2 and optionally boot the combo PHY in USB mode.
    /// Pass the active CC pin even for a deferred PIPE start.
    pub async fn start(
        &mut self,
        h: &(impl Hal + ?Sized),
        port: Orientation,
        pipe: bool,
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) || !self.votes.is_clear() {
            return Err(Invalid::State.into());
        }
        self.port = port;
        enter(h, &mut self.state, State::Reset);
        if let Err(e) = self.start_inner(h, pipe, set).await {
            if e != Error::Gone {
                let cleanup = self.shutdown(h, set).await;
                // linux: exynos_usbdrd_utmi_exit. Preserve the first bring-up error.
                hw::ignore(h, Wait::Release, cleanup);
            }
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn pipe_on(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        self.vote(set, Resource::Pipe, true).await?;
        self.pipe = true;
        self.attach()?;
        self.boot(h).await
    }
    /// Bring up SuperSpeed after a USB2-only interval. Also needed before
    /// a first DP mode request.
    pub async fn enable_pipe(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        self.running()?;
        if self.pipe {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.pipe_on(h, set).await;
        self.finish(h, r)
    }
    /// Detach a quiescent SuperSpeed path while keeping eUSB2 active.
    /// End DP use before dropping this shared resource.
    pub async fn disable_pipe(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        self.running()?;
        if !self.pipe || self.display.is_some() {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = async {
            self.detach()?;
            self.combo_off()?;
            // Once reset is complete no further PIPE MMIO is needed.
            // The isolation callback can take effect before it returns.
            self.forget_pipe();
            self.vote(set, Resource::Pipe, false).await?;
            Ok(())
        }
        .await;
        self.finish(h, r)
    }
    fn forget_pipe(&mut self) {
        self.pipe = false;
        self.mux = Mux::None;
        self.display = None;
        self.display_active = false;
        self.saved_interrupts = None;
        self.firmware = None;
    }
    // linux: exynos_usbdrd_utmi_exit. Keep clocks until both PHYs have
    // reached reset. A failed resource release can be retried by stop.
    async fn shutdown(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        self.finish_link_reset(h).await?;
        self.vote(set, Resource::ClockMux, false).await?;
        if self.utmi_live {
            self.cancel_assist()?;
            self.terminate(h).await?;
            self.utmi_live = false;
        }
        if self.pipe {
            self.combo_off()?;
            self.disable_link_pipe()?;
            self.forget_pipe();
        }
        for r in [
            Resource::Clocks,
            Resource::Utmi,
            Resource::Pipe,
            Resource::Repeater,
        ] {
            self.vote(set, r, false).await?;
        }
        Ok(())
    }
    /// Stop both quiescent PHYs. Outstanding resource votes remain
    /// tracked on failure. Use the original clock to finish an interrupted
    /// reset or UTMI startup interval. A removed device can be released with
    /// [`Self::release_removed`] once the caller guarantees isolation.
    pub async fn stop(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        let r = self.shutdown(h, set).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        r
    }
    /// Release outstanding external votes without MMIO after permanent
    /// removal or reset of the whole power domain. The caller guarantees
    /// both PHYs are isolated and all interrupts are drained.
    pub async fn release_removed(
        &mut self,
        h: &(impl hw::Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        self.utmi_live = false;
        self.link_reset = None;
        self.eusb_ready = None;
        self.forget_pipe();
        self.wake = Wake::NONE;
        enter(h, &mut self.state, State::Failed);
        for r in [
            Resource::ClockMux,
            Resource::Clocks,
            Resource::Utmi,
            Resource::Pipe,
            Resource::Repeater,
        ] {
            self.vote(set, r, false).await?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
