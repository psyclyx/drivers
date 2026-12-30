//! Host Target Transport data path and version negotiation.
//!
//! The controller owns CE and HTC. [`Data`] owns HTT's independent RX
//! pool and TX IDs. The caller keeps TX mappings and drains completions
//! on any of the negotiated HTT downlinks.
pub mod completion;
pub mod radio;
pub mod receive;
pub mod rx;
pub mod stats;
pub mod tx;
pub mod wire;
pub use receive::{Attention, Format, Info, encryption};
pub use rx::{Dropped, Layout, Received, Reorder};
pub use tx::{Encapsulation, Options, Packet};
pub use wire::{Aggregation, Completion, Event, Version};

use crate::{
    Controller, Error, Fault, Profile, Result, Rx as Message, Service, State, Unsupported, Wait,
    ce::{Classifier, check},
    error::{MEMORY, STATE},
};
use hw::{Barrier, DmaBuffer, Hal, Mmio, lifecycle::enter};

/// Firmware data-path limits. Advertise the same MSDU count and
/// reordering policy in WMI INIT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Continuous descriptor bank length.
    pub tx: u16,
    /// Ring size and delivery format.
    pub rx: Layout,
    /// Aggregate limits.
    pub aggregation: Aggregation,
}
impl Config {
    /// linux: TARGET_TLV_NUM_MSDU_DESC and HTT_RX_RING_FILL_LEVEL_DUAL_MAC.
    pub const LINUX: Self = Self {
        tx: 1056,
        rx: Layout::LINUX,
        aggregation: Aggregation::LINUX,
    };
    /// Required bank storage in bytes.
    #[must_use]
    pub const fn tx_bytes(self) -> usize {
        self.tx as usize * wire::EXT_BYTES
    }
}

/// Mappings must be disjoint from each other, CE storage and all
/// other mappings retained by the target.
pub struct Buffers<D> {
    /// Bank of extended MSDU descriptors, eight-byte aligned.
    pub bank: D,
    /// Address ring and slots sized by [`Layout::bytes_for`], eight-byte aligned.
    pub pool: D,
    /// One coherent DWORD allocation index.
    pub index: D,
}
impl<D: DmaBuffer> Buffers<D> {
    /// Validate the mapped extents before touching device memory.
    pub fn validate(&self, cfg: Config) -> Result<()> {
        self.validate_for(cfg, Profile::Ath10k)
    }
    /// Validate all extents for a specific target profile.
    pub fn validate_for(&self, cfg: Config, profile: Profile) -> Result<()> {
        cfg.aggregation.command()?;
        if !cfg.rx.valid_for(profile) {
            return Err(crate::Invalid::Ring.into());
        }
        let a = check(&self.bank, cfg.tx_bytes(), 8)?.0;
        let b = check(&self.pool, cfg.rx.bytes_for(profile), 8)?.0;
        let c = check(&self.index, 4, 4)?.0;
        let a_end = a + cfg.tx_bytes() as u64;
        let b_end = b + cfg.rx.bytes_for(profile) as u64;
        if (a < b_end && b < a_end) || (c < a_end && a < c + 4) || (c < b_end && b < c + 4) {
            return Err(MEMORY);
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Initial,
    Version,
    Bank,
    Steering,
    Arm,
    Ring,
    Aggregation,
    Running,
}

/// A completed transmit, a borrowed receive or another HTT event.
pub enum Report<'a, D> {
    /// A previously submitted ID may now be unmapped.
    Sent(Completion),
    /// A received MSDU, valid for the callback duration.
    Received(Received<'a, D>),
    /// An A-MSDU that a receive check refused, already back in the ring.
    Dropped(Dropped),
    /// A control event such as peer map or block ACK.
    Notice(Event<'a>),
}

/// One data plane and its memory. The default number of static tag
/// groups is sufficient for the full Linux descriptor bank.
pub struct Data<D, const N: usize = { tx::GROUPS }> {
    config: Config,
    tx: tx::Tx<D, N>,
    rx: rx::Rx<D>,
    phase: Phase,
    session: Option<crate::ctrl::Session>,
    version: Option<Version>,
}
impl<D: DmaBuffer, const N: usize> Data<D, N> {
    /// Validate and take ownership of HTT resources. No I/O occurs.
    pub fn new(buffers: Buffers<D>, config: Config) -> Result<Self> {
        Self::with_profile(buffers, config, Profile::Ath10k)
    }
    /// Take ownership of a bank and receive pool for the selected transport.
    pub fn with_profile(buffers: Buffers<D>, config: Config, profile: Profile) -> Result<Self> {
        buffers.validate_for(config, profile)?;
        Ok(Self {
            config,
            tx: tx::Tx::new(buffers.bank, config.tx)?,
            rx: rx::Rx::with_profile(buffers.pool, buffers.index, config.rx, profile)?,
            phase: Phase::Initial,
            session: None,
            version: None,
        })
    }
    pub(crate) fn stale<M: Mmio>(&self, c: &Controller<M, D>) -> bool {
        self.profile() != c.profile() || self.session.is_some_and(|old| old != c.session())
    }
    pub(crate) fn mappings(&self) -> [hw::Segment; 3] {
        let (pool, index) = self.rx.addresses();
        [
            hw::Segment::new(self.tx.base(), self.config.tx_bytes() as u32),
            hw::Segment::new(pool, self.config.rx.bytes_for(self.profile()) as u32),
            hw::Segment::new(index, 4),
        ]
    }
    /// The firmware ABI that determines the receive buffer layout.
    pub const fn profile(&self) -> Profile {
        self.rx.profile()
    }
    /// Data-path parameters.
    pub const fn config(&self) -> Config {
        self.config
    }
    /// Target-confirmed protocol revision.
    pub const fn version(&self) -> Option<Version> {
        self.version
    }
    /// TX descriptors retained by the target.
    pub const fn pending(&self) -> u16 {
        self.tx.pending()
    }
    /// True once hardware and firmware both own TX and RX resources.
    pub const fn active(&self) -> bool {
        matches!(self.phase, Phase::Running) && !self.rx.confused()
    }
    /// Contiguous posted RX pool following the pointer ring. WDI2
    /// requires the same addresses in WLAN and IPA. Maintain these
    /// mappings until both engines stop, including across suspend.
    pub fn receive_slots(&self) -> hw::Segment {
        let rx = self.config.rx;
        hw::Segment::new(
            self.rx.addresses().0.offset(u64::from(rx.entries) * 8),
            u32::from(rx.fill) * self.profile().slot_bytes() as u32,
        )
    }
    /// Current receive allocation index.
    pub const fn tail(&self) -> u16 {
        self.rx.tail()
    }

    /// Submit an MSDU and return its ID. Retain all mappings until the
    /// corresponding [`Report::Sent`] or [`Self::after_reset`].
    #[inline]
    pub fn transmit<M: Mmio>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Barrier + ?Sized),
        p: Packet<'_>,
    ) -> Result<u16> {
        self.send(c, h, p, None)
    }

    /// Submit with the Adrastea CE classifier enabled for Ethernet.
    /// Supply the decoded first header of the same DMA packet, retained
    /// before mapping. Group and VLAN traffic bypass classification while
    /// retaining the proper CE type. Use [`Self::transmit`] for ordinary
    /// firmware classification or the upstream profile.
    ///
    /// linux: htt_tx_desc_init and __qdf_nbuf_tx_info_get.
    #[inline]
    pub fn transmit_ethernet<M: Mmio>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Barrier + ?Sized),
        p: Packet<'_>,
        header: eth::frame::Header,
    ) -> Result<u16> {
        if !matches!(self.profile(), Profile::Adrastea { .. }) || p.mode != Encapsulation::Ethernet
        {
            return Err(crate::error::FRAME);
        }
        let class = Classifier {
            dot3: header.ethertype < 0x0600,
            enabled: header.ethertype != eth::frame::ETH_P_8021Q
                && !header.dst.is_multicast()
                && !p.options.contains(Options::NO_CLASSIFY),
        };
        self.send(c, h, p, Some(class))
    }

    #[inline]
    fn send<M: Mmio>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Barrier + ?Sized),
        p: Packet<'_>,
        class: Option<Classifier>,
    ) -> Result<u16> {
        if !self.active() || c.state() != State::Running {
            return Err(STATE);
        }
        c.check_data(self)?;
        if p.fragments.len() > wire::FRAGMENTS {
            return Err(crate::error::FRAME);
        }
        for &fragment in p.fragments {
            c.check_payload(fragment)?;
        }
        self.tx
            .submit_for(h, self.profile(), class, p, |header, segment| {
                c.send_packet(h, header, segment, class)
            })
    }

    /// Consume an HTT payload from the host poller. A single received
    /// message can deliver many independent completions or MSDUs.
    /// Propagate device faults to subsystem recovery.
    #[inline]
    pub fn process(
        &mut self,
        h: &(impl Barrier + ?Sized),
        bytes: &[u8],
        mut deliver: impl FnMut(Report<'_, D>),
    ) -> Result<usize> {
        if !self.active() {
            return Err(STATE);
        }
        match Event::parse(bytes)? {
            Event::Tx(batch) => self.tx.complete(h, batch, |v| deliver(Report::Sent(v))),
            Event::Ordered(ind) => self.rx.ordered(h, ind, |v| {
                deliver(match v {
                    Ok(v) => Report::Received(v),
                    Err(v) => Report::Dropped(v),
                });
            }),
            Event::Sequential(ind) => self.rx.sequential(h, ind, |v| deliver(Report::Received(v))),
            event => {
                deliver(Report::Notice(event));
                Ok(1)
            }
        }
    }
    /// After remote isolation, report pending TX mappings to the host
    /// and reset RX ownership. Pair with [`Controller::after_reset`].
    pub fn after_reset(&mut self, cancelled: impl FnMut(u16)) {
        self.tx.after_reset(cancelled);
        self.rx.after_reset();
        self.phase = Phase::Initial;
        self.session = None;
        self.version = None;
    }
    /// Return all data-plane allocations.
    pub fn into_buffers(self) -> Buffers<D> {
        let (pool, index) = self.rx.into_buffers();
        Buffers {
            pool,
            index,
            bank: self.tx.into_buffer(),
        }
    }
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Initialize the data plane after WMI ready. A cancelled wait
    /// resumes from the last published version or setup command.
    /// linux: ath10k_htt_setup.
    pub async fn start_htt<const N: usize>(
        &mut self,
        h: &(impl Hal + ?Sized),
        data: &mut Data<D, N>,
        scratch: &mut [u8],
        mut deliver: impl FnMut(Message<'_>) -> Result<()>,
    ) -> Result<Version> {
        if !matches!(self.state, State::Configured | State::Starting)
            || data.phase == Phase::Running
            || data.stale(self)
        {
            return Err(STATE);
        }
        if scratch.len() < crate::target::FRAME {
            return Err(crate::Invalid::Space.into());
        }
        self.reserve(data.config(), None, Some(data.mappings()))?;
        data.session = Some(self.session());
        if self.state != State::Starting {
            enter(h, &mut self.state, State::Starting);
        }
        let result = self.htt_setup(h, data, scratch, &mut deliver).await;
        match result {
            Ok(_) => enter(h, &mut self.state, State::Running),
            Err(_) => enter(h, &mut self.state, State::Failed),
        }
        result
    }
    async fn htt_setup<const N: usize>(
        &mut self,
        h: &(impl Hal + ?Sized),
        data: &mut Data<D, N>,
        scratch: &mut [u8],
        deliver: &mut impl FnMut(Message<'_>) -> Result<()>,
    ) -> Result<Version> {
        loop {
            match data.phase {
                Phase::Initial => {
                    self.send_wait(h, Service::Htt, &wire::VERSION_REQ, scratch, &mut *deliver)
                        .await?;
                    data.phase = Phase::Version;
                }
                Phase::Version => {
                    let version = self
                        .wait_for(
                            h,
                            scratch,
                            Wait::Version,
                            self.cfg.timeouts.version,
                            |event| {
                                if let Message::Htt(b) = event
                                    && b.first() == Some(&0)
                                {
                                    let Event::Version(v) = Event::parse(b)? else {
                                        return Err(Error::Device(Fault::Htt(0)));
                                    };
                                    return Ok(Some(v));
                                }
                                deliver(event)?;
                                Ok(None)
                            },
                        )
                        .await?;
                    if !version.supported_for(self.profile()) {
                        return Err(Unsupported::Version.into());
                    }
                    data.version = Some(version);
                    data.tx.prepare();
                    data.phase = Phase::Bank;
                }
                Phase::Bank => {
                    let command = data.tx.command()?;
                    let bank = &command[..self.profile().bank_bytes()];
                    self.send_wait(h, Service::Htt, bank, scratch, &mut *deliver)
                        .await?;
                    data.phase = Phase::Steering;
                }
                Phase::Steering => {
                    if let Some(command) = self.profile().rfs()? {
                        self.send_wait(h, Service::Htt, &command, scratch, &mut *deliver)
                            .await?;
                    }
                    data.phase = Phase::Arm;
                }
                Phase::Arm => {
                    data.rx.arm(h)?;
                    data.phase = Phase::Ring;
                }
                Phase::Ring => {
                    self.send_wait(h, Service::Htt, &data.rx.command()?, scratch, &mut *deliver)
                        .await?;
                    data.phase = Phase::Aggregation;
                }
                Phase::Aggregation => {
                    self.send_wait(
                        h,
                        Service::Htt,
                        &data.config.aggregation.command()?,
                        scratch,
                        &mut *deliver,
                    )
                    .await?;
                    data.phase = Phase::Running;
                }
                Phase::Running => return data.version.ok_or(STATE),
            }
        }
    }
}
