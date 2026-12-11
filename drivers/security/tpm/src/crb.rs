//! The Command Response Buffer interface (`tpm_crb.c`; TCG PTP §6.5).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`CrbLayout::identify`] | `crb_map_io`: request locality 0, `cmdReady` ("PTT HW bug w/a"), read the command/response buffer addresses and sizes, the overlapping-buffer rule, `goIdle`, relinquish |
//! | [`Crb::new`] | `crb_acpi_probe`'s `priv` fields (nothing touched) |
//! | [`Crb::request_locality`], [`relinquish_locality`](Crb::relinquish_locality) | `__crb_request_locality` / `__crb_relinquish_locality` |
//! | [`Crb::cmd_ready`], [`go_idle`](Crb::go_idle) | `__crb_cmd_ready` / `__crb_go_idle` (no-ops for start methods without idle) |
//! | [`Crb::send`] | `crb_send`: cancel cleared, `memcpy_toio`, `wmb()`, `CRB_START_INVOKE` |
//! | [`Crb::recv`] | `crb_recv` |
//! | [`Crb::status`], [`cancel`](Crb::cancel) | `crb_status`, `crb_cancel`, `crb_req_canceled` |
//!
//! The ACPI side (the `TPM2` table's `start_method`, `control_address`,
//! the `_DSM` start, SMC/FF-A/Pluton doorbells) is the caller's: it is
//! passed in as [`StartMethod`] and [`CrbLayout`]; the start methods that
//! need firmware to run the command are reported as `Unsupported`.

use hw::{Barrier, Diag, Fence, Mmio, Sleep, log, wait};

use crate::ctrl::{Config, Interface, Kind};
use crate::error::{BadResponse, Error, Invalid, Io, Result, Unsupported, Wait};
use crate::regs::crb::{self, LocState};
use crate::wire::header::HEADER_SIZE;

/// The `TPM2` ACPI table's `start_method` (`ACPI_TPM2_*` in
/// `include/acpi/actbl3.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StartMethod {
    /// `ACPI_TPM2_START_METHOD` (2): the `_DSM` start, no CRB start register.
    AcpiStart,
    /// `ACPI_TPM2_MEMORY_MAPPED` (6): a FIFO device; `tpm_crb` declines it.
    MemoryMapped,
    /// `ACPI_TPM2_COMMAND_BUFFER` (7): plain CRB with `CTRL_START`.
    CommandBuffer,
    /// `ACPI_TPM2_COMMAND_BUFFER_WITH_START_METHOD` (8): CRB registers, `_DSM` start.
    CommandBufferWithAcpiStart,
    /// `ACPI_TPM2_COMMAND_BUFFER_WITH_ARM_SMC` (11).
    ArmSmc,
    /// `ACPI_TPM2_COMMAND_BUFFER_WITH_PLUTON` (13).
    Pluton,
    /// `ACPI_TPM2_CRB_WITH_ARM_FFA` (15).
    ArmFfa,
}

impl StartMethod {
    /// From the table value; `None` for `NOT_ALLOWED` and reserved values.
    #[must_use]
    pub const fn from_acpi(v: u32) -> Option<Self> {
        Some(match v {
            2 => Self::AcpiStart,
            6 => Self::MemoryMapped,
            7 => Self::CommandBuffer,
            8 => Self::CommandBufferWithAcpiStart,
            11 => Self::ArmSmc,
            13 => Self::Pluton,
            15 => Self::ArmFfa,
            _ => return None,
        })
    }
    /// The table value.
    #[must_use]
    pub const fn acpi(self) -> u32 {
        match self {
            Self::AcpiStart => 2,
            Self::MemoryMapped => 6,
            Self::CommandBuffer => 7,
            Self::CommandBufferWithAcpiStart => 8,
            Self::ArmSmc => 11,
            Self::Pluton => 13,
            Self::ArmFfa => 15,
        }
    }
    /// `tpm_crb_has_idle`: does the device do the `cmdReady`/`goIdle`
    /// handshake?
    #[must_use]
    pub const fn has_idle(self) -> bool {
        !matches!(
            self,
            Self::AcpiStart | Self::CommandBufferWithAcpiStart | Self::ArmSmc
        )
    }
    /// `crb_map_io`: does the region start with a `crb_regs_head`
    /// (locality registers)?
    #[must_use]
    pub const fn has_head(self) -> bool {
        matches!(
            self,
            Self::CommandBuffer | Self::ArmFfa | Self::MemoryMapped
        )
    }
    /// `crb_send`: is the command started by `CTRL_START.invoke` alone,
    /// with no firmware call?
    #[must_use]
    pub const fn starts_with_register(self) -> bool {
        matches!(self, Self::CommandBuffer | Self::MemoryMapped)
    }
}

/// What the ACPI `TPM2` table and the resource it names say about the
/// CRB region: the physical address and length of the mapping behind the
/// `Mmio`, and the table's `control_address` (`crb_map_io`'s `buf->control_address`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CrbRegion {
    /// Physical address the register region is mapped at.
    pub pa: u64,
    /// Length of the mapping in bytes.
    pub len: usize,
    /// The table's `control_address`.
    pub control_pa: u64,
}

impl CrbRegion {
    /// A region whose control area is at the canonical `CRB_TAIL` offset.
    #[must_use]
    pub const fn canonical(pa: u64, len: usize) -> Self {
        Self {
            pa,
            len,
            control_pa: pa + crb::TAIL as u64,
        }
    }
}

/// Where things are in the CRB region, as byte offsets from its start.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CrbLayout {
    /// `crb_regs_head` offset (`Some(0)` on the canonical layout; `None`
    /// when the control area is not preceded by one: "Bad ACPI memory
    /// layout").
    pub head: Option<usize>,
    /// `crb_regs_tail` offset: the table's `control_address` relative to
    /// the region.
    pub control: usize,
    /// Command buffer offset.
    pub cmd: usize,
    /// `TPM_CRB_CTRL_CMD_SIZE`.
    pub cmd_size: u32,
    /// Response buffer offset (equal to `cmd` when they overlap).
    pub rsp: usize,
    /// `TPM_CRB_CTRL_RSP_SIZE`.
    pub rsp_size: u32,
}

impl CrbLayout {
    /// The canonical layout: head at 0, control area at `0x40`, both
    /// buffers at `0x80` of `size` bytes, overlapping (what QEMU's
    /// `tpm-crb` and most firmware present).
    #[must_use]
    pub const fn canonical(size: u32) -> Self {
        Self {
            head: Some(0),
            control: crb::TAIL,
            cmd: crb::TAIL + crb::TAIL_LEN + 0x10,
            cmd_size: size,
            rsp: crb::TAIL + crb::TAIL_LEN + 0x10,
            rsp_size: size,
        }
    }

    /// `crb_map_io`: discover the layout from the registers. `region`
    /// says where `regs` is mapped and what the `TPM2` table's
    /// `control_address` is; the buffer addresses the device reports must
    /// fall inside the region (the multi-resource case is the caller's to
    /// map). Touches the device the way Linux does: locality 0 is
    /// requested, `cmdReady` asserted to wake the registers, then `goIdle`
    /// and relinquish.
    pub async fn identify<H: Sleep + Barrier + Diag, M: Mmio>(
        hal: &H,
        cfg: &Config,
        regs: &M,
        region: CrbRegion,
        start: StartMethod,
    ) -> Result<Self> {
        let CrbRegion {
            pa: region_pa,
            len: region_len,
            control_pa,
        } = region;
        let control = control_pa
            .checked_sub(region_pa)
            .filter(|c| *c as usize + crb::TAIL_LEN <= region_len)
            .ok_or(Invalid::OutsideRegion { pa: control_pa })? as usize;
        let head = if start.has_head() {
            if control == crb::TAIL {
                Some(0)
            } else {
                log!(hal, Warn, "Bad ACPI memory layout");
                None
            }
        } else {
            None
        };
        let mut layout = Self {
            head,
            control,
            cmd: 0,
            cmd_size: 0,
            rsp: 0,
            rsp_size: 0,
        };
        let mut crb = Crb::new(regs, layout, start, false);
        crb.request_locality(hal, cfg, 0).await?;
        // "PTT HW bug w/a: wake up the device to access possibly not
        // retained registers."
        let r: Result<()> = async {
            crb.cmd_ready(hal, cfg).await?;
            let pa_high: u32 = crb.tail().read(crb::CTRL_CMD_PA_HIGH);
            let pa_low: u32 = crb.tail().read(crb::CTRL_CMD_PA_LOW);
            let cmd_pa = (u64::from(pa_high) << 32) | u64::from(pa_low);
            let cmd_size: u32 = crb.tail().read(crb::CTRL_CMD_SIZE);
            let rsp_pa: u64 = crb.tail().read(crb::CTRL_RSP_PA);
            let rsp_size: u32 = crb.tail().read(crb::CTRL_RSP_SIZE);
            log!(
                hal,
                Debug,
                "cmd_hi = {pa_high:X} cmd_low = {pa_low:X} cmd_size {cmd_size:X}"
            );
            let within = |pa: u64, size: u32| -> Result<(usize, u32)> {
                let off = pa
                    .checked_sub(region_pa)
                    .ok_or(Invalid::OutsideRegion { pa })?;
                if off as usize >= region_len {
                    return Err(Invalid::OutsideRegion { pa }.into());
                }
                // crb_fixup_cmd_size: trust the region over a size that
                // overruns it.
                let room = (region_len - off as usize) as u32;
                let size = if size > room {
                    log!(
                        hal,
                        Error,
                        "ACPI region does not cover the entire command/response buffer"
                    );
                    room
                } else {
                    size
                };
                Ok((off as usize, size))
            };
            let (cmd, cmd_size) = within(cmd_pa, cmd_size)?;
            let (rsp, rsp_size) = within(rsp_pa, rsp_size)?;
            if cmd_pa == rsp_pa && cmd_size != rsp_size {
                log!(
                    hal,
                    Error,
                    "overlapping command and response buffer sizes are not identical"
                );
                return Err(Invalid::BufferTooSmall {
                    need: cmd_size as usize,
                    have: rsp_size as usize,
                }
                .into());
            }
            layout.cmd = cmd;
            layout.cmd_size = cmd_size;
            layout.rsp = rsp;
            layout.rsp_size = rsp_size;
            Ok(())
        }
        .await;
        // linux: crb_map_io() ignores __crb_go_idle()'s result.
        hw::ignore(hal, Wait::CrbGoIdle, crb.go_idle(hal, cfg).await);
        crb.relinquish_locality(hal, cfg, 0).await?;
        // An address or size of all ones from a departed device is not an
        // ACPI layout error (no wait above sees it without a head).
        r.map_err(|e| if crb.is_gone() { Error::Gone } else { e })?;
        Ok(layout)
    }
}

/// The CRB interface over one register region.
pub struct Crb<M: Mmio> {
    regs: M,
    layout: CrbLayout,
    start: StartMethod,
    /// `!strcmp(priv->hid, "MSFT0101")`: the PTT quirk, "report only ACPI
    /// start but in practice seems to require both".
    hid_msft0101: bool,
}

impl<M: Mmio> Crb<M> {
    /// Attach; touches nothing. `hid_msft0101` is whether the ACPI device
    /// is `MSFT0101` (Linux then also writes `CTRL_START` on ACPI-start
    /// devices).
    #[must_use]
    pub const fn new(regs: M, layout: CrbLayout, start: StartMethod, hid_msft0101: bool) -> Self {
        Self {
            regs,
            layout,
            start,
            hid_msft0101,
        }
    }
    /// The register region.
    #[inline]
    #[must_use]
    pub const fn regs(&self) -> &M {
        &self.regs
    }
    /// The layout.
    #[inline]
    #[must_use]
    pub const fn layout(&self) -> &CrbLayout {
        &self.layout
    }
    /// The start method.
    #[inline]
    #[must_use]
    pub const fn start_method(&self) -> StartMethod {
        self.start
    }
    /// The control area (`crb_regs_tail`).
    #[inline]
    fn tail(&self) -> hw::Window<&M> {
        self.regs.window(self.layout.control)
    }
    /// The locality registers (`crb_regs_head`), if present.
    #[inline]
    fn head(&self) -> Option<hw::Window<&M>> {
        self.layout.head.map(|h| self.regs.window(h))
    }

    // -- sync data path -----------------------------------------------------

    /// `memcpy_toio(priv->cmd, buf, len)`: dword stores where aligned,
    /// bytes for the tail.
    #[inline]
    pub fn copy_to_cmd(&self, bytes: &[u8]) {
        copy_to(&self.regs, self.layout.cmd, bytes);
    }
    /// `memcpy_fromio(buf, priv->rsp, len)`.
    #[inline]
    pub fn copy_from_rsp(&self, dst: &mut [u8]) {
        copy_from(&self.regs, self.layout.rsp, dst);
    }
    /// `crb_status`: `CRB_DRV_STS_COMPLETE` once `CTRL_START.invoke` has
    /// cleared.
    #[inline]
    #[must_use]
    pub fn status(&self) -> u8 {
        let start: u32 = self.tail().read(crb::CTRL_START);
        if start & crb::START_INVOKE == crb::START_INVOKE {
            0
        } else {
            crb::DRV_STS_COMPLETE
        }
    }
    /// `TPM_CRB_CTRL_STS`.
    #[inline]
    #[must_use]
    pub fn ctrl_sts(&self) -> u32 {
        self.tail().read(crb::CTRL_STS)
    }
    /// `TPM_CRB_INTF_ID`.
    #[inline]
    #[must_use]
    pub fn intf_id(&self) -> Option<u64> {
        self.head().map(|h| h.read(crb::INTF_ID))
    }

    /// `crb_wait_for_reg_32`: `(reg & mask) == value` in `regs` (the head
    /// or the tail window) within `Timeouts::crb`.
    async fn wait_reg<H: Sleep + Diag>(
        &self,
        hal: &H,
        cfg: &Config,
        regs: hw::Window<&M>,
        w: RegWait,
    ) -> Result<()> {
        wait::until(hal, w.what, cfg.timeouts.crb, || {
            let v: u32 = regs.read(w.reg);
            if v == u32::MAX {
                return Some(Err(Error::Gone));
            }
            (v & w.mask == w.value).then_some(Ok(()))
        })
        .await?
    }
}

/// One `crb_wait_for_reg_32` condition.
#[derive(Debug, Clone, Copy)]
struct RegWait {
    reg: hw::Reg<u32>,
    mask: u32,
    value: u32,
    what: Wait,
}

/// Dword stores where aligned, bytes elsewhere (`memcpy_toio`).
#[inline]
fn copy_to<M: Mmio>(regs: &M, base: usize, bytes: &[u8]) {
    let mut i = 0;
    while i + 4 <= bytes.len() && (base + i).is_multiple_of(4) {
        regs.write32(
            base + i,
            u32::from_le_bytes([bytes[i], bytes[i + 1], bytes[i + 2], bytes[i + 3]]),
        );
        i += 4;
    }
    while i < bytes.len() {
        regs.write8(base + i, bytes[i]);
        i += 1;
    }
}

/// Dword loads where aligned, bytes elsewhere (`memcpy_fromio`).
#[inline]
fn copy_from<M: Mmio>(regs: &M, base: usize, dst: &mut [u8]) {
    let mut i = 0;
    while i + 4 <= dst.len() && (base + i).is_multiple_of(4) {
        dst[i..i + 4].copy_from_slice(&regs.read32(base + i).to_le_bytes());
        i += 4;
    }
    while i < dst.len() {
        dst[i] = regs.read8(base + i);
        i += 1;
    }
}

impl<M: Mmio> Interface for Crb<M> {
    fn kind(&self) -> Kind {
        Kind::Crb
    }
    #[inline]
    fn is_gone(&self) -> bool {
        self.ctrl_sts() == u32::MAX
    }
    #[inline]
    fn status(&self) -> u8 {
        Crb::status(self)
    }
    #[inline]
    fn completed(&self, status: u8) -> bool {
        status & crb::DRV_STS_COMPLETE == crb::DRV_STS_COMPLETE
    }
    /// `crb_req_canceled`: `CTRL_CANCEL.invoke` is set. All ones (its
    /// reserved bits set) is an empty bus, not a cancel: Linux reports
    /// `-ECANCELED` for a departed device; the next poll here says `Gone`.
    #[inline]
    fn req_canceled(&self, _status: u8) -> bool {
        let c: u32 = self.tail().read(crb::CTRL_CANCEL);
        c != u32::MAX && c & crb::CANCEL_INVOKE == crb::CANCEL_INVOKE
    }
    /// `crb_cancel` (the ACPI/FF-A start that follows on those methods is
    /// the caller's).
    #[inline]
    fn cancel(&self) {
        self.tail().write(crb::CTRL_CANCEL, crb::CANCEL_INVOKE);
    }

    /// Nothing: `crb_map_io`'s handshake is [`CrbLayout::identify`], which
    /// the caller runs to learn the layout before constructing `Crb`.
    async fn init<H: Sleep + Barrier + Diag>(&mut self, _hal: &H, _cfg: &Config) -> Result<()> {
        // The trait is `async` for TIS's sake; CRB has nothing to wait for here.
        core::future::ready(()).await;
        if self.start == StartMethod::MemoryMapped {
            // "Should the FIFO driver handle this?" tpm_crb returns -ENODEV.
            return Err(Unsupported::StartMethod(self.start.acpi()).into());
        }
        if self.is_gone() {
            return Err(Error::Gone);
        }
        Ok(())
    }

    /// `__crb_request_locality`: `requestAccess`, then `locAssigned |
    /// tpmRegValidSts` within `TPM2_TIMEOUT_C`. Nothing without a head.
    async fn request_locality<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
        _l: u8,
    ) -> Result<()> {
        let Some(head) = self.head() else {
            return Ok(());
        };
        head.write(crb::LOC_CTRL, crb::LOC_CTRL_REQUEST_ACCESS);
        self.wait_reg(
            hal,
            cfg,
            head,
            RegWait {
                reg: hw::Reg::new(crb::LOC_STATE.offset),
                mask: LocState::ASSIGNED_MASK,
                value: LocState::ASSIGNED_VALID,
                what: Wait::CrbLocality,
            },
        )
        .await
    }

    /// `__crb_relinquish_locality`.
    async fn relinquish_locality<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
        _l: u8,
    ) -> Result<()> {
        let Some(head) = self.head() else {
            return Ok(());
        };
        head.write(crb::LOC_CTRL, crb::LOC_CTRL_RELINQUISH);
        self.wait_reg(
            hal,
            cfg,
            head,
            RegWait {
                reg: hw::Reg::new(crb::LOC_STATE.offset),
                mask: LocState::ASSIGNED_MASK,
                value: LocState::TPM_REG_VALID_STS.mask(),
                what: Wait::CrbRelinquish,
            },
        )
        .await
    }

    /// `__crb_cmd_ready`: `CTRL_REQ.cmdReady`, cleared by the device within
    /// `TPM2_TIMEOUT_C`.
    async fn cmd_ready<H: Sleep + Barrier + Diag>(&mut self, hal: &H, cfg: &Config) -> Result<()> {
        if !self.start.has_idle() {
            return Ok(());
        }
        self.tail().write(crb::CTRL_REQ, crb::CTRL_REQ_CMD_READY);
        self.wait_reg(
            hal,
            cfg,
            self.tail(),
            RegWait {
                reg: crb::CTRL_REQ,
                mask: crb::CTRL_REQ_CMD_READY,
                value: 0,
                what: Wait::CrbCmdReady,
            },
        )
        .await
    }

    /// `__crb_go_idle`: `CTRL_REQ.goIdle`, cleared by the device within
    /// `TPM2_TIMEOUT_C`.
    async fn go_idle<H: Sleep + Barrier + Diag>(&mut self, hal: &H, cfg: &Config) -> Result<()> {
        if !self.start.has_idle() {
            return Ok(());
        }
        self.tail().write(crb::CTRL_REQ, crb::CTRL_REQ_GO_IDLE);
        self.wait_reg(
            hal,
            cfg,
            self.tail(),
            RegWait {
                reg: crb::CTRL_REQ,
                mask: crb::CTRL_REQ_GO_IDLE,
                value: 0,
                what: Wait::CrbGoIdle,
            },
        )
        .await
    }

    /// `crb_send`.
    async fn send<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        _cfg: &Config,
        cmd: &[u8],
    ) -> Result<()> {
        core::future::ready(()).await;
        // "Zero the cancel register so that the next command will not get
        // canceled."
        self.tail().write(crb::CTRL_CANCEL, 0);
        if cmd.len() > self.layout.cmd_size as usize {
            log!(
                hal,
                Error,
                "invalid command count value {} {}",
                cmd.len(),
                self.layout.cmd_size
            );
            return Err(Invalid::CommandLength(cmd.len() as u32).into());
        }
        self.copy_to_cmd(cmd);
        // "Make sure that cmd is populated before issuing start."
        hal.fence(Fence::DmaWrite);
        if self.start.starts_with_register() || self.hid_msft0101 {
            self.tail().write(crb::CTRL_START, crb::START_INVOKE);
        }
        match self.start {
            StartMethod::CommandBuffer | StartMethod::MemoryMapped => Ok(()),
            // The _DSM, SMC, FF-A and Pluton starts are firmware calls the
            // caller owns.
            other => Err(Unsupported::StartMethod(other.acpi()).into()),
        }
    }

    /// `crb_recv`: the error bit, eight bytes for the length, the rest.
    async fn recv<H: Sleep + Barrier + Diag>(
        &mut self,
        _hal: &H,
        _cfg: &Config,
        buf: &mut [u8],
    ) -> Result<usize> {
        core::future::ready(()).await;
        if buf.len() < HEADER_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: HEADER_SIZE,
                have: buf.len(),
            }
            .into());
        }
        // linux: crb_recv() reads CTRL_STS once and takes all ones for
        // the error bit; here all ones is the device gone.
        let sts = self.ctrl_sts();
        if sts == u32::MAX {
            return Err(Error::Gone);
        }
        if sts & crb::CTRL_STS_ERROR != 0 {
            return Err(Io::CrbError.into());
        }
        self.copy_from_rsp(&mut buf[..8]);
        let expected = u32::from_be_bytes([buf[2], buf[3], buf[4], buf[5]]);
        let have = buf.len().min(self.layout.rsp_size as usize);
        if expected as usize > have || (expected as usize) < HEADER_SIZE {
            // A header that left the bus part way reads as a huge length.
            if self.is_gone() {
                return Err(Error::Gone);
            }
            return Err(BadResponse::BadLength {
                claimed: expected,
                have,
            }
            .into());
        }
        copy_from(
            &self.regs,
            self.layout.rsp + 8,
            &mut buf[8..expected as usize],
        );
        // A device that left during the copy leaves all ones in the
        // body; one more status read tells (Linux returns the bytes).
        if self.is_gone() {
            return Err(Error::Gone);
        }
        Ok(expected as usize)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn start_methods() {
        for v in [2u32, 6, 7, 8, 11, 13, 15] {
            assert_eq!(StartMethod::from_acpi(v).unwrap().acpi(), v);
        }
        assert_eq!(StartMethod::from_acpi(0), None);
        assert_eq!(StartMethod::from_acpi(12), None);
        assert!(StartMethod::CommandBuffer.has_idle());
        assert!(!StartMethod::AcpiStart.has_idle());
        assert!(!StartMethod::ArmSmc.has_idle());
        assert!(StartMethod::Pluton.has_idle());
        assert!(StartMethod::CommandBuffer.has_head() && !StartMethod::AcpiStart.has_head());
    }

    /// Fault sweep findings: `crb_recv` on a departed device took the
    /// all-ones `CTRL_STS` for the error bit, and an all-ones header for a
    /// bad length; both are `Gone` now, a real error bit or a bad length
    /// on a live device stays what it was.
    #[test]
    fn recv_on_an_all_ones_bus_is_gone() {
        let m = ArrayMmio::<0x400>::new();
        let mut crb = Crb::new(
            &m,
            CrbLayout::canonical(0x100),
            StartMethod::CommandBuffer,
            false,
        );
        let mut buf = [0u8; 64];
        let hal = hw::NopHal::<(), ()>::new();
        let mut recv = |crb: &mut Crb<&ArrayMmio<0x400>>| {
            let f = core::pin::pin!(crb.recv(&hal, &Config::LINUX, &mut buf));
            match hw::exec::step(f) {
                core::task::Poll::Ready(r) => r,
                core::task::Poll::Pending => panic!("recv waits"),
            }
        };
        let sts = crb::TAIL + crb::CTRL_STS.offset;
        m.set_word(sts, crb::CTRL_STS_ERROR);
        assert_eq!(recv(&mut crb), Err(Io::CrbError.into()));
        m.set_word(sts, 0);
        for i in 0..2 {
            m.set_word(0x80 + 4 * i, u32::MAX);
        }
        assert!(matches!(
            recv(&mut crb),
            Err(Error::Device(crate::error::Fault::BadResponse(
                BadResponse::BadLength { .. }
            )))
        ));
        m.set_word(sts, u32::MAX);
        assert_eq!(recv(&mut crb), Err(Error::Gone));
    }

    #[test]
    fn copies_and_status() {
        let m = ArrayMmio::<0x400>::new();
        let crb = Crb::new(
            &m,
            CrbLayout::canonical(0x800),
            StartMethod::CommandBuffer,
            false,
        );
        crb.copy_to_cmd(&[1, 2, 3, 4, 5, 6, 7]);
        assert_eq!(m.word(0x80), 0x0403_0201);
        assert_eq!(m.word(0x84), 0x0007_0605);
        let mut out = [0u8; 7];
        crb.copy_from_rsp(&mut out);
        assert_eq!(out, [1, 2, 3, 4, 5, 6, 7]);
        assert_eq!(crb.status(), 1);
        m.set_word(0x40 + 0x0c, 1);
        assert_eq!(crb.status(), 0);
        assert!(!Interface::req_canceled(&crb, 0));
        crb.cancel();
        assert!(Interface::req_canceled(&crb, 0));
        assert!(!crb.is_gone());
        assert_eq!(crb.intf_id(), Some(0));
        assert_eq!(crb.layout().cmd, 0x80);
        assert_eq!(crb.start_method(), StartMethod::CommandBuffer);
    }
}
