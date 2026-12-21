//! Exclusively reserved bulk endpoints with externally owned descriptor
//! rings. Linux `gsi_configure_ep` and `__dwc3_msm_ep_queue`. The caller
//! programs the offload bridge and quiesces it before ending transfers.
use super::{
    CmdDone, ConfigAction, EpCmd, EpConfig, EpType, Gadget, GadgetState, Invalid, Result, Speed,
    bit,
};
use hw::{Barrier, DmaBuffer, Hal, Mmio};

/// A bulk endpoint whose TRBs belong to an external DMA bridge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Offload {
    /// Non-control physical endpoint.
    pub number: u8,
    /// USB maximum packet size in bytes.
    pub max_packet: u16,
    /// Packets per burst, 1 through 16.
    pub max_burst: u8,
    /// Enable bulk streams.
    pub streams: bool,
    /// Core interrupter index. Zero shares normal gadget events.
    pub interrupt: u8,
}

#[derive(Debug, Default)]
pub(super) struct Channels {
    pub(super) enabled: u32,
    pub(super) starting: u32,
    started: u32,
    resources: [u8; 32],
}

impl<M: Mmio, D: DmaBuffer> Gadget<M, D> {
    /// Set the bulk endpoint's interrupter and allocate a resource.
    /// No initial no-op TRB is submitted. This operation can claim an
    /// endpoint reserved from the normal software ring allocator.
    pub async fn enable_offload(&mut self, h: &(impl Hal + ?Sized), cfg: Offload) -> Result<()> {
        let n = cfg.number;
        if self.state != GadgetState::Connected
            || self.transition.is_some()
            || n < 2
            || u32::from(n) >= self.num_eps()
            || self.enabled & bit(n) != 0
            || !(1..=1024).contains(&cfg.max_packet)
            || !(1..=16).contains(&cfg.max_burst)
            || cfg.interrupt > 31
            || u32::from(cfg.interrupt) >= self.info.hwparams.num_int()
            || (cfg.streams && !self.superspeed())
        {
            return Err(Invalid::Offload.into());
        }
        self.resize_tx_fifo(n, EpType::Bulk, cfg.max_burst, 1)?;
        let config = EpConfig {
            number: n,
            kind: EpType::Bulk,
            max_packet: cfg.max_packet,
            max_burst: cfg.max_burst,
            interval: 0,
            superspeed: self.superspeed(),
            full_speed: self.speed == Some(Speed::Full),
            streams: cfg.streams,
            action: ConfigAction::Init,
        };
        self.command(
            h,
            n,
            EpCmd::SetOffloadConfig {
                config,
                interrupt: cfg.interrupt,
            },
        )
        .await?;
        if self.allocated & bit(n) == 0 {
            self.command(h, n, EpCmd::SetTransferResource).await?;
            self.allocated |= bit(n);
        }
        self.select_endpoints(bit(n), true)?;
        self.enabled |= bit(n);
        self.offload.enabled |= bit(n);
        self.halted &= !bit(n);
        self.wedged &= !bit(n);
        Ok(())
    }

    fn check_offload(&self, number: u8) -> Result<()> {
        if number >= 32 || self.offload.enabled & bit(number) == 0 {
            return Err(Invalid::Offload.into());
        }
        Ok(())
    }

    /// Submit an already synchronized descriptor chain. The caller keeps
    /// all mappings pinned, including any externally tagged address.
    /// Select `interrupt` for the DBM command completion event.
    pub async fn start_offload(
        &mut self,
        h: &(impl Hal + ?Sized),
        number: u8,
        trb: u64,
        interrupt: bool,
    ) -> Result<CmdDone> {
        self.check_offload(number)?;
        if trb & 15 != 0 {
            return Err(Invalid::BufferMisaligned { align: 16 }.into());
        }
        if (self.offload.starting | self.offload.started) & bit(number) != 0 {
            return Err(Invalid::TransferInFlight.into());
        }
        let command = if interrupt {
            EpCmd::StartTransferIoc { trb }
        } else {
            EpCmd::StartTransfer { trb, param: 0 }
        };
        self.submit(h, number, command)?;
        self.offload.starting |= bit(number);
        self.finish_offload_start(h, number).await
    }

    /// Resume polling an interrupted [`Self::start_offload`] without
    /// posting a second command. External ring ownership is retained
    /// until [`Self::disable_offload`] completes.
    pub async fn finish_offload_start(
        &mut self,
        h: &(impl Hal + ?Sized),
        number: u8,
    ) -> Result<CmdDone> {
        self.check_offload(number)?;
        if self.offload.starting & bit(number) == 0 {
            return Err(Invalid::NotStarted.into());
        }
        let bound = self.t().ep_cmd;
        let done = hw::wait::until(h, super::Wait::EpCommand(number), bound, || {
            self.collect(number)
        })
        .await?;
        self.offload.starting &= !bit(number);
        let done = done?;
        if done.status != super::CmdStatus::Ok {
            return Err(super::Fault::Command {
                ep: number,
                status: done.status,
            }
            .into());
        }
        self.offload.started |= bit(number);
        self.offload.resources[usize::from(number)] = done.resource;
        Ok(done)
    }

    /// Notify hardware after the bridge gives descriptors to the DWC.
    /// A non-isochronous UpdateTransfer requires no command response.
    #[inline]
    pub fn update_offload(&mut self, h: &(impl Barrier + ?Sized), number: u8) -> Result<()> {
        self.check_offload(number)?;
        if self.offload.started & bit(number) == 0 {
            return Err(Invalid::NotStarted.into());
        }
        let resource = self.offload.resources[usize::from(number)];
        self.submit(
            h,
            number,
            EpCmd::UpdateTransfer {
                resource,
                isochronous: false,
            },
        )?;
        Ok(())
    }

    /// End an active transfer, wait for the silent-end settle time and
    /// disable the endpoint. Stop external descriptor writes first.
    pub async fn disable_offload(&mut self, h: &(impl Hal + ?Sized), number: u8) -> Result<()> {
        self.check_offload(number)?;
        if self.offload.starting & bit(number) != 0 {
            self.finish_offload_start(h, number).await?;
        }
        if self.offload.started & bit(number) != 0 {
            let resource = self.offload.resources[usize::from(number)];
            self.silent_end(h, number, resource, true).await?;
            self.offload.started &= !bit(number);
        }
        self.select_endpoints(bit(number), false)?;
        self.offload.enabled &= !bit(number);
        self.enabled &= !bit(number);
        self.halted &= !bit(number);
        self.wedged &= !bit(number);
        Ok(())
    }
}
