//! Provisioned MAC addresses and host-managed data transfers.
//!
//! linux: icnss_setup_dms_mac, icnss_qmi_get_dms_mac,
//! ath10k_qmi_bdf_dnld_send_sync, ath10k_qmi_send_cal_report_req and
//! wlan_firmware_service_v01.c calibration transfer definitions.
use crate::{
    Address, CalibrationRequest, Controller, DMS, Error, Fault, Invalid, Result, Server, State,
    Wait,
    error::{RESPONSE, STATE},
};
use hw::{Diag, Sleep, wait::Paced};
use ipc::Datagram;
use qmi::{
    code, dms,
    wlfw::{self, Calibration, Fragment, Reply, Request},
};

/// DMS address service result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mac {
    /// WLFW accepted this MAC address.
    Provisioned([u8; 6]),
    /// DMS reported no provisioned address. The caller decides fallback.
    Unprovisioned,
}
/// Caller-selected board file, including any firmware format discriminator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board<'a> {
    /// File ID. Mainline BDF uses zero.
    pub file: u32,
    /// Optional format selector.
    pub kind: Option<u8>,
    /// Whole file contents.
    pub bytes: &'a [u8],
}

#[derive(Clone, Copy)]
enum Upload {
    Board,
    Calibration(Option<u32>),
}

fn valid_mac(mac: [u8; 6]) -> bool {
    mac[0] & 1 == 0 && mac != [0; 6]
}

pub(crate) fn copy_update(
    fragment: Fragment<'_>,
    target: &mut [u8],
    file: u32,
    segment: u32,
    offset: usize,
) -> Result<usize> {
    let end = offset
        .checked_add(fragment.data.len())
        .ok_or(Fault::Fragment)?;
    if fragment.file != file
        || fragment.segment != segment
        || fragment.total as usize != target.len()
        || fragment.data.is_empty()
        || fragment.last != (end == target.len())
    {
        return Err(Fault::Fragment.into());
    }
    target
        .get_mut(offset..end)
        .ok_or(Fault::Fragment)?
        .copy_from_slice(fragment.data);
    Ok(end)
}

impl<const N: usize> Controller<'_, N> {
    /// Resolve the device management service through the caller's name
    /// service pump. Keep the returned record for [`Self::provision`].
    pub async fn discover_dms(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        lookup: &mut impl AsyncFnMut() -> Option<Server>,
    ) -> Result<Server> {
        self.require(&[State::Ready])?;
        let mut remaining = self.cfg.retries.dms;
        let mut wait = Paced::start(h, Wait::Dms, self.cfg.timeouts.dms);
        loop {
            if let Some(server) = lookup().await {
                self.verify_dms(server)?;
                return Ok(wait.ready(server));
            }
            if remaining == 0 {
                return Err(Fault::Discovery.into());
            }
            remaining -= 1;
            wait.not_yet_unread().await?;
        }
    }
    fn verify_dms(&self, server: Server) -> Result<()> {
        if server.service != DMS
            || !server.address.is_data()
            || Some(server.address) == self.link.peer
        {
            return Err(Invalid::Peer.into());
        }
        Ok(())
    }

    /// Fetch the WLAN MAC address from DMS and transfer the six bytes to
    /// WLFW. Never clear a previous MAC on a failed query.
    pub async fn provision(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        server: Server,
    ) -> Result<Mac> {
        self.require_on(port, h, &[State::Ready])?;
        self.verify_dms(server)?;
        let reply = self.query_mac(port, h, server.address).await?;
        if !reply.status.is_ok() {
            if reply.status.error == dms::NOT_PROVISIONED {
                return Ok(Mac::Unprovisioned);
            }
            return Err(Fault::Rejected(dms::GET_MAC_ADDRESS, reply.status.error).into());
        }
        let mac = reply
            .mac()
            .filter(|v| valid_mac(*v))
            .ok_or(Fault::Address)?;
        self.program_mac(port, h, mac).await?;
        Ok(Mac::Provisioned(mac))
    }

    /// Program an externally selected unicast address.
    pub async fn program_mac(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        mac: [u8; 6],
    ) -> Result<()> {
        self.require_on(port, h, &[State::Ready])?;
        if !valid_mac(mac) {
            return Err(Invalid::Address.into());
        }
        self.request(port, h, &Request::Mac(mac)).await?;
        self.mac = Some(mac);
        Ok(())
    }

    fn host_files(&self) -> Result<()> {
        self.require(&[State::Booting])?;
        if !self.notifications().msa_ready || self.retained() {
            return Err(STATE);
        }
        Ok(())
    }
    /// Transfer a host-managed board file in ordered segments. Preserve
    /// the whole file length on each request. Reset the firmware after
    /// cancellation part way through a file.
    pub async fn board(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        board: Board<'_>,
    ) -> Result<()> {
        self.check_transport(port, h)?;
        self.host_files()?;
        self.send_file(port, h, board, Upload::Board).await
    }

    async fn send_file(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        board: Board<'_>,
        upload: Upload,
    ) -> Result<()> {
        let total = u32::try_from(board.bytes.len()).map_err(|_| Invalid::File)?;
        if total == 0 {
            return Err(Invalid::File.into());
        }
        let overhead = qmi::HEADER
            + if matches!(upload, Upload::Calibration(_)) {
                41
            } else {
                38
            };
        if self.link.tx_capacity() < overhead + board.bytes.len().min(wlfw::MAX_DATA) {
            return Err(Invalid::Space.into());
        }
        let tolerate_final = self.cfg.profile.last_bdf_quirk;
        let mut parts = board.bytes.chunks(wlfw::MAX_DATA);
        let mut segment = 0;
        while let Some(data) = parts.next() {
            let last = parts.len() == 0;
            let fragment = Fragment {
                file: board.file,
                total,
                segment,
                data,
                last,
            };
            let req = if let Upload::Calibration(location) = upload {
                Request::Download { fragment, location }
            } else {
                Request::Board {
                    fragment,
                    kind: board.kind,
                }
            };
            match self.request(port, h, &req).await {
                Ok(_) => {}
                // linux: ath10k_qmi_bdf_dnld_send_sync. Narrow this to
                // MALFORMED_MSG on the last BDF only.
                Err(Error::Device(Fault::Rejected(
                    wlfw::id::BDF_DOWNLOAD,
                    code::MALFORMED_MSG,
                ))) if last && tolerate_final => {}
                Err(e) => return Err(e),
            }
            segment += 1;
        }
        Ok(())
    }
    /// Report the host's calibration cache. If firmware sent an XO trim
    /// and the host supplied none, echo the firmware value.
    pub async fn calibration(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        mut report: Calibration,
    ) -> Result<()> {
        self.check_transport(port, h)?;
        self.host_files()?;
        if report.xo.is_none() {
            report.xo = self.notifications().xo;
        }
        self.request(port, h, &Request::Report(report)).await?;
        Ok(())
    }

    /// Answer the oldest calibration download request. A mismatched file
    /// or size leaves the request queued for the correct provider.
    pub async fn supply_calibration(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        index: u32,
        bytes: &[u8],
    ) -> Result<()> {
        self.require_on(port, h, &[State::Booting, State::Ready, State::Running])?;
        let Some(CalibrationRequest::Download {
            file,
            size,
            location,
        }) = self.next_calibration()
        else {
            return Err(Invalid::Calibration.into());
        };
        if index != file || size.is_some_and(|n| n as usize != bytes.len()) {
            return Err(Invalid::File.into());
        }
        self.send_file(
            port,
            h,
            Board {
                file,
                kind: None,
                bytes,
            },
            Upload::Calibration(location),
        )
        .await?;
        self.link.events.pop();
        Ok(())
    }
    /// Fetch the oldest calibration update into caller storage. Only
    /// publish or persist the bytes after success. The firmware can
    /// segment a file into arbitrary nonempty chunks.
    pub async fn fetch_calibration(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        index: u32,
        dst: &mut [u8],
    ) -> Result<usize> {
        self.require_on(port, h, &[State::Booting, State::Ready, State::Running])?;
        let Some(CalibrationRequest::Update {
            file,
            size,
            location,
        }) = self.next_calibration()
        else {
            return Err(Invalid::Calibration.into());
        };
        if file != index || size == 0 {
            return Err(Invalid::File.into());
        }
        let target = dst.get_mut(..size as usize).ok_or(Invalid::Space)?;
        if self.link.rx.len() < qmi::HEADER + 44 + target.len().min(wlfw::MAX_DATA) {
            return Err(Invalid::Space.into());
        }
        let (mut segment, mut offset) = (0, 0);
        while offset < target.len() {
            let Reply::Update {
                fragment,
                location: reported,
            } = self
                .request(port, h, &Request::Update { file, segment })
                .await?
            else {
                return Err(RESPONSE);
            };
            if let (Some(a), Some(b)) = (location, reported)
                && a != b
            {
                return Err(Fault::Fragment.into());
            }
            offset = copy_update(fragment, target, file, segment, offset)?;
            segment += 1;
        }
        self.link.events.pop();
        Ok(offset)
    }
}
