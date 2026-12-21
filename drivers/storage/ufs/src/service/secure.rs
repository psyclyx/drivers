//! Legacy UFS replay protected memory block transport. Linux
//! `drivers/ufs/core/ufs-rpmb.c` and `ufshcd_lu_init`.
use super::{ScsiQueue, Slot};
use crate::{
    Controller, DevCmdSlot, DeviceInfo, Fault, Invalid, Queue, Result, Unsupported,
    wire::{
        desc::{self, DescError, desc_idn},
        upiu::wlun,
    },
};
use hw::{DmaBuffer, Hal, Mmio};
use rpmb::{Frame, Geometry, Medium, Phase, Plan, SIZE};

/// The legacy regions advertised by the RPMB unit descriptor. Region
/// sizes use 128 KiB units. UFS 2.2 and earlier expose only one region.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Regions {
    sizes: [u8; 4],
    max_frames: u8,
}
impl Regions {
    /// Decode a legacy RPMB unit descriptor. Reject advanced mode and
    /// truncated data before exposing a region.
    pub fn parse(data: &[u8], version: u16, max_frames: u8) -> Result<Self> {
        let length = desc::check_header(data, desc_idn::UNIT, 0x18)?;
        if usize::from(length) > data.len() {
            return Err(DescError::Length(length).into());
        }
        if data[2] != wlun::RPMB || data[3] == 0 || data[9] & 0x10 != 0 || max_frames == 0 {
            return Err(Unsupported::Rpmb.into());
        }
        let mut sizes = [0; 4];
        if version <= 0x0220 {
            let mut raw = [0; 8];
            raw.copy_from_slice(&data[11..19]);
            let size = 1u64
                .checked_shl(u32::from(data[10]))
                .ok_or(Unsupported::Rpmb)?;
            let bytes = u64::from_be_bytes(raw)
                .checked_mul(size)
                .ok_or(Unsupported::Rpmb)?;
            if !(128 * 1024..=16 * 1024 * 1024).contains(&bytes) || !bytes.is_multiple_of(1 << 17) {
                return Err(Unsupported::Rpmb.into());
            }
            sizes[0] = (bytes >> 17) as u8;
        } else {
            sizes.copy_from_slice(&data[19..23]);
        }
        Ok(Self { sizes, max_frames })
    }
    /// Resolve one region. Disabled and out-of-range IDs return none.
    #[must_use]
    pub fn geometry(self, id: u8) -> Option<Geometry> {
        let units = *self.sizes.get(usize::from(id))?;
        (units != 0).then(|| Geometry::ufs(id, u32::from(units) << 9, self.max_frames))
    }
}

impl<M: Mmio, P> Controller<M, P> {
    /// Read the RPMB unit with the limits of an already enumerated device.
    pub async fn rpmb_regions<H: Hal + ?Sized, Q: Queue, D: DmaBuffer>(
        &self,
        h: &H,
        dev: &mut DevCmdSlot<D>,
        q: &mut Q,
        info: &DeviceInfo,
    ) -> Result<Regions> {
        let mut data = [0; desc::QUERY_DESC_MAX_SIZE];
        let received = self
            .read_descriptor(h, dev, q, desc_idn::UNIT, wlun::RPMB, 0, &mut data)
            .await?;
        if received > data.len() {
            return Err(Fault::ServiceResponse.into());
        }
        Regions::parse(
            &data[..received],
            info.device.spec_version,
            info.geometry.rpmb_rw_size,
        )
    }
}

impl<D: DmaBuffer> Slot<D> {
    /// Route frames through SECURITY PROTOCOL OUT/IN. The caller
    /// serializes all access to the region, supplies a signed write or
    /// fresh challenge and authenticates the result via [`Plan::verify`].
    /// A lost write acknowledgement must be reconciled by the caller.
    pub async fn route_rpmb<M: Mmio, P, Q: ScsiQueue, H: Hal + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &H,
        q: &mut Q,
        geometry: Geometry,
        request: &[Frame],
        response: &mut [Frame],
    ) -> Result<Plan> {
        let Medium::Ufs(region @ 0..=3) = geometry.medium else {
            return Err(Unsupported::Rpmb.into());
        };
        let plan = Plan::new(geometry, request, response.len()).map_err(Invalid::Rpmb)?;
        self.check(c, plan.scratch())?;
        let specific = (u16::from(region) << 8) | 1;
        for step in plan.steps() {
            let bytes = u32::from(step.count) * 512;
            match step.phase {
                Phase::Request => {
                    for (i, f) in request.iter().enumerate() {
                        self.buffer.write_bytes(i * SIZE, &f.0);
                    }
                }
                Phase::Result => self.buffer.write_bytes(0, &Frame::RESULT.0),
                Phase::Response => {}
            }
            let cmd = if step.phase == Phase::Response {
                scsi::Command::security_protocol_in(0xec, specific, bytes)
            } else {
                scsi::Command::security_protocol_out(0xec, specific, bytes)
            };
            // Only CHECK CONDITION for reset unit attention can retry.
            let moved = self.run(c, h, q, wlun::RPMB, cmd, 3).await?;
            if moved != bytes {
                return Err(Fault::ServiceResponse.into());
            }
            if step.phase == Phase::Response {
                for (i, f) in response.iter_mut().enumerate() {
                    self.buffer.read_bytes(i * SIZE, &mut f.0);
                }
            }
        }
        Ok(plan)
    }
}

#[cfg(kani)]
#[kani::proof]
fn rpmb_per_region_geometry() {
    let mut data = [0u8; 24];
    data[..4].copy_from_slice(&[24, 2, 0xc4, 1]);
    let field: u8 = kani::any();
    let sizes: [u8; 4] = kani::any();
    let frames: u8 = kani::any();
    let region: u8 = kani::any();
    data[9] = field;
    data[19..23].copy_from_slice(&sizes);
    let parsed = Regions::parse(&data, 0x0310, frames);
    assert_eq!(parsed.is_ok(), field & 16 == 0 && frames != 0);
    if let Ok(r) = parsed {
        let g = r.geometry(region);
        assert_eq!(g.is_some(), region < 4 && sizes[region as usize] != 0);
        if let Some(actual) = g {
            assert_eq!(actual.capacity, u32::from(sizes[region as usize]) * 512);
            assert_eq!(actual.medium, Medium::Ufs(region));
            assert_eq!(actual.read, u16::from(frames));
            assert_eq!(actual.write, u16::from(frames));
        }
    }
}
