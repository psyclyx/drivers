//! Context-bank aperture of the GPU's SMMU. The command processor
//! rewrites TTBR0 and CONTEXTIDR of its own bank, which the secure world
//! has to route to that bank first. Without this the first table switch
//! faults or hangs the command processor.
//!
//! linux: qcom_scm-smc.c __qcom_scm_kgsl_set_smmu_aperture,
//! kgsl_iommu.c set_smmu_aperture.
use crate::{Arg::Value, Request, Result, Scm, invoke, service::CP_SMMU_APERTURE};
use hw::{Hal, Kind, error::BusError};

/// QCOM_SCM_CP_APERTURE_REG.
const APERTURE_REG: u64 = 0;

/// Route the command processor's aperture to one context bank. The other
/// three words are an all-ones "unchanged" selection.
#[must_use]
pub const fn request(bank: u8) -> Request {
    Request::new(
        CP_SMMU_APERTURE,
        [
            Value(0xffff_0000 | (APERTURE_REG << 8) | bank as u64),
            Value(0xffff_ffff),
            Value(0xffff_ffff),
            Value(0xffff_ffff),
        ],
    )
}

/// Set the aperture, repeating the whole call once if the monitor stayed
/// busy through the transport's own retries. Setting the same bank again
/// has no further effect, so this is safe before every GPU start and after
/// a cancelled call.
///
/// Success is the transport status. The vendor and upstream drivers both
/// ignore the returned words, so their contents are not checked here.
pub async fn set<S: Scm + ?Sized, H: Hal + ?Sized>(s: &mut S, h: &H, bank: u8) -> Result<()> {
    let r = request(bank);
    if let Err(e) = s.call(h, &r).await {
        // A transport that paces rejections itself ends in a timeout.
        // Delivery is then immaterial, because the request is idempotent.
        if !s.rejected_busy(&e) && e.bus_kind() != Kind::Timeout {
            return Err(crate::transport(e));
        }
        invoke(s, h, &r).await?;
    }
    Ok(())
}
