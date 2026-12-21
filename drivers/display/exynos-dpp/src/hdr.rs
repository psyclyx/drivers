//! Per-layer HDR v2.2 programming. See cal_9865/hdr_reg.c.
use crate::{
    Error, Invalid, Result,
    regs::{
        HDR_EOTF_LUT_TS, HDR_EOTF_LUT_VS, HDR_EOTF_SCALER, HDR_GM_COEFF, HDR_GM_OFF, HDR_HDR_CON,
        HDR_OETF_LUT_TS, HDR_OETF_LUT_VS, HDR_TM_COEFF00, HDR_TM_LUT_TS, HDR_TM_LUT_VS,
        HDR_TM_YMIX_TF,
    },
};
use hw::{Mmio, Reg};

pub use exynos_color::{Curve, Eotf, Gamut, Tone};

fn load<const N: usize>(curve: &Curve<N>, m: &impl Mmio, ts: Reg<u32>, vs: Reg<u32>) {
    for (r, values) in [(ts, &curve.x), (vs, &curve.y)] {
        for (i, value) in exynos_color::pairs(values).enumerate() {
            m.write(r.at(i, 4), value);
        }
    }
}

/// Color stages to enable together with the layer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Hdr<'a> {
    /// Linearization.
    pub eotf: Option<&'a Eotf>,
    /// Linear gamut mapping.
    pub gamut: Option<&'a Gamut>,
    /// Tone mapping.
    pub tone: Option<&'a Tone>,
    /// Fourteen-bit linear values to ten-bit code values.
    pub oetf: Option<&'a Curve<48>>,
    /// Route FP16 values through the FP16 converter.
    pub convert_fp16: bool,
}
impl Hdr<'_> {
    const fn active(&self) -> bool {
        self.eotf.is_some() || self.gamut.is_some() || self.tone.is_some() || self.oetf.is_some()
    }
    /// Catch invalid component widths before any stage is enabled.
    /// linux: dpp_need_enable_hdr requires EOTF or a floating point path.
    pub fn validate(&self, fp16: bool) -> Result<()> {
        if (!fp16 && (self.convert_fp16 || self.active() && self.eotf.is_none()))
            || self.eotf.is_some_and(|v| !v.curve.fits(1023, u16::MAX))
            || self.oetf.is_some_and(|v| !v.fits(16383, 1023))
            || self
                .gamut
                .is_some_and(|g| g.offsets.iter().any(|n| !(-8192..8192).contains(n)))
            || self.tone.is_some_and(|t| {
                t.luma.iter().any(|v| *v > 4095)
                    || t.mix
                        .iter()
                        .zip([8191, 8191, 16383, 8191])
                        .any(|(n, max)| *n > max)
                    || !t.curve.fits(8191, 8191)
            })
        {
            return Err(Error::Invalid(Invalid::Hdr));
        }
        Ok(())
    }
    pub(crate) fn program(&self, m: &impl Mmio, fp16: bool) {
        let mut control =
            u32::from(self.active()) | (u32::from(fp16) << 4) | (u32::from(self.convert_fp16) << 5);
        if let Some(e) = self.eotf {
            load(&e.curve, m, HDR_EOTF_LUT_TS, HDR_EOTF_LUT_VS);
            m.write(HDR_EOTF_SCALER, u32::from(e.scaler));
            control |= (1 << 16) | (u32::from(e.lookup) << 17);
        }
        if let Some(g) = self.gamut {
            for (i, n) in g.coefficients.iter().enumerate() {
                m.write(HDR_GM_COEFF.at(i, 4), u32::from(n.cast_unsigned()));
            }
            for (i, n) in g.offsets.iter().enumerate() {
                m.write(HDR_GM_OFF.at(i, 4), u32::from(n.cast_unsigned() & 0x3fff));
            }
            control |= 1 << 20;
        }
        if let Some(t) = self.tone {
            for (i, n) in t.luma.iter().enumerate() {
                m.write(HDR_TM_COEFF00.at(i, 4), u32::from(*n));
            }
            for (i, n) in t.mix.iter().enumerate() {
                m.write(HDR_TM_YMIX_TF.at(i, 4), u32::from(*n));
            }
            load(&t.curve, m, HDR_TM_LUT_TS, HDR_TM_LUT_VS);
            control |= 1 << 24;
        }
        if let Some(o) = self.oetf {
            load(o, m, HDR_OETF_LUT_TS, HDR_OETF_LUT_VS);
            control |= 1 << 28;
        }
        m.write(HDR_HDR_CON, control);
    }
}
