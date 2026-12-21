//! Two-stage scaler arithmetic from `is_hw_mcsc_calc_poly_dst_size`.
//! Samsung 11.0 uses Q20 ratios and rounds the filter cutoffs to nearest.
use crate::{Invalid, Result};
use blit::Rect;

const ONE: u32 = 1 << 20;
/// Q20 filter breakpoints. MCSC rounds 8/7 and 8/5 differently from DPP.
const LIMITS: [u32; 6] = [ONE, 1_198_373, 1_398_101, 1_677_722, 2_097_152, 2_796_203];

/// Fixed point resampling controls for one axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Axis {
    /// Input size divided by output size in Q20.
    pub step: u32,
    /// Initial phase in Q20. Upscaling starts half a step into the image.
    pub phase: u32,
    /// Low-pass filter index into the Exynos 9-phase coefficient tables.
    pub filter: usize,
}
impl Axis {
    /// Convert nonzero dimensions to the 28-bit ratio and 20-bit phase.
    /// Extreme direct reductions of exactly 256:1 cannot be encoded.
    pub fn new(source: u32, destination: u32) -> Result<Self> {
        if source == 0 || destination == 0 || source > 65535 || destination > 65535 {
            return Err(Invalid::Geometry.into());
        }
        if destination > source * 25 || source >= destination * 256 {
            return Err(Invalid::Scale.into());
        }
        let step = ((u64::from(source) << 20) / u64::from(destination)) as u32;
        Ok(Self {
            step,
            phase: if step < ONE { step >> 1 } else { 0 },
            filter: LIMITS.iter().take_while(|&&limit| step > limit).count(),
        })
    }
}
/// Geometry and coefficient choices for a two-dimensional filter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stage {
    /// Incoming crop or intermediate extent.
    pub source: [u32; 2],
    /// Filter output extent.
    pub destination: [u32; 2],
    /// Column coordinates.
    pub horizontal: Axis,
    /// Row coordinates.
    pub vertical: Axis,
}
impl Stage {
    fn new(source: [u32; 2], destination: [u32; 2]) -> Result<Self> {
        Ok(Self {
            source,
            destination,
            horizontal: Axis::new(source[0], destination[0])?,
            vertical: Axis::new(source[1], destination[1])?,
        })
    }
}
/// Primary polyphase scaler and optional post scaler on outputs 0..2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scale {
    /// Unconditional crop and scale stage.
    pub poly: Stage,
    /// Present only when a second reduction is needed and the line fits.
    pub post: Option<Stage>,
}
impl Scale {
    /// Choose the intermediate size, honoring the 2048-pixel post buffer,
    /// aligned horizontal cuts and quality limit on primary downsampling.
    pub fn new(input: [u32; 2], crop: Rect, port: u8, output: [u32; 2]) -> Result<Self> {
        let [w, h] = input;
        let [ow, oh] = output;
        check_output(port, ow, oh)?;
        let source = [crop.width(), crop.height()];
        if !(16..=8192).contains(&w)
            || !(16..=65535).contains(&h)
            || crop.intersect(&Rect::from_size(w, h)) != Some(crop)
            || (crop.x1 | crop.y1) & 1 != 0
            || (source[0] | source[1] | w | h) & 1 != 0
        {
            return Err(Invalid::Geometry.into());
        }
        let middle = if port < 3 && ow <= 2048 {
            [
                intermediate(source[0], ow, 2)?.min(2048),
                intermediate(source[1], oh, 1)?,
            ]
        } else {
            output
        };
        Ok(Self {
            poly: Stage::new(source, middle)?,
            post: if middle == output {
                None
            } else {
                Some(Stage::new(middle, output)?)
            },
        })
    }
}
pub(crate) fn intermediate(source: u32, target: u32, align: u32) -> Result<u32> {
    Ok(if source <= 4 * target {
        target
    } else if source <= 64 * target {
        // Linux divides by four before rounding up for the chroma pair.
        (source / 4).next_multiple_of(align)
    } else if source <= 256 * target {
        16 * target
    } else {
        return Err(Invalid::Scale.into());
    })
}
pub(crate) fn check_output(port: u8, width: u32, height: u32) -> Result<()> {
    if port >= 5 {
        return Err(Invalid::Port.into());
    }
    if !(8..=65535).contains(&width) || !(16..=16383).contains(&height) || (width | height) & 1 != 0
    {
        return Err(Invalid::Geometry.into());
    }
    Ok(())
}
