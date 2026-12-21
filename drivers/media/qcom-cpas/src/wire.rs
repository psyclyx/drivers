//! Titan arbitration settings and slave error fields.
//! Linux `cam_cpas_api.h` and `cpastop_v{520,540,545}_*.h`.

/// Supported camera and CPAS pairs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Revision {
    /// Titan 520, CPAS 1.0.
    V520_100,
    /// Titan 520, CPAS 1.1.
    V520_110,
    /// Titan 540, CPAS 1.0.
    V540_100,
    /// Titan 545, CPAS 1.0.
    V545_100,
    /// Titan 545, CPAS 1.1.
    V545_110,
}
impl Revision {
    /// Match the two revision words together.
    #[must_use]
    pub const fn identify(camera: u32, cpas: u32) -> Option<Self> {
        Some(match (camera, cpas) {
            (0x0005_0200, 0x1000_0000) => Self::V520_100,
            (0x0005_0200, 0x1001_0000) => Self::V520_110,
            (0x0005_0400, 0x1000_0000) => Self::V540_100,
            (0x0005_0405, 0x1000_0000) => Self::V545_100,
            (0x0005_0405, 0x1001_0000) => Self::V545_110,
            _ => return None,
        })
    }
    /// Arbitration defaults for physically present ports.
    #[must_use]
    pub const fn qos(self, p: Port) -> Option<Qos> {
        let triple = matches!(self, Self::V545_100 | Self::V545_110);
        let mut q = Qos {
            priority: 0x3333_3333_3333_3333,
            urgency: 3,
            thresholds: None,
        };
        match p {
            Port::Cdm => {}
            Port::Ope => {
                q.urgency = 0x33;
                if matches!(self, Self::V540_100) {
                    q.thresholds = Some((0xffff_ff00, 0xf));
                }
            }
            Port::Tfe1 | Port::Tfe2 if !triple => return None,
            Port::Tfe0 | Port::Tfe1 | Port::Tfe2 => {
                q.priority = if triple {
                    0x6666_6655_5555_4433
                } else {
                    0x6666_5555_4444_3333
                };
                q.urgency = 0x1030;
                q.thresholds = Some((0xffff_0000, 3));
            }
        }
        Some(q)
    }
}

/// Registers captured before power-up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capabilities {
    /// Detected family and revision.
    pub revision: Revision,
    /// Raw capability bits. All ones is legal.
    pub features: u32,
}

/// Optional third TFE and its associated CSID 5.3 paths. These fuses
/// do not affect availability of the first two decoders.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tfe2 {
    /// Do not touch any frontend or decoder register.
    Disabled,
    /// Expose only the three RDI channels.
    RawOnly,
    /// The pixel pipe and all three RDI channels are available.
    Full,
}
impl Tfe2 {
    /// Linux `cam_tfe_csid_hw_probe_init` tests the entire word, with
    /// the frontend disable taking precedence over the pixel pipe.
    #[must_use]
    pub const fn from_words(disable: u32, pixel_disable: u32) -> Self {
        if disable != 0 {
            Self::Disabled
        } else if pixel_disable != 0 {
            Self::RawOnly
        } else {
            Self::Full
        }
    }

    /// Pixel path setting for the decoder, or `None` to skip it entirely.
    #[must_use]
    pub const fn pixel_pipe(self) -> Option<bool> {
        match self {
            Self::Disabled => None,
            Self::RawOnly => Some(false),
            Self::Full => Some(true),
        }
    }
}

/// Arbitration ports. TFE1 and TFE2 are independent on Titan 545.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Port {
    /// Command dispatcher.
    Cdm,
    /// Front end 0.
    Tfe0,
    /// Front end 1.
    Tfe1,
    /// Front end 2.
    Tfe2,
    /// Offline processing engine.
    Ope,
}
impl Port {
    /// Hardware programming order.
    pub const ALL: [Self; 5] = [Self::Cdm, Self::Tfe0, Self::Tfe1, Self::Tfe2, Self::Ope];
}

/// Priority lookup and bus urgency. Values are native register encodings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Qos {
    /// Sixteen priority nibbles. Low half written first.
    pub priority: u64,
    /// Urgency word.
    pub urgency: u16,
    /// Optional danger and safe LUTs for ports supporting thresholds.
    pub thresholds: Option<(u32, u32)>,
}

/// Latched interconnect report. Data words such as the fault address
/// and user attributes may legitimately contain all ones.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct SlaveFault {
    /// Logger state before acknowledgment.
    pub control: u32,
    /// ERRVLD bit 0.
    pub valid: bool,
    /// ERRLOG0..ERRLOG3 low, high in ascending address order.
    pub words: [u32; 8],
}
impl SlaveFault {
    /// Log information valid.
    #[must_use]
    pub const fn info_valid(&self) -> bool {
        (self.words[0] & 1) != 0
    }
    /// Uncorrectable word error.
    #[must_use]
    pub const fn word_error(&self) -> bool {
        ((self.words[0] >> 1) & 1) != 0
    }
    /// Nonsecure bus access.
    #[must_use]
    pub const fn nonsecure(&self) -> bool {
        ((self.words[0] >> 2) & 1) != 0
    }
    /// Device memory attribute.
    #[must_use]
    pub const fn device(&self) -> bool {
        ((self.words[0] >> 3) & 1) != 0
    }
    /// Three-bit transaction opcode.
    #[must_use]
    pub const fn opcode(&self) -> u8 {
        ((self.words[0] >> 4) & 7) as u8
    }
    /// Three-bit slave error code.
    #[must_use]
    pub const fn code(&self) -> u8 {
        ((self.words[0] >> 8) & 7) as u8
    }
    /// Encoded transaction size.
    #[must_use]
    pub const fn size(&self) -> u8 {
        ((self.words[0] >> 11) & 7) as u8
    }
    /// Address space.
    #[must_use]
    pub const fn space(&self) -> u8 {
        ((self.words[0] >> 16) & 63) as u8
    }
    /// Raw LEN1 field.
    #[must_use]
    pub const fn len1(&self) -> u16 {
        (self.words[1] & 1023) as u16
    }
    /// Routing path.
    #[must_use]
    pub const fn path(&self) -> u16 {
        (self.words[2] & 0xffff) as u16
    }
    /// External transaction identifier.
    #[must_use]
    pub const fn extid(&self) -> u32 {
        self.words[3] & 0x3_ffff
    }
    /// Forty-eight bit ERRLOG2 address.
    #[must_use]
    pub const fn address(&self) -> u64 {
        (self.words[4] as u64) | (((self.words[5] & 0xffff) as u64) << 32)
    }
    /// Raw ERRLOG3 data.
    #[must_use]
    pub const fn user(&self) -> u64 {
        (self.words[6] as u64) | ((self.words[7] as u64) << 32)
    }
}

/// Pending sideband inputs and the captured logger before acknowledgment.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Raw SBM fault status.
    pub status: u32,
    /// Slave fault at port zero.
    pub slave: Option<SlaveFault>,
}
