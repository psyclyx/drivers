//! Audio routing, analog gain, sidetone and DSP controls.
//! linux: aoc_alsa_hw.c. Numeric values are firmware units unless
//! specified. The host chooses paths and coordinates shared resources.
use crate::{
    Client, Command, Error, Fault, Invalid, Result, Service, Unsupported,
    command::{input as i, output as o},
    wire::{Parameter, Pdm},
};
use hw::{Diag, Sleep};
use ipc::Packet;
mod decoder;
pub use decoder::DecoderChannel;
mod paths;
pub use paths::{Gate, Haptics, SourceGain};
pub(crate) const VALUE: Error = Error::Invalid(Invalid::Control);
pub(crate) const PORT: Error = Error::Invalid(Invalid::Port);
pub(crate) const ID: Error = Error::Device(Fault::Identity);
pub(crate) fn sink_bit(n: u8) -> Result<u8> {
    if n < 5 { Ok(1 << n) } else { Err(PORT) }
}
fn mic(n: u8) -> Result<u8> {
    if n < 4 {
        Ok(n)
    } else {
        Err(Error::Invalid(Invalid::Microphones))
    }
}
impl Parameter {
    /// Output ultrasonic chirp interval.
    pub const CHIRP_INTERVAL: Self = Self {
        block: 9,
        component: 0,
        key: 0,
    };
    /// Output ultrasonic chirp enable.
    pub const CHIRP_ENABLE: Self = Self {
        block: 9,
        component: 0,
        key: 1,
    };
    /// Output ultrasonic chirp mode.
    pub const CHIRP_MODE: Self = Self {
        block: 9,
        component: 0,
        key: 2,
    };
    /// Output ultrasonic chirp gain.
    pub const CHIRP_GAIN: Self = Self {
        block: 9,
        component: 0,
        key: 3,
    };
    /// Audio trigger block selection.
    pub const AUDIO_TRIGGER: Self = Self {
        block: 23,
        component: 0,
        key: 0,
    };
    /// Recording gain on the input service.
    pub const MIC_GAIN: Self = Self {
        block: 136,
        component: 30,
        key: 16,
    };
    /// Memory-mapped recording gain on the input service.
    pub const MMAP_GAIN: Self = Self {
        block: 136,
        component: 0,
        key: 16,
    };
    /// PDM failure detector on the input service.
    pub const MIC_BROKEN: Self = Self {
        block: 139,
        component: 0,
        key: 16,
    };
    /// In-call microphone gain on the output service.
    pub const INCALL_MIC: Self = Self {
        block: 19,
        component: 0,
        key: 16,
    };
    /// In-call sink gain on the output service.
    pub const INCALL_SINK: Self = Self {
        block: 19,
        component: 30,
        key: 16,
    };
    /// Enable LVM processing on the output service.
    pub const LVM: Self = Self {
        block: 14,
        component: 0,
        key: 16,
    };
    /// Decoder reference on the output service.
    pub const DECODER_REF: Self = Self {
        block: 14,
        component: 1,
        key: 0,
    };
    /// Multichannel postprocessor selection on the output service.
    pub const MULTICHANNEL: Self = Self {
        block: 22,
        component: 43,
        key: 0,
    };
}
/// PDM hardware gain selector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gain {
    /// Low power.
    Low,
    /// High power.
    High,
    /// Active gain, read only.
    Current,
}

/// Sidetone parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sidetone {
    /// Gain in dB.
    pub db: i8,
    /// Active biquad stages.
    pub stages: u8,
    /// Input selector.
    pub mic: u8,
}

impl Sidetone {
    /// Encode valid mixer settings. All three wire fields are int8.
    pub fn encode(self) -> Result<[u8; 3]> {
        if !(-96..=0).contains(&self.db) || !(1..=5).contains(&self.stages) {
            return Err(VALUE);
        }
        Ok([self.db.cast_unsigned(), self.stages, mic(self.mic)?])
    }
    /// Decode a firmware report. Negative stage counts or selectors
    /// cannot identify a biquad or a microphone.
    pub fn parse([db, stages, mic]: [u8; 3]) -> Result<Self> {
        let cfg = Self {
            db: db.cast_signed(),
            stages,
            mic,
        };
        cfg.encode().map_err(|_| Error::Device(Fault::Format))?;
        Ok(cfg)
    }
}
#[cfg(kani)]
#[kani::proof]
fn sidetone_signed_fields() {
    let bytes: [u8; 3] = kani::any();
    let [db, n, mic] = bytes.map(u8::cast_signed);
    let side = Sidetone::parse(bytes);
    assert!(
        side.is_ok() == ((-96..=0).contains(&db) && (1..=5).contains(&n) && (0..=3).contains(&mic))
    );
    if let Ok(cfg) = side {
        assert!(cfg.encode().unwrap() == bytes);
    }
}

/// Decoder rate adjustment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Speed {
    /// IEEE 754 single-precision speed.
    pub speed_bits: u32,
    /// IEEE 754 single-precision pitch.
    pub pitch_bits: u32,
    /// Time stretch mode.
    pub stretch: i32,
    /// Fallback policy.
    pub fallback: i32,
}

impl Speed {
    /// Packed DECODER_CFG_SPEED payload.
    pub fn encode(self) -> [u8; 16] {
        let mut b = [0; 16];
        for (dst, n) in b.as_chunks_mut::<4>().0.iter_mut().zip([
            self.speed_bits,
            self.pitch_bits,
            self.stretch.cast_unsigned(),
            self.fallback.cast_unsigned(),
        ]) {
            dst.copy_from_slice(&n.to_le_bytes());
        }
        b
    }
}
impl<P: Packet + ?Sized> Client<'_, P> {
    pub(crate) async fn indexed<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: Command,
        index: u8,
    ) -> Result<u8> {
        let [id, value] = self.query(h, cmd, [index, 0]).await?;
        if id != index {
            return Err(ID);
        }
        Ok(value)
    }
    /// Read a DSP parameter on the current control queue.
    pub async fn parameter<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: Parameter,
    ) -> Result<u32> {
        let cmd = match self.service() {
            Service::Input => i::GET_PARAMETER,
            Service::Output => o::GET_PARAMETER,
        };
        let request = p.encode(0);
        let r = self.query(h, cmd, request).await?;
        if request[..6] != r[..6] {
            return Err(ID);
        }
        Ok(u32::from_le_bytes([r[6], r[7], r[8], r[9]]))
    }
    /// Set a DSP parameter on the current control queue.
    pub async fn set_parameter<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: Parameter,
        value: u32,
    ) -> Result<()> {
        let cmd = match self.service() {
            Service::Input => i::SET_PARAMETER,
            Service::Output => o::SET_PARAMETER,
        };
        self.set(h, cmd, &p.encode(value)).await
    }
    /// Bind or unbind a renderer source. Use [`crate::Playback::bind`]
    /// for sessions that should unbind automatically at close.
    pub async fn route<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        source: u8,
        sink: u8,
        on: bool,
    ) -> Result<()> {
        sink_bit(sink)?;
        self.set(h, o::BIND2, &[source, sink, u8::from(on)]).await
    }
    /// Enable or disable a rendering source outside a playback session.
    pub async fn source<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        source: u8,
        on: bool,
    ) -> Result<()> {
        self.set(h, o::SOURCE, &[source, u8::from(on)]).await
    }
    /// Set one contribution to the sink mixer.
    pub async fn volume<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        source: u8,
        sink: u8,
        value: u32,
    ) -> Result<()> {
        self.check(Service::Output)?;
        sink_bit(sink)?;
        self.set_parameter(
            h,
            Parameter {
                block: 16 + sink,
                component: 0,
                key: u32::from(source),
            },
            value,
        )
        .await
    }
    /// Configure a sink using SINK2's `SINK_ID` namespace.
    pub async fn set_sink<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        sink: u8,
        mode: u8,
        timestamping: bool,
    ) -> Result<()> {
        sink_bit(sink)?;
        self.set(h, o::SINK2, &[sink, mode, u8::from(timestamping)])
            .await
    }
    /// Query a sink's processing state.
    pub async fn sink_state<H: Sleep + Diag + ?Sized>(&mut self, h: &H, sink: u8) -> Result<u8> {
        sink_bit(sink)?;
        self.indexed(h, o::GET_SINK_PROCESSING_STATE, sink).await
    }
    /// Source channel bitmaps in GET_SINKS_BITMAPS wire order.
    /// The legacy `AUDIO_SINKS_ID` and `SINK_ID` enumerations differ in
    /// their USB and modem indices. Preserve the returned order.
    pub async fn sink_maps<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<[u16; 5]> {
        let b = self.query(h, o::GET_SINKS_BITMAPS, [0; 10]).await?;
        Ok(core::array::from_fn(|n| {
            u16::from_le_bytes([b[n * 2], b[n * 2 + 1]])
        }))
    }
    /// Query idle, playback or voice state.
    pub async fn dsp_state<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<u8> {
        Ok(self.query(h, o::GET_DSP_STATE, [0]).await?[0])
    }
    /// Query the selected DSP mode.
    pub async fn dsp_mode<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<u8> {
        Ok(self.query(h, o::DSP_MODE_GET, [0]).await?[0])
    }
    /// Select a DSP mode using the extended command deadline.
    pub async fn set_dsp_mode<H: Sleep + Diag + ?Sized>(&mut self, h: &H, mode: u8) -> Result<()> {
        self.set(h, o::DSP_MODE_SET, &[mode]).await
    }
    /// Select PDM slots for AP capture or telephony.
    pub async fn mic_mask<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        pdm: Pdm,
        voice: bool,
    ) -> Result<()> {
        self.check(Service::Input)?;
        let (mask, order) = pdm.encode()?;
        if mask == 0 {
            return Err(Error::Invalid(Invalid::Microphones));
        }
        let p = Parameter {
            block: 139,
            component: 0,
            key: u32::from(voice),
        };
        self.set_parameter(h, p, u32::from_le_bytes(order)).await
    }
    /// Switch one physical microphone.
    pub async fn set_mic_power<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        index: u8,
        on: bool,
    ) -> Result<()> {
        self.set(
            h,
            if on {
                i::MIC_POWER_ON
            } else {
                i::MIC_POWER_OFF
            },
            &[mic(index)?],
        )
        .await
    }
    /// Linux aoc_get_builtin_mic_power_state returns the firmware power byte intact.
    pub async fn mic_power_state<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        index: u8,
    ) -> Result<u8> {
        self.indexed(h, i::MIC_GET_POWER_STATE, mic(index)?).await
    }
    /// Whether the firmware reports nonzero power for this microphone.
    pub async fn mic_power<H: Sleep + Diag + ?Sized>(&mut self, h: &H, index: u8) -> Result<bool> {
        Ok(self.mic_power_state(h, index).await? != 0)
    }
    /// Query whether a microphone is active.
    pub async fn mic_active<H: Sleep + Diag + ?Sized>(&mut self, h: &H, index: u8) -> Result<bool> {
        Ok(self.indexed(h, i::GET_MIC_STATUS, mic(index)?).await? != 0)
    }
    /// PDM clock rate in hertz.
    pub async fn mic_clock<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<u32> {
        Ok(u32::from_le_bytes(
            self.query(h, i::GET_MIC_CLOCK_FREQUENCY, [0; 4]).await?,
        ))
    }
    /// Read PDM hardware gain in centibels.
    pub async fn mic_gain<H: Sleep + Diag + ?Sized>(&mut self, h: &H, gain: Gain) -> Result<i32> {
        let cmd = match gain {
            Gain::Low => i::GET_MIC_LOW_POWER_HW_GAIN,
            Gain::High => i::GET_MIC_HIGH_POWER_HW_GAIN,
            Gain::Current => i::GET_MIC_CURRENT_HW_GAIN,
        };
        Ok(i32::from_le_bytes(self.query(h, cmd, [0; 4]).await?))
    }
    /// Set PDM hardware gain in centibels.
    pub async fn set_mic_gain<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        gain: Gain,
        cb: i32,
    ) -> Result<()> {
        let cmd = match gain {
            Gain::Low => i::SET_MIC_LOW_POWER_HW_GAIN,
            Gain::High => i::SET_MIC_HIGH_POWER_HW_GAIN,
            Gain::Current => return Err(Error::Unsupported(Unsupported::Operation)),
        };
        if !(-720..=240).contains(&cb) {
            return Err(VALUE);
        }
        self.set(h, cmd, &cb.to_le_bytes()).await
    }
    /// Query DC blocker enable.
    pub async fn dc_blocker<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<bool> {
        Ok(self.query(h, i::GET_MIC_DC_BLOCKER, [0]).await?[0] != 0)
    }
    /// Set DC blocker enable.
    pub async fn set_dc_blocker<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        on: bool,
    ) -> Result<()> {
        self.set(h, i::SET_MIC_DC_BLOCKER, &[u8::from(on)]).await
    }
    /// Get the current sidetone settings.
    pub async fn sidetone<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Sidetone> {
        Sidetone::parse(self.query(h, o::GET_SIDETONE, [0; 3]).await?)
    }
    /// Configure sidetone. The host also selects the source and binds
    /// its route with [`Self::source`] and [`Self::route`].
    pub async fn set_sidetone<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cfg: Sidetone,
    ) -> Result<()> {
        self.set(h, o::SET_SIDETONE, &cfg.encode()?).await
    }
    /// Set six IEEE 754 coefficient bit patterns on one sidetone biquad.
    pub async fn set_sidetone_eq<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        stage: u8,
        values: [u32; 6],
    ) -> Result<()> {
        if stage >= 5 {
            return Err(VALUE);
        }
        let mut b = [0; 25];
        b[24] = stage;
        for (dst, n) in b.as_chunks_mut::<4>().0.iter_mut().zip(values) {
            dst.copy_from_slice(&n.to_le_bytes());
        }
        self.set(h, o::SET_SIDETONE_EQ, &b).await
    }
    /// Read one sidetone biquad in IEEE 754 bit patterns.
    pub async fn sidetone_eq<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        stage: u8,
    ) -> Result<[u32; 6]> {
        if stage >= 5 {
            return Err(VALUE);
        }
        let mut b = [0; 25];
        b[24] = stage;
        let r = self.query(h, o::GET_SIDETONE_EQ, b).await?;
        if r[24] != stage {
            return Err(ID);
        }
        Ok(core::array::from_fn(|n| {
            let k = n * 4;
            u32::from_le_bytes([r[k], r[k + 1], r[k + 2], r[k + 3]])
        }))
    }
    /// Change shared decoder speed and pitch.
    pub async fn set_speed<H: Sleep + Diag + ?Sized>(&mut self, h: &H, speed: Speed) -> Result<()> {
        self.set(h, o::DECODER_CFG_SPEED, &speed.encode()).await
    }
}
