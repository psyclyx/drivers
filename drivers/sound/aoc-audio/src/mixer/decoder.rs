//! AoC shared decoder channel masks.
//! linux: aoc-interface-zuma.h CMD_AUDIO_OUTPUT_DEC_CH_GAIN and
//! aoc_alsa_hw.c aoc_compr_offload_linear_gain_{get,set}.
use super::{Client, Diag, ID, Packet, Result, Sleep, o};

/// One channel in the fixed two-element gain vector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum DecoderChannel {
    /// First gain word, mask bit zero.
    Left = 1,
    /// Second gain word, mask bit one.
    Right = 2,
}
impl DecoderChannel {
    const fn index(self) -> usize {
        match self {
            Self::Left => 0,
            Self::Right => 1,
        }
    }
}

fn packet(one: Option<DecoderChannel>, gains: [i32; 2]) -> [u8; 12] {
    let mut out = [0; 12];
    let mask = one.map_or(3, |c| c as u32);
    out[..4].copy_from_slice(&mask.to_le_bytes());
    if mask & 1 != 0 {
        out[4..8].copy_from_slice(&gains[0].to_le_bytes());
    }
    if mask & 2 != 0 {
        out[8..].copy_from_slice(&gains[1].to_le_bytes());
    }
    out
}

fn response(request: &[u8; 12], reply: [u8; 12]) -> Result<[i32; 2]> {
    if reply[..4] != request[..4] {
        return Err(ID);
    }
    Ok([
        i32::from_le_bytes([reply[4], reply[5], reply[6], reply[7]]),
        i32::from_le_bytes([reply[8], reply[9], reply[10], reply[11]]),
    ])
}

impl<P: Packet + ?Sized> Client<'_, P> {
    /// Read the left and right linear gains of the shared decoder.
    pub async fn decoder_gain<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<[i32; 2]> {
        let query = packet(None, [0; 2]);
        response(&query, self.query(h, o::DEC_CH_GAIN_GET, query).await?)
    }
    /// Read one channel. Ignore the inactive word in the response.
    pub async fn decoder_channel<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        channel: DecoderChannel,
    ) -> Result<i32> {
        let query = packet(Some(channel), [0; 2]);
        let gains = response(&query, self.query(h, o::DEC_CH_GAIN_GET, query).await?)?;
        Ok(gains[channel.index()])
    }
    /// Update one channel. Even a zero gain leaves the peer alone.
    /// Only a joint stereo mute resets the shared current gain.
    pub async fn set_decoder_channel<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        channel: DecoderChannel,
        value: i32,
    ) -> Result<()> {
        self.set(h, o::DEC_CH_GAIN_SET, &packet(Some(channel), [value; 2]))
            .await
    }
    /// Write both decoder gains. Allow the firmware ramp to settle
    /// when muting both channels.
    pub async fn set_decoder_gain<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        values: [i32; 2],
    ) -> Result<()> {
        if values == [0; 2] {
            self.simple(h, o::DEC_RESET_CURRENT_GAIN).await?;
            hw::wait::delay(h, self.timeouts().mute).await;
        }
        self.set(h, o::DEC_CH_GAIN_SET, &packet(None, values)).await
    }
}

#[cfg(kani)]
#[kani::proof]
fn decoder_mask_and_gain() {
    let channel = if kani::any() {
        DecoderChannel::Left
    } else {
        DecoderChannel::Right
    };
    let gains: [i32; 2] = kani::any();
    let both = packet(None, gains);
    assert!(response(&both, both).unwrap() == gains);
    let one = packet(Some(channel), gains);
    let slot = channel.index();
    let selected = response(&one, one).unwrap();
    assert!(one[0] == 1 << slot && selected[slot] == gains[slot] && selected[slot ^ 1] == 0);
    let mut disturbed = one;
    let bit: u8 = kani::any();
    disturbed[usize::from((bit >> 3) & 3)] ^= 1 << (bit & 7);
    assert!(response(&one, disturbed).is_err());
}
