//! The time of a service centre.
use core::fmt;

/// Year, month, day, hour, minute, second and zone, as they are sent: two
/// digits each, the lower one in the upper half.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stamp(pub [u8; 7]);

const fn pair(b: u8) -> Option<u8> {
    let (tens, ones) = (b & 15, b >> 4);
    if tens < 10 && ones < 10 {
        Some(tens * 10 + ones)
    } else {
        None
    }
}
impl Stamp {
    /// The local time of the centre: year, month, day, hour, minute, second.
    /// None if there is no such time.
    pub fn parts(&self) -> Option<[u8; 6]> {
        let mut parts = [0; 6];
        for (to, from) in parts.iter_mut().zip(self.0) {
            *to = pair(from)?;
        }
        let least = [0, 1, 1, 0, 0, 0];
        let most = [99, 12, 31, 23, 59, 59];
        let fine = (0..6).all(|i| (least[i]..=most[i]).contains(&parts[i]));
        fine.then_some(parts)
    }
    /// How far that is from universal time, in quarters of an hour.
    pub fn zone(&self) -> Option<i8> {
        let quarters = pair(self.0[6] & !8)?;
        let quarters = i8::try_from(quarters).ok()?;
        Some(if self.0[6] & 8 != 0 {
            -quarters
        } else {
            quarters
        })
    }
}
impl fmt::Display for Stamp {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Some([year, month, day, hour, minute, _]) = self.parts() else {
            return f.write_str("at no known time");
        };
        write!(f, "20{year:02}-{month:02}-{day:02} {hour:02}:{minute:02}")
    }
}
