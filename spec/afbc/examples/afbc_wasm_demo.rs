//! Check byte extents for both YUV bit depths.
use afbc::{Block, Format, Layout};
fn main() {
    for format in [Format::Yuv420, Format::P010] {
        let l = Layout::new(format, Block::Wide, 1920, 1080).unwrap();
        assert_eq!(l.blocks, 8100);
        assert_eq!(l.header, 129_664);
        assert_eq!(l.payload, l.blocks * format.bytes());
        println!("{format:?} {} bytes", l.total);
    }
}
