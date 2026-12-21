//! AFBC v1.2 storage limits and independent rounded area arithmetic.
use afbc::{Block, Error, Format, Layout};
use proptest::prelude::*;

#[test]
fn full_blocks_and_edges() {
    assert_eq!(
        Layout::new(Format::Yuv420, Block::Wide, 32, 8),
        Ok(Layout {
            blocks: 1,
            header: 128,
            payload: 384,
            total: 512
        })
    );
    assert_eq!(
        Layout::new(Format::P010, Block::Wide, 34, 18),
        Ok(Layout {
            blocks: 6,
            header: 128,
            payload: 3072,
            total: 3200
        })
    );
    for block in [Block::Square, Block::Wide, Block::ExtraWide] {
        let (x, y) = block.dimensions();
        assert_eq!(
            Layout::new(Format::Rgb32, block, x * 8, y).unwrap().header,
            128
        );
        let l = Layout::new(Format::Rgb32, block, x * 8 + 1, y + 1).unwrap();
        assert_eq!(l.header, 384);
        assert_eq!(l.payload, 18 * 1024);
    }
}
#[test]
fn bad_sizes() {
    for n in [1, u32::MAX] {
        assert_eq!(
            Layout::new(Format::Rgb16, Block::Square, 0, n),
            Err(Error::Empty)
        );
        assert_eq!(
            Layout::new(Format::Yuv420, Block::Wide, n, 0),
            Err(Error::Empty)
        );
    }
    assert_eq!(
        Layout::new(Format::Rgb32, Block::Square, 32768, 32768),
        Err(Error::Overflow)
    );
    assert_eq!(
        Layout::new(Format::Yuv420, Block::Wide, u32::MAX, u32::MAX),
        Err(Error::Overflow)
    );
}

proptest! {
    #[test]
    fn allocation(w in prop_oneof![0..65537u32,any::<u32>()],h in prop_oneof![0..65537u32,any::<u32>()],shape in 0..3usize,p in 0..6usize){
        let (block,x,y)=[(Block::Square,16u128,16u128),(Block::Wide,32,8),(Block::ExtraWide,64,4)][shape];
        let (format,bits)=[(Format::Rgb16,16u128),(Format::Rgb32,32),(Format::Yuv420,12),(Format::Yuv422,16),(Format::P010,16),(Format::P210,20)][p];
        let pixels=u128::from(w).next_multiple_of(x)*u128::from(h).next_multiple_of(y);
        let bytes=(pixels/16).next_multiple_of(128)+pixels*bits/8;
        let result=Layout::new(format,block,w,h);
        match u32::try_from(bytes){
            Ok(0)=>prop_assert_eq!(result,Err(Error::Empty)),
            Ok(n)=>prop_assert_eq!(result.unwrap().total,n),
            Err(_)=>prop_assert_eq!(result,Err(Error::Overflow)),
        }
    }
}
