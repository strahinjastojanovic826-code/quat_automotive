use crate::can::CanFrame;
use crate::error::AutomotiveError;
use crate::quad::{get_quad, set_quad, Quad};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuadSignalSpec {
    pub start_quad: usize,
    pub quad_count: usize,
    pub scale: f32,
    pub offset: f32,
    pub min_phys: f32,
    pub max_phys: f32,
}

impl QuadSignalSpec {
    pub const fn new(
        start_quad: usize,
        quad_count: usize,
        scale: f32,
        offset: f32,
        min_phys: f32,
        max_phys: f32,
    ) -> Result<Self, AutomotiveError> {
        if quad_count == 0 {
            return Err(AutomotiveError::InvalidBitWidth);
        }
        // Each quad is 2 bits; max 32 quads in an 8-byte standard CAN frame.
        if start_quad + quad_count > 32 {
            return Err(AutomotiveError::BitRangeOutOfBounds);
        }
        Ok(Self {
            start_quad,
            quad_count,
            scale,
            offset,
            min_phys,
            max_phys,
        })
    }

    pub const fn required_bytes(&self) -> usize {
        ((self.start_quad + self.quad_count) * 2 + 7) / 8
    }

    pub fn quad_to_physical(&self, q: Quad) -> Result<f32, AutomotiveError> {
        let raw = q.as_bits() as f32;
        let phys = raw * self.scale + self.offset;
        if phys < self.min_phys || phys > self.max_phys {
            return Err(AutomotiveError::BitRangeOutOfBounds);
        }
        Ok(phys)
    }

    pub fn physical_to_quad(&self, phys: f32) -> Result<Quad, AutomotiveError> {
        if phys < self.min_phys || phys > self.max_phys || self.scale == 0.0 {
            return Err(AutomotiveError::BitRangeOutOfBounds);
        }
        let scaled = (phys - self.offset) / self.scale;
        let raw_f = if scaled >= 0.0 {
        (scaled + 0.5) as i32 as f32
         } else {
    (scaled - 0.5) as i32 as f32
         };
        Ok(Quad::from_bits(raw_f as u8))
    }

    pub fn encode_quads(&self, frame: &mut CanFrame, quads: &[Quad]) -> Result<(), AutomotiveError> {
        if quads.len() < self.quad_count {
            return Err(AutomotiveError::IndexOutOfBounds);
        }
        let req = self.required_bytes();
        if req > 8 {
            return Err(AutomotiveError::PayloadTooLarge);
        }
        if (frame.dlc as usize) < req {
            frame.dlc = req as u8;
        }
        for (i, &q) in quads.iter().take(self.quad_count).enumerate() {
            set_quad(&mut frame.data[..req], self.start_quad + i, q)?;
        }
        Ok(())
    }

    pub fn decode_quads(&self, frame: &CanFrame, out: &mut [Quad]) -> Result<(), AutomotiveError> {
        if out.len() < self.quad_count {
            return Err(AutomotiveError::IndexOutOfBounds);
        }
        let payload = frame.payload();
        let req = self.required_bytes();
        if payload.len() < req {
            return Err(AutomotiveError::BufferTooSmall);
        }
        for (i, slot) in out.iter_mut().take(self.quad_count).enumerate() {
            *slot = get_quad(payload, self.start_quad + i)?;
        }
        Ok(())
    }
}