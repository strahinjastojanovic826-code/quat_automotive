use crate::can::{CanFrame, CanId};
use crate::error::AutomotiveError;
use crate::quad::{Quad, QuadArray};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiagService {
    ReadQuadStatus = 0x22,
    ClearQuadFaults = 0x14,
}

impl DiagService {
    pub const fn from_u8(byte: u8) -> Result<Self, AutomotiveError> {
        match byte {
            0x22 => Ok(Self::ReadQuadStatus),
            0x14 => Ok(Self::ClearQuadFaults),
            _ => Err(AutomotiveError::UnexpectedFrameType),
        }
    }
}

/// Multi-frame sender packing `Quad` values into byte chunks with a 2-bit sequence quad.
#[derive(Debug, Clone, Copy)]
pub struct QuadTransportTx {
    pub tx_id: CanId,
    pub seq: Quad,
}

impl QuadTransportTx {
    pub const fn new(tx_id: CanId) -> Self {
        Self {
            tx_id,
            seq: Quad::Q00,
        }
    }

    /// Builds up to 7 packed bytes per frame (byte 0 holds sequence quad in low 2 bits).
    pub fn build_frame<const N: usize>(
        &mut self,
        source: &QuadArray<N>,
        quad_offset: usize,
        quad_len: usize,
    ) -> Result<CanFrame, AutomotiveError> {
        if quad_offset + quad_len > QuadArray::<N>::CAPACITY {
            return Err(AutomotiveError::IndexOutOfBounds);
        }
        // Max 24 quads fit in 6 data bytes (4 quads/byte); +1 header byte = 7 bytes max.
        if quad_len == 0 || quad_len > 24 {
            return Err(AutomotiveError::PayloadTooLarge);
        }

        let packed_len = (quad_len + 3) / 4;
        let mut buf = [0u8; 8];
        buf[0] = self.seq.as_bits();

        for i in 0..quad_len {
            let q = source.get(quad_offset + i)?;
            let byte_idx = 1 + (i / 4);
            let shift = (i % 4) * 2;
            buf[byte_idx] |= q.as_bits() << shift;
        }

        // Advance 2-bit sequence counter (00 -> 01 -> 10 -> 11 -> 00).
        let next_bits = (self.seq.as_bits() + 1) & 0b11;
        self.seq = Quad::from_bits(next_bits);

        CanFrame::new(self.tx_id, &buf[..1 + packed_len])
    }
}

pub fn encode_diag_request(
    diag_id: CanId,
    service: DiagService,
    slot_quad: Quad,
) -> Result<CanFrame, AutomotiveError> {
    let payload = [service as u8, slot_quad.as_bits()];
    CanFrame::new(diag_id, &payload)
}

pub fn decode_diag_request(frame: &CanFrame) -> Result<(DiagService, Quad), AutomotiveError> {
    let payload = frame.payload();
    if payload.len() < 2 {
        return Err(AutomotiveError::BufferTooSmall);
    }
    let service = DiagService::from_u8(payload[0])?;
    let slot_quad = Quad::from_bits(payload[1]);
    Ok((service, slot_quad))
}