use crate::can::{CanFrame, CanId};
use crate::error::AutomotiveError;
use crate::quad::{get_quad, set_quad, Quad, QuadArray};

/// DBC-like signal descriptor operating on 2-bit `Quad` symbols.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DbcQuadSignal {
    pub message_id: u32,
    pub start_quad: usize,
    pub quad_count: usize,
    pub factor: f32,
    pub offset: f32,
}

impl DbcQuadSignal {
    pub const fn new(
        message_id: u32,
        start_quad: usize,
        quad_count: usize,
        factor: f32,
        offset: f32,
    ) -> Result<Self, AutomotiveError> {
        if quad_count == 0 {
            return Err(AutomotiveError::InvalidBitWidth);
        }
        if start_quad + quad_count > 32 {
            return Err(AutomotiveError::BitRangeOutOfBounds);
        }
        Ok(Self {
            message_id,
            start_quad,
            quad_count,
            factor,
            offset,
        })
    }

    pub fn decode_value(&self, frame: &CanFrame, quad_offset: usize) -> Result<f32, AutomotiveError> {
        if quad_offset >= self.quad_count {
            return Err(AutomotiveError::IndexOutOfBounds);
        }
        let q = get_quad(frame.payload(), self.start_quad + quad_offset)?;
        Ok((q.as_bits() as f32) * self.factor + self.offset)
    }

    pub fn encode_value(
        &self,
        frame: &mut CanFrame,
        quad_offset: usize,
        raw_quad: Quad,
    ) -> Result<(), AutomotiveError> {
        if quad_offset >= self.quad_count {
            return Err(AutomotiveError::IndexOutOfBounds);
        }
        let req_bytes = ((self.start_quad + self.quad_count) * 2 + 7) / 8;
        if req_bytes > 8 {
            return Err(AutomotiveError::PayloadTooLarge);
        }
        if (frame.dlc as usize) < req_bytes {
            frame.dlc = req_bytes as u8;
        }
        set_quad(&mut frame.data[..req_bytes], self.start_quad + quad_offset, raw_quad)
    }
}

/// Simplified ISO-TP frame types for multi-frame quaternary transfers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IsoTpFrameKind {
    SingleFrame = 0x0,
    FirstFrame = 0x1,
    ConsecutiveFrame = 0x2,
}

/// Encodes a `QuadArray` into an ISO-TP-like First Frame carrying initial packed quads.
pub fn build_isotp_first_frame<const N: usize>(
    tx_id: CanId,
    array: &QuadArray<N>,
) -> Result<CanFrame, AutomotiveError> {
    let total_quads = QuadArray::<N>::CAPACITY;
    if total_quads > 0x0FFF {
        return Err(AutomotiveError::PayloadTooLarge);
    }

    // Byte 0 high nibble = 0x1 (FirstFrame), low nibble = upper 4 bits of quad length.
    // Byte 1 = lower 8 bits of quad length.
    // Bytes 2..=7 = up to 6 packed bytes (24 quads).
    let mut payload = [0u8; 8];
    payload[0] = ((IsoTpFrameKind::FirstFrame as u8) << 4) | (((total_quads >> 8) as u8) & 0x0F);
    payload[1] = (total_quads & 0xFF) as u8;

    let quads_in_ff = total_quads.min(24);
    let packed_bytes = (quads_in_ff + 3) / 4;
    for i in 0..quads_in_ff {
        let q = array.get(i)?;
        let b_idx = 2 + (i / 4);
        let shift = (i % 4) * 2;
        payload[b_idx] |= q.as_bits() << shift;
    }

    CanFrame::new(tx_id, &payload[..2 + packed_bytes])
}

/// UDS-style diagnostic request carrying a `Quad` sub-function/selector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UdsQuadSid {
    DiagnosticSessionControl = 0x10,
    ReadDataByIdentifier = 0x22,
}

pub fn encode_uds_quad_request(
    diag_req_id: CanId,
    sid: UdsQuadSid,
    did_high: u8,
    did_low: u8,
    quad_selector: Quad,
) -> Result<CanFrame, AutomotiveError> {
    let buf = [sid as u8, did_high, did_low, quad_selector.as_bits()];
    CanFrame::new(diag_req_id, &buf)
}