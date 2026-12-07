use crate::can::{CanId, FrameFlags};
use crate::error::AutomotiveError;
use crate::quad::{Quad, QuadArray};

pub const MAX_CAN_FD_BYTES: usize = 64;
pub const MAX_CAN_FD_QUADS: usize = MAX_CAN_FD_BYTES * 4;

/// Converts payload byte length (0..=64) into standard CAN/CAN-FD DLC code (0..=15).
pub const fn byte_len_to_dlc(len: usize) -> Result<u8, AutomotiveError> {
    match len {
        0..=8 => Ok(len as u8),
        9..=12 => Ok(9),
        13..=16 => Ok(10),
        17..=20 => Ok(11),
        21..=24 => Ok(12),
        25..=32 => Ok(13),
        33..=48 => Ok(14),
        49..=64 => Ok(15),
        _ => Err(AutomotiveError::PayloadTooLarge),
    }
}

/// Converts CAN/CAN-FD DLC code (0..=15) into actual payload byte length.
pub const fn dlc_to_byte_len(dlc: u8) -> Result<usize, AutomotiveError> {
    match dlc {
        0..=8 => Ok(dlc as usize),
        9 => Ok(12),
        10 => Ok(16),
        11 => Ok(20),
        12 => Ok(24),
        13 => Ok(32),
        14 => Ok(48),
        15 => Ok(64),
        _ => Err(AutomotiveError::InvalidBitWidth),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CanFdFrame {
    pub id: CanId,
    pub dlc: u8,
    pub flags: FrameFlags,
    pub data: [u8; MAX_CAN_FD_BYTES],
}

impl CanFdFrame {
    pub fn new(id: CanId, payload: &[u8], bit_rate_switch: bool) -> Result<Self, AutomotiveError> {
        if payload.len() > MAX_CAN_FD_BYTES {
            return Err(AutomotiveError::PayloadTooLarge);
        }
        let dlc = byte_len_to_dlc(payload.len())?;
        let mut data = [0u8; MAX_CAN_FD_BYTES];
        data[..payload.len()].copy_from_slice(payload);

        Ok(Self {
            id,
            dlc,
            flags: FrameFlags {
                extended_dlc: payload.len() > 8,
                bit_rate_switch,
                error_state_indicator: false,
            },
            data,
        })
    }

    pub fn payload_len(&self) -> Result<usize, AutomotiveError> {
        dlc_to_byte_len(self.dlc)
    }

    pub fn payload(&self) -> Result<&[u8], AutomotiveError> {
        let len = self.payload_len()?;
        Ok(&self.data[..len])
    }

    /// Packs up to `MAX_CAN_FD_QUADS` (256) `Quad` values into the CAN-FD payload.
    pub fn pack_quads<const N: usize>(&mut self, quads: &QuadArray<N>) -> Result<(), AutomotiveError> {
        let total_quads = QuadArray::<N>::CAPACITY;
        if total_quads > MAX_CAN_FD_QUADS {
            return Err(AutomotiveError::PayloadTooLarge);
        }
        let needed_bytes = (total_quads + 3) / 4;
        let dlc = byte_len_to_dlc(needed_bytes)?;

        // Zero unused tail bytes in the active DLC window.
        let active_len = dlc_to_byte_len(dlc)?;
        for b in &mut self.data[..active_len] {
            *b = 0;
        }

        for idx in 0..total_quads {
            let q = quads.get(idx)?;
            let byte_idx = idx / 4;
            let shift = (idx % 4) * 2;
            self.data[byte_idx] |= q.as_bits() << shift;
        }

        self.dlc = dlc;
        self.flags.extended_dlc = active_len > 8;
        Ok(())
    }

    /// Reads a single 2-bit `Quad` symbol at `quad_index` from the active CAN-FD payload.
    pub fn get_quad_at(&self, quad_index: usize) -> Result<Quad, AutomotiveError> {
        let active_len = self.payload_len()?;
        let byte_idx = quad_index / 4;
        if byte_idx >= active_len {
            return Err(AutomotiveError::IndexOutOfBounds);
        }
        let shift = (quad_index % 4) * 2;
        let bits = (self.data[byte_idx] >> shift) & 0b11;
        Ok(Quad::from_bits(bits))
    }
}