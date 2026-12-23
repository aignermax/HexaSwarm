//! MAVLink checksum: CRC-16/MCRF4XX ("X.25" in the MAVLink docs), seeded with 0xFFFF, with the
//! message's CRC_EXTRA byte appended so that sender and receiver agree on the message layout.

pub const SEED: u16 = 0xFFFF;

/// Fold one byte into the running checksum.
pub fn accumulate(byte: u8, crc: u16) -> u16 {
    let mut tmp = byte ^ (crc & 0xFF) as u8;
    tmp ^= tmp << 4;
    let tmp = tmp as u16;
    (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
}

pub fn checksum(bytes: &[u8]) -> u16 {
    bytes.iter().fold(SEED, |c, &b| accumulate(b, c))
}

/// Checksum of a frame: everything after the start byte up to the payload end, then CRC_EXTRA.
pub fn frame_checksum(header_and_payload: &[u8], crc_extra: u8) -> u16 {
    accumulate(crc_extra, checksum(header_and_payload))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_the_mcrf4xx_check_value() {
        // Standard check value of CRC-16/MCRF4XX over "123456789".
        assert_eq!(checksum(b"123456789"), 0x6F91);
    }

    #[test]
    fn empty_input_is_the_seed() {
        assert_eq!(checksum(&[]), SEED);
    }
}
