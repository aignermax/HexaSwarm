//! Streaming parser behaviour: chunking, garbage, bad checksums, unknown ids, sequence counter.

#[allow(dead_code)]
#[path = "golden/vectors.rs"]
mod vectors;

use hexa_hal_px4::mavlink::*;

fn all_vectors() -> Vec<&'static [u8]> {
    vec![
        vectors::HEARTBEAT_PX4,
        vectors::ATTITUDE_QUATERNION,
        vectors::LOCAL_POSITION_NED,
        vectors::HIGHRES_IMU,
        vectors::BATTERY_STATUS,
        vectors::ESC_STATUS,
        vectors::SET_POSITION_TARGET_LOCAL_NED,
        vectors::SET_ATTITUDE_TARGET_THRUST_BODY,
        vectors::COMMAND_LONG_LAND,
        vectors::PARAM_SET,
    ]
}

#[test]
fn byte_by_byte_feeding_yields_every_frame() {
    let stream: Vec<u8> = all_vectors().concat();
    let mut p = Parser::new();
    let mut n = 0;
    for b in &stream {
        n += p.push(std::slice::from_ref(b)).len();
    }
    assert_eq!(n, 10);
    assert_eq!(p.stats(), ParserStats { frames: 10, ..Default::default() });
}

#[test]
fn resyncs_after_garbage_including_false_start_bytes() {
    let mut stream = vec![0x00, 0xFD, 0x12, 0x34, 0xFE, 0xFD, 0x05];
    stream.extend_from_slice(&[0xFD; 3]);
    stream.extend_from_slice(vectors::HEARTBEAT_PX4);
    stream.extend_from_slice(&[0x55, 0xAA, 0xFD]);
    stream.extend_from_slice(vectors::LOCAL_POSITION_NED);
    let mut p = Parser::new();
    let frames = p.push(&stream);
    let ids: Vec<u32> = frames.iter().map(|f| f.message.id()).collect();
    assert_eq!(ids, vec![0, 32], "both real frames found behind garbage");
    assert!(p.stats().skipped_bytes > 0);
}

#[test]
fn rejects_a_corrupted_frame_and_keeps_the_next() {
    let mut bad = vectors::ATTITUDE_QUATERNION.to_vec();
    bad[20] ^= 0x01;
    let mut stream = bad;
    stream.extend_from_slice(vectors::HEARTBEAT_PX4);
    let mut p = Parser::new();
    let frames = p.push(&stream);
    assert_eq!(frames.len(), 1);
    assert_eq!(frames[0].message.id(), 0);
    assert_eq!(p.stats().crc_errors, 1);
}

#[test]
fn wrong_crc_extra_is_a_checksum_error() {
    // Same bytes, checksum recomputed with a wrong CRC_EXTRA: a layout mismatch must not decode.
    let mut f = vectors::LOCAL_POSITION_NED.to_vec();
    let end = f.len() - 2;
    let crc = crc::frame_checksum(&f[1..end], 185 ^ 0xFF).to_le_bytes();
    f[end..].copy_from_slice(&crc);
    let mut p = Parser::new();
    assert!(p.push(&f).is_empty());
    assert_eq!(p.stats().crc_errors, 1);
}

#[test]
fn unknown_message_ids_are_skipped_whole() {
    // A well-formed frame of id 30 (ATTITUDE), which this codec does not implement.
    let unknown = [0xFD, 4, 0, 0, 1, 1, 1, 30, 0, 0, 1, 2, 3, 4, 0xAB, 0xCD];
    let mut stream = unknown.to_vec();
    stream.extend_from_slice(vectors::HEARTBEAT_PX4);
    let mut p = Parser::new();
    assert_eq!(p.push(&stream).len(), 1);
    assert_eq!(p.stats().unknown, 1);
}

#[test]
fn signed_frames_skip_the_signature() {
    let mut signed = vectors::HEARTBEAT_PX4.to_vec();
    signed[2] = 0x01;
    // incompat_flags is covered by the checksum: recompute it, then append a dummy signature.
    let end = signed.len() - 2;
    let crc = crc::frame_checksum(&signed[1..end], 50).to_le_bytes();
    signed[end..].copy_from_slice(&crc);
    signed.extend_from_slice(&[0x11; 13]);
    signed.extend_from_slice(vectors::LOCAL_POSITION_NED);
    let frames = Parser::new().push(&signed);
    assert_eq!(frames.iter().map(|f| f.message.id()).collect::<Vec<_>>(), vec![0, 32]);
}

#[test]
fn unknown_incompat_flags_are_dropped() {
    let mut f = vectors::HEARTBEAT_PX4.to_vec();
    f[2] = 0x02;
    assert!(Parser::new().push(&f).is_empty());
}

#[test]
fn sequence_counter_increments_and_wraps() {
    let mut enc = Encoder::new(1, 191).with_seq(254);
    let hb = Message::Heartbeat(Heartbeat::default());
    let seqs: Vec<u8> = (0..3).map(|_| enc.encode(&hb)[4]).collect();
    assert_eq!(seqs, vec![254, 255, 0]);
}

#[test]
fn all_zero_payload_keeps_one_byte() {
    let mut enc = Encoder::new(1, 1);
    let bytes = enc.encode(&Message::LocalPositionNed(LocalPositionNed::default()));
    assert_eq!(bytes[1], 1);
    let f = Parser::new().push(&bytes)[0];
    assert_eq!(f.message, Message::LocalPositionNed(LocalPositionNed::default()));
}

#[test]
fn round_trip_with_chunk_boundaries_everywhere() {
    let stream: Vec<u8> = all_vectors().concat();
    for split in 1..stream.len() {
        let mut p = Parser::new();
        let n = p.push(&stream[..split]).len() + p.push(&stream[split..]).len();
        assert_eq!(n, 10, "split at {split}");
    }
}
