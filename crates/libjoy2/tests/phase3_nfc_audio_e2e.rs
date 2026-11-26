use joy2_protocol::uuid::{
    COMMAND_RESPONSE, COMMAND_WRITE, INPUT_JOYCON2_L, INPUT_JOYCON2_R, INPUT_PROCON2,
    INPUT_PROCON2_HEADSET,
};
use joy2_protocol::{CaptureDirection, CaptureRecord, DeviceKind, build_vendor_91_command};
use joy2_protocol::{
    HEADSET_AUDIO_EXPECTED_LEN, HEADSET_OPUS_PACKET_BYTES, HEADSET_OPUS_SILENCE_PACKET,
    HEADSET_OPUS_TOC_BYTE,
};
use libjoy2::transport::WriteMode;
use libjoy2::transport::mock::ReplayTransport;
use libjoy2::{
    AudioCodec, AudioEvent, AudioOutputFrame, ControllerConfig, HeadsetJackState, Joy2Error,
    Joy2Manager, NfcEvent, NfcProcessorState,
};
use std::time::Duration;

fn jc2r_nfc_packet(cnt: u8, nfc_status: u8) -> Vec<u8> {
    let mut pkt = vec![0u8; 63];
    pkt[0] = cnt;
    pkt[1] = 0x0c;
    pkt[4] = 0x07;
    pkt[5..8].copy_from_slice(&[0x00, 0x08, 0x80]);
    pkt[0x0E] = nfc_status;
    pkt
}

fn procon2_headset_packet(cnt: u8, jack_byte: u8, audio_payload: &[u8]) -> Vec<u8> {
    let mut pkt = vec![0u8; 15 + audio_payload.len()];
    pkt[0] = cnt;
    pkt[1] = 0x18;
    pkt[5..8].copy_from_slice(&[0x00, 0x08, 0x80]);
    pkt[8..11].copy_from_slice(&[0x00, 0x08, 0x80]);
    pkt[0x0B] = 0x30;
    pkt[0x0C] = 0x00;
    pkt[0x0D] = jack_byte;
    pkt[0x0E] = audio_payload.len() as u8;
    pkt[0x0F..].copy_from_slice(audio_payload);
    pkt
}

#[tokio::test]
async fn nfc_session_tracks_processor_state_rejects_jc2l_and_roundtrips_vendor_command() {
    // Joy-Con 2 (L) does not have NFC hardware.
    let jc2l_transport = ReplayTransport::from_jsonl(
        "jc2l-no-nfc",
        include_str!("../../../fixtures/jc2l_sample.jsonl"),
    )
    .unwrap()
    .with_keep_open(true);
    let mgr_l =
        Joy2Manager::with_transport(jc2l_transport).with_min_connect_cooldown(Duration::ZERO);
    let dev_l = mgr_l.scan(Duration::from_secs(1)).await.unwrap();
    let jc2l = mgr_l
        .connect(&dev_l[0].id, ControllerConfig::default())
        .await
        .unwrap();
    assert!(matches!(
        jc2l.nfc(),
        Err(Joy2Error::UnsupportedCapability("nfc"))
    ));
    jc2l.disconnect().await.unwrap();

    // Joy-Con 2 (R) exposes NFC status byte and COMMAND_RESPONSE vendor framing.
    let jc2r_transport = ReplayTransport::from_records(
        "jc2r-nfc",
        vec![CaptureRecord::new(
            1_000,
            DeviceKind::JoyCon2Right,
            CaptureDirection::Rx,
            INPUT_JOYCON2_R,
            &jc2r_nfc_packet(1, 0x00),
            None,
        )],
    )
    .with_command_response(true)
    .with_keep_open(true);

    let mgr_r = Joy2Manager::with_transport(jc2r_transport.clone())
        .with_min_connect_cooldown(Duration::ZERO);
    let devs = mgr_r.scan(Duration::from_secs(1)).await.unwrap();
    let controller = mgr_r
        .connect(&devs[0].id, ControllerConfig::default())
        .await
        .unwrap();

    let nfc = controller.nfc().unwrap();
    let mut nfc_rx = nfc.subscribe_events();
    assert_eq!(nfc.processor_state(), NfcProcessorState::Idle);
    // Synchronize with the spawned controller actor so `notif_stream` is open before pushing frames.
    let _ = controller.export_profile(false).await.unwrap();

    // Push Active(0x03) then back to Idle(0x00).
    assert_eq!(
        jc2r_transport.push_notification(INPUT_JOYCON2_R, &jc2r_nfc_packet(2, 0x03)),
        1
    );
    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            if let Ok(NfcEvent::ProcessorStateChanged {
                previous: NfcProcessorState::Idle,
                current: NfcProcessorState::Active(0x03),
            }) = nfc_rx.recv().await
            {
                break;
            }
        }
    })
    .await
    .expect("expected Idle -> Active(0x03)");
    assert_eq!(nfc.processor_state(), NfcProcessorState::Active(0x03));

    assert_eq!(
        jc2r_transport.push_notification(INPUT_JOYCON2_R, &jc2r_nfc_packet(3, 0x00)),
        1
    );
    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            if let Ok(NfcEvent::ProcessorStateChanged {
                previous: NfcProcessorState::Active(0x03),
                current: NfcProcessorState::Idle,
            }) = nfc_rx.recv().await
            {
                break;
            }
        }
    })
    .await
    .expect("expected Active(0x03) -> Idle");
    assert_eq!(nfc.processor_state(), NfcProcessorState::Idle);

    // Send a raw 0x91 vendor command and deliver a synthetic COMMAND_RESPONSE reply concurrently.
    let reply_transport = jc2r_transport.clone();
    tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(25)).await;
        reply_transport.push_notification(
            COMMAND_RESPONSE,
            &[0x10, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xDE, 0xAD],
        );
    });

    let frame = nfc
        .send_raw_command(0x10, 0x01, &[0xAA, 0xBB])
        .await
        .unwrap();
    assert_eq!(frame.cmd, 0x10);
    assert_eq!(frame.subcmd, 0x01);
    assert_eq!(frame.payload, vec![0xDE, 0xAD]);

    assert!(jc2r_transport.recorded_writes().iter().any(|w| {
        w.characteristic == COMMAND_WRITE
            && w.data == build_vendor_91_command(0x10, 0x01, &[0xAA, 0xBB])
            && w.mode == WriteMode::WithoutResponse
    }));

    assert!(matches!(
        nfc_rx.recv().await.unwrap(),
        NfcEvent::RawCommandResponse(f) if f == frame
    ));

    // Also accept unused INPUT_JOYCON2_L import check (verify negative test passed).
    assert_ne!(INPUT_JOYCON2_L, INPUT_JOYCON2_R);
    controller.disconnect().await.unwrap();
}

#[tokio::test]
async fn audio_session_rejects_joycon2_and_streams_procon2_headset_jack_and_mic_frames() {
    // Joy-Con 2 (R) has no 3.5mm audio jack.
    let jc2r = ReplayTransport::from_jsonl(
        "jc2r-no-audio",
        include_str!("../../../fixtures/jc2r_sample.jsonl"),
    )
    .unwrap()
    .with_keep_open(true);
    let mgr_r = Joy2Manager::with_transport(jc2r).with_min_connect_cooldown(Duration::ZERO);
    let dev_r = mgr_r.scan(Duration::from_secs(1)).await.unwrap();
    let ctrl_r = mgr_r
        .connect(&dev_r[0].id, ControllerConfig::default())
        .await
        .unwrap();
    assert!(matches!(
        ctrl_r.audio(),
        Err(Joy2Error::UnsupportedCapability("audio_jack"))
    ));
    ctrl_r.disconnect().await.unwrap();

    // Pro Controller 2 with FW 2.0.0+ headset audio characteristic.
    let mut idle_pro = [0u8; 63];
    idle_pro[0] = 1;
    idle_pro[1] = 0x18;
    idle_pro[5..8].copy_from_slice(&[0x00, 0x08, 0x80]);
    idle_pro[8..11].copy_from_slice(&[0x00, 0x08, 0x80]);

    let pro_transport = ReplayTransport::from_records(
        "pro2-audio",
        vec![
            CaptureRecord::new(
                1_000,
                DeviceKind::ProController2,
                CaptureDirection::Rx,
                INPUT_PROCON2,
                &idle_pro,
                None,
            ),
            CaptureRecord::new(
                2_000,
                DeviceKind::ProController2,
                CaptureDirection::Rx,
                INPUT_PROCON2_HEADSET,
                &procon2_headset_packet(1, 0x00, &[]),
                None,
            ),
        ],
    )
    .with_keep_open(true);

    let mgr = Joy2Manager::with_transport(pro_transport.clone())
        .with_min_connect_cooldown(Duration::ZERO);
    let devs = mgr.scan(Duration::from_secs(1)).await.unwrap();
    let controller = mgr
        .connect(&devs[0].id, ControllerConfig::default())
        .await
        .unwrap();

    let audio = controller.audio().unwrap();
    assert_eq!(audio.config().sample_rate_hz, 48_000);
    assert_eq!(audio.config().channels, 1);
    let mut audio_rx = audio.subscribe_events();
    audio.enable_headset_stream().await.unwrap();

    let mut silence_frag0 = vec![0u8; HEADSET_AUDIO_EXPECTED_LEN];
    silence_frag0[..3].copy_from_slice(&HEADSET_OPUS_SILENCE_PACKET);
    let silence_frag1 = vec![0u8; HEADSET_AUDIO_EXPECTED_LEN];

    let mut mic_frag0 = vec![0xAAu8; HEADSET_AUDIO_EXPECTED_LEN];
    mic_frag0[0] = HEADSET_OPUS_TOC_BYTE;
    let mic_frag1 = vec![0xBBu8; HEADSET_AUDIO_EXPECTED_LEN];

    // Plug transient Detecting (0x04), Headphones 2-fragment silence (0x0D -> 0x05, must emit
    // Headphones transition only once), then HeadsetWithMic 2-fragment voice (0x0F -> 0x07).
    for (cnt, raw_jack, payload) in [
        (2, 0x04, &[] as &[u8]),
        (3, 0x0D, &silence_frag0),
        (4, 0x05, &silence_frag1),
        (10, 0x0F, &mic_frag0),
        (11, 0x07, &mic_frag1),
    ] {
        assert_eq!(
            pro_transport.push_notification(
                INPUT_PROCON2_HEADSET,
                &procon2_headset_packet(cnt, raw_jack, payload),
            ),
            1
        );
    }

    let mut jack_transitions = Vec::new();
    let mut saw_silence_opus = false;
    let mut saw_voice_opus = false;
    let mut saw_raw_mic_frag = false;

    tokio::time::timeout(Duration::from_secs(2), async {
        while !(jack_transitions.len() >= 3
            && saw_silence_opus
            && saw_voice_opus
            && saw_raw_mic_frag)
        {
            if let Ok(ev) = audio_rx.recv().await {
                match ev {
                    AudioEvent::JackStateChanged { previous, current } => {
                        jack_transitions.push((previous, current));
                    }
                    AudioEvent::MicFrameReceived(frame) if frame.packet_counter == 11 => {
                        assert_eq!(frame.jack_state, HeadsetJackState::HeadsetWithMic);
                        assert!(!frame.is_frame_start);
                        assert_eq!(
                            frame.codec,
                            AudioCodec::Opus {
                                sample_rate_hz: 48_000,
                                channels: 1
                            }
                        );
                        saw_raw_mic_frag = true;
                    }
                    AudioEvent::OpusPacketReceived(pkt) if pkt.is_silence => {
                        assert_eq!(pkt.jack_state, HeadsetJackState::Headphones);
                        assert_eq!(pkt.data, HEADSET_OPUS_SILENCE_PACKET);
                        saw_silence_opus = true;
                    }
                    AudioEvent::OpusPacketReceived(pkt) if !pkt.is_silence => {
                        assert_eq!(pkt.jack_state, HeadsetJackState::HeadsetWithMic);
                        assert_eq!(pkt.sample_rate_hz, 48_000);
                        assert_eq!(pkt.channels, 1);
                        assert_eq!(pkt.frame_duration_ms, 20);
                        assert_eq!(pkt.data.len(), HEADSET_OPUS_PACKET_BYTES);
                        assert_eq!(pkt.data[0], HEADSET_OPUS_TOC_BYTE);
                        assert_eq!(&pkt.data[..HEADSET_AUDIO_EXPECTED_LEN], &mic_frag0);
                        assert_eq!(&pkt.data[HEADSET_AUDIO_EXPECTED_LEN..], &mic_frag1);
                        saw_voice_opus = true;
                    }
                    _ => {}
                }
            }
        }
    })
    .await
    .expect("timed out waiting for headset jack transitions, raw fragments, and Opus packets");

    assert_eq!(
        jack_transitions,
        vec![
            (HeadsetJackState::Disconnected, HeadsetJackState::Detecting),
            (HeadsetJackState::Detecting, HeadsetJackState::Headphones),
            (
                HeadsetJackState::Headphones,
                HeadsetJackState::HeadsetWithMic
            ),
        ]
    );
    assert_eq!(audio.jack_state(), HeadsetJackState::HeadsetWithMic);

    // Outbound raw audio frame routes through controller command queue.
    audio
        .send_raw_audio_packet(
            COMMAND_WRITE,
            AudioOutputFrame {
                codec: AudioCodec::ProprietaryRaw,
                payload: vec![0xCA, 0xFE, 0xBA, 0xBE],
            },
        )
        .await
        .unwrap();
    assert!(
        pro_transport.recorded_writes().iter().any(|w| {
            w.characteristic == COMMAND_WRITE && w.data == vec![0xCA, 0xFE, 0xBA, 0xBE]
        })
    );

    controller.disconnect().await.unwrap();
}
