use crate::util::{
    connect_single_controller, format_vendor_response, open_capture_writer, parse_hex_u8,
    parse_nfc_cmd_spec, write_capture_record,
};
use joy2_protocol::uuid::INPUT_PROCON2_HEADSET;
use joy2_protocol::{
    CaptureDirection, FeatureMask, NdefRecord, NfcUid, Ntag215Image, encode_ogg_opus_mono_48khz,
    parse_ndef_message,
};
use libjoy2::{AudioEvent, ControllerConfig, HeadsetJackState, Joy2Error, NfcEvent};
use std::fs;
use std::io::Write;
use std::path::PathBuf;
use std::time::{Duration, Instant};

pub(crate) struct NfcOptions {
    pub id: Option<String>,
    pub scan_timeout_secs: u64,
    pub parse_dump: Option<PathBuf>,
    pub enable_features: Option<String>,
    pub send_cmds: Vec<String>,
    pub duration_secs: Option<u64>,
}

pub(crate) struct AudioOptions {
    pub id: Option<String>,
    pub scan_timeout_secs: u64,
    pub enable_features: Option<String>,
    pub capture_path: Option<PathBuf>,
    pub record_opus_path: Option<PathBuf>,
    pub duration_secs: Option<u64>,
    pub verbose_frames: bool,
}

pub(crate) async fn cmd_nfc(opts: NfcOptions) -> Result<(), Joy2Error> {
    let enable_mask = opts
        .enable_features
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?
        .map(FeatureMask::from_bits_retain);
    let send_specs = opts
        .send_cmds
        .iter()
        .map(|s| parse_nfc_cmd_spec(s))
        .collect::<Result<Vec<_>, _>>()
        .map_err(Joy2Error::Transport)?;

    if let Some(dump_path) = opts.parse_dump.as_deref() {
        let raw = fs::read(dump_path).map_err(|e| {
            Joy2Error::Transport(format!("failed to read {}: {e}", dump_path.display()))
        })?;
        let img =
            Ntag215Image::from_bytes(&raw).map_err(|e| Joy2Error::Transport(e.to_string()))?;
        let uid =
            NfcUid::from_slice(&img.uid()).map_err(|e| Joy2Error::Transport(e.to_string()))?;
        println!("\n=== NTAG215 Dump ({}) ===", dump_path.display());
        println!(
            "UID            : {uid} (BCC valid: {})",
            img.verify_uid_bcc()
        );
        if let Some(pwd) = uid.amiibo_write_password() {
            println!("Write Password : {}", hex::encode(pwd));
        }
        println!(
            "CC (Page 3)    : {}",
            hex::encode(img.capability_container())
        );
        if let Some(amiibo) = img.amiibo_model_id() {
            println!(
                "Amiibo Model   : {} (char={:#06x} var={:#04x} type={:#04x} model={:#06x} series={:#04x})",
                amiibo.hex_id(),
                amiibo.character_id(),
                amiibo.variant(),
                amiibo.figure_type(),
                amiibo.model_number(),
                amiibo.series(),
            );
        } else {
            println!("Amiibo Model   : none/blank");
        }
        match img.read_ndef_payload() {
            Ok(Some(ndef_bytes)) => {
                println!("NDEF TLV Bytes : {} bytes", ndef_bytes.len());
                match parse_ndef_message(&ndef_bytes) {
                    Ok(records) => {
                        println!("NDEF Records   : {}", records.len());
                        for (idx, rec) in records.iter().enumerate() {
                            print_ndef_record(idx, rec);
                        }
                    }
                    Err(err) => println!("NDEF Parse Err : {err}"),
                }
            }
            Ok(None) => println!("NDEF TLV Bytes : none"),
            Err(err) => println!("NDEF TLV Err   : {err}"),
        }
        return Ok(());
    }

    let Some(controller) = connect_single_controller(
        opts.id.as_deref(),
        opts.scan_timeout_secs,
        ControllerConfig::default(),
    )
    .await?
    else {
        return Ok(());
    };

    println!(
        "Connected: {} | capabilities: nfc={}",
        controller.kind(),
        controller.capabilities().has_nfc
    );

    let nfc = match controller.nfc() {
        Ok(session) => session,
        Err(err) => {
            let _ = controller.sleep_and_disconnect().await;
            return Err(err);
        }
    };

    let mut events = nfc.subscribe_events();
    if let Some(mask) = enable_mask {
        println!("Activating feature mask {:#04x}...", mask.bits());
        if let Err(err) = controller.set_feature_mask(mask).await {
            let _ = controller.sleep_and_disconnect().await;
            return Err(err);
        }
    }

    println!("Initial NFC processor state: {:?}", nfc.processor_state());
    for (cmd, subcmd, payload) in send_specs {
        println!(
            "Sending 0x91 vendor cmd={cmd:#04x} subcmd={subcmd:#04x} payload={}...",
            if payload.is_empty() {
                "<empty>".to_owned()
            } else {
                hex::encode(&payload)
            }
        );
        match nfc.send_raw_command(cmd, subcmd, &payload).await {
            Ok(resp) => println!("[NFC-RESP] {}", format_vendor_response(&resp)),
            Err(err) => eprintln!("[NFC-ERR]  {err}"),
        }
    }

    println!("Monitoring NFC events... (press Ctrl-C to stop)\n");
    let deadline = opts
        .duration_secs
        .map(|s| tokio::time::Instant::now() + Duration::from_secs(s));
    let mut ctrl_c = std::pin::pin!(tokio::signal::ctrl_c());

    loop {
        tokio::select! {
            _ = &mut ctrl_c => {
                println!("\nCtrl-C received, shutting down...");
                break;
            }
            _ = async {
                if let Some(dl) = deadline {
                    tokio::time::sleep_until(dl).await;
                } else {
                    std::future::pending::<()>().await;
                }
            } => {
                println!("\nDuration elapsed, disconnecting...");
                break;
            }
            ev = events.recv() => {
                match ev {
                    Ok(NfcEvent::ProcessorStateChanged { previous, current }) => {
                        println!("[NFC-STATE] {previous:?} -> {current:?}");
                    }
                    Ok(NfcEvent::TagDetected { uid, amiibo_id }) => {
                        let model = amiibo_id.map_or_else(|| "none".to_owned(), |id| id.hex_id());
                        println!("[NFC-TAG]   uid={uid} amiibo={model}");
                    }
                    Ok(NfcEvent::TagRemoved) => {
                        println!("[NFC-TAG]   removed");
                    }
                    Ok(_) => {}
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(skipped)) => {
                        eprintln!("[NFC-WARN]  dropped {skipped} event(s)");
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }

    controller.sleep_and_disconnect().await?;
    Ok(())
}

fn print_ndef_record(index: usize, rec: &NdefRecord) {
    if let Some((lang, text)) = rec.as_text() {
        println!("  [{index}] Text ({lang}): {text:?}");
    } else if let Some(uri) = rec.as_uri() {
        println!("  [{index}] URI: {uri}");
    } else {
        println!(
            "  [{index}] {:?} type={} payload={}",
            rec.tnf,
            String::from_utf8_lossy(&rec.record_type),
            hex::encode(&rec.payload)
        );
    }
}

pub(crate) async fn cmd_audio(opts: AudioOptions) -> Result<(), Joy2Error> {
    let enable_mask = opts
        .enable_features
        .as_deref()
        .map(parse_hex_u8)
        .transpose()
        .map_err(Joy2Error::Transport)?
        .map(FeatureMask::from_bits_retain);

    let Some(controller) = connect_single_controller(
        opts.id.as_deref(),
        opts.scan_timeout_secs,
        ControllerConfig::default(),
    )
    .await?
    else {
        return Ok(());
    };

    let kind = controller.kind();
    println!("Connected: {kind} (experimental ProCon 2 headset audio probe)");

    let audio = match controller.audio() {
        Ok(session) => session,
        Err(err) => {
            let _ = controller.sleep_and_disconnect().await;
            return Err(err);
        }
    };

    let mut events = audio.subscribe_events();
    if let Err(err) = audio.enable_headset_stream().await {
        let _ = controller.sleep_and_disconnect().await;
        return Err(err);
    }
    if let Some(mask) = enable_mask {
        println!("Activating feature mask {:#04x}...", mask.bits());
        if let Err(err) = controller.set_feature_mask(mask).await {
            let _ = controller.sleep_and_disconnect().await;
            return Err(err);
        }
    }

    if let Some(path) = opts.capture_path.as_deref()
        && path.exists()
    {
        println!("Note: overwriting existing file {}", path.display());
    }
    if let Some(path) = opts.record_opus_path.as_deref()
        && path.exists()
    {
        println!("Note: overwriting existing file {}", path.display());
    }
    let mut writer = match open_capture_writer(opts.capture_path.as_deref()) {
        Ok(w) => w,
        Err(err) => {
            let _ = controller.sleep_and_disconnect().await;
            return Err(err);
        }
    };

    let cfg = audio.config();
    println!(
        "Initial jack={:?} | config: {}Hz ch={} mic={} | subscribed to {INPUT_PROCON2_HEADSET}",
        audio.jack_state(),
        cfg.sample_rate_hz,
        cfg.channels,
        cfg.mic_enabled
    );
    println!("Monitoring ProCon 2 headset audio events... (press Ctrl-C to stop)\n");

    let start = Instant::now();
    let deadline = opts
        .duration_secs
        .map(|s| tokio::time::Instant::now() + Duration::from_secs(s));
    let mut ctrl_c = std::pin::pin!(tokio::signal::ctrl_c());
    let mut frame_count: u64 = 0;
    let mut opus_count: u64 = 0;
    let mut recorded_opus_packets: Vec<Vec<u8>> = Vec::new();

    loop {
        tokio::select! {
            _ = &mut ctrl_c => {
                println!("\nCtrl-C received, shutting down...");
                break;
            }
            _ = async {
                if let Some(dl) = deadline {
                    tokio::time::sleep_until(dl).await;
                } else {
                    std::future::pending::<()>().await;
                }
            } => {
                println!("\nDuration elapsed, disconnecting...");
                break;
            }
            ev = events.recv() => {
                match ev {
                    Ok(AudioEvent::JackStateChanged { previous, current }) => {
                        println!("[AUDIO-JACK] {previous:?} -> {current:?}");
                    }
                    Ok(AudioEvent::MicFrameReceived(frame)) => {
                        frame_count += 1;
                        let non_zero = frame.payload.iter().filter(|&&b| b != 0).count();
                        write_capture_record(
                            writer.as_mut(),
                            start,
                            kind,
                            CaptureDirection::Rx,
                            INPUT_PROCON2_HEADSET,
                            &frame.payload,
                            &format!(
                                "audio_payload cnt={} jack={:?} raw={:#04x} start={} nfc={:#04x} len={}",
                                frame.packet_counter,
                                frame.jack_state,
                                frame.raw_jack_byte,
                                frame.is_frame_start,
                                frame.nfc_state,
                                frame.payload.len()
                            ),
                        )?;
                        if opts.verbose_frames {
                            println!(
                                "[AUDIO-FRAG] #{frame_count} cnt={} jack={:?} raw={:#04x} start={} len={} non_zero={} hex={}",
                                frame.packet_counter,
                                frame.jack_state,
                                frame.raw_jack_byte,
                                frame.is_frame_start,
                                frame.payload.len(),
                                non_zero,
                                hex::encode(&frame.payload),
                            );
                        }
                    }
                    Ok(AudioEvent::OpusPacketReceived(pkt)) => {
                        opus_count += 1;
                        if opts.record_opus_path.is_some()
                            && pkt.jack_state == HeadsetJackState::HeadsetWithMic
                        {
                            recorded_opus_packets.push(pkt.data.clone());
                        }
                        if opts.verbose_frames || !pkt.is_silence || opus_count % 25 == 1 {
                            println!(
                                "[AUDIO-OPUS] #{opus_count} jack={:?} silence={} len={} hex={}",
                                pkt.jack_state,
                                pkt.is_silence,
                                pkt.data.len(),
                                hex::encode(&pkt.data),
                            );
                        }
                    }
                    Ok(_) => {}
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(skipped)) => {
                        eprintln!("[AUDIO-WARN] dropped {skipped} frame(s)");
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }

    if let Some(mut w) = writer {
        w.flush()
            .map_err(|e| Joy2Error::Transport(format!("failed to flush capture file: {e}")))?;
    }
    if let Some(opus_path) = opts.record_opus_path.as_deref() {
        if let Some(parent) = opus_path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent).map_err(|e| {
                Joy2Error::Transport(format!("failed to create {}: {e}", parent.display()))
            })?;
        }
        let packet_refs: Vec<&[u8]> = recorded_opus_packets.iter().map(Vec::as_slice).collect();
        let ogg = encode_ogg_opus_mono_48khz(&packet_refs);
        fs::write(opus_path, &ogg).map_err(|e| {
            Joy2Error::Transport(format!("failed to write {}: {e}", opus_path.display()))
        })?;
        let secs = recorded_opus_packets.len() as f64 * 0.02;
        println!(
            "Saved {} Opus mic packet(s) ({secs:.2}s @ 48kHz mono, {} bytes) to {}",
            recorded_opus_packets.len(),
            ogg.len(),
            opus_path.display()
        );
    }
    println!("Captured {frame_count} raw fragment(s), {opus_count} assembled Opus packet(s).");
    controller.sleep_and_disconnect().await?;
    Ok(())
}
