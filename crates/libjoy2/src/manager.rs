//! Top-level [`Joy2Manager`] orchestrating BLE scanning, cooldown checks, and connections.

use crate::controller::{Controller, ControllerConfig, ControllerEvent, ReconnectFn};
use crate::error::Joy2Error;
use crate::hub::{HotplugConfig, HotplugEvent, HotplugWatcher};
use crate::transport::{
    BleConnection, BleScanner, CharProperties, DeviceId, DiscoveredDevice, DiscoveryStream,
    GattProfile, ScanFilter, Transport,
};
use futures::StreamExt;
use joy2_protocol::DeviceKind;
use joy2_protocol::uuid::{
    COMMAND_RESPONSE, COMMAND_WRITE, INPUT_PROCON2_HEADSET, PRIMARY_SERVICE,
    infer_kind_from_characteristics, input_uuid_for, is_known_input_uuid,
};
use std::collections::HashMap;
use std::sync::{Arc, Mutex as StdMutex};
use std::time::{Duration, Instant};
use tokio::sync::{Mutex as AsyncMutex, broadcast, mpsc};
use uuid::Uuid;

const DEFAULT_CONNECT_COOLDOWN: Duration = Duration::from_millis(1_000);

/// Entry point for discovering and connecting to Nintendo Switch 2 controllers (Joy-Con 2 / Pro Controller 2).
#[doc(alias = "joycon2")]
#[doc(alias = "Joy-Con 2")]
#[doc(alias = "switch2")]
pub struct Joy2Manager<T: Transport> {
    transport: Arc<T>,
    scanner: Arc<AsyncMutex<Option<T::Scanner>>>,
    discovered_kinds: Arc<StdMutex<HashMap<DeviceId, DeviceKind>>>,
    last_connect_attempts: Arc<StdMutex<HashMap<DeviceId, Instant>>>,
    min_connect_cooldown: Duration,
}

#[cfg(any(
    feature = "ble-btleplug",
    all(target_os = "macos", feature = "ble-corebluetooth")
))]
impl Joy2Manager<crate::transport::DefaultTransport> {
    /// Creates a [`Joy2Manager`] backed by the platform's default BLE transport
    /// (`CoreBluetoothTransport` on macOS when `ble-corebluetooth` is enabled,
    /// or `BtleplugTransport` on Windows/Linux and `ble-btleplug`-only builds).
    pub async fn new() -> Result<Self, Joy2Error> {
        let transport = crate::transport::DefaultTransport::new();
        let scanner = transport.scanner().await?;
        Ok(Self {
            transport: Arc::new(transport),
            scanner: Arc::new(AsyncMutex::new(Some(scanner))),
            discovered_kinds: Arc::new(StdMutex::new(HashMap::new())),
            last_connect_attempts: Arc::new(StdMutex::new(HashMap::new())),
            min_connect_cooldown: DEFAULT_CONNECT_COOLDOWN,
        })
    }
}

impl<T: Transport> Joy2Manager<T> {
    /// Creates a [`Joy2Manager`] with a custom [`Transport`] (e.g. [`ReplayTransport`](crate::transport::mock::ReplayTransport)).
    #[must_use]
    pub fn with_transport(transport: T) -> Self {
        Self {
            transport: Arc::new(transport),
            scanner: Arc::new(AsyncMutex::new(None)),
            discovered_kinds: Arc::new(StdMutex::new(HashMap::new())),
            last_connect_attempts: Arc::new(StdMutex::new(HashMap::new())),
            min_connect_cooldown: DEFAULT_CONNECT_COOLDOWN,
        }
    }

    /// Overrides the minimum cooldown enforced between rapid connection attempts to the same device.
    #[must_use]
    pub fn with_min_connect_cooldown(mut self, cooldown: Duration) -> Self {
        self.min_connect_cooldown = cooldown;
        self
    }

    /// Starts a background [`HotplugWatcher`] scanning continuously for newly connected or
    /// button-woken Switch 2 controllers.
    #[must_use]
    pub fn watch_hotplug(
        self: &Arc<Self>,
        config: HotplugConfig,
    ) -> (HotplugWatcher, mpsc::Receiver<HotplugEvent>) {
        HotplugWatcher::spawn(Arc::clone(self), config)
    }

    /// Scans for Switch 2 controller candidates for `timeout`.
    pub async fn scan(&self, timeout: Duration) -> Result<Vec<DiscoveredDevice>, Joy2Error> {
        self.scan_with_filter(ScanFilter::default(), timeout).await
    }

    /// Scans for BLE peripherals matching `filter` for `timeout`.
    pub async fn scan_with_filter(
        &self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<Vec<DiscoveredDevice>, Joy2Error> {
        let mut scanner_guard = self.scanner.lock().await;
        if scanner_guard.is_none() {
            *scanner_guard = Some(self.transport.scanner().await?);
        }
        let scanner = scanner_guard
            .as_mut()
            .expect("scanner initialized immediately above");
        let devices = scanner.discover(filter, timeout).await?;

        {
            let mut cache = self
                .discovered_kinds
                .lock()
                .expect("discovered_kinds mutex poisoned");
            for dev in &devices {
                cache.insert(dev.id.clone(), dev.kind);
            }
        }

        Ok(devices)
    }

    /// Streams discovered Switch 2 controller candidates in real time until `timeout` elapses.
    ///
    /// Unlike [`Joy2Manager::scan_with_filter`], peripherals are yielded immediately as their BLE
    /// advertisements arrive so callers can connect without waiting for the entire timeout.
    pub async fn scan_stream(
        &self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<DiscoveryStream, Joy2Error> {
        let raw_stream = {
            let mut scanner_guard = self.scanner.lock().await;
            if scanner_guard.is_none() {
                *scanner_guard = Some(self.transport.scanner().await?);
            }
            let scanner = scanner_guard
                .as_mut()
                .expect("scanner initialized immediately above");
            scanner.discover_stream(filter, timeout).await?
        };
        let cache = Arc::clone(&self.discovered_kinds);
        let mapped = raw_stream.map(move |dev| {
            cache
                .lock()
                .expect("discovered_kinds mutex poisoned")
                .insert(dev.id.clone(), dev.kind);
            dev
        });
        Ok(Box::pin(mapped))
    }

    /// Stops any active BLE scan started by this manager.
    pub async fn stop_scan(&self) -> Result<(), Joy2Error> {
        let mut scanner_guard = self.scanner.lock().await;
        if let Some(scanner) = scanner_guard.as_mut() {
            scanner.stop_scan().await?;
        }
        Ok(())
    }

    /// Scans up to `timeout` and returns immediately on the first device satisfying `predicate`.
    pub async fn scan_first_matching<F>(
        &self,
        filter: ScanFilter,
        timeout: Duration,
        mut predicate: F,
    ) -> Result<DiscoveredDevice, Joy2Error>
    where
        F: FnMut(&DiscoveredDevice) -> bool,
    {
        let mut stream = self.scan_stream(filter, timeout).await?;
        let mut found = None;
        while let Some(dev) = stream.next().await {
            if predicate(&dev) {
                found = Some(dev);
                break;
            }
        }
        drop(stream);
        let _ = self.stop_scan().await;
        found.ok_or_else(|| {
            Joy2Error::DeviceNotFound(
                "no matching Switch 2 controller discovered before scan timeout".into(),
            )
        })
    }

    /// Scans up to `timeout` and returns immediately on the first matching device.
    pub async fn scan_first(
        &self,
        filter: ScanFilter,
        timeout: Duration,
    ) -> Result<DiscoveredDevice, Joy2Error> {
        self.scan_first_matching(filter, timeout, |_| true).await
    }

    /// Scans up to `timeout`, connecting immediately to the first device satisfying `predicate`.
    pub async fn connect_first_matching<F>(
        &self,
        filter: ScanFilter,
        timeout: Duration,
        predicate: F,
        config: ControllerConfig,
    ) -> Result<
        (
            DiscoveredDevice,
            Controller,
            broadcast::Receiver<ControllerEvent>,
        ),
        Joy2Error,
    >
    where
        F: FnMut(&DiscoveredDevice) -> bool,
    {
        let dev = self.scan_first_matching(filter, timeout, predicate).await?;
        let (controller, events) = self.connect_with_events(&dev.id, config).await?;
        Ok((dev, controller, events))
    }

    /// Scans up to `timeout`, connecting immediately as soon as any matching controller is seen.
    pub async fn connect_first(
        &self,
        filter: ScanFilter,
        timeout: Duration,
        config: ControllerConfig,
    ) -> Result<
        (
            DiscoveredDevice,
            Controller,
            broadcast::Receiver<ControllerEvent>,
        ),
        Joy2Error,
    > {
        self.connect_first_matching(filter, timeout, |_| true, config)
            .await
    }

    /// Connects to `id` and starts the controller input pipeline.
    pub async fn connect(
        &self,
        id: &DeviceId,
        config: ControllerConfig,
    ) -> Result<Controller, Joy2Error> {
        let (controller, _) = self.connect_with_events(id, config).await?;
        Ok(controller)
    }

    /// Connects to `id` and returns both [`Controller`] and an initial event receiver
    /// subscribed before the actor starts consuming notifications (preventing startup drops).
    pub async fn connect_with_events(
        &self,
        id: &DeviceId,
        config: ControllerConfig,
    ) -> Result<(Controller, broadcast::Receiver<ControllerEvent>), Joy2Error> {
        self.enforce_connect_cooldown(id)?;

        let mut conn = {
            let mut scanner_guard = self.scanner.lock().await;
            if scanner_guard.is_none() {
                *scanner_guard = Some(self.transport.scanner().await?);
            }
            let scanner = scanner_guard
                .as_ref()
                .expect("scanner initialized immediately above");
            scanner.connect(id).await?
        };

        let init = async {
            let profile = conn.discover_gatt().await?;
            let inferred = infer_kind_from_characteristics(&profile.characteristic_uuids());
            let fallback = self
                .discovered_kinds
                .lock()
                .expect("discovered_kinds mutex poisoned")
                .get(id)
                .copied()
                .unwrap_or(DeviceKind::Unknown);
            let kind = if inferred != DeviceKind::Unknown {
                inferred
            } else {
                fallback
            };

            let input_uuid = select_primary_input_uuid(&profile, kind).ok_or_else(|| {
                Joy2Error::HandshakeFailed("no subscribable input characteristic found".into())
            })?;
            conn.subscribe(input_uuid).await?;

            let has_command_response = if let Some(ch) =
                profile.find_characteristic(COMMAND_RESPONSE)
                && (ch.properties.contains(CharProperties::NOTIFY)
                    || ch.properties.contains(CharProperties::INDICATE))
            {
                conn.subscribe(COMMAND_RESPONSE).await?;
                true
            } else {
                false
            };

            let has_headset_input = profile
                .find_characteristic(INPUT_PROCON2_HEADSET)
                .is_some_and(|ch| {
                    ch.properties.contains(CharProperties::NOTIFY)
                        || ch.properties.contains(CharProperties::INDICATE)
                });

            if let Some(mask) = config.feature_mask {
                if profile.find_characteristic(COMMAND_WRITE).is_none() {
                    return Err(Joy2Error::HandshakeFailed(format!(
                        "command write characteristic {COMMAND_WRITE} not present"
                    )));
                }
                crate::controller::activate_feature_mask_on_conn(
                    conn.as_mut(),
                    mask,
                    config.feature_activation_delay,
                    config.write_timeout,
                )
                .await?;
            }

            Ok::<_, Joy2Error>((kind, input_uuid, has_command_response, has_headset_input))
        }
        .await;

        let (kind, input_uuid, has_command_response, has_headset_input) = match init {
            Ok(v) => v,
            Err(err) => {
                let _ = tokio::time::timeout(Duration::from_secs(5), conn.disconnect()).await;
                return Err(err);
            }
        };

        let reconnect_fn: Option<ReconnectFn> = config.reconnect.enabled.then(|| {
            let scanner_arc = Arc::clone(&self.scanner);
            let transport_arc = Arc::clone(&self.transport);
            let target_id = id.clone();
            let scan_before_connect = config.reconnect.scan_before_connect;
            let scan_window = config.reconnect.scan_window;
            let f: ReconnectFn = Arc::new(move || {
                let scanner_arc = Arc::clone(&scanner_arc);
                let transport_arc = Arc::clone(&transport_arc);
                let target_id = target_id.clone();
                Box::pin(async move {
                    let mut guard = scanner_arc.lock().await;
                    if guard.is_none() {
                        *guard = Some(transport_arc.scanner().await?);
                    }
                    let scanner = guard.as_mut().expect("scanner initialized");
                    reconnect_device(scanner, &target_id, scan_before_connect, scan_window).await
                })
            });
            f
        });

        Ok(Controller::spawn(
            id.clone(),
            kind,
            input_uuid,
            has_command_response,
            has_headset_input,
            conn,
            config,
            reconnect_fn,
        ))
    }

    fn enforce_connect_cooldown(&self, id: &DeviceId) -> Result<(), Joy2Error> {
        if self.min_connect_cooldown.is_zero() {
            return Ok(());
        }
        let now = Instant::now();
        let mut attempts = self
            .last_connect_attempts
            .lock()
            .expect("cooldown mutex poisoned");
        if let Some(&prev) = attempts.get(id) {
            let elapsed = now.saturating_duration_since(prev);
            if elapsed < self.min_connect_cooldown {
                let remaining = (self.min_connect_cooldown - elapsed).as_millis() as u64;
                return Err(Joy2Error::ConnectionCooldown {
                    retry_after_ms: remaining.max(1),
                });
            }
        }
        attempts.insert(id.clone(), now);
        Ok(())
    }
}

async fn scan_for_device<S: BleScanner>(
    scanner: &mut S,
    target_id: &DeviceId,
    scan_window: Duration,
) -> Result<bool, Joy2Error> {
    let filter = ScanFilter::new().with_include_all_ble(true);
    let mut stream = scanner.discover_stream(filter, scan_window).await?;
    let mut seen = false;
    while let Some(dev) = stream.next().await {
        if dev.id == *target_id {
            seen = true;
            break;
        }
    }
    drop(stream);
    let _ = scanner.stop_scan().await;
    Ok(seen)
}

async fn reconnect_device<S: BleScanner>(
    scanner: &mut S,
    target_id: &DeviceId,
    scan_before_connect: bool,
    scan_window: Duration,
) -> Result<Box<dyn BleConnection>, Joy2Error> {
    if scan_before_connect {
        let seen = scan_for_device(scanner, target_id, scan_window).await?;
        if !seen {
            return Err(Joy2Error::Timeout(format!(
                "wake scan timed out waiting for {target_id}"
            )));
        }
        return scanner.connect(target_id).await;
    }

    match scanner.connect(target_id).await {
        Ok(conn) => Ok(conn),
        Err(err) => {
            let is_fatal = matches!(
                err,
                Joy2Error::AdapterUnavailable | Joy2Error::PermissionDenied
            );
            if is_fatal || scan_window.is_zero() {
                return Err(err);
            }
            tracing::debug!(
                id = %target_id,
                error = %err,
                ?scan_window,
                "direct reconnect failed; falling back to BLE scan"
            );
            let seen = scan_for_device(scanner, target_id, scan_window).await?;
            if !seen {
                return Err(Joy2Error::Timeout(format!(
                    "reconnect fallback scan timed out waiting for {target_id} (initial connect error: {err})"
                )));
            }
            scanner.connect(target_id).await
        }
    }
}

fn select_primary_input_uuid(profile: &GattProfile, kind: DeviceKind) -> Option<Uuid> {
    let is_subscribable = |props: CharProperties| {
        props.contains(CharProperties::NOTIFY) || props.contains(CharProperties::INDICATE)
    };

    if let Some(preferred) = input_uuid_for(kind)
        && let Some(ch) = profile.find_characteristic(preferred)
        && is_subscribable(ch.properties)
    {
        return Some(ch.uuid);
    }

    if let Some(ch) = profile
        .all_characteristics()
        .find(|c| is_known_input_uuid(c.uuid) && is_subscribable(c.properties))
    {
        return Some(ch.uuid);
    }

    if let Some(ch) = profile
        .all_characteristics()
        .find(|c| c.service_uuid == PRIMARY_SERVICE && is_subscribable(c.properties))
    {
        return Some(ch.uuid);
    }

    profile
        .all_characteristics()
        .find(|c| is_subscribable(c.properties))
        .map(|c| c.uuid)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::ConnectionState;
    use crate::transport::mock::ReplayTransport;
    use joy2_input::{Button, ButtonGestureKind, InputEvent};

    const JC2L_SAMPLE_JSONL: &str = concat!(
        r#"{"timestamp_us":34828,"device_kind":"JoyCon2Left","direction":"rx","characteristic":"cc1bbbb5-7354-4d32-a716-a81cb241a32a","payload_hex":"020c000007d3e78530000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000","note":"idle baseline"}"#,
        "\n",
        r#"{"timestamp_us":11010503,"device_kind":"JoyCon2Left","direction":"rx","characteristic":"cc1bbbb5-7354-4d32-a716-a81cb241a32a","payload_hex":"660c080007b9c78330000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000","note":"buttons 0x08 0x00 0x07"}"#,
        "\n",
    );

    #[tokio::test]
    async fn manager_enforces_cooldown_and_replays_fixture_with_failsafe() {
        let transport = ReplayTransport::from_jsonl("jc2l-test", JC2L_SAMPLE_JSONL).unwrap();
        let manager = Joy2Manager::with_transport(transport);

        let devices = manager.scan(Duration::from_secs(1)).await.unwrap();
        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].kind, DeviceKind::JoyCon2Left);

        let (controller, mut events) = manager
            .connect_with_events(&devices[0].id, ControllerConfig::default())
            .await
            .unwrap();
        assert_eq!(controller.kind(), DeviceKind::JoyCon2Left);

        // Immediate second connect triggers cooldown guard.
        let err = match manager
            .connect(&devices[0].id, ControllerConfig::default())
            .await
        {
            Ok(_) => panic!("expected ConnectionCooldown error"),
            Err(e) => e,
        };
        assert!(matches!(err, Joy2Error::ConnectionCooldown { .. }));

        let mut saw_power = false;
        let mut saw_dpad_up = false;
        let mut saw_disconnected = false;
        while let Ok(ev) = events.recv().await {
            match ev {
                ControllerEvent::PowerUpdated(p) => {
                    assert_eq!(p.battery_level, 3);
                    saw_power = true;
                }
                ControllerEvent::Input(InputEvent::ButtonGesture(g))
                    if g.button == Button::DpadUp && g.gesture == ButtonGestureKind::Pressed =>
                {
                    saw_dpad_up = true;
                }
                ControllerEvent::ConnectionStateChanged {
                    to: ConnectionState::Disconnected,
                    ..
                } => {
                    saw_disconnected = true;
                    break;
                }
                _ => {}
            }
        }

        assert!(saw_power);
        assert!(saw_dpad_up);
        assert!(saw_disconnected);
        assert_eq!(
            controller.snapshot().connection_state,
            ConnectionState::Disconnected
        );
    }

    #[tokio::test]
    async fn connect_first_returns_immediately_without_waiting_for_timeout() {
        let transport = ReplayTransport::from_jsonl("jc2l-fast", JC2L_SAMPLE_JSONL)
            .unwrap()
            .with_discover_delay(Duration::from_millis(20));
        let manager = Joy2Manager::with_transport(transport);

        let started = Instant::now();
        let (dev, controller, _events) = manager
            .connect_first(
                ScanFilter::default(),
                Duration::from_secs(5),
                ControllerConfig::default(),
            )
            .await
            .unwrap();
        let elapsed = started.elapsed();

        assert_eq!(dev.kind, DeviceKind::JoyCon2Left);
        assert_eq!(controller.kind(), DeviceKind::JoyCon2Left);
        assert!(
            elapsed < Duration::from_secs(1),
            "expected immediate connect well before 5s timeout, took {elapsed:?}"
        );
    }

    #[derive(Clone, Copy)]
    enum MockConnectError {
        DeviceNotFound,
        AdapterUnavailable,
        PermissionDenied,
    }

    struct FallbackMockState {
        device_id: DeviceId,
        available_for_connect: std::sync::atomic::AtomicBool,
        rediscover_on_scan: std::sync::atomic::AtomicBool,
        unavailable_error: StdMutex<MockConnectError>,
        connect_attempts: std::sync::atomic::AtomicUsize,
        direct_failures: std::sync::atomic::AtomicUsize,
        discover_stream_calls: std::sync::atomic::AtomicUsize,
        stop_scan_calls: std::sync::atomic::AtomicUsize,
        live_tx: StdMutex<Option<mpsc::UnboundedSender<crate::transport::NotificationPacket>>>,
    }

    #[derive(Clone)]
    struct FallbackMockTransport {
        state: Arc<FallbackMockState>,
    }

    impl FallbackMockTransport {
        fn new(id: &str) -> Self {
            Self {
                state: Arc::new(FallbackMockState {
                    device_id: DeviceId(id.to_owned()),
                    available_for_connect: std::sync::atomic::AtomicBool::new(true),
                    rediscover_on_scan: std::sync::atomic::AtomicBool::new(true),
                    unavailable_error: StdMutex::new(MockConnectError::DeviceNotFound),
                    connect_attempts: std::sync::atomic::AtomicUsize::new(0),
                    direct_failures: std::sync::atomic::AtomicUsize::new(0),
                    discover_stream_calls: std::sync::atomic::AtomicUsize::new(0),
                    stop_scan_calls: std::sync::atomic::AtomicUsize::new(0),
                    live_tx: StdMutex::new(None),
                }),
            }
        }

        fn drop_connection(&self) {
            self.state
                .available_for_connect
                .store(false, std::sync::atomic::Ordering::SeqCst);
            *self.state.live_tx.lock().expect("live_tx mutex poisoned") = None;
        }
    }

    struct FallbackMockScanner {
        state: Arc<FallbackMockState>,
    }

    struct FallbackMockConnection {
        state: Arc<FallbackMockState>,
        connected: bool,
    }

    #[async_trait::async_trait]
    impl Transport for FallbackMockTransport {
        type Scanner = FallbackMockScanner;

        async fn scanner(&self) -> Result<Self::Scanner, Joy2Error> {
            Ok(FallbackMockScanner {
                state: Arc::clone(&self.state),
            })
        }
    }

    #[async_trait::async_trait]
    impl BleScanner for FallbackMockScanner {
        async fn discover(
            &mut self,
            _filter: ScanFilter,
            _timeout: Duration,
        ) -> Result<Vec<DiscoveredDevice>, Joy2Error> {
            Ok(Vec::new())
        }

        async fn discover_stream(
            &mut self,
            _filter: ScanFilter,
            _timeout: Duration,
        ) -> Result<DiscoveryStream, Joy2Error> {
            self.state
                .discover_stream_calls
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            let dev = if self
                .state
                .rediscover_on_scan
                .load(std::sync::atomic::Ordering::SeqCst)
            {
                self.state
                    .available_for_connect
                    .store(true, std::sync::atomic::Ordering::SeqCst);
                Some(DiscoveredDevice {
                    id: self.state.device_id.clone(),
                    kind: DeviceKind::JoyCon2Left,
                    advertisement: joy2_protocol::AdvertisementInfo {
                        local_name: Some("Joy-Con 2 (L)".into()),
                        rssi: Some(-42),
                        manufacturer_data: vec![],
                        service_uuids: vec![PRIMARY_SERVICE],
                    },
                })
            } else {
                None
            };
            Ok(Box::pin(futures::stream::iter(dev)))
        }

        async fn stop_scan(&mut self) -> Result<(), Joy2Error> {
            self.state
                .stop_scan_calls
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            Ok(())
        }

        async fn connect(
            &self,
            id: &DeviceId,
        ) -> Result<Box<dyn crate::transport::BleConnection>, Joy2Error> {
            self.state
                .connect_attempts
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            if *id != self.state.device_id {
                return Err(Joy2Error::DeviceNotFound(id.to_string()));
            }
            if !self
                .state
                .available_for_connect
                .load(std::sync::atomic::Ordering::SeqCst)
            {
                self.state
                    .direct_failures
                    .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                let err = match *self
                    .state
                    .unavailable_error
                    .lock()
                    .expect("unavailable_error mutex poisoned")
                {
                    MockConnectError::DeviceNotFound => Joy2Error::DeviceNotFound(id.to_string()),
                    MockConnectError::AdapterUnavailable => Joy2Error::AdapterUnavailable,
                    MockConnectError::PermissionDenied => Joy2Error::PermissionDenied,
                };
                return Err(err);
            }
            Ok(Box::new(FallbackMockConnection {
                state: Arc::clone(&self.state),
                connected: true,
            }))
        }
    }

    #[async_trait::async_trait]
    impl crate::transport::BleConnection for FallbackMockConnection {
        async fn discover_gatt(&mut self) -> Result<GattProfile, Joy2Error> {
            if !self.connected {
                return Err(Joy2Error::Disconnected("mock connection closed".into()));
            }
            Ok(GattProfile {
                services: vec![crate::transport::ServiceInfo {
                    uuid: PRIMARY_SERVICE,
                    primary: true,
                    characteristics: vec![crate::transport::CharacteristicInfo {
                        uuid: joy2_protocol::uuid::INPUT_JOYCON2_L,
                        service_uuid: PRIMARY_SERVICE,
                        properties: CharProperties::NOTIFY,
                    }],
                }],
            })
        }

        async fn subscribe(&mut self, _char_uuid: Uuid) -> Result<(), Joy2Error> {
            if !self.connected {
                return Err(Joy2Error::Disconnected("mock connection closed".into()));
            }
            Ok(())
        }

        async fn notifications(
            &mut self,
        ) -> Result<crate::transport::NotificationStream, Joy2Error> {
            if !self.connected {
                return Err(Joy2Error::Disconnected("mock connection closed".into()));
            }
            let (tx, rx) = mpsc::unbounded_channel();
            *self.state.live_tx.lock().expect("live_tx mutex poisoned") = Some(tx);
            Ok(Box::pin(futures::stream::unfold(rx, |mut rx| async move {
                rx.recv().await.map(|pkt| (pkt, rx))
            })))
        }

        async fn write(
            &mut self,
            _char_uuid: Uuid,
            _data: &[u8],
            _mode: crate::transport::WriteMode,
        ) -> Result<(), Joy2Error> {
            if !self.connected {
                return Err(Joy2Error::Disconnected("mock connection closed".into()));
            }
            Ok(())
        }

        async fn disconnect(&mut self) -> Result<(), Joy2Error> {
            self.connected = false;
            self.state
                .available_for_connect
                .store(false, std::sync::atomic::Ordering::SeqCst);
            *self.state.live_tx.lock().expect("live_tx mutex poisoned") = None;
            Ok(())
        }
    }

    #[tokio::test]
    async fn auto_reconnect_falls_back_to_scan_when_direct_connect_returns_device_not_found() {
        let transport = FallbackMockTransport::new("jc2l-fallback");
        let manager = Joy2Manager::with_transport(transport.clone())
            .with_min_connect_cooldown(Duration::ZERO);

        let mut policy = crate::controller::ReconnectPolicy::auto();
        assert!(!policy.scan_before_connect);
        policy.initial_delay = Duration::from_millis(20);
        policy.max_delay = Duration::from_millis(40);
        policy.min_cooldown = Duration::from_millis(20);
        policy.scan_window = Duration::from_millis(200);
        let cfg = ControllerConfig::default().with_reconnect_policy(policy);

        let target_id = DeviceId("jc2l-fallback".into());
        let (controller, mut events) = manager.connect_with_events(&target_id, cfg).await.unwrap();

        // Synchronize actor startup so notifications() is registered before dropping the link.
        let _ = controller.export_profile(false).await.unwrap();

        transport.drop_connection();

        tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                match events.recv().await {
                    Ok(ControllerEvent::ConnectionStateChanged {
                        to: ConnectionState::Connected,
                        ..
                    }) => break,
                    Ok(_) => {}
                    Err(e) => panic!("event stream closed unexpectedly: {e}"),
                }
            }
        })
        .await
        .expect("timed out waiting for fallback-to-scan reconnection");

        assert_eq!(
            controller.snapshot().connection_state,
            ConnectionState::Connected
        );
        assert!(
            transport
                .state
                .direct_failures
                .load(std::sync::atomic::Ordering::SeqCst)
                >= 1
        );
        assert!(
            transport
                .state
                .discover_stream_calls
                .load(std::sync::atomic::Ordering::SeqCst)
                >= 1
        );
        assert!(
            transport
                .state
                .stop_scan_calls
                .load(std::sync::atomic::Ordering::SeqCst)
                >= 1
        );
        assert!(
            transport
                .state
                .connect_attempts
                .load(std::sync::atomic::Ordering::SeqCst)
                >= 3
        );

        controller.disconnect().await.unwrap();
    }

    #[tokio::test]
    async fn reconnect_device_skips_scan_on_fatal_error_zero_window_and_reports_timeout() {
        let target_id = DeviceId("jc2l-edge".into());
        let transport = FallbackMockTransport::new("jc2l-edge");
        transport.drop_connection();
        let mut scanner = transport.scanner().await.unwrap();

        // AdapterUnavailable must not trigger a fallback scan.
        *transport
            .state
            .unavailable_error
            .lock()
            .expect("unavailable_error mutex poisoned") = MockConnectError::AdapterUnavailable;
        let err =
            match reconnect_device(&mut scanner, &target_id, false, Duration::from_millis(100))
                .await
            {
                Ok(_) => panic!("expected AdapterUnavailable error"),
                Err(e) => e,
            };
        assert!(matches!(err, Joy2Error::AdapterUnavailable));
        assert_eq!(
            transport
                .state
                .discover_stream_calls
                .load(std::sync::atomic::Ordering::SeqCst),
            0
        );

        // PermissionDenied must not trigger a fallback scan.
        *transport
            .state
            .unavailable_error
            .lock()
            .expect("unavailable_error mutex poisoned") = MockConnectError::PermissionDenied;
        let err =
            match reconnect_device(&mut scanner, &target_id, false, Duration::from_millis(100))
                .await
            {
                Ok(_) => panic!("expected PermissionDenied error"),
                Err(e) => e,
            };
        assert!(matches!(err, Joy2Error::PermissionDenied));
        assert_eq!(
            transport
                .state
                .discover_stream_calls
                .load(std::sync::atomic::Ordering::SeqCst),
            0
        );

        // Zero scan_window must return the direct error without scanning.
        *transport
            .state
            .unavailable_error
            .lock()
            .expect("unavailable_error mutex poisoned") = MockConnectError::DeviceNotFound;
        let err = match reconnect_device(&mut scanner, &target_id, false, Duration::ZERO).await {
            Ok(_) => panic!("expected DeviceNotFound error"),
            Err(e) => e,
        };
        assert!(matches!(err, Joy2Error::DeviceNotFound(_)));
        assert_eq!(
            transport
                .state
                .discover_stream_calls
                .load(std::sync::atomic::Ordering::SeqCst),
            0
        );

        // Recoverable error + non-zero window + device absent from scan returns Timeout with context.
        transport
            .state
            .rediscover_on_scan
            .store(false, std::sync::atomic::Ordering::SeqCst);
        let err = match reconnect_device(&mut scanner, &target_id, false, Duration::from_millis(50))
            .await
        {
            Ok(_) => panic!("expected Timeout error"),
            Err(e) => e,
        };
        match err {
            Joy2Error::Timeout(msg) => {
                assert!(msg.contains("reconnect fallback scan timed out waiting for"));
                assert!(msg.contains("jc2l-edge"));
                assert!(msg.contains("initial connect error:"));
            }
            other => panic!("expected Timeout error, got {other:?}"),
        }
        assert_eq!(
            transport
                .state
                .discover_stream_calls
                .load(std::sync::atomic::Ordering::SeqCst),
            1
        );
        assert_eq!(
            transport
                .state
                .stop_scan_calls
                .load(std::sync::atomic::Ordering::SeqCst),
            1
        );
    }
}
