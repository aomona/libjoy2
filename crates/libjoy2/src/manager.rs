//! Top-level [`Joy2Manager`] orchestrating BLE scanning, cooldown checks, and connections.

use crate::controller::{Controller, ControllerConfig, ControllerEvent, ReconnectFn};
use crate::error::Joy2Error;
use crate::hub::{HotplugConfig, HotplugEvent, HotplugWatcher};
#[cfg(feature = "ble-btleplug")]
use crate::transport::btleplug::BtleplugTransport;
use crate::transport::{
    BleScanner, CharProperties, DeviceId, DiscoveredDevice, DiscoveryStream, GattProfile,
    ScanFilter, Transport,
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

/// Entry point for discovering and connecting to Switch 2 controllers.
pub struct Joy2Manager<T: Transport> {
    transport: Arc<T>,
    scanner: Arc<AsyncMutex<Option<T::Scanner>>>,
    discovered_kinds: Arc<StdMutex<HashMap<DeviceId, DeviceKind>>>,
    last_connect_attempts: Arc<StdMutex<HashMap<DeviceId, Instant>>>,
    min_connect_cooldown: Duration,
}

#[cfg(feature = "ble-btleplug")]
impl Joy2Manager<BtleplugTransport> {
    /// Creates a [`Joy2Manager`] backed by the platform `btleplug` BLE transport.
    pub async fn new() -> Result<Self, Joy2Error> {
        let transport = BtleplugTransport::new();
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
                )
                .await?;
            }

            Ok::<_, Joy2Error>((kind, input_uuid, has_command_response, has_headset_input))
        }
        .await;

        let (kind, input_uuid, has_command_response, has_headset_input) = match init {
            Ok(v) => v,
            Err(err) => {
                let _ = conn.disconnect().await;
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
                    if scan_before_connect {
                        let filter = ScanFilter::new().with_include_all_ble(true);
                        let mut stream = scanner.discover_stream(filter, scan_window).await?;
                        let mut seen = false;
                        while let Some(dev) = stream.next().await {
                            if dev.id == target_id {
                                seen = true;
                                break;
                            }
                        }
                        drop(stream);
                        let _ = scanner.stop_scan().await;
                        if !seen {
                            return Err(Joy2Error::Timeout(format!(
                                "wake scan timed out waiting for {target_id}"
                            )));
                        }
                    }
                    scanner.connect(&target_id).await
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
}
