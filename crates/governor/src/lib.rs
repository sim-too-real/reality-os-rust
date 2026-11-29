//! Last driver gate. Identity + safety + envelope. Does not invent. Does not plan tasks.
//!
//! Distinct from any slide-task PhysicsGovernor. Foundry never spends through this crate.
//!
//! Typestates: [`Simulation`], [`Hil`], [`OnlineLocked`]. Only unlocked rails expose
//! `config_mut` / `envelope_mut` / `plant_mut` / `ledger_mut`.

pub mod envelope;
pub mod gate;
pub mod governor;
pub mod identity;
pub mod latch;
pub mod rail;
pub mod trace;

pub use envelope::{
    design_limit_action_violations, envelope_from_signed_design_limits, per_joint_clip,
    sign_design_limits, sign_driver_envelope_from_claim, signed_pack_from_design_limit_json,
    verify_design_limits, verify_signed_driver_envelope, DesignLimitClaim, DriverEnvelopePack,
    SignedDesignLimits, SignedDriverEnvelopePack, DESIGN_LIMIT_CLAIM_SCHEMA,
};
pub use gate::{admit_from_parts, GovernorGateRequest, GovernorGateVerdict};
pub use governor::{GovernorConfig, OnlineInitError, OnlineWrite, RuntimeGovernor};
pub use identity::{
    canonical_instance_bytes, match_expected_to_measured, ExpectedRuntimeIdentity,
    MeasuredHardwareIdentity, RuntimeIdentity, ValidatedRuntimeIdentity, INSTANCE_SCHEMA,
};
pub use latch::{EstopLatch, SafeState, SafeStateLatch};
pub use rail::{Hil, OnlineLocked, Rail, Simulation, UnlockedRail};
pub use trace::RuntimeTrace;

pub const SCHEMA: &str = "realityos.governor/1";

/// Veto polarity for stack-composed governors: true = halt.
#[inline]
pub const fn veto_means_halt() -> bool {
    true
}

pub fn assert_veto_polarity(safe_veto: bool, unsafe_veto: bool) -> Result<(), String> {
    if safe_veto {
        return Err("polarity inverted — safe state returned veto=true".into());
    }
    if !unsafe_veto {
        return Err("polarity inverted — unsafe state returned veto=false".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    use realityos_kernel::{
        AuthorityClock, CalibrationId, DesignContentHash, FakeClock, FirmwareId, OsMonotonicClock,
        ReleaseHash, SerialOrAsBuilt,
    };
    use realityos_plant::{HardwareIdentity, Plant, SensorPacket, SimPlant};

    fn sim_gov() -> RuntimeGovernor<SimPlant> {
        let id = RuntimeIdentity::sim("rel-sim-1").unwrap();
        let plant = SimPlant::new("sim", 1, 10.0);
        let mut g = RuntimeGovernor::new(id, plant);
        g.heartbeat(10.0);
        g.mark_sensor(10.0, None);
        g
    }

    #[test]
    fn estop_never_auto_clears() {
        let mut g = sim_gov();
        g.engage_estop("manual", 11.0);
        assert!(g.estop());
        let t = g.clear_estop_requires_recovery(false, 11.0);
        assert!(!t.ok);
        assert!(g.estop());
        g.heartbeat(11.0);
        let t = g.clear_estop_requires_recovery(true, 11.0);
        assert!(t.ok);
        assert!(!g.estop());
    }

    #[test]
    fn online_identity_precheck() {
        let id = RuntimeIdentity {
            release_hash: ReleaseHash::new("rel1").unwrap(),
            design_content_hash: Some(DesignContentHash::new("d").unwrap()),
            serial_or_as_built: Some(SerialOrAsBuilt::new("SIM_SERIAL").unwrap()),
            firmware_id: Some(FirmwareId::new("FW").unwrap()),
            calibration_id: Some(CalibrationId::new("SIM_CAL").unwrap()),
        };
        let mut g = RuntimeGovernor::new(id, SimPlant::new("p", 1, 1.0));
        g.config_mut().require_online_identity = true;
        g.heartbeat(1.0);
        g.mark_sensor(1.0, None);
        let errs = g.pre_actuation_check(1.0);
        assert!(errs
            .iter()
            .any(|e| e == "incomplete_online_runtime_identity"));
    }

    struct Cmd {
        action: Vec<f64>,
        cals: Vec<String>,
    }

    impl realityos_plant::ActuationCommand for Cmd {
        fn command_id(&self) -> &str {
            "c1"
        }
        fn sequence(&self) -> i64 {
            1
        }
        fn issued_at_s(&self) -> f64 {
            10.0
        }
        fn expires_at_s(&self) -> f64 {
            1.0e9
        }
        fn allowed_action(&self) -> &[f64] {
            &self.action
        }
        fn issuer_allowed_action(&self) -> &[f64] {
            &self.action
        }
        fn certificate_status(&self) -> realityos_kernel::DecisionStatus {
            realityos_kernel::DecisionStatus::Allow
        }
        fn issuer_certificate_status(&self) -> &str {
            "allow"
        }
        fn issuer_physical_reason(&self) -> &str {
            "ok"
        }
        fn release_hash(&self) -> &str {
            "rel-sim-1"
        }
        fn as_built_hash(&self) -> &str {
            ""
        }
        fn calibration_ids(&self) -> &[String] {
            &self.cals
        }
        fn acknowledged(&self) -> bool {
            true
        }
        fn sensor_snapshot_id(&self) -> &str {
            ""
        }
        fn sensor_packet_hash(&self) -> &str {
            ""
        }
        fn belief_snapshot_id(&self) -> &str {
            ""
        }
        fn payload_hash(&self) -> &str {
            ""
        }
        fn signature(&self) -> &str {
            ""
        }
        fn signer(&self) -> &str {
            ""
        }
        fn signing_scheme(&self) -> &str {
            ""
        }
        fn actuator_ids(&self) -> &[String] {
            &[]
        }
    }

    #[test]
    fn signed_design_limit_refuses_a_wider_torque_after_the_envelope_is_raised() {
        use realityos_plant::ActionParams;

        let raw = r#"{"schema":"realityos.design-limit-claim/v1","source":"ed.local-limit-claim/v2:fixture","torque_nm":0.2,"speed_rad_s":null,"force_n":null,"thermal_time_constant_s":null,"contact_pressure_pa":null}"#;
        let claim: DesignLimitClaim = serde_json::from_str(raw).expect("claim");
        let key = b"test-signing-key-32bytes-minimum!!";
        let signed = sign_design_limits(&claim, key).expect("sign");
        let mut g = sim_gov();
        let mut env = DriverEnvelopePack::scalar(10.0, true);
        env.max_torque_nm = Some(4.0);
        g.set_envelope(env);
        g.set_signing_key(Some(key.to_vec()));
        g.install_signed_design_limits(signed).expect("install");
        assert_eq!(g.envelope().unwrap().max_torque_nm, Some(0.2));
        assert_eq!(g.envelope().unwrap().max_action_abs, 10.0);
        let cmd = Cmd {
            action: vec![0.5],
            cals: vec!["SIM_CAL".into()],
        };
        let params = ActionParams { values: Vec::new() };
        let refused = g.write_driver(&cmd, &params, 10.0);
        assert!(!refused.ok);
        assert!(refused
            .violations
            .iter()
            .any(|item| item.starts_with("design_limit_torque_nm:")));
        g.envelope_mut().unwrap().max_torque_nm = Some(9.0);
        g.envelope_mut().unwrap().max_action_abs = 9.0;
        let still = g.write_driver(&cmd, &params, 10.0);
        assert!(still
            .violations
            .iter()
            .any(|item| item.starts_with("design_limit_torque_nm:")));

        let mut loose = sim_gov();
        let mut capped = DriverEnvelopePack::scalar(10.0, true);
        capped.max_torque_nm = Some(0.2);
        loose.set_envelope(capped);
        loose.set_signing_key(Some(key.to_vec()));
        let wider = DesignLimitClaim {
            torque_nm: Some(4.0),
            ..claim
        };
        loose
            .install_signed_design_limits(sign_design_limits(&wider, key).expect("sign wider"))
            .expect("install wider");
        assert_eq!(loose.envelope().unwrap().max_torque_nm, Some(0.2));
    }

    #[test]
    fn signed_driver_envelope_installs_the_claim_torque() {
        let raw = r#"{"schema":"realityos.design-limit-claim/v1","source":"ed.local-limit-claim/v2:fixture","torque_nm":0.2,"speed_rad_s":null,"force_n":null,"thermal_time_constant_s":null,"contact_pressure_pa":null}"#;
        let key = b"test-signing-key-32bytes-minimum!!";
        let signed = signed_pack_from_design_limit_json(raw, key).expect("sign");
        let mut g = sim_gov();
        let mut env = DriverEnvelopePack::scalar(10.0, true);
        env.max_torque_nm = Some(4.0);
        g.set_envelope(env);
        g.set_signing_key(Some(key.to_vec()));
        g.install_signed_driver_envelope(signed).expect("install");
        assert_eq!(g.envelope().unwrap().max_torque_nm, Some(0.2));
        assert_eq!(g.envelope().unwrap().max_action_abs, 10.0);
        g.envelope_mut().unwrap().max_torque_nm = Some(9.0);
        g.envelope_mut().unwrap().max_action_abs = 9.0;
        let params = realityos_plant::ActionParams { values: Vec::new() };
        let refused = g.write_driver(
            &Cmd {
                action: vec![0.5],
                cals: vec!["SIM_CAL".into()],
            },
            &params,
            10.0,
        );
        assert!(!refused.ok);
        assert!(
            refused
                .violations
                .iter()
                .any(|item| item.starts_with("envelope_action_exceeds_max_abs")),
            "{refused:?}"
        );
    }

    #[test]
    fn veto_polarity() {
        assert!(assert_veto_polarity(false, true).is_ok());
        assert!(assert_veto_polarity(true, true).is_err());
    }

    #[test]
    fn online_locked_config_cannot_disable_rails() {
        let id = RuntimeIdentity {
            release_hash: ReleaseHash::new("rel1").unwrap(),
            design_content_hash: Some(DesignContentHash::new("des1").unwrap()),
            serial_or_as_built: Some(SerialOrAsBuilt::new("SN-1").unwrap()),
            firmware_id: Some(FirmwareId::new("FW-1").unwrap()),
            calibration_id: Some(CalibrationId::new("cal-1").unwrap()),
        };
        let dir = std::env::temp_dir().join(format!(
            "realityos-gov-online-{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let _ = std::fs::create_dir_all(&dir);
        let journal = dir.join("driver.jsonl");
        let plant = online_plant(&id);
        let g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id,
            plant,
            journal,
            b"test-signing-key-32bytes-minimum".to_vec(),
            true,
            vec!["a0".into()],
            test_clock(1.0),
        )
        .expect("online governor");
        let c = g.config();
        assert!(c.require_command_signature);
        assert!(c.require_monotonic_sequence);
        assert!(c.require_sensor_packet_hash);
        assert!(c.require_online_identity);
        assert!(c.require_sensor_before_write);
        assert!(g.plant().production_locked());
    }

    #[test]
    fn new_online_os_clock_immediate_watchdog_does_not_miss() {
        let id = online_identity();
        let plant = online_plant(&id);
        let journal = temp_journal("os-wd");
        let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id,
            plant,
            journal,
            b"test-signing-key-32bytes-minimum".to_vec(),
            true,
            vec!["a0".into()],
            Arc::new(OsMonotonicClock::new()),
        )
        .expect("online");
        let t = g.watchdog_tick_now();
        assert!(
            t.ok && !g.estop(),
            "start heartbeat persist must not consume the 100ms watchdog budget: {t:?}"
        );
        assert!(
            g.watchdog_age_s() < 0.05,
            "successful watchdog pet stamps in memory immediately, got {}",
            g.watchdog_age_s()
        );
    }

    #[test]
    fn successful_watchdog_pets_do_not_journal_and_do_not_hide_a_gap() {
        let id = online_identity();
        let plant = online_plant(&id);
        let journal = temp_journal("wd-nodurable");
        let clock = FakeClock::arc(1.0);
        let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id,
            plant,
            &journal,
            b"test-signing-key-32bytes-minimum".to_vec(),
            true,
            vec!["a0".into()],
            clock.clone(),
        )
        .expect("online");
        let events_after_start = g.ledger().events().len();
        for _ in 0..20 {
            let t = g.watchdog_tick_now();
            assert!(t.ok && !g.estop(), "{t:?}");
        }
        assert_eq!(
            g.ledger().events().len(),
            events_after_start,
            "successful pets must not append journal+seal events"
        );

        realityos_plant::set_test_journal_write_delay_ms(40);
        let before_heartbeat = g.ledger().events().len();
        let hb = g.heartbeat_now();
        realityos_plant::set_test_journal_write_delay_ms(0);
        assert!(hb.ok, "{hb:?}");
        assert!(
            g.ledger().events().len() > before_heartbeat,
            "heartbeat remains a durable transition"
        );

        // Last pet was at 1.0. A later stall is a clock jump, not a
        // post-persist restamp that would hide the gap.
        clock.set(1.15);
        let miss = g.watchdog_tick_now();
        assert!(!miss.ok, "a 150 ms gap must still miss: {miss:?}");
        assert!(
            miss.violations
                .iter()
                .any(|v| v.contains("software_watchdog_miss")),
            "{miss:?}"
        );
        let _ = std::fs::remove_file(&journal);
        let _ = std::fs::remove_file(format!("{}.authority-seal", journal.display()));
    }

    #[test]
    fn slow_journal_write_does_not_force_watchdog_journaling() {
        let id = online_identity();
        let plant = online_plant(&id);
        let journal = temp_journal("wd-slow");
        let clock = test_clock(2.0);
        let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id,
            plant,
            &journal,
            b"test-signing-key-32bytes-minimum".to_vec(),
            true,
            vec!["a0".into()],
            clock,
        )
        .expect("online");
        realityos_plant::set_test_journal_write_delay_ms(50);
        let n0 = g.ledger().events().len();
        let start = std::time::Instant::now();
        for _ in 0..10 {
            assert!(g.watchdog_tick_now().ok);
        }
        let pet_elapsed = start.elapsed();
        realityos_plant::set_test_journal_write_delay_ms(0);
        assert_eq!(g.ledger().events().len(), n0);
        assert!(
            pet_elapsed < std::time::Duration::from_millis(80),
            "in-memory pets must not pay the 50 ms journal delay each, elapsed={pet_elapsed:?}"
        );
        let _ = std::fs::remove_file(&journal);
    }

    fn online_identity() -> RuntimeIdentity {
        RuntimeIdentity {
            release_hash: ReleaseHash::new("rel1").unwrap(),
            design_content_hash: Some(DesignContentHash::new("des1").unwrap()),
            serial_or_as_built: Some(SerialOrAsBuilt::new("SN-1").unwrap()),
            firmware_id: Some(FirmwareId::new("FW-1").unwrap()),
            calibration_id: Some(CalibrationId::new("cal-1").unwrap()),
        }
    }

    fn measured_matching(id: &RuntimeIdentity) -> HardwareIdentity {
        HardwareIdentity {
            serial: id.serial_str().to_string(),
            firmware_id: id.firmware_str().to_string(),
            calibration_id: id.calibration_id_str().to_string(),
            design_content_hash: id.design_str().to_string(),
            connected: true,
            metal: false,
            evidence_status: "TEST_ATTACHED".into(),
            actuator_ids: Vec::new(),
        }
    }

    fn online_plant(id: &RuntimeIdentity) -> SimPlant {
        let mut plant = SimPlant::new("p", 1, 1.0);
        plant.go_online();
        plant.bind_measured_identity(measured_matching(id));
        plant
    }

    fn test_clock(now_s: f64) -> Arc<dyn AuthorityClock> {
        FakeClock::arc(now_s)
    }

    fn temp_journal(tag: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "realityos-gov-cap-{tag}-{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let _ = std::fs::create_dir_all(&dir);
        dir.join("driver.jsonl")
    }

    #[test]
    fn online_valid_path_is_exactly_one_actuation() {
        use realityos_core::{DecideRequest, Intent, RealityOs, WorldView};
        use realityos_plant::ActionParams;

        let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            online_identity(),
            online_plant(&online_identity()),
            temp_journal("one"),
            b"online-cap-key".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(10.0),
        )
        .unwrap();
        g.ingest_sensor_packet(SensorPacket::from_samples(vec![("q0".into(), 0.0)], 10.0))
            .unwrap();
        let mut ros = RealityOs::new();
        let d = ros.decide(DecideRequest::new(
            Intent::language("hold", "hold"),
            WorldView {
                tau_max: vec![5.0],
                ..WorldView::default()
            },
            10.0,
        ));
        let issued = d.command.expect("allow");
        let write = g.authorize_issued(issued).expect("authorize");
        let t = g.write_online(&write, &ActionParams::empty(), 10.0);
        assert!(t.ok, "{:?}", t.violations);
        assert_eq!(g.plant().write_count(), 1);
        let t2 = g.write_online(&write, &ActionParams::empty(), 10.1);
        assert!(!t2.ok);
        assert_eq!(g.plant().write_count(), 1);
    }

    #[test]
    fn online_safe_state_cannot_return_to_running() {
        let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            online_identity(),
            online_plant(&online_identity()),
            temp_journal("hold"),
            b"online-cap-key".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(10.0),
        )
        .unwrap();
        g.latch_safe_state(SafeState::Hold);
        assert_eq!(g.safe_state(), SafeState::Hold);
        g.latch_safe_state(SafeState::Running);
        assert_eq!(g.safe_state(), SafeState::Hold);
        g.latch_safe_state(SafeState::Fault);
        assert_eq!(g.safe_state(), SafeState::Fault);
    }

    fn online_gov(
        tag: &str,
        id: RuntimeIdentity,
        key: &[u8],
        actuators: Vec<String>,
    ) -> RuntimeGovernor<SimPlant, OnlineLocked> {
        let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id.clone(),
            online_plant(&id),
            temp_journal(tag),
            key.to_vec(),
            true,
            actuators,
            test_clock(10.0),
        )
        .unwrap();
        g.ingest_sensor_packet(SensorPacket::from_samples(vec![("q0".into(), 0.0)], 10.0))
            .unwrap();
        g
    }

    fn decide_hold(seq: i64, now_s: f64) -> realityos_core::IssuedCommand {
        use realityos_core::{DecideRequest, Intent, RealityOs, WorldView};
        let mut ros = RealityOs::new();
        let mut req = DecideRequest::new(
            Intent::language("hold", "hold"),
            WorldView {
                tau_max: vec![5.0],
                ..WorldView::default()
            },
            now_s,
        );
        req.sequence = seq;
        req.command_id = format!("cmd-inst-{seq}-{now_s}");
        ros.decide(req).command.expect("allow")
    }

    fn mutate_serial(mut id: RuntimeIdentity, serial: &str) -> RuntimeIdentity {
        id.serial_or_as_built = Some(SerialOrAsBuilt::new(serial).unwrap());
        id
    }

    fn mutate_fw(mut id: RuntimeIdentity, fw: &str) -> RuntimeIdentity {
        id.firmware_id = Some(FirmwareId::new(fw).unwrap());
        id
    }

    fn mutate_cal(mut id: RuntimeIdentity, cal: &str) -> RuntimeIdentity {
        id.calibration_id = Some(CalibrationId::new(cal).unwrap());
        id
    }

    #[test]
    fn online_write_refuses_same_design_different_serial() {
        use realityos_plant::ActionParams;
        let key = b"shared-key-across-instances";
        let mut a = online_gov("ser-a", online_identity(), key, vec!["joint-0".into()]);
        let mut b = online_gov(
            "ser-b",
            mutate_serial(online_identity(), "SN-2"),
            key,
            vec!["joint-0".into()],
        );
        let write = a.authorize_issued(decide_hold(1, 10.0)).unwrap();
        assert!(a.write_online(&write, &ActionParams::empty(), 10.0).ok);
        let t = b.write_online(&write, &ActionParams::empty(), 10.0);
        assert!(!t.ok, "{:?}", t.violations);
        assert!(
            t.violations
                .iter()
                .any(|v| v.contains("runtime_instance_mismatch")),
            "{:?}",
            t.violations
        );
        assert_eq!(b.plant().write_count(), 0);
    }

    #[test]
    fn online_write_refuses_same_serial_different_firmware() {
        use realityos_plant::ActionParams;
        let key = b"shared-key-across-instances";
        let a = online_gov("fw-a", online_identity(), key, vec!["joint-0".into()]);
        let mut b = online_gov(
            "fw-b",
            mutate_fw(online_identity(), "FW-2"),
            key,
            vec!["joint-0".into()],
        );
        let write = a.authorize_issued(decide_hold(2, 11.0)).unwrap();
        let t = b.write_online(&write, &ActionParams::empty(), 11.0);
        assert!(!t.ok);
        assert!(t
            .violations
            .iter()
            .any(|v| v.contains("runtime_instance_mismatch")));
        assert_eq!(b.plant().write_count(), 0);
    }

    #[test]
    fn online_write_refuses_changed_calibration() {
        use realityos_plant::ActionParams;
        let key = b"shared-key-across-instances";
        let a = online_gov("cal-a", online_identity(), key, vec!["joint-0".into()]);
        let mut b = online_gov(
            "cal-b",
            mutate_cal(online_identity(), "cal-2"),
            key,
            vec!["joint-0".into()],
        );
        let write = a.authorize_issued(decide_hold(3, 12.0)).unwrap();
        let t = b.write_online(&write, &ActionParams::empty(), 12.0);
        assert!(!t.ok);
        assert!(t
            .violations
            .iter()
            .any(|v| v.contains("runtime_instance_mismatch")));
        assert_eq!(b.plant().write_count(), 0);
    }

    #[test]
    fn online_write_refuses_changed_actuator_set() {
        use realityos_plant::ActionParams;
        let key = b"shared-key-across-instances";
        let a = online_gov("act-a", online_identity(), key, vec!["joint-0".into()]);
        let mut b = online_gov(
            "act-b",
            online_identity(),
            key,
            vec!["joint-0".into(), "joint-1".into()],
        );
        let write = a.authorize_issued(decide_hold(4, 13.0)).unwrap();
        let t = b.write_online(&write, &ActionParams::empty(), 13.0);
        assert!(!t.ok);
        assert!(t
            .violations
            .iter()
            .any(|v| v.contains("runtime_instance_mismatch")
                || v.contains("actuator_scope_not_authorized")));
        assert_eq!(b.plant().write_count(), 0);
    }

    #[test]
    fn online_write_refuses_reused_key_on_foreign_instance() {
        use realityos_plant::ActionParams;
        let key = b"accidentally-reused-signing-key";
        let a = online_gov("key-a", online_identity(), key, vec!["joint-0".into()]);
        let mut b = online_gov(
            "key-b",
            mutate_serial(online_identity(), "SN-OTHER"),
            key,
            vec!["joint-0".into()],
        );
        let write = a.authorize_issued(decide_hold(5, 14.0)).unwrap();
        let t = b.write_online(&write, &ActionParams::empty(), 14.0);
        assert!(!t.ok);
        assert_eq!(b.plant().write_count(), 0);
    }

    #[test]
    fn online_write_from_governor_a_refused_by_governor_b() {
        use realityos_plant::ActionParams;
        let a = online_gov(
            "ab-a",
            online_identity(),
            b"key-a-unique",
            vec!["joint-0".into()],
        );
        let mut b = online_gov(
            "ab-b",
            mutate_serial(online_identity(), "SN-B"),
            b"key-b-unique",
            vec!["joint-0".into()],
        );
        let write = a.authorize_issued(decide_hold(6, 15.0)).unwrap();
        let t = b.write_online(&write, &ActionParams::empty(), 15.0);
        assert!(!t.ok);
        assert_eq!(b.plant().write_count(), 0);
        assert_eq!(a.plant().write_count(), 0);
    }

    #[test]
    fn new_online_refuses_configured_vs_probed_mismatches() {
        let id = online_identity();
        let mut plant = online_plant(&id);
        let mut wrong = measured_matching(&id);
        wrong.serial = "SN-B".into();
        plant.replace_measured_identity(wrong);
        let err = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id.clone(),
            plant,
            temp_journal("mm-sn"),
            b"k".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(1.0),
        )
        .err()
        .unwrap();
        assert!(err.0.contains("hardware_serial_mismatch"), "{err}");

        let mut plant = online_plant(&id);
        let mut wrong = measured_matching(&id);
        wrong.firmware_id = "FW-B".into();
        plant.replace_measured_identity(wrong);
        let err = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id.clone(),
            plant,
            temp_journal("mm-fw"),
            b"k".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(1.0),
        )
        .err()
        .unwrap();
        assert!(err.0.contains("hardware_firmware_mismatch"), "{err}");

        let mut plant = online_plant(&id);
        let mut wrong = measured_matching(&id);
        wrong.calibration_id = "cal-B".into();
        plant.replace_measured_identity(wrong);
        let err = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id.clone(),
            plant,
            temp_journal("mm-cal"),
            b"k".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(1.0),
        )
        .err()
        .unwrap();
        assert!(err.0.contains("hardware_calibration_mismatch"), "{err}");

        let mut plant = online_plant(&id);
        let mut wrong = measured_matching(&id);
        wrong.design_content_hash = "des-B".into();
        plant.replace_measured_identity(wrong);
        let err = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id,
            plant,
            temp_journal("mm-des"),
            b"k".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(1.0),
        )
        .err()
        .unwrap();
        assert!(err.0.contains("hardware_design_mismatch"), "{err}");
    }

    #[test]
    fn new_online_refuses_disconnected_placeholder_and_missing() {
        let id = online_identity();
        let mut plant = online_plant(&id);
        plant.set_measured_connected(false);
        let err = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id.clone(),
            plant,
            temp_journal("disc"),
            b"k".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(1.0),
        )
        .err()
        .unwrap();
        assert!(err.0.contains("disconnected"), "{err}");

        let mut plant = SimPlant::new("p", 1, 1.0);
        plant.go_online();
        plant.bind_measured_identity(HardwareIdentity {
            serial: "SIM_SERIAL".into(),
            firmware_id: "SIM_FW".into(),
            calibration_id: "SIM_CAL".into(),
            design_content_hash: "des1".into(),
            connected: true,
            metal: false,
            evidence_status: "TEST".into(),
            actuator_ids: vec![],
        });
        let err = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id.clone(),
            plant,
            temp_journal("simid"),
            b"k".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(1.0),
        )
        .err()
        .unwrap();
        assert!(err.0.contains("placeholder"), "{err}");

        let mut plant = SimPlant::new("p", 1, 1.0);
        plant.go_online();
        let err = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id,
            plant,
            temp_journal("noid"),
            b"k".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(1.0),
        )
        .err()
        .unwrap();
        assert!(err.0.contains("online_requires_hardware_identity"), "{err}");
    }

    #[test]
    fn identity_change_after_online_faults_and_writes_zero() {
        use realityos_plant::ActionParams;
        let id = online_identity();
        let mut plant = SimPlant::new("p", 1, 1.0);
        plant.go_online();
        let handle = plant.bind_measured_identity(measured_matching(&id));
        let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id,
            plant,
            temp_journal("hot"),
            b"online-cap-key".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(10.0),
        )
        .unwrap();
        g.ingest_sensor_packet(SensorPacket::from_samples(vec![("q0".into(), 0.0)], 10.0))
            .unwrap();
        let write = g.authorize_issued(decide_hold(1, 10.0)).unwrap();
        assert!(g.write_online(&write, &ActionParams::empty(), 10.0).ok);
        assert_eq!(g.plant().write_count(), 1);

        handle.lock().unwrap().serial = "SN-REPLACED".into();
        let t = g.write_online(&write, &ActionParams::empty(), 10.1);
        assert!(!t.ok, "{:?}", t.violations);
        assert!(t
            .violations
            .iter()
            .any(|v| v.contains("hardware_serial_mismatch")
                || v.contains("hardware_session_requires_online_restart")));
        assert!(g.hardware_session_dead());
        assert_eq!(g.plant().write_count(), 1);
        assert_eq!(g.safe_state(), SafeState::Fault);
        let rec = g.clear_estop_requires_recovery_now(true);
        assert!(!rec.ok);
        assert!(g.hardware_session_dead());
        assert!(g.authorize_issued(decide_hold(3, 10.3)).is_err());
    }

    #[test]
    fn disconnect_then_reconnect_different_device_stays_dead() {
        use realityos_plant::ActionParams;
        let id = online_identity();
        let mut plant = SimPlant::new("p", 1, 1.0);
        plant.go_online();
        let handle = plant.bind_measured_identity(measured_matching(&id));
        let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            id,
            plant,
            temp_journal("reconn"),
            b"online-cap-key".to_vec(),
            true,
            vec!["joint-0".into()],
            test_clock(10.0),
        )
        .unwrap();
        g.ingest_sensor_packet(SensorPacket::from_samples(vec![("q0".into(), 0.0)], 10.0))
            .unwrap();
        handle.lock().unwrap().connected = false;
        let write = g.authorize_issued(decide_hold(1, 10.0)).unwrap();
        let t = g.write_online(&write, &ActionParams::empty(), 10.0);
        assert!(!t.ok);
        assert!(g.hardware_session_dead());
        assert_eq!(g.plant().write_count(), 0);

        handle.lock().unwrap().connected = true;
        handle.lock().unwrap().serial = "SN-OTHER".into();
        let t2 = g.write_online(&write, &ActionParams::empty(), 10.1);
        assert!(!t2.ok);
        assert_eq!(g.plant().write_count(), 0);
        assert!(g.hardware_session_dead());
    }

    #[test]
    fn proposer_timestamp_cannot_refresh_online_freshness() {
        let clock = FakeClock::arc(10.0);
        let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            online_identity(),
            online_plant(&online_identity()),
            temp_journal("fresh"),
            b"online-cap-key".to_vec(),
            true,
            vec!["joint-0".into()],
            clock.clone(),
        )
        .unwrap();
        g.ingest_sensor_packet(SensorPacket::from_samples(vec![("q0".into(), 0.0)], 999.0))
            .unwrap();
        assert!((g.last_sensor_s() - 10.0).abs() < 1e-9);
        assert!((g.last_device_capture_s() - 999.0).abs() < 1e-9);
        clock.set(80.0);
        let errs = g.pre_actuation_check(80.0);
        assert!(
            errs.iter().any(|e| e == "sensor_stale"),
            "{errs:?} last_sensor={}",
            g.last_sensor_s()
        );
    }

    fn assert_fresh_command_does_not_execute(
        g: &mut RuntimeGovernor<SimPlant, OnlineLocked>,
        seq: i64,
        now_s: f64,
        writes_before: u32,
    ) {
        use realityos_plant::ActionParams;
        if let Ok(write) = g.authorize_issued(decide_hold(seq, now_s)) {
            let t = g.write_online(&write, &ActionParams::empty(), now_s);
            assert!(
                !t.ok,
                "fresh command_id must not execute after integrity abort: {t:?}"
            );
        }
        assert_eq!(
            g.plant().write_count(),
            writes_before,
            "fresh command_id produced physical writes"
        );
    }

    fn assert_recover_refused_integrity(
        rec: &RuntimeTrace,
        clears_before: u32,
        g: &RuntimeGovernor<SimPlant, OnlineLocked>,
    ) {
        assert!(!rec.ok, "integrity recover must refuse: {rec:?}");
        assert_eq!(rec.event, "recovery_refused");
        assert!(
            rec.violations
                .iter()
                .any(|v| v == "integrity_abort_requires_online_restart"),
            "missing integrity_abort_requires_online_restart: {rec:?}"
        );
        assert!(
            g.integrity_aborted(),
            "integrity must stay latched: {rec:?}"
        );
        assert_eq!(
            g.plant().clear_estop_count(),
            clears_before,
            "Plant::clear_estop must not be invoked on integrity recover"
        );
    }

    #[test]
    fn recover_after_ordinary_estop_clears_and_allows_new_command() {
        use realityos_plant::ActionParams;
        let mut g = online_gov(
            "rec-estop",
            online_identity(),
            b"online-cap-key",
            vec!["joint-0".into()],
        );
        let _ = g.engage_estop_now("operator_estop");
        assert!(g.estop());
        assert!(g.abort_latched());
        assert!(
            !g.integrity_aborted(),
            "ordinary ESTOP must not classify as integrity abort"
        );
        let clears_before = g.plant().clear_estop_count();
        let rec = g.clear_estop_requires_recovery_now(true);
        assert!(rec.ok, "ordinary ESTOP must remain recoverable: {rec:?}");
        assert_eq!(g.plant().clear_estop_count(), clears_before + 1);
        assert!(!g.estop());
        assert!(!g.abort_latched());
        assert!(!g.integrity_aborted());
        let write = g
            .authorize_issued(decide_hold(1, 10.0))
            .expect("authorize after ESTOP recover");
        assert!(g.write_online(&write, &ActionParams::empty(), 10.0).ok);
        assert_eq!(g.plant().write_count(), 1);
    }

    #[test]
    fn recover_after_unknown_outcome_refuses_before_clear_estop() {
        use realityos_plant::ActionParams;
        use std::sync::atomic::Ordering;
        let mut g = online_gov(
            "rec-unk",
            online_identity(),
            b"online-cap-key",
            vec!["joint-0".into()],
        );
        g.plant()
            .fail_next_act_handle()
            .store(true, Ordering::SeqCst);
        let write = g.authorize_issued(decide_hold(1, 10.0)).unwrap();
        let t = g.write_online(&write, &ActionParams::empty(), 10.0);
        assert!(!t.ok, "injected plant unknown must fail the write: {t:?}");
        assert_eq!(t.event, "driver_write_unknown");
        assert!(
            g.integrity_aborted(),
            "unknown_outcome must integrity-abort: {t:?}"
        );
        assert!(!g.estop());
        let clears_before = g.plant().clear_estop_count();
        let writes_before = g.plant().write_count();
        let rec = g.clear_estop_requires_recovery_now(true);
        assert_recover_refused_integrity(&rec, clears_before, &g);
        assert_fresh_command_does_not_execute(&mut g, 2, 10.0, writes_before);
    }

    #[test]
    fn recover_after_replay_refuses_and_fresh_id_cannot_execute() {
        use realityos_plant::ActionParams;
        let mut g = online_gov(
            "rec-replay",
            online_identity(),
            b"online-cap-key",
            vec!["joint-0".into()],
        );
        let write = g.authorize_issued(decide_hold(1, 10.0)).unwrap();
        assert!(g.write_online(&write, &ActionParams::empty(), 10.0).ok);
        let replay = g.write_online(&write, &ActionParams::empty(), 10.1);
        assert!(!replay.ok);
        assert!(
            g.integrity_aborted(),
            "replay must integrity-latch: {replay:?}"
        );
        let clears_before = g.plant().clear_estop_count();
        let writes_before = g.plant().write_count();
        assert_eq!(writes_before, 1);
        let rec = g.clear_estop_requires_recovery_now(true);
        assert_recover_refused_integrity(&rec, clears_before, &g);
        assert_eq!(g.plant().write_count(), writes_before);
        assert_fresh_command_does_not_execute(&mut g, 2, 10.2, writes_before);
    }

    #[test]
    fn recover_after_integrity_then_engage_estop_still_refused() {
        use realityos_plant::ActionParams;
        use std::sync::atomic::Ordering;
        let mut g = online_gov(
            "rec-downgrade",
            online_identity(),
            b"online-cap-key",
            vec!["joint-0".into()],
        );
        g.plant()
            .fail_next_act_handle()
            .store(true, Ordering::SeqCst);
        let write = g.authorize_issued(decide_hold(1, 10.0)).unwrap();
        let unknown = g.write_online(&write, &ActionParams::empty(), 10.0);
        assert!(!unknown.ok);
        assert!(g.integrity_aborted());
        let _ = g.engage_estop_now("software_watchdog_miss");
        assert!(g.estop());
        assert!(
            g.integrity_aborted(),
            "engage/watchdog must not downgrade integrity abort"
        );
        let clears_before = g.plant().clear_estop_count();
        let writes_before = g.plant().write_count();
        let rec = g.clear_estop_requires_recovery_now(true);
        assert_recover_refused_integrity(&rec, clears_before, &g);
        assert_eq!(g.plant().write_count(), writes_before);
        assert_fresh_command_does_not_execute(&mut g, 2, 10.0, writes_before);
    }

    #[test]
    fn recover_after_time_rollback_integrity_refuses() {
        use realityos_plant::ActionParams;
        let mut g = online_gov(
            "rec-rollback",
            online_identity(),
            b"online-cap-key",
            vec!["joint-0".into()],
        );
        let write = g.authorize_issued(decide_hold(1, 10.0)).unwrap();
        assert!(g.write_online(&write, &ActionParams::empty(), 10.0).ok);
        let later = g
            .authorize_issued(decide_hold(2, 10.0))
            .expect("fresh id before rollback write");
        let rolled = g.write_online(&later, &ActionParams::empty(), 9.0);
        assert!(!rolled.ok, "time rollback must refuse: {rolled:?}");
        assert!(
            g.integrity_aborted(),
            "time_rollback must integrity-abort via the same API, not a unknown_outcome string special case: {rolled:?}"
        );
        let clears_before = g.plant().clear_estop_count();
        let writes_before = g.plant().write_count();
        let rec = g.clear_estop_requires_recovery_now(true);
        assert_recover_refused_integrity(&rec, clears_before, &g);
        assert_fresh_command_does_not_execute(&mut g, 3, 10.0, writes_before);
    }

    #[test]
    fn journaled_estop_after_restart_still_recovers() {
        use realityos_plant::ActionParams;
        let journal = temp_journal("estop-restart");
        {
            let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
                online_identity(),
                online_plant(&online_identity()),
                &journal,
                b"online-cap-key".to_vec(),
                true,
                vec!["joint-0".into()],
                test_clock(10.0),
            )
            .unwrap();
            g.ingest_sensor_packet(SensorPacket::from_samples(vec![("q0".into(), 0.0)], 10.0))
                .unwrap();
            let _ = g.engage_estop_now("operator_estop");
            assert!(g.estop());
            assert!(!g.integrity_aborted());
        }
        let mut g = RuntimeGovernor::<SimPlant, OnlineLocked>::new_online(
            online_identity(),
            online_plant(&online_identity()),
            &journal,
            b"online-cap-key".to_vec(),
            false,
            vec!["joint-0".into()],
            test_clock(10.0),
        )
        .expect("restart with journaled ESTOP must start");
        g.ingest_sensor_packet(SensorPacket::from_samples(vec![("q0".into(), 0.0)], 10.0))
            .unwrap();
        assert!(g.estop(), "continuity must re-engage journaled ESTOP");
        assert!(
            !g.integrity_aborted(),
            "journaled ESTOP after --restart is not an integrity abort"
        );
        let rec = g.clear_estop_requires_recovery_now(true);
        assert!(
            rec.ok,
            "journal-carried ESTOP after restart must recover: {rec:?}"
        );
        assert!(!g.estop());
        assert!(!g.abort_latched());
        let write = g
            .authorize_issued(decide_hold(1, 10.0))
            .expect("authorize after restart ESTOP recover");
        assert!(g.write_online(&write, &ActionParams::empty(), 10.0).ok);
        assert_eq!(g.plant().write_count(), 1);
    }
}
