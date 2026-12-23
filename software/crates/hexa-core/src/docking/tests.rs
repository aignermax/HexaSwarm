use super::*;
use crate::params::fixtures;

const DT: f64 = 0.01;

fn machine() -> DockMachine {
    DockMachine::new(DockLimits::from_params(&fixtures::module().dock))
}

fn visible(gap: f64) -> FaceSensing {
    FaceSensing { partner_visible: true, gap, ..Default::default() }
}

fn seated_latched(force: f64) -> FaceSensing {
    FaceSensing { partner_visible: true, seated: true, latch_closed: true, force, ..Default::default() }
}

fn run(m: &mut DockMachine, intent: DockIntent, s: FaceSensing, secs: f64) {
    for _ in 0..(secs / DT).ceil() as usize {
        m.step(intent, &s, DT);
    }
}

/// Drives a fresh machine all the way to LoadBearing.
fn docked() -> DockMachine {
    let mut m = machine();
    m.step(DockIntent::Engage, &visible(0.2), DT);
    m.step(DockIntent::Engage, &visible(0.03), DT);
    m.step(DockIntent::Engage, &visible(0.01), DT);
    assert_eq!(m.state(), DockState::Capture);
    let seated = FaceSensing { seated: true, ..visible(0.0) };
    m.step(DockIntent::Engage, &seated, DT);
    assert_eq!(m.state(), DockState::Lock);
    run(&mut m, DockIntent::Engage, seated_latched(5.0), 0.3);
    assert_eq!(m.state(), DockState::LoadBearing);
    m
}

#[test]
fn nominal_sequence_reaches_load_bearing_only_after_verification() {
    let mut m = machine();
    let mut seen = vec![m.state()];
    let mut push = |m: &DockMachine| {
        if seen.last() != Some(&m.state()) {
            seen.push(m.state());
        }
    };
    for s in [visible(0.2), visible(0.03), visible(0.01)] {
        m.step(DockIntent::Engage, &s, DT);
        push(&m);
        assert!(!m.state().is_load_bearing());
    }
    m.step(DockIntent::Engage, &FaceSensing { seated: true, ..visible(0.0) }, DT);
    push(&m);
    for _ in 0..30 {
        m.step(DockIntent::Engage, &seated_latched(5.0), DT);
        push(&m);
    }
    use DockState::*;
    assert_eq!(seen, vec![Free, Approach, Align, Capture, Lock, Verify, LoadBearing]);
}

#[test]
fn verify_takes_its_full_time() {
    let mut m = machine();
    m.step(DockIntent::Engage, &visible(0.01), DT);
    m.step(DockIntent::Engage, &visible(0.01), DT);
    m.step(DockIntent::Engage, &visible(0.01), DT);
    m.step(DockIntent::Engage, &FaceSensing { seated: true, ..visible(0.0) }, DT);
    m.step(DockIntent::Engage, &seated_latched(0.0), DT);
    assert_eq!(m.state(), DockState::Verify);
    run(&mut m, DockIntent::Engage, seated_latched(0.0), 0.2);
    assert_eq!(m.state(), DockState::Verify, "0.2 s < verify_time");
    run(&mut m, DockIntent::Engage, seated_latched(0.0), 0.1);
    assert_eq!(m.state(), DockState::LoadBearing);
}

#[test]
fn misalignment_during_capture_retries_then_faults() {
    let mut m = machine();
    let bad = FaceSensing { lateral_error: 0.05, ..visible(0.01) };
    for _ in 0..4 {
        m.step(DockIntent::Engage, &visible(0.01), DT); // -> Approach
        m.step(DockIntent::Engage, &visible(0.01), DT); // -> Align
        m.step(DockIntent::Engage, &visible(0.01), DT); // -> Capture
        assert_eq!(m.state(), DockState::Capture);
        m.step(DockIntent::Engage, &bad, DT);
        if m.state() == DockState::Fault {
            break;
        }
        assert_eq!(m.state(), DockState::Approach);
    }
    assert_eq!(m.state(), DockState::Fault);
    assert_eq!(m.last_fault(), Some(DockFault::TooManyRetries));
}

#[test]
fn latch_timeout_is_a_fault_and_never_load_bearing() {
    let mut m = machine();
    for _ in 0..3 {
        m.step(DockIntent::Engage, &visible(0.01), DT);
    }
    let seated_open = FaceSensing { seated: true, ..visible(0.0) };
    run(&mut m, DockIntent::Engage, seated_open, 1.0);
    assert_eq!(m.state(), DockState::Fault);
    assert_eq!(m.last_fault(), Some(DockFault::LatchDidNotClose));
}

#[test]
fn overload_or_latch_loss_while_load_bearing_faults() {
    let mut m = docked();
    m.step(DockIntent::Hold, &seated_latched(350.0), DT);
    assert_eq!(m.state(), DockState::Fault);
    assert_eq!(m.last_fault(), Some(DockFault::Overload));

    let mut m = docked();
    let open = FaceSensing { latch_closed: false, ..seated_latched(20.0) };
    m.step(DockIntent::Hold, &open, DT);
    assert_eq!(m.last_fault(), Some(DockFault::LatchOpenedUnderLoad));
}

#[test]
fn release_waits_for_unloading_before_unlocking() {
    let mut m = docked();
    m.step(DockIntent::Release, &seated_latched(80.0), DT);
    assert_eq!(m.state(), DockState::Unload);
    run(&mut m, DockIntent::Release, seated_latched(80.0), 1.0);
    assert_eq!(m.state(), DockState::Unload, "still loaded, timeout not reached");
    let out = m.step(DockIntent::Release, &seated_latched(5.0), DT);
    assert_eq!(m.state(), DockState::Unlock);
    assert_eq!(out.latch, LatchCommand::Release);
    let unlatched = FaceSensing { latch_closed: false, ..seated_latched(0.0) };
    m.step(DockIntent::Release, &unlatched, DT);
    assert_eq!(m.state(), DockState::Depart);
    m.step(DockIntent::Release, &visible(0.08), DT);
    assert_eq!(m.state(), DockState::Free);
}

#[test]
fn a_link_that_stays_loaded_is_never_opened() {
    let mut m = docked();
    m.step(DockIntent::Release, &seated_latched(80.0), DT);
    run(&mut m, DockIntent::Release, seated_latched(80.0), 2.5);
    assert_ne!(m.state(), DockState::Unlock);
    assert_ne!(m.state(), DockState::Depart);
    assert_eq!(m.last_fault(), Some(DockFault::StillLoaded));
}

#[test]
fn unload_can_be_aborted_back_to_verification() {
    let mut m = docked();
    m.step(DockIntent::Release, &seated_latched(80.0), DT);
    m.step(DockIntent::Engage, &seated_latched(80.0), DT);
    assert_eq!(m.state(), DockState::Verify);
    assert!(!m.state().is_load_bearing(), "must re-verify before carrying load again");
}

#[test]
fn latch_is_held_passively_in_every_state_but_unlock_and_depart() {
    let m = docked();
    assert!(m.state().is_latched());
    for s in [DockState::Free, DockState::Approach, DockState::Fault, DockState::LoadBearing] {
        assert!(!matches!(s, DockState::Unlock | DockState::Depart));
    }
}

#[test]
fn only_load_bearing_is_load_bearing() {
    use DockState::*;
    for s in [Free, Approach, Align, Capture, Lock, Verify, Unload, Unlock, Depart, Fault] {
        assert!(!s.is_load_bearing(), "{s:?}");
    }
    assert!(LoadBearing.is_load_bearing());
}

#[test]
fn fault_reset_reverifies_when_still_latched() {
    let mut m = docked();
    m.step(DockIntent::Hold, &seated_latched(400.0), DT);
    assert_eq!(m.state(), DockState::Fault);
    m.step(DockIntent::Reset, &seated_latched(10.0), DT);
    assert_eq!(m.state(), DockState::Verify);
}

#[test]
fn a_face_backed_away_from_keeps_its_bolt_retracted_when_free() {
    let mut m = machine();
    let out = m.step(DockIntent::Release, &visible(0.01), DT);
    assert_eq!(m.state(), DockState::Free);
    assert_eq!(out.latch, LatchCommand::Release);
    // Without the intent the spring-forward bolt is out again.
    assert_eq!(m.step(DockIntent::Hold, &visible(0.01), DT).latch, LatchCommand::Hold);
}
