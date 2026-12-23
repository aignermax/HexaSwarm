//! Fault injection for scenarios and the interactive app.

use std::collections::BTreeSet;

use hexa_core::{Face, ModuleId};
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Fault {
    /// Rotor stops producing thrust (motor/ESC/propeller failure).
    RotorFailure {
        module: ModuleId,
        rotor: usize,
    },
    /// The lock of a dock link fails (balls shear / plunger jams open).
    DockFailure {
        module: ModuleId,
        face: Face,
    },
    /// Radio of a module goes silent (TX and RX).
    RadioLoss {
        module: ModuleId,
    },
    RadioRestore {
        module: ModuleId,
    },
    /// Network splits into groups; nodes in no group are isolated.
    Partition {
        groups: Vec<BTreeSet<ModuleId>>,
    },
    HealPartition,
    /// Battery energy scaled (cell degradation or a badly charged pack).
    BatteryCapacity {
        module: ModuleId,
        factor: f64,
    },
    /// Mean wind change.
    Wind {
        velocity: Vector3<f64>,
        gust_sigma: f64,
    },
    /// Network quality change.
    Network {
        latency: f64,
        jitter: f64,
        loss: f64,
    },
}
