//! Names for the numeric ids ArduPilot writes to `MODE`, `ERR` and `EV`
//! records.
//!
//! The tables follow ArduPilot's `AP_Logger.h` (`LogErrorSubsystem`,
//! `LogErrorCode`, `LogEvent`), `ModeReason.h` and the per-vehicle mode
//! enumerations. Ids that are not in a table decode to `None`.

/// The vehicle firmware that wrote a log. Mode numbers depend on it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vehicle {
    /// ArduCopter (multirotors and traditional helicopters).
    Copter,
    /// ArduPlane, including QuadPlanes.
    Plane,
    /// Rover and boats.
    Rover,
    /// ArduSub.
    Sub,
}

impl Vehicle {
    /// Recognises the vehicle from the firmware banner in a `MSG` record,
    /// for example `"ArduCopter V4.6.0 (abcdef12)"`.
    pub fn from_banner(text: &str) -> Option<Self> {
        let text = text.trim_start();
        if text.starts_with("ArduCopter") || text.starts_with("APM:Copter") {
            Some(Self::Copter)
        } else if text.starts_with("ArduPlane") || text.starts_with("APM:Plane") {
            Some(Self::Plane)
        } else if text.starts_with("ArduRover")
            || text.starts_with("APMrover2")
            || text.starts_with("APM:Rover")
        {
            Some(Self::Rover)
        } else if text.starts_with("ArduSub") {
            Some(Self::Sub)
        } else {
            None
        }
    }

    /// Lower case name used in reports.
    pub fn name(self) -> &'static str {
        match self {
            Self::Copter => "copter",
            Self::Plane => "plane",
            Self::Rover => "rover",
            Self::Sub => "sub",
        }
    }

    /// The name of a flight mode number for this vehicle.
    pub fn mode_name(self, mode: u64) -> Option<&'static str> {
        let table: &[(u64, &str)] = match self {
            Self::Copter => COPTER_MODES,
            Self::Plane => PLANE_MODES,
            Self::Rover => ROVER_MODES,
            Self::Sub => SUB_MODES,
        };
        lookup(table, mode)
    }
}

fn lookup(table: &[(u64, &'static str)], id: u64) -> Option<&'static str> {
    table
        .iter()
        .find(|(key, _)| *key == id)
        .map(|(_, name)| *name)
}

const COPTER_MODES: &[(u64, &str)] = &[
    (0, "STABILIZE"),
    (1, "ACRO"),
    (2, "ALT_HOLD"),
    (3, "AUTO"),
    (4, "GUIDED"),
    (5, "LOITER"),
    (6, "RTL"),
    (7, "CIRCLE"),
    (9, "LAND"),
    (11, "DRIFT"),
    (13, "SPORT"),
    (14, "FLIP"),
    (15, "AUTOTUNE"),
    (16, "POSHOLD"),
    (17, "BRAKE"),
    (18, "THROW"),
    (19, "AVOID_ADSB"),
    (20, "GUIDED_NOGPS"),
    (21, "SMART_RTL"),
    (22, "FLOWHOLD"),
    (23, "FOLLOW"),
    (24, "ZIGZAG"),
    (25, "SYSTEMID"),
    (26, "AUTOROTATE"),
    (27, "AUTO_RTL"),
    (28, "TURTLE"),
];

const PLANE_MODES: &[(u64, &str)] = &[
    (0, "MANUAL"),
    (1, "CIRCLE"),
    (2, "STABILIZE"),
    (3, "TRAINING"),
    (4, "ACRO"),
    (5, "FBWA"),
    (6, "FBWB"),
    (7, "CRUISE"),
    (8, "AUTOTUNE"),
    (10, "AUTO"),
    (11, "RTL"),
    (12, "LOITER"),
    (13, "TAKEOFF"),
    (14, "AVOID_ADSB"),
    (15, "GUIDED"),
    (16, "INITIALISING"),
    (17, "QSTABILIZE"),
    (18, "QHOVER"),
    (19, "QLOITER"),
    (20, "QLAND"),
    (21, "QRTL"),
    (22, "QAUTOTUNE"),
    (23, "QACRO"),
    (24, "THERMAL"),
    (25, "LOITER_ALT_QLAND"),
    (26, "AUTOLAND"),
];

const ROVER_MODES: &[(u64, &str)] = &[
    (0, "MANUAL"),
    (1, "ACRO"),
    (3, "STEERING"),
    (4, "HOLD"),
    (5, "LOITER"),
    (6, "FOLLOW"),
    (7, "SIMPLE"),
    (8, "DOCK"),
    (9, "CIRCLE"),
    (10, "AUTO"),
    (11, "RTL"),
    (12, "SMART_RTL"),
    (15, "GUIDED"),
    (16, "INITIALISING"),
];

const SUB_MODES: &[(u64, &str)] = &[
    (0, "STABILIZE"),
    (1, "ACRO"),
    (2, "ALT_HOLD"),
    (3, "AUTO"),
    (4, "GUIDED"),
    (7, "CIRCLE"),
    (9, "SURFACE"),
    (16, "POSHOLD"),
    (19, "MANUAL"),
    (20, "MOTOR_DETECT"),
    (21, "SURFTRAK"),
];

/// The name of a `MODE.Rsn` value (`ModeReason`).
pub fn mode_reason_name(reason: u64) -> Option<&'static str> {
    const NAMES: &[&str] = &[
        "UNKNOWN",
        "RC_COMMAND",
        "GCS_COMMAND",
        "RADIO_FAILSAFE",
        "BATTERY_FAILSAFE",
        "GCS_FAILSAFE",
        "EKF_FAILSAFE",
        "GPS_GLITCH",
        "MISSION_END",
        "THROTTLE_LAND_ESCAPE",
        "FENCE_BREACHED",
        "TERRAIN_FAILSAFE",
        "BRAKE_TIMEOUT",
        "FLIP_COMPLETE",
        "AVOIDANCE",
        "AVOIDANCE_RECOVERY",
        "THROW_COMPLETE",
        "TERMINATE",
        "TOY_MODE",
        "CRASH_FAILSAFE",
        "SOARING_FBW_B_WITH_MOTOR_RUNNING",
        "SOARING_THERMAL_DETECTED",
        "SOARING_THERMAL_ESTIMATE_DETERIORATED",
        "VTOL_FAILED_TRANSITION",
        "VTOL_FAILED_TAKEOFF",
        "FAILSAFE",
        "INITIALISED",
        "SURFACE_COMPLETE",
        "BAD_DEPTH",
        "LEAK_FAILSAFE",
        "SERVOTEST",
        "STARTUP",
        "SCRIPTING",
        "UNAVAILABLE",
        "AUTOROTATION_START",
        "AUTOROTATION_BAILOUT",
        "SOARING_ALT_TOO_HIGH",
        "SOARING_ALT_TOO_LOW",
        "SOARING_DRIFT_EXCEEDED",
        "RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL",
        "RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND",
        "MISSION_CMD",
        "FRSKY_COMMAND",
        "FENCE_RETURN_PREVIOUS_MODE",
        "QRTL_INSTEAD_OF_RTL",
        "AUTO_RTL_EXIT",
        "LOITER_ALT_REACHED_QLAND",
        "LOITER_ALT_IN_VTOL",
        "RADIO_FAILSAFE_RECOVERY",
        "QLAND_INSTEAD_OF_RTL",
        "DEADRECKON_FAILSAFE",
        "MODE_TAKEOFF_FAILSAFE",
        "DDS_COMMAND",
        "AUX_FUNCTION",
        "FIXED_WING_AUTOLAND",
        "FENCE_REENABLE",
    ];
    NAMES.get(usize::try_from(reason).ok()?).copied()
}

/// The name of an `ERR.Subsys` value (`LogErrorSubsystem`).
pub fn error_subsystem_name(subsystem: u64) -> Option<&'static str> {
    const NAMES: &[&str] = &[
        "MAIN",
        "RADIO",
        "COMPASS",
        "OPTFLOW",
        "FAILSAFE_RADIO",
        "FAILSAFE_BATT",
        "FAILSAFE_GPS",
        "FAILSAFE_GCS",
        "FAILSAFE_FENCE",
        "FLIGHT_MODE",
        "GPS",
        "CRASH_CHECK",
        "FLIP",
        "AUTOTUNE",
        "PARACHUTES",
        "EKFCHECK",
        "FAILSAFE_EKFINAV",
        "BARO",
        "CPU",
        "FAILSAFE_ADSB",
        "TERRAIN",
        "NAVIGATION",
        "FAILSAFE_TERRAIN",
        "EKF_PRIMARY",
        "THRUST_LOSS_CHECK",
        "FAILSAFE_SENSORS",
        "FAILSAFE_LEAK",
        "PILOT_INPUT",
        "FAILSAFE_VIBE",
        "INTERNAL_ERROR",
        "FAILSAFE_DEADRECKON",
    ];
    // Subsystem ids start at 1.
    let index = usize::try_from(subsystem).ok()?.checked_sub(1)?;
    NAMES.get(index).copied()
}

/// The meaning of an `ERR.ECode` value, which depends on the subsystem
/// (`LogErrorCode` reuses the same numbers for different subsystems).
pub fn error_code_name(subsystem: u64, code: u64) -> Option<&'static str> {
    let specific = match (error_subsystem_name(subsystem)?, code) {
        ("MAIN", 1) => Some("INS_DELAY"),
        ("RADIO", 2) => Some("LATE_FRAME"),
        ("CRASH_CHECK", 1) => Some("CRASH"),
        ("CRASH_CHECK", 2) => Some("LOSS_OF_CONTROL"),
        ("FLIP", 2) => Some("ABANDONED"),
        ("TERRAIN", 2) => Some("MISSING_TERRAIN_DATA"),
        ("NAVIGATION", 2) => Some("FAILED_TO_SET_DESTINATION"),
        ("NAVIGATION", 3) => Some("RESTARTED_RTL"),
        ("NAVIGATION", 4) => Some("FAILED_CIRCLE_INIT"),
        ("NAVIGATION", 5) => Some("DEST_OUTSIDE_FENCE"),
        ("NAVIGATION", 6) => Some("RTL_MISSING_RNGFND"),
        ("INTERNAL_ERROR", 1) => Some("INTERNAL_ERRORS_DETECTED"),
        ("PARACHUTES", 2) => Some("PARACHUTE_TOO_LOW"),
        ("PARACHUTES", 3) => Some("PARACHUTE_LANDED"),
        ("EKFCHECK", 0) => Some("VARIANCE_CLEARED"),
        ("EKFCHECK", 2) => Some("BAD_VARIANCE"),
        ("BARO", 2) => Some("BARO_GLITCH"),
        ("BARO", 3) => Some("BAD_DEPTH"),
        ("GPS", 2) => Some("GPS_GLITCH"),
        ("FAILSAFE_SENSORS", 3) => Some("BAD_DEPTH"),
        // The code is the number of the core that became primary.
        ("EKF_PRIMARY", _) => return Some("PRIMARY_LANE_CHANGED"),
        // The code is the number of the mode that could not be entered.
        ("FLIGHT_MODE", _) => return Some("MODE_CHANGE_FAILED"),
        (name, 0) if is_failsafe(name) => Some("FAILSAFE_RESOLVED"),
        // Fence errors encode active breaches as a bitmask. Zero resolved above.
        ("FAILSAFE_FENCE", _) => Some("FAILSAFE_OCCURRED"),
        (name, 1) if is_failsafe(name) => Some("FAILSAFE_OCCURRED"),
        _ => None,
    };
    specific.or(match code {
        0 => Some("ERROR_RESOLVED"),
        1 => Some("FAILED_TO_INITIALISE"),
        4 => Some("UNHEALTHY"),
        _ => None,
    })
}

/// True if an `ERR` record reports that a problem ended: code 0, except for
/// `FLIGHT_MODE`, whose code is the number of the mode that could not be
/// entered (0 is `STABILIZE` on a copter and `MANUAL` on a plane), and
/// `EKF_PRIMARY`, whose code is the number of the core that took over.
pub fn is_error_resolved(subsystem: u64, code: u64) -> bool {
    code == 0
        && !matches!(
            error_subsystem_name(subsystem),
            Some("FLIGHT_MODE" | "EKF_PRIMARY")
        )
}

fn is_failsafe(subsystem: &str) -> bool {
    // CPU is the main loop lockup failsafe, which cuts the motors.
    // PILOT_INPUT is the ArduSub failsafe for lost manual control.
    subsystem.starts_with("FAILSAFE")
        || matches!(subsystem, "THRUST_LOSS_CHECK" | "CPU" | "PILOT_INPUT")
}

/// The name of an `EV.Id` value (`LogEvent`).
pub fn event_name(id: u64) -> Option<&'static str> {
    const EVENTS: &[(u64, &str)] = &[
        (10, "ARMED"),
        (11, "DISARMED"),
        (15, "AUTO_ARMED"),
        (17, "LAND_COMPLETE_MAYBE"),
        (18, "LAND_COMPLETE"),
        (19, "LOST_GPS"),
        (21, "FLIP_START"),
        (22, "FLIP_END"),
        (25, "SET_HOME"),
        (26, "SET_SIMPLE_ON"),
        (27, "SET_SIMPLE_OFF"),
        (28, "NOT_LANDED"),
        (29, "SET_SUPERSIMPLE_ON"),
        (30, "AUTOTUNE_INITIALISED"),
        (31, "AUTOTUNE_OFF"),
        (32, "AUTOTUNE_RESTART"),
        (33, "AUTOTUNE_SUCCESS"),
        (34, "AUTOTUNE_FAILED"),
        (35, "AUTOTUNE_REACHED_LIMIT"),
        (36, "AUTOTUNE_PILOT_TESTING"),
        (37, "AUTOTUNE_SAVEDGAINS"),
        (38, "SAVE_TRIM"),
        (39, "SAVEWP_ADD_WP"),
        (41, "FENCE_ENABLE"),
        (42, "FENCE_DISABLE"),
        (43, "ACRO_TRAINER_OFF"),
        (44, "ACRO_TRAINER_LEVELING"),
        (45, "ACRO_TRAINER_LIMITED"),
        (46, "GRIPPER_GRAB"),
        (47, "GRIPPER_RELEASE"),
        (49, "PARACHUTE_DISABLED"),
        (50, "PARACHUTE_ENABLED"),
        (51, "PARACHUTE_RELEASED"),
        (52, "LANDING_GEAR_DEPLOYED"),
        (53, "LANDING_GEAR_RETRACTED"),
        (54, "MOTORS_EMERGENCY_STOPPED"),
        (55, "MOTORS_EMERGENCY_STOP_CLEARED"),
        (56, "MOTORS_INTERLOCK_DISABLED"),
        (57, "MOTORS_INTERLOCK_ENABLED"),
        (58, "ROTOR_RUNUP_COMPLETE"),
        (59, "ROTOR_SPEED_BELOW_CRITICAL"),
        (60, "EKF_ALT_RESET"),
        (61, "LAND_CANCELLED_BY_PILOT"),
        (62, "EKF_YAW_RESET"),
        (63, "AVOIDANCE_ADSB_ENABLE"),
        (64, "AVOIDANCE_ADSB_DISABLE"),
        (65, "AVOIDANCE_PROXIMITY_ENABLE"),
        (66, "AVOIDANCE_PROXIMITY_DISABLE"),
        (67, "GPS_PRIMARY_CHANGED"),
        (71, "ZIGZAG_STORE_A"),
        (72, "ZIGZAG_STORE_B"),
        (73, "LAND_REPO_ACTIVE"),
        (74, "STANDBY_ENABLE"),
        (75, "STANDBY_DISABLE"),
        (76, "FENCE_ALT_MAX_ENABLE"),
        (77, "FENCE_ALT_MAX_DISABLE"),
        (78, "FENCE_CIRCLE_ENABLE"),
        (79, "FENCE_CIRCLE_DISABLE"),
        (80, "FENCE_ALT_MIN_ENABLE"),
        (81, "FENCE_ALT_MIN_DISABLE"),
        (82, "FENCE_POLYGON_ENABLE"),
        (83, "FENCE_POLYGON_DISABLE"),
        (85, "EK3_SOURCES_SET_TO_PRIMARY"),
        (86, "EK3_SOURCES_SET_TO_SECONDARY"),
        (87, "EK3_SOURCES_SET_TO_TERTIARY"),
        (90, "AIRSPEED_PRIMARY_CHANGED"),
        (163, "SURFACED"),
        (164, "NOT_SURFACED"),
        (165, "BOTTOMED"),
        (166, "NOT_BOTTOMED"),
        (167, "EKF_MAG_OFFSETS_SAVED"),
    ];
    lookup(EVENTS, id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vehicles_from_banner() {
        assert_eq!(
            Vehicle::from_banner("ArduCopter V4.6.0-dev (c8dd3041)"),
            Some(Vehicle::Copter)
        );
        assert_eq!(
            Vehicle::from_banner("ArduPlane V4.5.7"),
            Some(Vehicle::Plane)
        );
        assert_eq!(
            Vehicle::from_banner("ArduRover V4.5.0"),
            Some(Vehicle::Rover)
        );
        assert_eq!(Vehicle::from_banner("APMrover2 V3.1"), Some(Vehicle::Rover));
        assert_eq!(Vehicle::from_banner("ArduSub V4.1.0"), Some(Vehicle::Sub));
        assert_eq!(Vehicle::from_banner("ChibiOS: 331fe75d"), None);
        assert_eq!(Vehicle::Copter.name(), "copter");
    }

    #[test]
    fn mode_names_depend_on_the_vehicle() {
        assert_eq!(Vehicle::Copter.mode_name(0), Some("STABILIZE"));
        assert_eq!(Vehicle::Copter.mode_name(4), Some("GUIDED"));
        assert_eq!(Vehicle::Copter.mode_name(5), Some("LOITER"));
        assert_eq!(Vehicle::Copter.mode_name(9), Some("LAND"));
        assert_eq!(Vehicle::Copter.mode_name(8), None);
        assert_eq!(Vehicle::Plane.mode_name(5), Some("FBWA"));
        assert_eq!(Vehicle::Plane.mode_name(19), Some("QLOITER"));
        assert_eq!(Vehicle::Rover.mode_name(4), Some("HOLD"));
        assert_eq!(Vehicle::Sub.mode_name(19), Some("MANUAL"));
        assert_eq!(Vehicle::Sub.mode_name(200), None);
    }

    #[test]
    fn reasons_subsystems_codes_events() {
        assert_eq!(mode_reason_name(0), Some("UNKNOWN"));
        assert_eq!(mode_reason_name(2), Some("GCS_COMMAND"));
        assert_eq!(mode_reason_name(26), Some("INITIALISED"));
        assert_eq!(mode_reason_name(55), Some("FENCE_REENABLE"));
        assert_eq!(mode_reason_name(56), None);

        assert_eq!(error_subsystem_name(0), None);
        assert_eq!(error_subsystem_name(1), Some("MAIN"));
        assert_eq!(error_subsystem_name(6), Some("FAILSAFE_BATT"));
        assert_eq!(error_subsystem_name(16), Some("EKFCHECK"));
        assert_eq!(error_subsystem_name(31), Some("FAILSAFE_DEADRECKON"));
        assert_eq!(error_subsystem_name(32), None);

        assert_eq!(error_code_name(6, 1), Some("FAILSAFE_OCCURRED"));
        assert_eq!(error_code_name(6, 0), Some("FAILSAFE_RESOLVED"));
        assert_eq!(error_code_name(19, 1), Some("FAILSAFE_OCCURRED"));
        assert_eq!(error_code_name(19, 0), Some("FAILSAFE_RESOLVED"));
        assert_eq!(error_code_name(16, 2), Some("BAD_VARIANCE"));
        assert_eq!(error_code_name(16, 0), Some("VARIANCE_CLEARED"));
        assert_eq!(error_code_name(12, 1), Some("CRASH"));
        assert_eq!(error_code_name(10, 7), Some("MODE_CHANGE_FAILED"));
        assert_eq!(error_code_name(3, 4), Some("UNHEALTHY"));
        assert_eq!(error_code_name(3, 0), Some("ERROR_RESOLVED"));
        assert_eq!(error_code_name(11, 2), Some("GPS_GLITCH"));
        // These three were FAILED_TO_INITIALISE (or ERROR_RESOLVED for core
        // 0), FAILED_TO_INITIALISE and unnamed.
        assert_eq!(error_code_name(24, 0), Some("PRIMARY_LANE_CHANGED"));
        assert_eq!(error_code_name(24, 1), Some("PRIMARY_LANE_CHANGED"));
        assert_eq!(error_code_name(28, 1), Some("FAILSAFE_OCCURRED"));
        assert_eq!(error_code_name(26, 3), Some("BAD_DEPTH"));
        assert!(is_error_resolved(6, 0) && !is_error_resolved(6, 1));
        assert!(!is_error_resolved(10, 0) && !is_error_resolved(24, 0));
        assert_eq!(error_code_name(3, 9), None);
        assert_eq!(error_code_name(99, 1), None);

        assert_eq!(event_name(10), Some("ARMED"));
        assert_eq!(event_name(11), Some("DISARMED"));
        assert_eq!(event_name(18), Some("LAND_COMPLETE"));
        assert_eq!(event_name(167), Some("EKF_MAG_OFFSETS_SAVED"));
        assert_eq!(event_name(1), None);
    }
}
