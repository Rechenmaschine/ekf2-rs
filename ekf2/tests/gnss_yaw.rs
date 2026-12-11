#![cfg(feature = "gnss-yaw")]

use ekf2::{
    types::{GnssSample, ImuSample},
    ControlStatus, Ekf, GnssControl,
};

mod common;
use common::yaw_from_quaternion;

const HEADING_RAD: f32 = 0.7;

/// Runs a stationary vehicle with good GNSS for 30 s and returns the filter.
fn run_stationary(gnss_yaw: f32) -> Ekf<'static> {
    let mut ekf = Ekf::new().expect("EKF construction should succeed");
    let gps_control = ekf.params().gps_control() | GnssControl::YAW;
    ekf.params_mut().set_gps_control(gps_control);

    let dt_s = 0.01_f32;
    for i in 1..=3_000_u64 {
        let ts = i * 10_000;
        let imu = ImuSample::new(ts, [0.0; 3], [0.0, 0.0, -9.81 * dt_s], dt_s, dt_s);
        ekf.set_imu_data(&imu);

        if i % 10 == 0 {
            let mut gps =
                GnssSample::new(ts, 47.0, 8.0, 400.0, [0.0; 3], 0.5, 0.8, 0.2, 1.0, 3, 16);
            gps.yaw = gnss_yaw;
            gps.yaw_acc = 0.05;
            ekf.set_gps_data(&gps);
        }

        let _ = ekf.update();
    }

    ekf
}

#[test]
fn gnss_yaw_is_fused_and_sets_heading() {
    let ekf = run_stationary(HEADING_RAD);

    assert!(
        ekf.control_status().contains(ControlStatus::GNSS_YAW),
        "GNSS yaw fusion should be active: {:?}",
        ekf.control_status()
    );
    assert_ne!(ekf.aid_src_gnss_yaw().fused, 0, "GNSS yaw should be fused");

    let yaw = yaw_from_quaternion(ekf.quaternion());
    assert!(
        (yaw - HEADING_RAD).abs() < 0.05,
        "estimated yaw {yaw} should follow GNSS heading {HEADING_RAD}"
    );
}

#[test]
fn nan_gnss_yaw_is_not_fused() {
    let ekf = run_stationary(f32::NAN);

    assert!(
        !ekf.control_status().contains(ControlStatus::GNSS_YAW),
        "NaN GNSS yaw must not start yaw fusion: {:?}",
        ekf.control_status()
    );
}
