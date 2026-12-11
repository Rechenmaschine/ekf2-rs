use std::env;
use std::path::{Path, PathBuf};

/// Cargo feature (upper-case, as in `CARGO_FEATURE_*`) → PX4 `CONFIG_EKF2_*` define.
const FEATURE_DEFINES: &[(&str, &str)] = &[
    ("GNSS", "CONFIG_EKF2_GNSS"),
    ("GNSS_YAW", "CONFIG_EKF2_GNSS_YAW"),
    ("MAGNETOMETER", "CONFIG_EKF2_MAGNETOMETER"),
    ("BAROMETER", "CONFIG_EKF2_BAROMETER"),
    ("BARO_COMPENSATION", "CONFIG_EKF2_BARO_COMPENSATION"),
    ("AIRSPEED", "CONFIG_EKF2_AIRSPEED"),
    ("RANGE_FINDER", "CONFIG_EKF2_RANGE_FINDER"),
    ("OPTICAL_FLOW", "CONFIG_EKF2_OPTICAL_FLOW"),
    ("EXTERNAL_VISION", "CONFIG_EKF2_EXTERNAL_VISION"),
    ("AUX_VEL", "CONFIG_EKF2_AUXVEL"),
    ("DRAG_FUSION", "CONFIG_EKF2_DRAG_FUSION"),
    ("WIND", "CONFIG_EKF2_WIND"),
    ("TERRAIN", "CONFIG_EKF2_TERRAIN"),
    ("GRAVITY_FUSION", "CONFIG_EKF2_GRAVITY_FUSION"),
    ("SIDESLIP", "CONFIG_EKF2_SIDESLIP"),
];

/// EKF sources compiled unconditionally, relative to the `EKF` directory.
const CORE_SOURCES: &[&str] = &[
    "ekf.cpp",
    "ekf_helper.cpp",
    "estimator_interface.cpp",
    "height_control.cpp",
    "position_fusion.cpp",
    "velocity_fusion.cpp",
    "yaw_fusion.cpp",
    "control.cpp",
    "covariance.cpp",
    "imu_down_sampler/imu_down_sampler.cpp",
    "aid_sources/fake_height_control.cpp",
    "aid_sources/fake_pos_control.cpp",
    "aid_sources/ZeroGyroUpdate.cpp",
    "aid_sources/ZeroVelocityUpdate.cpp",
    "aid_sources/zero_innovation_heading_update.cpp",
    "output_predictor/output_predictor.cpp",
    "bias_estimator/bias_estimator.cpp",
];

/// Feature-gated EKF sources, relative to the `EKF` directory.
const FEATURE_SOURCES: &[(&str, &str)] = &[
    ("GNSS", "aid_sources/gnss/gnss_checks.cpp"),
    ("GNSS", "aid_sources/gnss/gnss_height_control.cpp"),
    ("GNSS", "aid_sources/gnss/gps_control.cpp"),
    ("GNSS", "yaw_estimator/EKFGSF_yaw.cpp"),
    ("GNSS_YAW", "aid_sources/gnss/gnss_yaw_control.cpp"),
    ("MAGNETOMETER", "aid_sources/magnetometer/mag_control.cpp"),
    ("MAGNETOMETER", "aid_sources/magnetometer/mag_fusion.cpp"),
    ("BAROMETER", "aid_sources/barometer/baro_height_control.cpp"),
    ("AIRSPEED", "aid_sources/airspeed/airspeed_fusion.cpp"),
    (
        "RANGE_FINDER",
        "aid_sources/range_finder/range_finder_consistency_check.cpp",
    ),
    (
        "RANGE_FINDER",
        "aid_sources/range_finder/range_height_control.cpp",
    ),
    (
        "RANGE_FINDER",
        "aid_sources/range_finder/range_height_fusion.cpp",
    ),
    (
        "RANGE_FINDER",
        "aid_sources/range_finder/sensor_range_finder.cpp",
    ),
    (
        "OPTICAL_FLOW",
        "aid_sources/optical_flow/optical_flow_control.cpp",
    ),
    (
        "OPTICAL_FLOW",
        "aid_sources/optical_flow/optical_flow_fusion.cpp",
    ),
    (
        "EXTERNAL_VISION",
        "aid_sources/external_vision/ev_control.cpp",
    ),
    (
        "EXTERNAL_VISION",
        "aid_sources/external_vision/ev_height_control.cpp",
    ),
    (
        "EXTERNAL_VISION",
        "aid_sources/external_vision/ev_pos_control.cpp",
    ),
    (
        "EXTERNAL_VISION",
        "aid_sources/external_vision/ev_vel_control.cpp",
    ),
    (
        "EXTERNAL_VISION",
        "aid_sources/external_vision/ev_yaw_control.cpp",
    ),
    ("AUX_VEL", "aid_sources/auxvel/auxvel_fusion.cpp"),
    ("DRAG_FUSION", "aid_sources/drag/drag_fusion.cpp"),
    ("SIDESLIP", "aid_sources/sideslip/sideslip_fusion.cpp"),
    ("GRAVITY_FUSION", "aid_sources/gravity/gravity_fusion.cpp"),
    ("TERRAIN", "terrain_control.cpp"),
    ("WIND", "wind.cpp"),
];

/// PX4 support library sources, relative to `src/lib`.
const LIB_SOURCES: &[&str] = &[
    "geo/geo.cpp",
    "atmosphere/atmosphere.cpp",
    "lat_lon_alt/lat_lon_alt.cpp",
    "world_magnetic_model/geo_mag_declination.cpp",
];

fn feature_enabled(feature: &str) -> bool {
    env::var_os(format!("CARGO_FEATURE_{feature}")).is_some()
}

fn is_bare_metal() -> bool {
    env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("none")
}

/// Returns `path`, panicking if the vendored file is missing.
fn vendored(path: PathBuf) -> PathBuf {
    assert!(
        path.exists(),
        "[ekf2-sys] vendored PX4 file missing: {}",
        path.display()
    );
    path
}

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());

    let px4_src_dir = manifest_dir.join("vendor/PX4-Autopilot/src");
    let ekf2_module_dir = px4_src_dir.join("modules/ekf2");
    let ekf_dir = ekf2_module_dir.join("EKF");
    let lib_dir = px4_src_dir.join("lib");
    // Provides the allocator API and include-path shims for PX4 headers:
    //   px4_platform_common/ — minimal platform stubs (no PX4 OS dependency)
    //   uORB/topics/         — plain C structs; PX4's ekf.h includes them by
    //                          this fixed path. Not the uORB pub/sub system.
    let wrapper_dir = manifest_dir.join("wrapper");

    let include_dirs = [
        ekf2_module_dir.clone(), // <EKF/ekf.h>
        ekf_dir.clone(),
        ekf_dir.join("python"), // <ekf_derivation/generated/...>
        lib_dir.join("matrix"),
        lib_dir.join("geo"),
        lib_dir.join("atmosphere"),
        lib_dir.join("lat_lon_alt"),
        lib_dir.join("world_magnetic_model"),
        px4_src_dir.clone(), // <lib/ringbuffer/...>
        lib_dir.clone(),     // <mathlib/math/...>
        wrapper_dir.clone(), // <px4_platform_common/...>, <uORB/topics/...>
    ];

    let defines: Vec<&str> = FEATURE_DEFINES
        .iter()
        .filter(|(feature, _)| feature_enabled(feature))
        .map(|&(_, define)| define)
        .collect();

    compile_cpp(&include_dirs, &defines, &ekf_dir, &lib_dir, &wrapper_dir);
    generate_bindings(&include_dirs, &defines, &wrapper_dir, &out_dir);

    println!("cargo:rerun-if-changed=wrapper/");
    println!("cargo:rerun-if-changed=vendor/PX4-Autopilot/");
    println!("cargo:rerun-if-changed=build.rs");
}

fn compile_cpp(
    include_dirs: &[PathBuf],
    defines: &[&str],
    ekf_dir: &Path,
    lib_dir: &Path,
    wrapper_dir: &Path,
) {
    let mut build = cc::Build::new();
    build
        .cpp(true)
        .std("c++17")
        .includes(include_dirs)
        // Suppress warnings from vendored PX4 code
        .flag_if_supported("-Wno-unused-parameter")
        .flag_if_supported("-Wno-unused-variable")
        .flag_if_supported("-Wno-unused-but-set-variable")
        .flag_if_supported("-Wno-sign-compare")
        .flag_if_supported("-Wno-missing-field-initializers")
        .flag_if_supported("-Wno-deprecated-declarations")
        .flag_if_supported("-Wno-strict-aliasing")
        // Needed for correct float behaviour
        .flag_if_supported("-fno-associative-math")
        // Keep C++ strictly non-throwing across the FFI boundary.
        .flag_if_supported("-fno-exceptions")
        .flag_if_supported("-fno-rtti");

    for define in defines {
        build.define(define, "1");
    }

    // Without MODULE_NAME: ECL_INFO/WARN/ERR fall through to printf/fprintf —
    // the client provides the implementation (e.g. via c-stubs on bare-metal).
    // With MODULE_NAME: ECL macros route to our no-op PX4_DEBUG stubs, silencing
    // all output. This is the default; enable the `logging` feature to opt out.
    if !feature_enabled("LOGGING") {
        build.define("MODULE_NAME", "\"ekf2_rs\"");
    }

    if is_bare_metal() {
        build
            // Disable C assert() to avoid pulling hosted libc assert runtime.
            .define("NDEBUG", None)
            // In this mode we intentionally avoid auto-linking a host C++ stdlib.
            .cpp_link_stdlib(None);
    }

    let feature_sources = FEATURE_SOURCES
        .iter()
        .filter(|(feature, _)| feature_enabled(feature))
        .map(|&(_, src)| src);
    for src in CORE_SOURCES.iter().copied().chain(feature_sources) {
        build.file(vendored(ekf_dir.join(src)));
    }
    for src in LIB_SOURCES {
        build.file(vendored(lib_dir.join(src)));
    }
    build.file(wrapper_dir.join("ekf2_wrapper.cpp"));

    build.compile("ekf2_cpp");
}

fn generate_bindings(
    include_dirs: &[PathBuf],
    defines: &[&str],
    wrapper_dir: &Path,
    out_dir: &Path,
) {
    let clang_args = ["-xc++".to_owned(), "-std=c++17".to_owned()]
        .into_iter()
        .chain(
            include_dirs
                .iter()
                .map(|dir| format!("-I{}", dir.display())),
        )
        .chain(defines.iter().map(|define| format!("-D{define}=1")))
        // The header only needs freestanding headers (stdint.h, stddef.h,
        // stdbool.h). Without this, clang defers to the target's libc headers,
        // and newer newlib/libclang combinations then lack the stdint types.
        .chain(is_bare_metal().then(|| "-ffreestanding".to_owned()));

    bindgen::Builder::default()
        .header(wrapper_dir.join("ekf2_wrapper.h").to_str().unwrap())
        .use_core()
        .ctypes_prefix("::core::ffi")
        .clang_args(clang_args)
        // Only emit what the header declares (Ekf-prefixed types and functions).
        .allowlist_function("ekf2_.*")
        .allowlist_type("Ekf.*")
        .derive_default(true)
        // Inputs get no Default: an all-zero value disagrees with PX4's own
        // initialisers (e.g. `in_air`, EV frames) and is never a valid input.
        .no_default("Ekf.*Sample|EkfSystemFlagUpdate|EkfAllocator")
        .derive_copy(true)
        .derive_debug(true)
        .parse_callbacks(Box::new(bindgen::CargoCallbacks::new()))
        .generate()
        .expect("bindgen failed to generate bindings from wrapper/ekf2_wrapper.h")
        .write_to_file(out_dir.join("bindings.rs"))
        .expect("could not write bindings.rs");
}
