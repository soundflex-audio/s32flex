//! Passes the S32 linker script and generates build-date version constants.

use std::env;
use std::fs;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

/// Convert days since 1970-01-01 to proleptic Gregorian `(year, month, day)`.
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = y + i64::from(m <= 2);
    (y, m as u32, d as u32)
}

fn to_bcd(v: u32) -> u8 {
    (((v / 10) % 10) << 4 | (v % 10)) as u8
}

fn build_utc_date() -> (i64, u32, u32) {
    let secs = env::var("SOURCE_DATE_EPOCH")
        .ok()
        .and_then(|s| s.parse::<i64>().ok())
        .unwrap_or_else(|| {
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_secs() as i64)
                .unwrap_or(0)
        });
    civil_from_days(secs.div_euclid(86_400))
}

fn main() {
    let dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());

    let (year, month, day) = build_utc_date();
    // Stock bootloader reads vector slot 13 (+0x34): byte 0 = ~major, byte 1 = ~minor,
    // displayed as hex "XX.YY" (e.g. stock 3.1 stores 0x0000_FEFC -> ~0xFC=03, ~0xFE=01).
    // Encode the UTC build date as BCD MM.DD so the bootloader displays e.g. "S32 12.27".
    let mm_bcd = to_bcd(month);
    let dd_bcd = to_bcd(day);
    let ver_word: u32 = (u32::from(!dd_bcd) << 8) | u32::from(!mm_bcd);
    let version_rs = format!(
        "pub const FW_BOOT_VER_WORD: usize = 0x{ver_word:08X};\n\
         pub const FW_BUILD_DATE: &str = \"{year:04}-{month:02}-{day:02}\";\n"
    );
    let ver_path = out_dir.join("version.rs");
    if fs::read_to_string(&ver_path).ok().as_deref() != Some(version_rs.as_str()) {
        fs::write(&ver_path, version_rs).unwrap();
    }

    println!("cargo:rustc-link-search={}", dir.display());
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=--gc-sections");
    println!("cargo:rustc-link-arg-bins=-Map={}", out_dir.join("s32-fw.map").display());
    println!("cargo:rerun-if-changed=link.x");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src");
    println!("cargo:rerun-if-changed=../s32-core/src");
    let git_head = dir.join("../../.git/HEAD");
    if git_head.exists() {
        println!("cargo:rerun-if-changed={}", git_head.display());
    }
    println!("cargo:rerun-if-env-changed=SOURCE_DATE_EPOCH");
}
