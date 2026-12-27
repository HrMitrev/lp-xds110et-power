use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR not set"));

    // Place memory.x on the linker search path for cortex-m-rt's link.x.
    fs::copy("memory.x", out_dir.join("memory.x")).expect("failed to copy memory.x");
    println!("cargo:rustc-link-search={}", out_dir.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");

    if env::var_os("CARGO_FEATURE_BMP").is_some() {
        build_blackmagic(&out_dir);
    }
}

fn find_bmp_root() -> PathBuf {
    let candidates = [
        Path::new("third_party/blackmagic"),
        Path::new("../firmware_src/third_party/blackmagic"),
    ];
    for cand in candidates {
        if cand.join("src/gdb_main.c").is_file() {
            return cand.to_path_buf();
        }
    }
    panic!(
        "Black Magic Debug sources not found in third_party/blackmagic or ../firmware_src/third_party/blackmagic. \
         Run `python3 firmware_src/scripts/fetch_bmp.py` first."
    );
}

fn query_gcc_file(gcc: &str, extra_args: &[&str], query_arg: &str) -> PathBuf {
    let out = Command::new(gcc)
        .args([
            "-mcpu=cortex-m4",
            "-mthumb",
            "-mfloat-abi=hard",
            "-mfpu=fpv4-sp-d16",
        ])
        .args(extra_args)
        .arg(query_arg)
        .output()
        .unwrap_or_else(|e| panic!("failed to invoke `{gcc}`: {e}"));
    assert!(
        out.status.success(),
        "`{gcc} {query_arg}` failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let path_str = String::from_utf8_lossy(&out.stdout).trim().to_string();
    PathBuf::from(path_str)
}

fn build_blackmagic(out_dir: &Path) {
    let bmp_root = find_bmp_root();
    let bmp_src = bmp_root.join("src");
    let gen_inc = out_dir.join("bmp_gen");
    fs::create_dir_all(&gen_inc).expect("failed to create bmp_gen dir");

    // Generate version.h matching firmware_src/Makefile.
    let vcs_tag = Command::new("git")
        .args([
            "-C",
            bmp_root.to_str().expect("non-UTF8 bmp_root"),
            "describe",
            "--always",
            "--dirty",
        ])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "v2.0-openfw".to_string());

    let version_h = format!("#define FIRMWARE_VERSION \"v2.0-{vcs_tag}\"\n");
    let version_h_path = gen_inc.join("version.h");
    if fs::read_to_string(&version_h_path).ok().as_deref() != Some(version_h.as_str()) {
        fs::write(&version_h_path, version_h).expect("failed to write version.h");
    }

    let core_srcs = [
        "command.c",
        "crc32.c",
        "exception.c",
        "gdb_main.c",
        "gdb_packet.c",
        "hex_utils.c",
        "maths_utils.c",
        "morse.c",
        "remote.c",
        "rtt.c",
        "timing.c",
    ];

    let target_srcs = [
        "target/adi.c",
        "target/adiv5.c",
        "target/adiv5_jtag.c",
        "target/adiv5_swd.c",
        "target/adiv6.c",
        "target/cortex.c",
        "target/cortexm.c",
        "target/gdb_reg.c",
        "target/jtag_devs.c",
        "target/jtag_scan.c",
        "target/onboard_flash.c",
        "target/semihosting.c",
        "target/sfdp.c",
        "target/spi.c",
        "target/target.c",
        "target/target_flash.c",
        "target/stm32_common.c",
        "target/stm32f1.c",
        "target/stm32f4.c",
        "target/stm32g0.c",
        "target/stm32h5.c",
        "target/stm32h7.c",
        "target/stm32l0.c",
        "target/stm32l4.c",
        "target/stm32mp15.c",
        "target/stm32wb0.c",
        "target/nrf51.c",
        "target/nrf54l.c",
        "target/nrf91.c",
        "target/msp432e4.c",
        "target/msp432p4.c",
        "target/mspm0.c",
        "target/icepick.c",
        "target/lpc_common.c",
        "target/lpc11xx.c",
        "target/lpc15xx.c",
        "target/lpc17xx.c",
        "target/lpc40xx.c",
        "target/lpc43xx.c",
        "target/lpc546xx.c",
        "target/lpc55xx.c",
        "target/sam3x.c",
        "target/sam4l.c",
        "target/samd.c",
        "target/samx5x.c",
        "target/imxrt.c",
        "target/kinetis.c",
        "target/nxpke04.c",
        "target/s32k3xx.c",
        "target/renesas_ra.c",
        "target/puya.c",
        "target/target_probe.c",
    ];

    let local_bmp_srcs = [
        "../firmware_src/src/bmp/bmp_cc23xx_hooks.c",
        "../firmware_src/src/bmp/ti_cc_common.c",
        "../firmware_src/src/bmp/cc23xx.c",
    ];

    println!("cargo:rerun-if-changed=src/bmp/c_shim/bmp_shim.c");
    println!("cargo:rerun-if-changed=src/bmp/c_shim/platform.h");
    println!("cargo:rerun-if-changed=../firmware_src/src/bmp/ti_cc_common.h");
    for src in &local_bmp_srcs {
        println!("cargo:rerun-if-changed={src}");
    }

    let gcc = env::var("ARM_GCC").unwrap_or_else(|_| "arm-none-eabi-gcc".to_string());

    let mut build = cc::Build::new();
    build
        .compiler(&gcc)
        .opt_level(3)
        .debug(true)
        .warnings(false)
        .flag("-mcpu=cortex-m4")
        .flag("-mthumb")
        .flag("-mfloat-abi=hard")
        .flag("-mfpu=fpv4-sp-d16")
        .flag("--specs=nano.specs")
        .flag("-ffunction-sections")
        .flag("-fdata-sections")
        .flag("-std=gnu11")
        .include("src/bmp/c_shim")
        .include(&gen_inc)
        .include(&bmp_src)
        .include(bmp_src.join("include"))
        .include(bmp_src.join("target"))
        .define("NO_LIBOPENCM3", "1")
        .define("CONFIG_BMDA", "0")
        .define("ENABLE_DEBUG", "0")
        .define("ENABLE_RTT", "1")
        .define("ADVERTISE_NOACKMODE", "1")
        .define("CONFIG_CORTEXM", "1")
        .define("CONFIG_STM", "1")
        .define("CONFIG_NRF", "1")
        .define("CONFIG_TI", "1")
        .define("CONFIG_TI_ICEPICK", "1")
        .define("CONFIG_LPC", "1")
        .define("CONFIG_SAM", "1")
        .define("CONFIG_NXP", "1")
        .define("CONFIG_RA", "1")
        .define("CONFIG_PUYA", "1")
        .define("CONFIG_GD32", "1")
        .file("src/bmp/c_shim/bmp_shim.c");

    for src in core_srcs.iter().chain(target_srcs.iter()) {
        build.file(bmp_src.join(src));
    }
    for src in &local_bmp_srcs {
        build.file(src);
    }

    build.compile("blackmagic");

    // Wire local TI CC23xx hooks into unmodified upstream adiv5.c and cortexm.c via linker --wrap.
    for sym in [
        "adiv5_dp_init",
        "adi_configure_ap",
        "lpc55_dmap_probe",
        "mspm0_probe",
    ] {
        println!("cargo:rustc-link-arg=--wrap={sym}");
    }

    // Link newlib-nano (`libc_nano.a`) and `libgcc.a` for the compiled BMP C core.
    let libc_nano = query_gcc_file(
        &gcc,
        &["--specs=nano.specs"],
        "-print-file-name=libc_nano.a",
    );
    let libgcc = query_gcc_file(&gcc, &[], "-print-libgcc-file-name");

    if let Some(dir) = libc_nano.parent() {
        println!("cargo:rustc-link-search=native={}", dir.display());
    }
    if let Some(dir) = libgcc.parent() {
        println!("cargo:rustc-link-search=native={}", dir.display());
    }
    println!("cargo:rustc-link-lib=static=c_nano");
    println!("cargo:rustc-link-lib=static=gcc");
}
