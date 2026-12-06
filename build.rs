use std::path::PathBuf;
use std::{env, fs};

fn main() {
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    // The crash-record linker fragment (`_crash` in the CRASH region) and
    // the WCH-LinkE memory map, which the runtime's `link.x` includes.
    fs::copy("osc-crash.x", out.join("osc-crash.x")).unwrap();
    fs::copy("boards/osc-adapter-wchlinke/memory.x", out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rustc-link-arg-bins=-Tosc-crash.x");
    println!("cargo:rerun-if-changed=osc-crash.x");
    println!("cargo:rerun-if-changed=boards/osc-adapter-wchlinke/memory.x");
    println!("cargo:rerun-if-changed=build.rs");
}
