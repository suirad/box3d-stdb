#[cfg(not(any(
    all(target_arch = "wasm32", target_os = "unknown"),
    all(not(target_arch = "wasm32"), target_pointer_width = "64")
)))]
compile_error!(
    "box3d-sys (stdb flavor) targets wasm32-unknown-unknown and 64-bit native platforms only"
);

// Lint scope: allows live on this module so they cover ONLY the generated bindings —
// handwritten code (stdb.rs) is fully linted. Every entry is forced by bindgen output:
// - naming: C identifiers verbatim
// - approx_constant: B3_PI must match the C header's TRUNCATED 3.14159265359f bit-for-bit;
//   f64::consts::PI would diverge from what the C side computes with
// - useless_transmute / ptr_offset_with_cast / missing_safety_doc: bindgen's bitfield
//   accessors and prelude (regenerated on version bumps — hand-fixes would be clobbered)
mod bindings {
    #![allow(non_camel_case_types, non_snake_case, non_upper_case_globals)]
    #![allow(
        clippy::approx_constant,
        clippy::missing_safety_doc,
        clippy::ptr_offset_with_cast,
        clippy::useless_transmute
    )]
    // One file for both flavors: generated without layout tests, the output is
    // identical for wasm32 and x86_64 (checked when regenerating).
    include!("bindings.rs");
}
pub use bindings::*;

// The shim libc and allocator: wasm only. On native targets the platform libc
// provides these symbols, and defining them here would replace it.
#[cfg(target_arch = "wasm32")]
mod stdb;
#[cfg(target_arch = "wasm32")]
pub use stdb::smoke;
