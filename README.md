# sw2sc-next

A clean-room SolidWorks → SolidCraft importer plugin, built on the open-source
[sw2sc](https://github.com/bobthecooldad/sw2sc) project.

`sw2sc-next` packages the **SolidCraft importer plugin** from that lineage (the Rust
`sw2sc-core` converter and the `sw2sc-plugin` WebAssembly component) together with its
related test cases. It opens SolidWorks parts (`.sldprt`) and assemblies (`.sldasm`) in
SolidCraft, keeping the model structure. Editable feature-tree modification of
`.sldprt` parts is **limited support**: it works only when the plugin can decode the
feature tree and reproduce the saved solid; otherwise the saved solid is imported and
the loss report lists what was not converted.

## Origin and attribution

- **Earliest source:** [`bobthecooldad/sw2sc`](https://github.com/bobthecooldad/sw2sc),
  first commit `787166b` on 2026-11-23 ("sw2sc: clean-room SolidWorks to SolidCraft
  converter, with a SolidCraft importer plugin"), MIT licensed.
- **This project:** extracts and continues the plugin code from that project under the
  name **sw2sc-next**, with a renamed plugin package (`sw2sc-next`) and English/Chinese
  UI text for the plugin's runtime messages. The original MIT licence and copyright
  notice are preserved in [`LICENSE`](LICENSE).
- **Clean-room:** the converter reads SolidWorks files directly from public
  specifications and sample-file study. It does not use the SolidWorks API/SDK,
  needs no SolidWorks licence, and contains no proprietary code.
- **Third-party code:** parts of the rib, hole and sketch readers are ported from
  [cadkit-kernel](https://github.com/civilkit/cadkit-kernel) (MIT OR Apache-2.0); see
  [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).

## What the plugin does

- Opens `.sldprt` parts with their feature tree: sketches, dimensions, relations,
  extrudes/cuts, revolves, fillets, chamfers, Hole Wizard holes, mirrors, patterns,
  threads, shells and more.
- **Limited support for modifying `.sldprt` feature trees:** the tree is editable in
  SolidCraft only when every step converts and the rebuild matches the solid SolidWorks
  saved. Parts with unsupported features, sketches or end conditions fall back to the
  saved solid as an Import feature, with the limitations listed in the loss report.
- Opens `.sldasm` assemblies as designs: components, placements, hidden/suppressed
  occurrences, part geometry, and optional links to separately converted designs named
  after the files beside the assembly.
- Rebuilds the feature tree in SolidCraft and checks it against the solid SolidWorks
  saved; when the rebuild matches, the design keeps the editable tree, otherwise the
  saved solid is embedded as an Import feature and the loss report lists what was not
  converted.
- Turns SolidWorks' Y-up frame to SolidCraft's Z-up frame.
- Localizes its runtime progress messages, logs, summaries and loss-report items into
  **English** and **Simplified Chinese**.

Plugin manifest identity:

| Field | Value |
|---|---|
| Plugin id | `sw2sc-next` |
| Display name | `SolidWorks Importer (sw2sc-next)` |
| Component module | `sw2sc-next.wasm` |
| File extensions | `.sldprt`, `.sldasm` |
| Capabilities | `formats@0.2`, `evaluate@0.2` |
| Permissions | `clock`, `input_folder` |

## Support status

| Format | Import | Feature-tree modification |
|---|---|---|
| `.sldprt` (part) | Supported, including saved solid geometry | **Limited support** — editable only when the complete tree decodes and rebuilds to the saved solid; otherwise imported as a solid |
| `.sldasm` (assembly) | Structure and geometry supported; optional links to designs beside it | Not supported (structure import only) |

## Interface language

The import dialog has a **`language`** option:

- `auto` (default) — follows the opened document's language: a SolidWorks document whose
  feature/configuration names are Chinese imports with Chinese messages, otherwise
  English.
- `zh` — Simplified Chinese.
- `en` — English.

The dialog's option labels themselves are bilingual static text because SolidCraft 0.66
does not provide localized manifest strings. Its WebAssembly plugin sandbox also exposes
neither the host UI language nor the system locale to a plugin, so `auto` reads the
document's own language (the language SolidWorks used when saving the file); use `zh` or
`en` to override it explicitly.

## Build

Requirements: Rust with the `wasm32-unknown-unknown` target, `wasm-tools`, and Python 3
for the version-stamping script.

```powershell
rustup target add wasm32-unknown-unknown
cargo install wasm-tools
powershell -File plugin/build.ps1
```

`build.ps1` writes the version from [`VERSION`](VERSION) into the manifest and Cargo
workspace, builds `sw2sc-plugin` for `wasm32-unknown-unknown`, wraps it as a component
into `plugin/package/sw2sc-next/sw2sc-next.wasm`, creates `plugin/sw2sc-next.zip`, and -
when `solidcraft-cli` is installed - runs `solidcraft-cli plugin check sw2sc-next.zip`.

Manual build from `plugin/`:

```powershell
python stamp_version.py
cargo build --release --target wasm32-unknown-unknown -p sw2sc-plugin
wasm-tools component new target/wasm32-unknown-unknown/release/sw2sc_plugin.wasm `
  -o package/sw2sc-next/sw2sc-next.wasm
```

## Install in SolidCraft

Open **Preferences › Plugins › Install plugin…**, choose `plugin/sw2sc-next.zip`, review
the package, and allow the memory it asks for. The manifest requests up to 1024 MiB for
large parts; a package asking above SolidCraft's default ceiling needs the user's
approval for that limit.

## Tests

```powershell
# Rust unit and integration tests
cd plugin
cargo test --release -p sw2sc-core

# Check the plugin package without running code
solidcraft-cli plugin check plugin/package/sw2sc-next
```

Plugin test cases live in `plugin/package/sw2sc-next/tests/*.json`. They are driven by
`solidcraft-cli plugin test <folder>` and expect matching local SolidWorks fixtures
(`part.SLDPRT`, `assembly.SLDASM`, `machine.SLDASM`) placed in that folder; fixtures are
not redistributed and are git-ignored. A large plugin memory request can be allowed for a
test run with a limits file:

```powershell
solidcraft-cli --plugin-limits plugin-limits.json plugin test plugin/package/sw2sc-next
```

where `plugin-limits.json` sets `max_memory_mib` (and optionally the other ceilings) high
enough for the fixture being tested.

## Repository layout

```text
sw2sc-next/
├── LICENSE
├── README.md
├── THIRD_PARTY_NOTICES.md
├── VERSION
└── plugin/
    ├── Cargo.toml / Cargo.lock
    ├── build.ps1
    ├── stamp_version.py
    ├── sw2sc-core/            # Rust converter library, clean-room readers, rebuild search
    │   ├── src/
    │   └── tests/
    ├── sw2sc-plugin/          # SolidCraft importer component (WIT `importer-plugin`)
    │   ├── src/lib.rs
    │   └── wit/plugin.wit
    └── package/
        └── sw2sc-next/
            ├── plugin.json    # plugin manifest
            └── tests/         # plugin test case definitions (local fixtures git-ignored)
```

This project intentionally contains only the plugin code and its related tests; it does
not include the Python reference converter, vault GUI, or a changelog.

## Licence and trademarks

MIT — see [`LICENSE`](LICENSE). The MIT notice from the original `sw2sc` project is
preserved.

SolidWorks is a trademark of Dassault Systèmes; Parasolid is a trademark of Siemens. They
are named here only to say which files this tool reads. This project is not affiliated
with, endorsed by or sponsored by either company, and contains none of their code.
