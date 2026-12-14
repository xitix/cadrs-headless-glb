# cadrs-headless-glb

Headless CLI that loads CADRS documents (`.cadrs`, `.step`) and writes an **official binary glTF (GLB)** through `cadrs_core::glb::write`.

Built for the make3d `.cadrs` viewer integration, published separately so the upstream CADRS author can review or adopt the approach.

## Upstream

- CADRS: https://github.com/rvdende/cadrs
- Pinned upstream revision: `b2e8a1c5963bbe3bd665c3ea7fcbb76a8ac886b3` (`0.2.12-beta`)
- The CLI does **not** ship a custom GLB writer; it uses `cadrs_core::glb::write`.

## Build

Requires Rust (tested with stable). Cargo fetches the pinned upstream CADRS git dependency.

```bash
cargo build --release
# binary:
target/release/cadrs-headless
```

For offline/monorepo development, clone `github.com/rvdende/cadrs` at the pinned revision and replace the two git dependencies with local `path` dependencies in `Cargo.toml`.

## Usage

```bash
# STEP -> GLB + metadata JSON
cadrs-headless input.step out.glb out.json --deflection=0.2 --angle=15

# .cadrs -> GLB + metadata JSON (Variable Studio values applied)
cadrs-headless input.cadrs out.glb out.json

# .cadrs with parameter overrides + a new versioned .cadrs
cadrs-headless input.cadrs out.glb out.json \
  --set=diam_total=80 --set=H=40 \
  --write-cadrs=out.cadrs

# inspect exposed variables/configurations
cadrs-headless --params input.cadrs

# STEP -> STEP (official STEP writer)
cadrs-headless --step input.cadrs out.step

cadrs-headless --version
```

### Metadata JSON

The metadata includes:

- source, units, CADRS version/commit;
- GLB SHA-256, byte size, triangle count;
- bounding box (mm), volume (mm³), part names;
- tessellation deflection/angle and elapsed time.

### CADRS-specific behavior

- `.cadrs` is a ZIP package with `document.ron`; older bare `document.ron` files are accepted.
- Variable Studios are propagated and the Part Studio feature expressions are refreshed before rebuild, so features that use `#variables` build with the configured values.
- `--set=NAME=VALUE` overrides a Variable Studio variable for this run.
- `--write-cadrs=PATH` writes a new `.cadrs` containing the overridden variables; the other ZIP entries (blobs/thumbnails) are preserved.
- CADRS is Z-up; glTF output is Y-up and metres, as required by `cadrs_core::glb::write`.

## Status / limitations

- Linux x86-64 is the target used in make3d production; other targets should build but are not exercised here.
- Parameter overrides currently target Variable Studio variables, not every future configuration input kind.
- The upstream CADRS API is pinned; update the revision deliberately and rebuild.

## License

MIT. See [LICENSE](LICENSE).
