# Contributing to galaw

Thank you for your interest in contributing to galaw! This document provides guidelines for development, testing, and submitting changes.

## Development Setup

### Prerequisites

- Rust 1.85+ (see `rust-version` in `crates/galaw/Cargo.toml`)
- CMake 3.16+ (for C++ benchmarking)
- Python 3.7+ (for benchmark plotting)

### Optional: Pinocchio Setup

For benchmarking against C++ Pinocchio (not required for general development):

```bash
# Install Pinocchio via robotpkg (Linux only)
sudo apt install robotpkg-pinocchio

# Set environment variables
export PINOCCHIO_PREFIX=/opt/openrobots
export PKG_CONFIG_PATH=/opt/openrobots/lib/pkgconfig:$PKG_CONFIG_PATH
export LD_LIBRARY_PATH=/opt/openrobots/lib:$LD_LIBRARY_PATH

# See docs/pinocchio.md for full setup details
```

## Running Tests

```bash
# All tests
cargo test -p galaw

# Specific test file
cargo test -p galaw --test fk_correctness

# Single test
cargo test -p galaw fk_correctness::simple_arm_2dof

# With output
cargo test -p galaw -- --nocapture
```

## Running Benchmarks

### Rust Benchmarks (k and IK)

```bash
# All benchmarks
cargo bench -p galaw

# FK only
cargo bench -p galaw --bench fk_speed

# Jacobian only
cargo bench -p galaw --bench jacobian_speed

# IK only
cargo bench -p galaw --bench ik_speed
```

### C++ Pinocchio Benchmarks

Requires Pinocchio to be installed:

```bash
# Configure
cmake -S benches/cpp -B benches/cpp/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=/opt/openrobots

# Build
cmake --build benches/cpp/build -j$(nproc)

# Run (from repo root)
export LD_LIBRARY_PATH=/opt/openrobots/lib:$LD_LIBRARY_PATH
./benches/cpp/build/fk_bench
./benches/cpp/build/jacobian_bench
```

### Generate Plots

After running benchmarks:

```bash
# Generate all plots
python3 scripts/plot_bench.py

# Generate specific plot
python3 scripts/plot_bench.py fk

# Generate table
python3 scripts/plot_bench.py --plots table
```

## Code Generation

The `codegen_kinematics` binary generates ahead-of-time (AoT) kinematics implementations:

```bash
# Generate code for a URDF
cargo run --bin codegen_kinematics -- \
  assets/urdf/custom/simple_arm_2dof.urdf \
  crates/galaw/src/generated/simple_arm_2dof.rs

# Generate code for an MJCF
cargo run --bin codegen_kinematics -- \
  assets/mjcf/third_party/Boston-Dynamics_Spot/spot.xml \
  crates/galaw/src/generated/spot.rs
```

Generated code is committed to the repository.

## Coding Style

- Follow standard Rust conventions (enforced by `rustfmt`)
- Run `cargo fmt` before committing
- Use `cargo clippy` to catch common mistakes
- Keep functions focused and readable
- Add comments for non-obvious algorithms or design decisions

## Commit Messages

Follow [Conventional Commits](https://www.conventionalcommits.org/):

```
<type>: <description>

[optional body]
```

**Types:**
- `feat:` new feature
- `fix:` bug fix
- `perf:` performance improvement
- `refactor:` code restructuring (no behavior change)
- `test:` add/update tests
- `docs:` documentation changes
- `chore:` maintenance (version bumps, dependency updates, etc.)

**Examples:**
```
feat: add MJCF parsing support

fix: correct Jacobian computation for prismatic joints

perf: precompute ancestor lists to speed up Jacobian

docs: update README with new API examples
```

## Pull Requests

1. **Fork & branch**: Create a branch from `main`
   ```bash
   git checkout -b feature/your-feature
   ```

2. **Keep commits atomic**: Each commit should be logically independent and pass tests

3. **Update documentation**: If adding features, update README.md or relevant docs

4. **Run tests & benchmarks**:
   ```bash
   cargo test -p galaw
   cargo clippy -p galaw
   cargo fmt -p galaw
   ```

5. **Write a clear PR description**: Explain what, why, and any trade-offs

## Documentation

### README Maintenance

**Important**: The README is symlinked from the crate root:
- **Source**: `/README.md` (repo root)
- **Link**: `/crates/galaw/README.md` (symlink)

Always edit `/README.md` directly. The symlink ensures consistent documentation across GitHub and crates.io.

### Code Documentation

- Add doc comments to public APIs
- Include examples in doc comments where helpful
- Keep comments up-to-date with code changes

```rust
/// Computes forward kinematics for all links.
///
/// # Arguments
/// * `joint_commands` - Joint positions (radians for revolute, meters for prismatic)
/// * `data` - Output buffer for poses and Jacobians
///
/// # Returns
/// Ok if successful, Err with descriptive message on failure
///
/// # Example
/// ```ignore
/// model.compute_fk(&joint_cmds, &mut data)?;
/// println!("{:?}", data.link_poses);
/// ```
pub fn compute_fk(&self, joint_commands: &[f64], data: &mut GalawData<f64>) -> Result<(), GalawError<f64>> {
    // ...
}
```

## Project Structure

```
galaw/
├── crates/galaw/           # Main library crate
│   ├── src/
│   │   ├── parser/         # URDF and MJCF parsers
│   │   ├── generated/      # AoT-generated kinematics modules
│   │   ├── kinematics.rs   # FK, Jacobian, IK computation
│   │   └── types.rs        # Core data structures
│   ├── tests/              # Integration tests
│   └── benches/            # Criterion benchmarks
├── benches/cpp/            # C++ Pinocchio benchmarks
├── scripts/                # Utility scripts (plotting, codegen)
├── docs/                   # Documentation
└── assets/                 # Robot descriptions (URDF, MJCF)
```

## Debugging

### Enable debug output

```bash
RUST_LOG=debug cargo test -p galaw -- --nocapture
```

### Profile benchmarks

```bash
cargo bench -p galaw --bench fk_speed -- --profile-time=10
```

## Questions?

Open an issue on GitHub with:
- Clear description of the problem or feature
- Minimal reproduction case (if applicable)
- Environment details (OS, Rust version, etc.)

Thank you for contributing!
