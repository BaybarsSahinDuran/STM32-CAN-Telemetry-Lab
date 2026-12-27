# Continuous integration

## `ci.yml`: every push and pull request

| Job | What it does |
| --- | --- |
| Host tests | Builds with warnings as errors and runs CTest: Ubuntu GCC, Ubuntu Clang, Ubuntu Clang with AddressSanitizer and UBSan, Windows MinGW GCC |
| DBC matches C codec | Runs the check in [can-database.md](can-database.md) |
| Firmware | Builds the three images with ARM GNU 12.2.MPACBTI-Rel1 and warnings as errors, uploads `.elf`, `.bin`, `.hex` and `.map` as the artifact `firmware`, then checks the size budget |

- A newer push to the same branch cancels the older run.
- A branch with an open pull request runs twice: once for the branch and once for the merge result.
- MSVC is not covered.

## `release.yml`: tags `v*`

It calls `ci.yml`, so a release passes the same jobs. It then creates a GitHub release from the files that this run built and tested, with a `SHA256SUMS` file. A tag with a hyphen, such as `v0.3.0-rc1`, becomes a pre-release.

If the release already exists, the job fails and does not replace published files.

To check a download:

```bash
sha256sum --check SHA256SUMS
```

## Size budget

`tools/check_size.py` compares each image with a fixed budget and writes a table to the job summary. The budgets come from the device limits, not from the current size.

| Image | Flash budget | RAM budget |
| --- | --- | --- |
| `ecu_simulator_f103c6` | 24 of 32 KB | 8 of 10 KB |
| `ecu_simulator_f103c8` | 48 of 64 KB | 16 of 20 KB |
| `gateway_logger_f407vg` | 128 of 1024 KB (sectors 0 to 4) | 96 of 128 KB |

RAM includes the stack that the linker script reserves. It is not a measurement of the stack that is really used.

```powershell
python tools/check_size.py build/firmware
```

## Supply chain

- Only actions from the `actions` organization are used, each pinned to a full commit SHA. The release itself uses the `gh` tool of the runner.
- Tokens are read-only. Only the publish job may write, and it runs no code from the repository.
- The ARM toolchain archive is checked against a pinned SHA-256 on every run, including after a cache hit.
- The CMSIS sources are cached for branches and fetched again for a release. `cmake/stm32_cmsis.cmake` pins them by tag, not by commit.

To update an action, look up the commit of the new tag and change the SHA and the version comment together:

```bash
git ls-remote --tags https://github.com/actions/checkout
```

If the output has a second line for the tag that ends in `^{}`, use the SHA of that line.
