# Publication and privacy review

## Firmware 4.4.18 — 2026-12-19

Prepared from verified `main` baseline `38e5d58` (`v4.4.17`). The release
includes dual-slot compressed OTA staging, `WCH2` binary history streaming,
4-slot batch recording pools, dashboard/OTA UI updates, dual-core concurrency
and stack/power fixes, RISC-V/Xtensa assembly optimizations, and the expanded
39-suite host/concurrency test coverage.

- Verified the existing installation key (`.tools/ota/signing.key`) against
  `Firmware/shared/include/ota_public_key.h` and prior trusted `4.4.17` OTA
  packages without replacing any signing identity.
- Verified both `sensor-v3-4.4.18.ota` and `sensor-v4-4.4.18.ota` signatures
  and compared each payload byte-for-byte with its final compiled `firmware.bin`;
  synchronized `station-4.4.18.bin` with its final `station_s3` build.
- Retired superseded `4.4.16` release binaries from `Firmware/releases/`
  (preserved in Git tag `v4.4.16` and GitHub Releases), keeping `4.4.18` and
  previous full release `4.4.17`, and removed local ignored scratch/cache
  directories while keeping `.tools/`, `AGENTS.md`, `.agents/` and
  `ota_public_key.h` excluded from Git.
- Scanned the worktree, staged blobs, final commit, firmware binaries and ZIP
  archive members with `Firmware/tools/check_publication.py` (0 findings) and
  ran `Firmware/tests/test_publication.py` (7/7 passing).
- Earlier historical findings documented below remain separate; no Git history
  rewrite or credential rotation was performed. No hardware board was flashed
  or physically measured during release preparation.

## Firmware 4.4.11 - 2026-11-28

The publication scope includes the onboarding changes, release notes, station application, both signed node packages and the update bundle. The onboarding browser test uses a generated session token and synthetic network data. Signing material and local agent instructions stay outside the public tree.

## Firmware 4.4.10 — 2026-11-22

The release uses the existing installation key. The build and package checks cover the station application, both signed node payloads, ZIP members and checksum manifests. Public dashboard images are rendered locally from synthetic fixtures. Private keys, hardware captures, local guidance and intermediate builds stay outside Git. The publication checker scans the current tree and new Git objects. Earlier historical findings are documented below.

## Firmware 4.4.4 preparation - 2026-11-07

Prepared from verified main `1c6a4ba` after merged PR #36. All maintained local
audit work, English documentation and new versioned packages are included.
Previous packages remain byte-identical. The existing signing identity matches
the trusted public header and prior sensor packages; new payloads match final
builds. ZIP members, slot bounds and all manifests are verified.

Worktree, staged blobs and final commit are scanned before push, including
firmware and archive contents. Keys, device data, agent files, dependency/build
caches and raw diagnostic logs remain ignored. The audit evidence uses relative
paths. Existing historical findings below remain separate; no history rewrite
or credential rotation is performed. No board is flashed or physically measured.

## Firmware 4.4.1 publication

The publication baseline is `c9bf109`, the merge of
[PR #31](https://github.com/Ans1S/esp32-c3-iot-sensor-board/pull/31).
The new branch retains the existing 4.3.5, 4.4.0 and 4.4.1 work and packages,
then refreshes the root README and publication safeguards. A local ignored
snapshot preserves the pre-publication working copy.

### Review scope and result

- Scan every tracked or nonignored new file, including firmware bytes and ZIP
  members; repeat against the actual index and final commit before publishing.
  The working-tree pass covers 361 files and 72 archive members with no findings.
- Review credential assignments, provider tokens, private-key material,
  signed access URLs, personal build paths and private file names. A separate
  inventory checks email addresses, local-network addresses and MAC addresses.
  The remaining email is upstream license attribution; setup-network addresses
  and locally administered test MACs are intentional examples, not credentials.
- Inspect all public raster images and their metadata, including the five new
  embedded-page captures. Public images contain no EXIF/XMP metadata. The new
  views use fixed example measurements, generic node names, reserved example
  IP addresses and local demo MACs. Password/key fields remain empty. Original
  user screenshots are not copied into the repository.
- Inventory ignored local files. Signing keys, the installation public header,
  build/dependency caches, raw source renders, agent guidance, local snapshots
  and previous artifact archives remain outside Git. Add exclusions for device
  exports, NVS/flash dumps, raw captures, SSH/cloud authentication directories,
  client certificates, VPN files and package-registry credentials.
- Remove the broad factory-image exception. Permit only the reviewed versioned
  station applications despite the general binary exclusion. Explicit binary
  attributes and byte-preserving release text keep Git clones, ZIP members and
  SHA-256 manifests consistent across Windows/macOS/Linux. Required source,
  build scripts and key-initialization instructions stay public.
- Verify the existing installation key against the trusted header, verify all
  seven retained sensor packages and compare both current sensor payloads with
  final builds. Synchronize the station package with its final compiled image,
  then rebuild its complete ZIP and checksums. No installation key is replaced.
  All sixteen manifest entries and both update-bundle member sets match. A
  version-specific manifest covers the six current release download assets.

The seven publication regressions include ignored-data rejection, retained
public build inputs, staged/worktree disagreement, ZIP/binary scanning and
new-history findings. All 24 production host suites, eight embedded browser
suites, cryptographic/package/library/upload/script checks and all three
PlatformIO builds pass. No hardware was flashed or physically measured.

### Historical findings remain separate

The baseline reachable-history scan covers 652 unique file blobs and 72 archive
members. It reports 48 personal-path occurrences, 114 signed-download-URL
occurrences and one previously tracked local agent file. These are occurrences,
not counts of unique credentials. No provider-token or complete private-key
material is detected by these rules. URL validity and permissions are not
tested. The scan does not perform OCR or prove the absence of every secret.

The current exclusions do not remove already published Git objects. This
publication does not rewrite history or revoke third-party access. Retain the
earlier review below as the record of the original cleanup.

## Previous review — firmware 4.3.4, 2026-10-07

This review prepares firmware 4.3.4 and the changes after commit `1f690bc` /
[PR #30](https://github.com/Ans1S/esp32-c3-iot-sensor-board/pull/30) for public
GitHub publication. It is a targeted credential/privacy review, not an
application security audit or proof that every possible secret is absent.

### Previous publication scope

- Inspect all tracked/new publication candidates, actual staged Git blobs and
  the final commit tree. Checks include source/docs, hardware files, binary
  firmware and four ZIP archives containing 61 members.
- Check complete private-key blocks, common provider tokens, credential
  literals, signed access URLs, personal home/build paths and local-file names.
  Reports contain categories and locations only, never matched values.
- Inspect the three README dashboard/settings/OTA screenshots visually. Their
  device addresses, network, identifiers and IP are synthetic demo fixtures;
  credential fields are blank. Pixel-only text requires visual review because
  the byte scanner is not OCR.
- Verify the final V3/V4 OTA signatures with the existing installation public
  header, compare the signing identity with previous trusted packages, and
  match new payloads to their final build outputs. Match the station application
  to its final build and regenerate all three SHA-256 checksums.

No actual credentials, private signing-key material, signed access URLs or
personal build paths were detected in the cleaned publication candidates.
The ignored installation private key and public header remain local. Local
agent instructions, the project release skill, build outputs, raw screenshots,
device captures and the old release archive are outside the publication set.

### Corrections made

The initial review found personal compiler paths in the newly built firmware
and previous distribution binaries. Both projects now use
`shared/scripts/public_build_paths.py`; compiler prefix mapping covers project,
Arduino framework and dependency sources. The final applications and signed
packages pass the byte scan. See
[GCC's mapping behavior](https://gcc.gnu.org/onlinedocs/gcc/Preprocessor-Options.html#index-fmacro-prefix-map).

Eleven older path-bearing binaries were preserved in an ignored local archive
and withdrawn from the current release directory. Seven were previously
tracked; four were unpublished 4.3.2/4.3.3 intermediates. The current directory
contains only the two 4.3.4 OTA packages, the station application and their
documentation/checksums. No flash dump containing NVS or device recordings was
created or uploaded.

The previous Git hooks only scanned text and printed the matching source line.
They now run `tools/check_publication.py` against actual staged/pushed blobs and
newly introduced commit history, including binary bytes and ZIP members. A
working-tree edit cannot hide an already staged secret. Bare private-key PEM
markers in the TLS parser are distinguished from key material; the firmware
contains parser strings and the legitimate public verification key.

### Already published history

The baseline historical scan before creating this release covered 570 reachable
file blobs and the archive members.
It found old personal build paths and signed third-party download URLs, plus a
previously tracked agent-instruction file. No provider token or complete private
key material was detected by these rules. The signed URLs' current validity and
permissions were not tested; the review did not request them over the network.

Cleaning the current tree does **not** erase those already published objects.
This PR does not rewrite history, force-push old branches, revoke external
credentials or modify third-party accounts. Historical removal would require
a separately coordinated repository rewrite and cannot retract existing
clones or caches. Do not describe the entire historical repository as clean.

## Reproduce the checks

Run from the repository root:

```sh
python Firmware/tests/test_publication.py
python Firmware/tools/check_publication.py
python Firmware/tools/check_publication.py --staged
python Firmware/tools/check_publication.py --revision HEAD
python Firmware/tools/check_publication.py --history
git config core.hooksPath .githooks
```

The historical command intentionally reports the existing old findings. The
current worktree/index/commit checks must pass before publishing new changes.
The checker is heuristic; unrelated formats, encrypted archives, opaque secret
encodings and pixel-only text can require additional manual inspection.
