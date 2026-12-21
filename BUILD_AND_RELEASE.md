# Local builds and GitHub Releases

Use PlatformIO, Python with cryptography, Node.js and a C++17 host compiler.
Follow [firmware setup](Firmware/README.md) and [OTA signing](Firmware/OTA.md)
before building. Preserve the installation signing identity. Build the v3
sensor before the host suite to resolve Bosch dependencies.

```sh
pio run -d Firmware/sensor -e sensor_pcb_v3 -e sensor_pcb_v4
pio run -d Firmware/station -e station_s3
python Firmware/tests/run_tests.py
python -m unittest discover -s Firmware/tests -p "test_*.py"
```

For C++ security analysis, use the local CodeQL CLI with the C++ query pack.
Trace clean PlatformIO builds with CodeQL database creation, check that each
target was extracted and review the local analysis results. Keep databases
and scan output outside Git. Record [hardware tests](Firmware/HARDWARE_TESTPLAN.md)
separately. No hosted build runs after a push.

## Stable release

Verify both signed OTA packages, the matching station image, archive, install
guide, release notes and checksums locally. Run
`python Firmware/tools/check_publication.py --staged` before committing and
`python Firmware/tools/check_publication.py --revision HEAD` before pushing.
Keep credentials, signing keys and device data private.

For an approved release, push the reviewed revision and confirm the remote
branch SHA. In Bash set V to the bare version and SHA to the full tested
commit. Stop if the tag or release already exists. From the repository root:

```bash
(
  set -e
  cd Firmware/releases
  sha256sum -c "SHA256SUMS-$V.txt"
  gh release create "v$V" --target "$SHA" --notes-file "RELEASE-NOTES-$V.txt" \
    "INSTALL-$V.txt" "RELEASE-NOTES-$V.txt" "SHA256SUMS-$V.txt" \
    "sensor-v3-$V.ota" "sensor-v4-$V.ota" "station-$V.bin" "w-charger-$V.zip"
)
```

Verify the remote tag commit. Download the seven assets to a fresh directory
and compare their SHA-256 hashes with the local files.
