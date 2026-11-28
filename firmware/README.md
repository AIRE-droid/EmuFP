# Local firmware inputs and generated components

From the package root, run `python3 extract_firmware.py "/path/to/firmware-update.bin"`.
The extractor reads the update from that path and writes its outputs to this directory.
The supported update SHA-256 is
`c9fa76f32f523bb2dc9a3fbda39418c31573cab6a1aa5c56d28c371862066ed8`.

The extractor verifies the update identity and stored-byte checksums. It
leaves the input file intact and writes the following files:

- `main-region_copyrighted.bin`: original 49,245,696-byte main payload,
  loaded at physical `0x40000000`, executed through the `0xC0000000` alias.
- `secondary-region_copyrighted.bin`: original 236,032-byte secondary payload,
  loaded at `0x42EF6E00`, virtual alias `0xC2EF6E00`.
- `extraction.json`: input hash, region boundaries, checksums and output hashes.

During boot, the firmware builds its own MMU table.

All extracted components are local generated files ignored by `.gitignore`.
Only this README is distributed. Other firmware versions are rejected because
startup addresses and hardware assumptions were recovered for this exact update.
