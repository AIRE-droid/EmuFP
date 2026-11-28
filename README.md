# EmuFP

EmuFP runs the target camera’s V5.02 firmware in a custom QEMU machine. You provide the firmware update locally.

## Quick start on macOS

Run these commands from the EmuFP repository root. Install the Xcode Command Line Tools with `xcode-select --install` if needed. The commands below use Homebrew.

1. Install the build tools and activate a Python 3.11 environment.

   ```sh
   brew install python@3.11 pkgconf ninja glib pixman dtc jpeg-turbo
   python3.11 -m venv ~/.venvs/emufp
   source ~/.venvs/emufp/bin/activate
   ```

2. Download the firmware and unpack it if needed. Pass the path to the update file. The extractor writes the verified payloads and manifest to the repository’s `firmware/` directory.

   ```sh
   python extract_firmware.py "/path/to/firmware-update.bin"
   python extract_firmware.py --verify
   ```

3. Download and build QEMU 10.2.0 using the official source archive.

   ```sh
   qemu_src_dir="$(mktemp -d)"
   curl -fL https://download.qemu.org/qemu-10.2.0.tar.xz -o "$qemu_src_dir/qemu-10.2.0.tar.xz"
   tar -xf "$qemu_src_dir/qemu-10.2.0.tar.xz" -C "$qemu_src_dir"
   python boot-lab/firmware-ui/build_qemu.py --source "$qemu_src_dir/qemu-10.2.0" --configure
   ```

4. Start EmuFP in **STILL** mode with the `USB/` folder attached as USB-C storage.

   ```sh
   python launch.py --mode STILL --usb --no-sd --usb-folder USB --no-mic
   ```

   Put files in `USB/` before launching. Run `python launch.py --help` for options. In a new terminal, reactivate the Python environment before running EmuFP again.

EmuFP is an independent project. See [NOTICE.txt](NOTICE.txt) for licensing and trademark information.

NOTICE: All credit goes to Gemini 3.8 Flash, GPT-6
