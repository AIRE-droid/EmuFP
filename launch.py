#!/usr/bin/env python3
"""Boot the original EmuFP fp UI.

Defaults include both USB-C mass storage and the emulated SD card attached.
Opt-in and opt-out options:

  --preview   experimental sensor/ISP path (approximate ISP on every frame)
  --no-usb    detach USB-C mass storage
  --no-sd     detach emulated SD card

The launcher never presses camera buttons.
"""
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

from session_guard import session_is_live

ROOT = Path(__file__).resolve().parent
BOOT = ROOT / 'boot-lab'

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--headless', action='store_true', help='Run without opening the QEMU display window')
parser.add_argument('--label', default='main-screen')
parser.add_argument('--paused', action='store_true', help='Leave the guest paused before normal startup')
parser.add_argument('--no-qmp', action='store_true', help='Use a GDB-only headless diagnostic session')
parser.add_argument('--keep-running', action='store_true', help='Retain a headless guest for inspection')
parser.add_argument('--no-preview', action='store_true',
                    help='Deprecated: the ordinary boot path is the default now')
parser.add_argument('--preview', action='store_true',
                    help='Enable the experimental sensor preview path (slow: runs '
                         'the approximate ISP on every frame)')
parser.add_argument('--dng-folder', type=Path,
                    help='Use this folder as the sensor-preview DNG input')
parser.add_argument('--prepare', action='store_true',
                    help='Regenerate the sensor stream before boot')
parser.add_argument('--limit', type=int, default=26,
                    help='Sensor DNG preparation limit; 0 means all')
parser.add_argument('--seconds', type=float, default=None,
                    help='Boot observation interval (default: 120)')
parser.add_argument('--usb', dest='usb_inserted', action='store_true', default=None,
                    help='Attach USB-C mass storage (on by default)')
parser.add_argument('--no-usb', dest='usb_inserted', action='store_false',
                    help='Detach USB-C mass storage')
parser.add_argument('--sd', dest='sd_inserted', action='store_true', default=None,
                    help='Attach emulated SD card (on by default)')
parser.add_argument('--no-sd', dest='sd_inserted', action='store_false',
                    help='Detach emulated SD card')
parser.add_argument('--usb-folder', type=Path,
                    help='Select the host folder backing USB mass storage')
parser.add_argument('--sd-folder', type=Path,
                    help='Select the host folder backing emulated SD card')
parser.add_argument('--config', type=Path, default=ROOT / 'boot_options.json',
                    help='Path to boot options JSON configuration file')
parser.add_argument('--mode', choices=['STILL', 'CINE', 'still', 'cine'],
                    help='Initial camera mode (STILL or CINE)')
parser.add_argument('--settings', type=Path, default=None,
                    help='Path to persistence settings JSON file (default: persistence_settings.json)')
parser.add_argument('--no-settings', action='store_true',
                    help='Boot with clean factory defaults (do not preload persistence settings)')
parser.add_argument('--mic', dest='mic_enabled', action='store_true', default=None,
                    help='Enable live host microphone input into the camera audio DSP')
parser.add_argument('--no-mic', dest='mic_enabled', action='store_false',
                    help='Disable live host microphone input')
parser.add_argument('--audio-device', default=None,
                    help='AVFoundation audio device selector (e.g. ":1", or "auto")')
parser.add_argument('--audio-input', type=Path, default=None,
                    help='Raw s16le 48kHz stereo file or FIFO for EMUFP_AUDIO_INPUT')
args = parser.parse_args()

if args.no_settings and args.settings is not None:
    parser.error('--no-settings and --settings contradict each other')

boot_options = {}
config_file = args.config if args.config.is_absolute() else (ROOT / args.config)
if config_file.is_file():
    try:
        boot_options = json.loads(config_file.read_text())
        print(f"Loaded boot configuration from {config_file.name}: {boot_options}")
    except Exception as e:
        print(f"Warning: Failed to parse {config_file}: {e}")

camera_mode = (args.mode or boot_options.get('mode', 'STILL')).upper()
if camera_mode not in ('STILL', 'CINE'):
    camera_mode = 'STILL'
os.environ['EMUFP_INITIAL_MODE'] = camera_mode.lower()

if args.no_settings:
    os.environ.pop('EMUFP_SAVE_AREA_IMAGE', None)
    os.environ['EMUFP_NO_DEFAULT_PERSISTENCE'] = '1'
else:
    os.environ.pop('EMUFP_NO_DEFAULT_PERSISTENCE', None)
    settings_val = args.settings or boot_options.get('persistence_settings')
    if settings_val:
        settings_path = Path(settings_val) if Path(settings_val).is_absolute() else (ROOT / settings_val)
        baseline_path = ROOT / 'context' / 'menu-setting-baseline-v502.json'
        persistence_module = ROOT / 'persistence_settings.py'
        if not persistence_module.is_file() or not baseline_path.is_file():
            if args.settings is not None:
                parser.error('Persistence settings compilation is unavailable: baseline data is withheld.')
            os.environ.pop('EMUFP_SAVE_AREA_IMAGE', None)
        elif not settings_path.is_file():
            if args.settings is not None:
                parser.error(f'Persistence settings file not found: {settings_path}')
            os.environ.pop('EMUFP_SAVE_AREA_IMAGE', None)
        else:
            from persistence_settings import compile_settings_json
            save_area_bin = ROOT / '.runtime' / 'save-area.bin'
            meta = compile_settings_json(settings_path, save_area_bin, baseline_path=baseline_path)
            os.environ['EMUFP_SAVE_AREA_IMAGE'] = str(save_area_bin.resolve())
            print(f"Compiled persistence settings {settings_path.name} -> {save_area_bin} (checksum 0x{meta['checksum']:08x})")
    else:
        os.environ.pop('EMUFP_SAVE_AREA_IMAGE', None)

if not args.headless and boot_options.get('headless'):
    args.headless = bool(boot_options['headless'])
if args.seconds is None:
    args.seconds = float(boot_options.get('seconds', 120))


def detect_avfoundation_mic_device():
    ffmpeg = shutil.which('ffmpeg') or ('/opt/homebrew/bin/ffmpeg' if Path('/opt/homebrew/bin/ffmpeg').exists() else None)
    if not ffmpeg:
        return None
    try:
        res = subprocess.run(
            [ffmpeg, '-hide_banner', '-f', 'avfoundation', '-list_devices', 'true', '-i', ''],
            capture_output=True, text=True, timeout=5
        )
    except Exception:
        return None
    in_audio = False
    devices = []
    for line in res.stderr.splitlines():
        if 'AVFoundation audio devices:' in line:
            in_audio = True
            continue
        if 'AVFoundation video devices:' in line:
            in_audio = False
            continue
        if in_audio:
            m = re.search(r'\[(\d+)\]\s+(.+)$', line.strip())
            if m:
                devices.append((f':{m.group(1)}', m.group(2).strip()))
    if not devices:
        return None
    for dev_id, name in devices:
        low = name.lower()
        if ('macbook' in low or 'built-in' in low or
                ('microphone' in low and not any(bad in low for bad in ('iphone', 'teams', 'virtual', 'zoom')))):
            return dev_id, name
    return devices[0]


if args.audio_input is not None:
    audio_path = args.audio_input if args.audio_input.is_absolute() else (ROOT / args.audio_input)
    if not audio_path.exists():
        parser.error(f'Audio input file/FIFO not found: {audio_path}')
    os.environ['EMUFP_AUDIO_INPUT'] = str(audio_path.resolve())
elif args.mic_enabled is False:
    os.environ.pop('EMUFP_AUDIO_INPUT', None)
elif 'EMUFP_AUDIO_INPUT' not in os.environ:
    mic_enabled = args.mic_enabled if args.mic_enabled is not None else (
        False if args.headless else bool(boot_options.get('mic', True))
    )
    if mic_enabled:
        dev_opt = str(args.audio_device or boot_options.get('audio_device', 'auto')).strip()
        if dev_opt.lower() == 'auto':
            detected = detect_avfoundation_mic_device()
            if detected:
                dev_id, dev_name = detected
                os.environ['EMUFP_AUDIO_INPUT'] = f'avfoundation:{dev_id}'
                print(f'Host microphone enabled: {dev_id} ({dev_name}) -> EMUFP_AUDIO_INPUT=avfoundation:{dev_id}')
            else:
                print('Warning: --mic enabled but no AVFoundation microphone detected (ffmpeg missing or no audio devices).')
        else:
            dev_id = f':{dev_opt}' if dev_opt.isdigit() else dev_opt
            os.environ['EMUFP_AUDIO_INPUT'] = f'avfoundation:{dev_id}'
            print(f'Host microphone enabled: {dev_id} -> EMUFP_AUDIO_INPUT=avfoundation:{dev_id}')

# Storage configuration (both USB-C mass storage and SD card on by default).
if args.usb_inserted is not None:
    usb_inserted = args.usb_inserted
elif 'usb_inserted' in boot_options:
    usb_inserted = bool(boot_options['usb_inserted'])
else:
    usb_inserted = True

if args.sd_inserted is not None:
    sd_inserted = args.sd_inserted
elif 'sd_inserted' in boot_options:
    sd_inserted = bool(boot_options['sd_inserted'])
else:
    sd_inserted = True

usb_folder_val = args.usb_folder or boot_options.get('usb_folder', 'USB' if (ROOT / 'USB').is_dir() else 'USB_SDIM0534_JPG')
sd_folder_val = args.sd_folder or boot_options.get('sd_folder', 'card' if (ROOT / 'card').is_dir() else 'SD_card')

usb_folder_path = (ROOT / usb_folder_val) if not Path(usb_folder_val).is_absolute() else Path(usb_folder_val)
sd_folder_path = (ROOT / sd_folder_val) if not Path(sd_folder_val).is_absolute() else Path(sd_folder_val)

if usb_inserted:
    os.environ['EMUFP_USB_ENABLE'] = '1'
    os.environ['EMUFP_USB_FOLDER'] = str(usb_folder_path.resolve())
else:
    os.environ.pop('EMUFP_USB_ENABLE', None)
    os.environ.pop('EMUFP_USB_IMAGE', None)
    os.environ.pop('EMUFP_USB_FOLDER', None)

if sd_inserted:
    os.environ['EMUFP_SD_PRESENT'] = '1'
    os.environ['EMUFP_SD_FOLDER'] = str(sd_folder_path.resolve())
else:
    os.environ['EMUFP_SD_PRESENT'] = '0'
    os.environ.pop('EMUFP_SD_IMAGE', None)
    os.environ.pop('EMUFP_SD_FOLDER', None)

sensor_options = args.dng_folder is not None or args.prepare
# Preview is OFF unless asked for. The experimental sensor/ISP path runs the
# approximate ISP over every captured frame and is the single largest cost in an
# interactive session, so the ordinary boot path is the default.
preview_enabled = args.preview
if args.no_preview:
    preview_enabled = False
elif not preview_enabled:
    preview_enabled = bool(boot_options.get('preview', False))
sensor_lab = preview_enabled or sensor_options
if args.no_preview and args.preview:
    parser.error('--no-preview and --preview contradict each other')
if args.no_preview and sensor_options:
    parser.error('DNG preparation requires the sensor preview path; remove --no-preview')

# Keep opt-in sensor settings separate from ordinary boot. No QMP key/button
# event is sent from this launcher; interactive keys are handled by QEMU.
from extract_firmware import verify_runtime
try:
    verify_runtime()
except ValueError as error:
    parser.error(str(error))

run_dir = BOOT / 'runs' / f'{args.label}-cortex-a7'
record = run_dir / 'result.json'
if record.exists():
    live = json.loads(record.read_text()).get('live_session', {})
    try:
        active = session_is_live(live)
    except OSError as error:
        parser.error(f'Cannot verify the saved session: {error}. Use another --label to preserve it.')
    if active:
        parser.error('This label has a live session. Stop it with session.py or choose another --label.')
    for sock_key in ('gdb_socket', 'qmp_socket'):
        sock_path = live.get(sock_key)
        if sock_path and Path(sock_path).exists():
            try:
                Path(sock_path).unlink()
            except OSError:
                pass

if sensor_lab:
    sensor_launcher = BOOT / 'sensor-lab' / 'launch.py'
    if not sensor_launcher.exists():
        parser.error('The experimental sensor preview path is not included in this release package.')
    command = [sys.executable, str(sensor_launcher),
               '--label', args.label, '--seconds', str(args.seconds),
               '--experimental-raw12', '--adapt-readout', '--diagnostic-isp',
               '--diagnostic-output-completion', '--approximate-isp',
               '--start-preview']
    if usb_inserted and not sd_inserted:
        command.append('--usb-only')
    else:
        command.append('--usb' if usb_inserted else '--no-usb')
        command.append('--sd' if sd_inserted else '--no-sd')
    if not args.headless:
        command.append('--accept-at-gui-up')
    if args.headless:
        command.append('--headless')
        if not args.keep_running:
            command.append('--keep-running')
    if args.keep_running and '--keep-running' not in command:
        command.append('--keep-running')
    if args.paused:
        command.append('--paused')
    if args.no_qmp:
        command.append('--no-qmp')
    if args.dng_folder:
        command += ['--dng-folder', str(args.dng_folder.resolve()), '--prepare']
    elif args.prepare:
        command.append('--prepare')
    command += ['--limit', str(args.limit)]
else:
    command = [sys.executable, str(BOOT / 'sd-lab' / 'launch.py'),
               '--label', args.label, '--seconds', str(args.seconds)]
    if args.headless:
        command.append('--headless')
        if not args.keep_running:
            command.append('--keep-running')
    if args.keep_running and '--keep-running' not in command:
        command.append('--keep-running')
    if args.paused:
        command.append('--paused')
    if args.no_qmp:
        command.append('--no-qmp')
    if usb_inserted and not sd_inserted:
        command.append('--usb-only')
    elif not usb_inserted and not sd_inserted:
        # Neither transport: no image build, no card init.
        command.append('--no-storage')

try:
    subprocess.run(command, cwd=ROOT, check=True)
finally:
    # USB-backed headless sessions are retained by the lower launcher for
    # diagnostics. Unless explicitly requested, close that exact run on exit.
    if (args.headless and not args.keep_running and record.exists()):
        state = json.loads(record.read_text()).get('live_session')
        if state:
            subprocess.run([sys.executable, str(BOOT / 'firmware-ui' / 'session.py'),
                            str(run_dir), '--stop'], cwd=ROOT, check=False)
    live_after_run = False
    if record.exists():
        try:
            state = json.loads(record.read_text()).get('live_session')
            live_after_run = bool(state and session_is_live(state))
        except (OSError, ValueError, TypeError):
            live_after_run = True
    if usb_inserted and not live_after_run:
        try:
            sys.path.insert(0, str(BOOT / 'usb-lab'))
            from storage import sync_out as sync_usb
            sync_usb()
        except Exception as error:
            print(f'USB storage synchronization on shutdown: {error}', flush=True)
