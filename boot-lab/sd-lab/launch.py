#!/usr/bin/env python3
"""Boot original EmuFP fp firmware with the experimental writable SD card."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--headless', action='store_true')
parser.add_argument('--keep-running', action='store_true', help='Retain a headless guest for playback or debugging')
parser.add_argument('--paused', action='store_true', help='Pause retained GUI for debugger inspection')
parser.add_argument('--no-qmp', action='store_true', help='Retain only GDB for headless diagnostics')
parser.add_argument('--usb-only', action='store_true',
                    help='Diagnostic mode: leave the emulated SD card absent')
parser.add_argument('--no-storage', action='store_true',
                    help='Attach neither USB nor the emulated SD card. The '
                         'fastest start: no 8 GiB image build and no card '
                         'init/FAT scan during boot.')
parser.add_argument('--label', default='sd-interactive')
parser.add_argument('--seconds', type=float, default=30)
parser.add_argument('--enable-logging', action='store_true',
                    help='Enable guest_errors log output to file (default off)')
args = parser.parse_args()
sys.path.insert(0, str(HERE.parent.parent))
from sd_folder import prepare, sync_out, CARD as sd_source_folder
env = os.environ.copy()
usb_enabled = env.get('EMUFP_USB_ENABLE') == '1'
if args.no_storage:
    # Neither transport. Nothing is prepared, built or attached, so the guest
    # boots with an empty storage subsystem, which is the cheapest possible
    # start and the default for interactive work.
    env.pop('EMUFP_USB_ENABLE', None)
    env.pop('EMUFP_SD_PRESENT', None)
    env.pop('EMUFP_SD_IMAGE', None)
    usb_enabled = False
    card = None
elif args.usb_only:
    # A genuinely USB-only boot must not pass EMUFP_SD_IMAGE: the board
    # creates and realizes an SD card whenever that variable is present,
    # regardless of the separate firmware-facing card-detect flag.
    env['EMUFP_USB_ENABLE'] = '1'
    env.pop('EMUFP_SD_PRESENT', None)
    env.pop('EMUFP_SD_IMAGE', None)
    usb_enabled = True
    card = None
else:
    card = prepare()
# The SD controller completes transfers asynchronously in this model.  The
# firmware's card-init/FAT scan loses completion when the default 20 us delay
# is used, while a 1 ms interval reaches the healthy mounted-card state.
# Apply this to SD-only boots too; USB startup is independently deferred below.
env.setdefault('EMUFP_SD_COMPLETION_NS', '1000000')
if usb_enabled:
    defer_phy = env.get('EMUFP_USB_DEFER_PHY', '0') == '1'
    if defer_phy:
        env['EMUFP_USB_DEFER_PHY'] = '1'
    else:
        env.pop('EMUFP_USB_DEFER_PHY', None)
    sys.path.insert(0, str(HERE.parent/'usb-lab'))
    from storage import prepare as prepare_usb
    env['EMUFP_USB_IMAGE'] = str(prepare_usb())
if not args.usb_only and not args.no_storage:
    env['EMUFP_SD_PRESENT'] = '1'
    env['EMUFP_SD_IMAGE'] = str(card)
else:
    env.pop('EMUFP_SD_PRESENT', None)
    env.pop('EMUFP_SD_IMAGE', None)
    if not usb_enabled and not args.no_storage:
        raise RuntimeError('--usb-only requires USB mass storage')
run = HERE.parent/'runs'/(args.label+'-cortex-a7')
run.mkdir(parents=True, exist_ok=True)
transport = {
    'sd_device_instantiated': not (args.usb_only or args.no_storage),
    'sd_image_environment_variable': env.get('EMUFP_SD_IMAGE'),
    'sd_source_folder': str(sd_source_folder.resolve())
                        if not (args.usb_only or args.no_storage) else None,
    'usb_mass_storage_enabled': usb_enabled,
    'no_storage': bool(args.no_storage),
}
if usb_enabled:
    usb_image = Path(env['EMUFP_USB_IMAGE'])
    transport.update({
        'usb_source_folder': str(Path(env.get('EMUFP_USB_FOLDER', HERE.parent.parent/'USB')).resolve()),
        'usb_image': str(usb_image),
        'usb_image_bytes': usb_image.stat().st_size,
        'usb_filesystem': 'FAT32',
        'usb_capacity_gib': usb_image.stat().st_size // (1024**3),
    })
(run/'transport-selection.json').write_text(json.dumps(transport, indent=2)+'\n')
qemu_bin = HERE.parent / 'firmware-ui/qemu-build/qemu-system-arm'
if not qemu_bin.exists() and (HERE.parent / 'firmware-ui/qemu-system-arm').exists():
    qemu_bin = HERE.parent / 'firmware-ui/qemu-system-arm'
command = [sys.executable, str(HERE.parent/'run_boot.py'),
           '--machine', 'emufp-fp', '--qemu', str(qemu_bin),
           '--seconds', str(args.seconds),
           '--label', args.label]
if args.enable_logging:
    command.append('--enable-logging')
if args.keep_running or usb_enabled or not args.headless:
    command.append('--keep-running')
    if args.paused:
        command.append('--pause-after-boot')
if args.no_qmp:
    command.append('--no-qmp')
if not args.headless:
    command += ['--display', 'cocoa']
subprocess.run(command, env=env, check=True)
if usb_enabled:
    run = HERE.parent / 'runs' / (args.label + '-cortex-a7')
if not args.headless:
    print('Controls: M/F1 MENU; arrows/F5–F8 navigation; Return OK;')
    print('[ / ] GPIO dial; comma / period ADC dial; mouse click/drag touch.')
    print('S half shutter; Space full shutter; R record; Delete delete.')

# Non-retained headless guests have released the block transport here.
if args.headless and usb_enabled and not args.keep_running and not args.usb_only:
    subprocess.run([sys.executable, str(HERE.parent/'firmware-ui/session.py'), str(run), '--stop'], check=True)
if args.headless and not args.keep_running:
    if not (args.usb_only or args.no_storage):
        sync_out()
