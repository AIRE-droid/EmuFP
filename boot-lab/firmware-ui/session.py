#!/usr/bin/env python3
"""Control a retained QEMU session through QMP."""
import argparse
import json
from pathlib import Path
import socket
import sys

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--screenshot', action='store_true')
    parser.add_argument('--stop', action='store_true')
    parser.add_argument('--quiet', action='store_true', help='Disable QEMU tracing for a retained session')
    parser.add_argument('--status', action='store_true', help='Report QEMU run state and CPU registers')
    state = parser.add_mutually_exclusive_group()
    state.add_argument('--pause', action='store_true')
    state.add_argument('--resume', action='store_true')
    args = parser.parse_args()
    session = json.loads((args.run / 'result.json').read_text())['live_session']
    if args.screenshot or args.stop or args.quiet or args.pause or args.resume or args.status:
        with socket.socket(socket.AF_UNIX) as qmp:
            qmp.settimeout(10)
            qmp.connect(session['qmp_socket'])
            stream = qmp.makefile('rb')
            json.loads(stream.readline())
            requests = [{'execute':'qmp_capabilities', 'id':'capabilities'}]
            if args.status:
                requests.extend([
                    {'execute':'query-status', 'id':'status'},
                    {'execute':'query-cpus-fast', 'id':'cpus'},
                    {'execute':'human-monitor-command', 'arguments':{'command-line':'info registers'}, 'id':'registers'},
                ])
            if args.pause or args.resume:
                requests.append({'execute':'stop' if args.pause else 'cont', 'id':'execution_state'})
            if args.screenshot:
                requests.append({'execute':'screendump', 'id':'screen', 'arguments':{
                    'filename':str((args.run / 'firmware-screen-live.png').resolve()), 'format':'png'}})
            if args.stop:
                requests.append({'execute':'quit', 'id':'quit'})
            if args.quiet:
                requests.append({'execute':'human-monitor-command', 'id':'quiet',
                                 'arguments':{'command-line':'log none'}})
            for request in requests:
                qmp.sendall(json.dumps(request).encode() + b'\n')
                while True:
                    line = stream.readline()
                    if not line and args.stop:
                        break
                    reply = json.loads(line)
                    if reply.get('id') == request['id']:
                        if 'error' in reply:
                            raise RuntimeError(reply['error'])
                        if request['id'] == 'status':
                            print('QEMU status:', json.dumps(reply.get('return'), sort_keys=True))
                        elif request['id'] == 'cpus':
                            print('QEMU CPUs:', json.dumps(reply.get('return'), sort_keys=True))
                        elif request['id'] == 'registers':
                            print(request['id'] + ':\n' + str(reply.get('return', '')).rstrip())
                        break
            if args.screenshot:
                print(args.run / 'firmware-screen-live.png')
            if args.pause or args.resume or args.stop:
                status_path = args.run / 'session-status.json'
                status_path.write_text(json.dumps({'state':'stopped' if args.stop else ('paused' if args.pause else 'running'),
                                                  'pid':session['pid']}, indent=2) + '\n')

    if args.stop:
        # QMP quit can reply before the process releases its block locks.
        import time
        transport_path = args.run / 'transport-selection.json'
        usb_only = (transport_path.exists() and
                    json.loads(transport_path.read_text()).get('sd_device_instantiated') is False)
        # USB is off by default, so syncing it unconditionally would reopen and
        # rewrite the USB image for a run that never attached it. Only sync the
        # transports this run actually instantiated.
        usb_attached = (transport_path.exists() and
                        bool(json.loads(transport_path.read_text()).get('usb_mass_storage_enabled')))
        if not usb_only:
            if transport_path.exists():
                sd_source = json.loads(transport_path.read_text()).get('sd_source_folder')
                if sd_source:
                    import os
                    os.environ['EMUFP_SD_FOLDER'] = sd_source
            sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
            from sd_folder import sync_out
        if usb_attached:
            sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'usb-lab'))
            from storage import sync_out as sync_usb
        else:
            sync_usb = None
        for attempt in range(50):
            try:
                if not usb_only:
                    sync_out()
                if sync_usb is not None:
                    sync_usb()
                break
            except (BlockingIOError, RuntimeError) as error:
                if isinstance(error, RuntimeError) and 'in use' not in str(error):
                    raise
                if attempt == 49:
                    raise
                time.sleep(0.1)

if __name__ == '__main__':
    main()
