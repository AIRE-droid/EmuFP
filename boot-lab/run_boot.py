#!/usr/bin/env python3
"""Start QEMU with locally extracted firmware."""
import argparse
import contextlib
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
QEMU = '/opt/homebrew/bin/qemu-system-arm'

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cpu', choices=['cortex-a9', 'cortex-a7', 'cortex-a5'], default='cortex-a7')
    parser.add_argument('--seconds', type=float, default=3)
    parser.add_argument('--label', default='baseline')
    parser.add_argument('--debug-log-items', help='Optional comma-separated QEMU -d log items')
    parser.add_argument('--debug-log-filter', help='Optional QEMU -dfilter address ranges')
    parser.add_argument('--machine', choices=['none', 'emufp-fp'], default='none')
    parser.add_argument('--qemu', default=QEMU)
    parser.add_argument('--display', choices=['none', 'cocoa'], default='none')
    parser.add_argument('--keep-running', action='store_true', help='Leave a successful boot running with its sockets and PID recorded')
    parser.add_argument('--no-qmp', action='store_true', help='Retain a headless guest with only its GDB socket')
    parser.add_argument('--pause-after-boot', action='store_true', help='Retain QEMU paused at reset')
    parser.add_argument('--enable-logging', action='store_true',
                        help='Enable QEMU guest execution and error logging (default off for performance)')
    args = parser.parse_args()
    if args.pause_after_boot and not args.keep_running:
        parser.error('--pause-after-boot requires --keep-running')
    if args.no_qmp and not (args.keep_running and args.display == 'none'):
        parser.error('--no-qmp requires a retained headless guest')
    if args.seconds <= 0 or args.seconds > 600:
        parser.error('--seconds must be in (0, 600]')
    if not args.label.replace('-', '').replace('_', '').isalnum():
        parser.error('label must use letters, digits, hyphens or underscores')
    out = HERE / 'runs' / f'{args.label}-{args.cpu}'
    out.mkdir(parents=True, exist_ok=True)
    import sys
    sys.path.insert(0, str(ROOT))
    from extract_firmware import verify_runtime
    try:
        firmware = verify_runtime()
    except ValueError as error:
        parser.error(str(error))

    # as zero-initialized RAM. Duplicate loads stand in for the pre-MMU C/4 alias;
    # they are NOT coherent aliases. No peripheral or interrupt model exists.
    # Retained sockets must survive the launcher process and live in a short,
    # stable path: macOS AF_UNIX limits reject the deeply nested run directory.
    if args.keep_running and args.no_qmp:
        # Use a sandbox-approved fresh temp directory for retained GDB-only
        # sessions. macOS may deny QEMU socket creation in persistent roots.
        session_path = Path(tempfile.mkdtemp(prefix='emufp-live-'))
    elif args.keep_running:
        session_key = hashlib.sha256(str(out.resolve()).encode()).hexdigest()[:12]
        # macOS privacy controls can deny AF_UNIX socket creation under a
        # protected workspace. Allow an explicit private temp root for retained
        # diagnostic sessions while keeping the workspace default unchanged.
        session_root = Path(os.environ.get('EMUFP_SESSION_ROOT', ROOT / '.runtime' / 'sessions'))
        session_path = session_root / session_key
        session_path.mkdir(parents=True, exist_ok=True)
        for sock_file in (session_path / 'gdb.sock', session_path / 'qmp.sock'):
            if sock_file.exists():
                is_live = False
                try:
                    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as test_sock:
                        test_sock.settimeout(0.5)
                        test_sock.connect(str(sock_file))
                        is_live = True
                except (ConnectionRefusedError, socket.timeout):
                    is_live = False
                except Exception:
                    is_live = False
                if is_live:
                    parser.error(f'Retained socket path already exists: {session_path}; stop its guest or choose another label')
                else:
                    try:
                        sock_file.unlink()
                    except OSError:
                        pass
    else:
        session_path = out / 'session'
    session_context = (contextlib.nullcontext(str(session_path)) if args.keep_running
                       else tempfile.TemporaryDirectory(prefix='emufp-boot-'))
    with session_context as tmp:
        path = str(Path(tmp) / 'gdb.sock')
        # TCG translation cache. The default is small for a guest that runs a
        # modern C++ firmware with its own GUI toolkit: a full boot thrashes it
        # and pays repeated re-translation. EMUFP_TCG_TB_SIZE makes the size an
        # explicit, measurable choice instead of an inherited default.
        accel = 'tcg'
        if os.environ.get('EMUFP_TCG_TB_SIZE'):
            accel += ',tb-size=' + os.environ['EMUFP_TCG_TB_SIZE']
        cmd = [args.qemu, '-M', args.machine, '-cpu', args.cpu, '-accel', accel, '-m', '4G',
               '-display', args.display, '-serial', 'none', '-monitor', 'none']
        if args.pause_after_boot:
            cmd.append('-S')
        if args.no_qmp:
            cmd += ['-gdb', f'unix:{path},server=on,wait=off']
        else:
            cmd += ['-qmp', f'unix:{tmp}/qmp.sock,server=on,wait=off']
        logging_enabled = args.enable_logging or os.environ.get('EMUFP_LOGGING') == '1' or args.debug_log_items
        if logging_enabled:
            log_item = args.debug_log_items or 'guest_errors'
            cmd += ['-d', log_item, '-D', str(out / 'qemu_copyrighted.log')]
            if args.debug_log_filter:
                cmd += ['-dfilter', args.debug_log_filter]
        if args.machine == 'emufp-fp':
            # The guest really is dual-core, so 2 is the faithful setting and
            # stays the default. EMUFP_SMP exists only to measure: under MTTCG
            # each exception return takes QEMU's global BQL in
            # helper_cpsr_write_eret, so two vCPU threads contend on it, and
            # running one vCPU says how much of the cost that contention is.
            cmd += ['-smp', os.environ.get('EMUFP_SMP', '2')]
        loads = [('main', 0x40000000), ('secondary', 0x42ef6e00)]
        if args.machine == 'none':
            loads += [('main', 0xc0000000), ('secondary', 0xc2ef6e00)]
        for name, addr in loads:
            cmd += ['-device', f'loader,file={firmware / (name + "-region_copyrighted.bin")},addr={addr:#x},force-raw=on']
        cmd += ['-device', 'loader,addr=0xc0000600,cpu-num=0']
        result = {'command': cmd, 'cpu_is_hypothesis': True,
                  'model': 'flat RAM with duplicate initial images; MMIO is RAM, no interrupts; not a EmuFP board'}
        if args.machine == 'emufp-fp':
            result['model'] = 'experimental emufp-fp: coherent C/4 RAM alias, timer/interrupt controller, clock/I2C/IMU, original auxiliary Cortex-M3 program/mailbox, released keys, power/thermal samples, JPEG reset, display timing, original ARGB4444 overlay scanout, absent SD; unknown MMIO storage stubs'
        (out / 'command.json').write_text(json.dumps(cmd, indent=2) + '\n')
        qemu_env = os.environ.copy()
        if (args.machine == 'emufp-fp' and
                not qemu_env.get('EMUFP_SAVE_AREA_IMAGE') and
                not qemu_env.get('EMUFP_SETTINGS_STORE') and
                qemu_env.get('EMUFP_VIRTUAL_NAND') != '1' and
                qemu_env.get('EMUFP_NO_DEFAULT_PERSISTENCE') != '1'):
            default_settings = ROOT / 'persistence_settings.json'
            default_baseline = ROOT / 'context' / 'menu-setting-baseline-v502.json'
            if default_settings.is_file() and default_baseline.is_file():
                from persistence_settings import compile_settings_json
                save_area_bin = ROOT / '.runtime' / 'save-area.bin'
                compile_settings_json(default_settings, save_area_bin, baseline_path=default_baseline)
                qemu_env['EMUFP_SAVE_AREA_IMAGE'] = str(save_area_bin.resolve())
        result['save_area_image'] = qemu_env.get('EMUFP_SAVE_AREA_IMAGE')
        result['qemu_version'] = subprocess.check_output([args.qemu, '--version'], text=True).splitlines()[0]
        result['input_hashes'] = {name: hashlib.sha256((firmware / (name + '-region_copyrighted.bin')).read_bytes()).hexdigest() for name in ['main', 'secondary']}
        with (out / 'stderr.txt').open('w') as err:
            proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=err,
                                    env=qemu_env, start_new_session=args.keep_running)
            leave_running = False
            try:
                qmp_path = None if args.no_qmp else str(Path(tmp) / 'qmp.sock')
                control_path = qmp_path or path
                deadline = time.monotonic() + 10
                while not os.path.exists(control_path):
                    if proc.poll() is not None:
                        raise RuntimeError('QEMU failed: see stderr.txt')
                    if time.monotonic() > deadline:
                        raise TimeoutError('QEMU control socket did not appear')
                    time.sleep(.05)
                if args.keep_running:
                    result['live_session'] = {'pid': proc.pid,
                                              'gdb_socket': path if args.no_qmp else None,
                                              'qmp_socket': qmp_path,
                                              'state': 'paused' if args.pause_after_boot else 'running'}
                    (out / 'qemu.pid').write_text(str(proc.pid) + '\n')
                    leave_running = True
                else:
                    try:
                        proc.wait(timeout=args.seconds)
                    except subprocess.TimeoutExpired:
                        pass
            except Exception as exc:
                result['error'] = repr(exc)
                raise
            finally:
                if not leave_running and proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
                result['qemu_exit_code'] = proc.returncode
                (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    print(f'Results: {out}')

if __name__ == '__main__':
    main()
