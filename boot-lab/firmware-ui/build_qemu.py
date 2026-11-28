#!/usr/bin/env python3
"""Build the board against an extracted official QEMU 10.2.0 release archive."""
import argparse
import os
import sys
from pathlib import Path
import shutil
import subprocess

HERE = Path(__file__).resolve().parent

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path('/tmp/qemu-10.2.0'))
    parser.add_argument('--configure', action='store_true')
    args = parser.parse_args()
    source = args.source.resolve()
    if not (source / 'subprojects/keycodemapdb/meson.build').exists():
        parser.error('Use the official release archive; GitHub archives lack subprojects')
    core=source/'hw/usb/hcd-xhci.c'
    if 'context-size' not in core.read_text():
        subprocess.run(['patch','-p1','-i',str(HERE.parent/'usb-lab/qemu-xhci-context-size.patch')],cwd=source,check=True)
    shutil.copyfile(HERE/'emufp-usb-host.h',source/'hw/arm/emufp-usb-host.h')
    shutil.copyfile(HERE / 'emufp-fp.c', source / 'hw/arm/emufp-fp.c')
    shutil.copyfile(HERE / 'emufp-sensor-source.h', source / 'hw/arm/emufp-sensor-source.h')
    shutil.copyfile(HERE / 'emufp-sies.c', source / 'hw/arm/emufp-sies.c')
    shutil.copyfile(HERE / 'emufp-sies.h', source / 'hw/arm/emufp-sies.h')
    shutil.copyfile(HERE / 'emufp-3021.c', source / 'hw/arm/emufp-3021.c')
    shutil.copyfile(HERE / 'emufp-3021.h', source / 'hw/arm/emufp-3021.h')
    shutil.copyfile(HERE / 'emufp-bufef.c', source / 'hw/arm/emufp-bufef.c')
    shutil.copyfile(HERE / 'emufp-bufef.h', source / 'hw/arm/emufp-bufef.h')
    shutil.copyfile(HERE / 'emufp-rawcd.c', source / 'hw/arm/emufp-rawcd.c')
    shutil.copyfile(HERE / 'emufp-rawcd.h', source / 'hw/arm/emufp-rawcd.h')
    shutil.copyfile(HERE / 'emufp-memmap.h', source / 'hw/arm/emufp-memmap.h')
    meson = source / 'hw/arm/meson.build'
    entry = "arm_common_ss.add(files('emufp-fp.c'))\n"
    sies_entry = "arm_common_ss.add(files('emufp-sies.c'))\n"
    image_entry = "arm_common_ss.add(files('emufp-3021.c'))\n"
    bufef_entry = "arm_common_ss.add(files('emufp-bufef.c'))\n"
    rawcd_entry = "arm_common_ss.add(files('emufp-rawcd.c'))\n"
    content = meson.read_text()
    if entry not in content:
        meson.write_text(content + entry)
        content += entry
    if sies_entry not in content:
        meson.write_text(content + sies_entry)
        content += sies_entry
    if image_entry not in content:
        meson.write_text(content + image_entry)
        content += image_entry
    if bufef_entry not in content:
        meson.write_text(content + bufef_entry)
        content += bufef_entry
    if rawcd_entry not in content:
        meson.write_text(content + rawcd_entry)
    build = HERE / 'qemu-build'
    build.mkdir(exist_ok=True)
    env = os.environ.copy()
    env['PATH'] = str(HERE / 'build-tools/bin') + ':' + env['PATH']
    if args.configure or not (build / 'build.ninja').exists():
        extra_cflags = []
        extra_ldflags = []
        pkg = shutil.which('pkg-config')
        if pkg:
            try:
                cflags = subprocess.check_output([pkg, '--cflags', 'libfdt'], text=True).strip()
                if cflags:
                    extra_cflags.extend(cflags.split())
                ldflags = subprocess.check_output([pkg, '--libs', 'libfdt'], text=True).strip()
                if ldflags:
                    extra_ldflags.extend(ldflags.split())
            except (subprocess.CalledProcessError, OSError):
                pass
        if not extra_cflags:
            for cand in [Path('/opt/homebrew/opt/dtc'), Path('/usr/local/opt/dtc'), Path('/usr')]:
                if (cand / 'include/libfdt.h').exists():
                    extra_cflags.append(f'-I{cand / "include"}')
                    if (cand / 'lib').exists():
                        extra_ldflags.append(f'-L{cand / "lib"}')
                    break

        command = [str(source / 'configure'), '--target-list=arm-softmmu',
                   '--python=' + sys.executable,
                   '--disable-docs', '--disable-download', '--disable-containers', '--enable-fdt=system']
        if extra_cflags:
            command.append('--extra-cflags=' + ' '.join(extra_cflags))
        if extra_ldflags:
            command.append('--extra-ldflags=' + ' '.join(extra_ldflags))

        if sys.platform == 'darwin':
            command += ['--enable-cocoa']
        else:
            command += ['--disable-cocoa']

        command += ['--disable-gtk', '--disable-sdl',
                    '--disable-werror', '--disable-rust', '--disable-tools',
                    '--disable-user', '--disable-slirp']
        with (build / 'configure.log').open('w') as log:
            subprocess.run(command, cwd=build, env=env, stdout=log,
                           stderr=subprocess.STDOUT, check=True)
    subprocess.run([shutil.which('ninja') or 'ninja', '-j', '6',
                    'qemu-system-arm'], cwd=build, env=env, check=True)
    built_bin = build / 'qemu-system-arm'
    fallback_bin = HERE / 'qemu-system-arm'
    shutil.copy2(built_bin, fallback_bin)
    os.chmod(fallback_bin, 0o755)

if __name__ == '__main__':
    main()
