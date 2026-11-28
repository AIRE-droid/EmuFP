# Emulated SD card contents

Put SD files and folders here before an SD-only boot (`python3 launch.py
--no-usb`). This README is documentation and is not copied onto the virtual
card. Stop the guest before editing this folder.

When the regular USB-C storage is also attached, use `python3 launch.py
--with-sd`. That mode imports the same `USB_SDIM0534_JPG/` source folder into
both independent virtual volumes, allowing SD-specific firmware paths to see
the USB test files. The chosen folder is remembered in `.runtime/sd-source.json`
for stop-time and manual synchronization. Avoid changing the same file on
both virtual volumes during one run; sync detects and preserves conflicts.
To run that same source as SD-only with USB detached, use
`python3 launch.py --no-preview --no-usb --sd-folder USB_SDIM0534_JPG`.

`python3 launch.py` imports this folder into a private 4 GiB FAT32 block device
under `.runtime/`; you do not need to create or manage a card.img file.
Original firmware SD commands, DMA and IRQ119 still operate on FAT32 sectors.

Stop a retained guest using `boot-lab/firmware-ui/session.py RUN --stop` to
export its writes back here. After closing the QEMU window yourself, run
`python3 sd_folder.py sync` before browsing new camera files. Guest-side file
deletions move unchanged host files into `.runtime/deleted/` for recovery.
Conflicting host/guest edits preserve the guest version in `.runtime/conflicts/`
and report an error. Do not edit the folder while the guest is running.

Long Unicode filenames and nested directories are supported. Symlinks and
names that differ only by case are rejected. Photo/movie recording remains
unfinished in the emulator; folder synchronization does not establish recording.
Personal card contents and `.runtime/` are excluded from the shared archive.
