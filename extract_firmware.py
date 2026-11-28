#!/usr/bin/env python3
"""Extract the exact supported EmuFP update into firmware/.

The update is read from the supplied path. Generated payloads and the
manifest are written to the repository's firmware directory.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import tempfile

ROOT = Path(__file__).resolve().parent
FIRMWARE_DIR = ROOT / 'firmware'
SOURCE_SHA256 = 'c9fa76f32f523bb2dc9a3fbda39418c31573cab6a1aa5c56d28c371862066ed8'
PAYLOAD_SHA256 = {
    'main': 'aaa5208a028d9c4aebb9cc8614add723d456e96b2a95914f433079954320e622',
    'secondary': '0dcaca8f5441fe4ddc6ed801cb888e325df4e76006e4f53a1c3219809b22ce7b',
}

def decode(data, start, stored_length, decoded_length):
    # fpSup documents the Okumura LZSS window, flag order, and match encoding.
    # https://github.com/ijigen/fpSup/blob/9353d40d0d9569761176c2ec10401c0d0e8b43f4/research/firmware/notes/FORMAT.md#L52-L61
    ring = bytearray(4096)
    cursor, pos = 4078, start
    output = bytearray()
    end = start + stored_length
    while len(output) < decoded_length:
        if pos >= end:
            raise ValueError('Region exhausted')
        flags = data[pos]
        pos += 1
        for bit in range(8):
            if len(output) >= decoded_length:
                break
            if flags & (1 << bit):
                if pos >= end:
                    raise ValueError('Truncated literal')
                value = data[pos]
                pos += 1
                output.append(value)
                ring[cursor] = value
                cursor = (cursor + 1) & 4095
            else:
                if pos + 2 > end:
                    raise ValueError('Truncated reference')
                low, high = data[pos:pos + 2]
                pos += 2
                offset = low | ((high & 240) << 4)
                for k in range((high & 15) + 3):
                    value = ring[(offset + k) & 4095]
                    output.append(value)
                    ring[cursor] = value
                    cursor = (cursor + 1) & 4095
    return bytes(output[:decoded_length]), pos, len(output) - decoded_length

def extract(source):
    source = Path(source).expanduser().resolve()
    data = source.read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    if digest != SOURCE_SHA256:
        raise ValueError('Unsupported update: expected the verified EmuFP fp V5.02 image '
                         + SOURCE_SHA256 + '; received ' + digest)
    # fpSup documents the update headers, DFI region records, and checksums.
    # https://github.com/ijigen/fpSup/blob/9353d40d0d9569761176c2ec10401c0d0e8b43f4/research/firmware/notes/FORMAT.md#L8-L46
    u32 = lambda offset: struct.unpack_from('<I', data, offset)[0]
    outer_length = int(re.search(rb'LENGTH=(\d+)', data[:100])[1])
    outer_sum = int(re.search(rb'SUM=(\d+)', data[:100])[1])
    if sum(data[0x100:0x100 + outer_length]) & 0xffffffff != outer_sum:
        raise ValueError('Outer checksum mismatch')
    regions, outputs = [], {}
    start = 0x300
    for name, length_offset, address_offset, checksum_offset, stored_offset in [
        ('main', 0x120, 0x128, 0x12c, 0x134),
        ('secondary', 0x138, 0x140, 0x144, 0x14c),
    ]:
        stored, length, address = u32(stored_offset), u32(length_offset), u32(address_offset)
        if start + stored > len(data):
            raise ValueError('Truncated stored region')
        checksum = sum(data[start:start + stored]) & 0xffffffff
        if checksum != u32(checksum_offset):
            raise ValueError(name + ' stored-byte checksum mismatch')
        payload, consumed_end, excess = decode(data, start, stored, length)
        payload_digest = hashlib.sha256(payload).hexdigest()
        if name in PAYLOAD_SHA256 and payload_digest != PAYLOAD_SHA256[name]:
            raise ValueError(name + ' decoded hash mismatch')
        filename = name + '-region_copyrighted.bin'
        outputs[filename] = payload
        regions.append(dict(name=name, artifact=filename, file_offset=start,
                            stored_length=stored, decoded_length=length,
                            inferred_address=hex(address), checksum=checksum,
                            checksum_verified=True, consumed_end=consumed_end,
                            discarded_final_token_bytes=excess, decoded_sha256=payload_digest))
        start += stored
    manifest = dict(source=source.name, source_sha256=digest,
                    outer_checksum=outer_sum, outer_checksum_verified=True,
                    regions=regions, files={name: dict(bytes=len(content), sha256=hashlib.sha256(content).hexdigest())
                                           for name, content in outputs.items()},
                    limitation='Verified V5.02 payload extraction. Hardware model remains approximate.')
    # Validate everything before replacing outputs. Each replacement is atomic;
    # the final manifest is the commit record for launch-time verification.
    outputs['extraction.json'] = (json.dumps(manifest, indent=2) + '\n').encode()
    output_dir = FIRMWARE_DIR.resolve()
    if source.parent == output_dir and source.name in outputs:
        raise ValueError('Firmware input conflicts with an extraction output filename')
    output_dir.mkdir(parents=True, exist_ok=True)
    for name, content in outputs.items():
        with tempfile.NamedTemporaryFile(dir=output_dir, prefix='.extract-', delete=False) as stream:
            temporary = Path(stream.name)
            try:
                stream.write(content)
                stream.flush()
            except BaseException:
                temporary.unlink(missing_ok=True)
                raise
        try:
            temporary.replace(output_dir / name)
        finally:
            temporary.unlink(missing_ok=True)
    return manifest


def verify_runtime(folder=None):
    folder = Path(folder) if folder is not None else FIRMWARE_DIR
    try:
        manifest = json.loads((folder / 'extraction.json').read_text())
        if manifest['source_sha256'] != SOURCE_SHA256:
            raise ValueError('Unsupported extraction manifest')
        pinned = {f'{name}-region_copyrighted.bin': digest
                  for name, digest in PAYLOAD_SHA256.items()}
        files = manifest['files']
        if set(files) != set(pinned):
            raise ValueError('Invalid extraction file inventory')
        for name, digest in pinned.items():
            entry = files[name]
            payload = (folder / name).read_bytes()
            if entry['sha256'] != digest or len(payload) != entry['bytes'] or hashlib.sha256(payload).hexdigest() != digest:
                raise ValueError(name + ' is incomplete or modified; extract again')
        return folder
    except (OSError, ValueError, KeyError, TypeError) as error:
        raise ValueError(f'Firmware not prepared: {error}. Run python3 extract_firmware.py with the firmware update first.') from error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', nargs='?', type=Path, metavar='FIRMWARE',
                        help='Path to the firmware update to extract into firmware/')
    parser.add_argument('--verify', action='store_true', help='Verify prepared runtime files without extracting')
    args = parser.parse_args()
    if args.verify and args.source is not None:
        parser.error('--verify checks firmware/ and does not accept a source path')
    if not args.verify and args.source is None:
        parser.error('provide the path to the firmware update')
    try:
        if args.verify:
            verify_runtime()
            print('Verified both firmware payloads')
            return
        result = extract(args.source)
        print('Verified update and both stored-byte checksums; extracted:')
        for name, entry in result['files'].items():
            print(f"  {FIRMWARE_DIR / name}: {entry['bytes']:,} bytes, SHA256 {entry['sha256']}")
        print('Now run python3 launch.py')
    except (OSError, ValueError, struct.error) as error:
        parser.exit(1, f'error: {error}\n')


if __name__ == '__main__':
    main()
