#!/usr/bin/env python3
"""Synchronize the host card/ folder with a private FAT32 block transport.

Only operate with the guest stopped. QEMU continues to execute the original
sector-based SD driver; no host filesystem calls are injected into firmware.
"""
import argparse
from contextlib import contextmanager
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import struct
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parent
STATE = ROOT/'.runtime'
IMAGE = STATE/'sd-block.img'
BASELINE = STATE/'sd-folder.json'


def get_card_folder():
    """Return the configured host folder backing the emulated SD card.

    EMUFP_SD_FOLDER selects a folder for this launch. The last selected folder
    is also recorded privately so a later standalone `sd_folder.py sync` or
    session stop exports to the same place.
    """
    configured = os.environ.get('EMUFP_SD_FOLDER')
    if configured:
        return Path(configured).expanduser().resolve()
    config = STATE/'sd-source.json'
    if config.exists():
        try:
            saved = json.loads(config.read_text()).get('source_folder')
            if saved:
                return Path(saved).expanduser().resolve()
        except (OSError, ValueError, TypeError):
            pass
    # Check if SD_card folder exists in project root or current working dir
    for candidate in [ROOT/'SD_card', Path.cwd()/'SD_card', ROOT/'card']:
        if candidate.exists() and candidate.is_dir():
            return candidate.resolve()
    return ROOT/'card'


CARD = get_card_folder()
sys.path.insert(0, str(ROOT/'boot-lab/sd-lab'))
from create_card import create, START, RESERVED, SECTOR, CLUSTER_SECTORS


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


@contextmanager
def stopped_image():
    STATE.mkdir(exist_ok=True)
    # QEMU's raw backend holds POSIX byte-range locks. Lock the entire file so
    # import/export cannot run against a guest that is still using this image.
    with (STATE/'sd-sync.lock').open('a+b') as guard:
        fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        stream = IMAGE.open('r+b') if IMAGE.exists() else None
        try:
            if stream:
                fcntl.lockf(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
            yield
        except BlockingIOError as error:
            raise RuntimeError('SD storage is in use. Stop the guest before changing or syncing card/.') from error
        finally:
            if stream:
                stream.close()


class FAT32:
    def __init__(self, stream):
        self.stream = stream
        mbr = self.read(0, 512)
        self.start = struct.unpack_from('<I', mbr, 454)[0]*512
        boot = self.read(self.start, 512)
        self.bps = struct.unpack_from('<H', boot, 11)[0]
        self.spc = boot[13]
        reserved = struct.unpack_from('<H', boot, 14)[0]
        self.copies = boot[16]
        self.spf = struct.unpack_from('<I', boot, 36)[0]
        self.root = struct.unpack_from('<I', boot, 44)[0]
        if self.bps != 512 or not self.spc or not self.spf or boot[510:] != b'\x55\xaa':
            raise ValueError('Unsupported or damaged FAT32 transport')
        self.cluster_size = self.bps*self.spc
        self.fat_offset = self.start+reserved*self.bps
        self.data_offset = self.fat_offset+self.copies*self.spf*self.bps
        self.fat = bytearray(self.read(self.fat_offset, self.spf*self.bps))
        total = struct.unpack_from('<I', boot, 32)[0]
        self.limit = (total-reserved-self.copies*self.spf)//self.spc+2

    def read(self, offset, size):
        self.stream.seek(offset)
        data = self.stream.read(size)
        if len(data) != size:
            raise ValueError('Truncated SD transport')
        return data

    def offset(self, cluster):
        if not 2 <= cluster < self.limit:
            raise ValueError('Invalid FAT cluster')
        return self.data_offset+(cluster-2)*self.cluster_size

    def chain(self, first):
        seen = set()
        while first >= 2 and first < 0xffffff8:
            if first in seen or first >= self.limit:
                raise ValueError('Invalid or cyclic FAT chain')
            seen.add(first)
            yield first
            first = struct.unpack_from('<I', self.fat, first*4)[0]&0xfffffff
        if first not in (0, 0xffffff8, 0xffffff9, 0xffffffa, 0xffffffb, 0xffffffc, 0xffffffd, 0xffffffe, 0xfffffff):
            raise ValueError('Damaged FAT chain terminator')

    def entries(self, cluster):
        long = {}
        for c in self.chain(cluster):
            data = self.read(self.offset(c), self.cluster_size)
            for i in range(0, len(data), 32):
                entry = data[i:i+32]
                if entry[0] == 0:
                    return
                if entry[0] == 0xe5:
                    long = {};continue
                if entry[11] == 15:
                    units = entry[1:11]+entry[14:26]+entry[28:32]
                    long[entry[0]&31] = units
                    continue
                if entry[11]&8:
                    long = {};continue
                name = (b''.join(long[k] for k in sorted(long)).decode('utf-16le').split('\0')[0].rstrip('\uffff')
                        if long else entry[:8].decode('ascii').rstrip()+
                        ('.'+entry[8:11].decode('ascii').rstrip() if entry[8:11].strip() else ''))
                long = {}
                if name in ('.', '..'):
                    continue
                if not name or '/' in name or '\\' in name or name in ('.', '..'):
                    raise ValueError('Unsafe guest filename')
                first = (struct.unpack_from('<H', entry, 20)[0]<<16)|struct.unpack_from('<H', entry, 26)[0]
                yield name, bool(entry[11]&16), first, struct.unpack_from('<I', entry, 28)[0]

    def export(self, directory, cluster=None, visited=None):
        cluster = self.root if cluster is None else cluster
        visited = set() if visited is None else visited
        if cluster in visited:
            raise ValueError('Cyclic guest directories')
        visited.add(cluster)
        directory.mkdir(parents=True, exist_ok=True)
        for name, is_dir, first, size in self.entries(cluster):
            path = directory/name
            if is_dir:
                self.export(path, first, visited)
            else:
                remaining = size
                with path.open('xb') as output:
                    for c in self.chain(first):
                        count = min(remaining, self.cluster_size)
                        if not count:break
                        output.write(self.read(self.offset(c), count));remaining -= count
                if remaining:
                    raise ValueError('Guest file exceeds its FAT chain')


def lfn(name, short):
    units = list(struct.unpack('<'+'H'*(len(name.encode('utf-16le'))//2), name.encode('utf-16le')))
    if len(units)>255 or any(c in name for c in '\\/:*?"<>|'):
        raise ValueError('Name not supported by FAT32: '+name)
    units.append(0)
    while len(units)%13:units.append(0xffff)
    checksum = 0
    for value in short:checksum = (((checksum&1)<<7)+(checksum>>1)+value)&255
    records=[]
    for index in range(len(units)//13, 0, -1):
        entry=bytearray(32);entry[0]=index|(0x40 if index==len(units)//13 else 0)
        entry[11]=15;entry[13]=checksum
        chunk=struct.pack('<13H',*units[(index-1)*13:index*13])
        entry[1:11]=chunk[:10];entry[14:26]=chunk[10:22];entry[28:32]=chunk[22:]
        records.append(bytes(entry))
    return records


def build_image(folder, output):
    geometry=create(output)
    with output.open('r+b') as stream:
        fs=FAT32(stream);next_cluster=3
        def allocate(count):
            nonlocal next_cluster
            if next_cluster+count>fs.limit:raise ValueError('card/ exceeds the virtual 4 GiB card capacity')
            chain=list(range(next_cluster,next_cluster+count));next_cluster+=count
            for index,c in enumerate(chain):struct.pack_into('<I',fs.fat,c*4,chain[index+1] if index+1<len(chain) else 0xfffffff)
            return chain
        def entry(short, attr, cluster, size):
            e=bytearray(32);e[:11]=short;e[11]=attr
            struct.pack_into('<H',e,20,cluster>>16);struct.pack_into('<H',e,26,cluster&65535);struct.pack_into('<I',e,28,size)
            struct.pack_into('<H',e,24,(2026-1980)<<9|1<<5|1)
            return bytes(e)
        def directory(path, first, parent):
            children=sorted(path.iterdir(),key=lambda p:p.name.casefold())
            records=[] if first==2 else [entry(b'.          ',16,first,0),entry(b'..         ',16,parent,0)]
            planned=[]
            used_short=set()
            names=[p.name.casefold() for p in children]
            if len(names)!=len(set(names)):raise ValueError('FAT32 names cannot differ only by case')
            for index,p in enumerate(children,1):
                if p.is_symlink():raise ValueError('Symlinks are not supported in card/: '+str(p))
                if p.name in ('README.md','.DS_Store','.gitignore'):continue
                if not p.is_file() and not p.is_dir():raise ValueError('Unsupported card entry: '+str(p))
                stem=p.stem.upper();ext=p.suffix[1:].upper()
                clean=lambda s:''.join(c for c in s if c in 'ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_$~!#%&-{}()@`')
                natural=(stem.ljust(8)+ext.ljust(3)).encode('ascii') if (
                    1 <= len(stem) <= 8 and len(ext) <= 3 and
                    clean(stem) == stem and clean(ext) == ext) else None
                if natural is not None and natural not in used_short:
                    short=natural
                else:
                    suffix=index
                    while True:
                        alias=(clean(stem)[:max(1,8-len(str(suffix))-1)]+'~'+str(suffix))[:8]
                        short=(alias.ljust(8)+clean(ext)[:3].ljust(3)).encode('ascii')
                        if short not in used_short:break
                        suffix+=1
                used_short.add(short)
                size=0 if p.is_dir() else p.stat().st_size
                if size>0xffffffff:raise ValueError('FAT32 file exceeds 4 GiB: '+str(p))
                chain=allocate(1 if p.is_dir() else math.ceil(size/fs.cluster_size))
                cluster=chain[0] if chain else 0
                records.extend(lfn(p.name,short));records.append(entry(short,16 if p.is_dir() else 32,cluster,size))
                planned.append((p,chain))
            own=[first]+allocate(max(0,math.ceil((len(records)+1)*32/fs.cluster_size)-1))
            if len(own)>1:struct.pack_into('<I',fs.fat,first*4,own[1])
            payload=b''.join(records)+bytes(32)
            for i,c in enumerate(own):
                stream.seek(fs.offset(c));stream.write(payload[i*fs.cluster_size:(i+1)*fs.cluster_size].ljust(fs.cluster_size,b'\0'))
            for p,chain in planned:
                if p.is_dir():
                    # FAT32 encodes the parent of a root child as cluster 0;
                    # writing root cluster 2 here is rejected by fsck_msdos.
                    directory(p,chain[0],0 if first==2 else first)
                else:
                    with p.open('rb') as source:
                        for c in chain:stream.seek(fs.offset(c));stream.write(source.read(fs.cluster_size))
        directory(folder,2,0)
        for copy in range(fs.copies):stream.seek(fs.fat_offset+copy*len(fs.fat));stream.write(fs.fat)
        free=fs.limit-next_cluster
        for sector in (START+1,START+7):stream.seek(sector*512+488);stream.write(struct.pack('<II',free,next_cluster))
    return geometry


def inventory(folder):
    return {p.relative_to(folder).as_posix():digest(p) for p in folder.rglob('*') if p.is_file() and p.name not in ('README.md','.DS_Store')}


def sync_out():
    with stopped_image():
        if not IMAGE.exists():return
        CARD.mkdir(exist_ok=True)
        baseline=json.loads(BASELINE.read_text()) if BASELINE.exists() else {}
        with tempfile.TemporaryDirectory(dir=STATE,prefix='sd-export-') as temporary:
            folder=Path(temporary)
            with IMAGE.open('rb') as stream:FAT32(stream).export(folder)
            guest=inventory(folder)
            for directory in folder.rglob('*'):
                if directory.is_dir():
                    target=CARD/directory.relative_to(folder)
                    if target.is_symlink() or any(p.is_symlink() for p in target.parents if p==CARD or CARD in p.parents):
                        raise ValueError('Symlink in card/')
                    target.mkdir(parents=True,exist_ok=True)
            for name,h in guest.items():
                target=CARD/name
                if h==baseline.get(name):
                    continue  # Preserve host edits/deletions when the guest did not change this file.
                if target.is_symlink() or any(p.is_symlink() for p in target.parents if p==CARD or CARD in p.parents):raise ValueError('Symlink in card/')
                if target.exists() and digest(target)!=h and digest(target)!=baseline.get(name):
                    conflict=STATE/'conflicts'/str(time.time_ns())/name;conflict.parent.mkdir(parents=True,exist_ok=True)
                    shutil.copyfile(folder/name,conflict)
                    raise RuntimeError('Host and guest changed '+name+'; guest version saved at '+str(conflict))
                target.parent.mkdir(parents=True,exist_ok=True)
                with tempfile.NamedTemporaryFile(dir=target.parent,prefix='.sd-sync-',delete=False) as temporary:
                    staged=Path(temporary.name)
                try:
                    shutil.copyfile(folder/name,staged)
                    staged.replace(target)
                finally:
                    staged.unlink(missing_ok=True)
            for name in baseline.keys()-guest.keys():
                target=CARD/name
                if target.is_file() and digest(target)==baseline[name]:
                    saved=STATE/'deleted'/str(time.time_ns())/name;saved.parent.mkdir(parents=True,exist_ok=True);shutil.move(str(target),str(saved))
            BASELINE.write_text(json.dumps(guest,indent=2)+'\n')
        print('SD writes synchronized to',CARD)


def prepare():
    global CARD
    if os.environ.get('EMUFP_SD_FOLDER') or (STATE/'sd-source.json').exists():
        CARD = get_card_folder()
    if not CARD.is_dir():
        raise ValueError('SD source folder does not exist: '+str(CARD))
    CARD.mkdir(exist_ok=True);STATE.mkdir(exist_ok=True)
    (STATE/'sd-source.json').write_text(json.dumps({'source_folder':str(CARD)},indent=2)+'\n')
    legacy=ROOT/'boot-lab/sd-lab/card.img'
    if not IMAGE.exists() and legacy.exists():
        # Preserve the previous card in place; copy its sparse contents without
        # expanding the 4 GiB empty space. It is never overwritten by this tool.
        temporary=STATE/'legacy-import.partial.img'
        try:
            with legacy.open('r+b') as source:
                fcntl.lockf(source, fcntl.LOCK_EX | fcntl.LOCK_NB)
                with temporary.open('wb') as target:
                    target.truncate(legacy.stat().st_size)
                    offset=0
                    for block in iter(lambda:source.read(1024*1024),b''):
                        if any(block):target.seek(offset);target.write(block)
                        offset+=len(block)
                temporary.replace(IMAGE)
        finally:
            temporary.unlink(missing_ok=True)
        sync_out()
        legacy.rename(STATE/'previous-sd.img')
    if IMAGE.exists():sync_out()
    with stopped_image():
        # Apply host edits on each new launch. Guest writes are exported at stop.
        temporary=STATE/'sd-block.partial.img'
        temporary.unlink(missing_ok=True)
        try:
            build_image(CARD,temporary)
            temporary.replace(IMAGE)
            BASELINE.write_text(json.dumps(inventory(CARD),indent=2)+'\n')
        finally:temporary.unlink(missing_ok=True)
    return IMAGE


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('action',choices=('prepare','sync'))
    args=parser.parse_args()
    try:
        print(prepare()) if args.action=='prepare' else sync_out()
    except (OSError,ValueError,RuntimeError) as error:parser.exit(1,f'error: {error}\n')
