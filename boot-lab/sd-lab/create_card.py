#!/usr/bin/env python3
"""Create a sparse 4 GiB SDHC image with an MBR and an empty FAT32 volume."""
import argparse
from pathlib import Path
import struct

SECTOR = 512
TOTAL = 8_388_608
START = 2048
RESERVED = 32
CLUSTER_SECTORS = 8

def create(path, total_sectors=TOTAL):
    if not TOTAL <= total_sectors <= 0xffffffff:
        raise ValueError("FAT32 transport size must be between 4 GiB and 2 TiB")
    sectors = total_sectors - START
    fat_sectors = 1
    while True:
        clusters = (sectors - RESERVED - 2*fat_sectors)//CLUSTER_SECTORS
        required = (clusters+2)*4//SECTOR+1
        if required == fat_sectors:
            break
        fat_sectors = required
    clusters = (sectors - RESERVED - 2*fat_sectors)//CLUSTER_SECTORS
    with path.open('xb') as stream:
        stream.truncate(total_sectors*SECTOR)
        def write(lba, data):
            stream.seek(lba*SECTOR)
            stream.write(data)
        mbr = bytearray(SECTOR)
        mbr[446:462] = struct.pack('<B3sB3sII', 0, b'\xfe\xff\xff', 0x0c,
                                  b'\xfe\xff\xff', START, sectors)
        mbr[510:] = b'\x55\xaa'
        write(0,mbr)
        boot = bytearray(SECTOR)
        boot[:11] = b'\xeb\x58\x90EMUFPEMU'
        struct.pack_into('<HBHBHHBHHHII',boot,11,SECTOR,CLUSTER_SECTORS,
                         RESERVED,2,0,0,0xf8,0,63,255,START,sectors)
        struct.pack_into('<IHHIHH',boot,36,fat_sectors,0,0,2,1,6)
        boot[64] = 0x80
        boot[66] = 0x29
        struct.pack_into('<I',boot,67,0x5349474d)
        boot[71:82] = b'EMUFP_SD   '
        boot[82:90] = b'FAT32   '
        boot[510:] = b'\x55\xaa'
        write(START,boot); write(START+6,boot)
        info = bytearray(SECTOR)
        struct.pack_into('<I',info,0,0x41615252)
        struct.pack_into('<III',info,484,0x61417272,clusters-1,3)
        struct.pack_into('<I',info,508,0xaa550000)
        write(START+1,info); write(START+7,info)
        fat = bytearray(SECTOR)
        struct.pack_into('<III',fat,0,0x0ffffff8,0xffffffff,0x0fffffff)
        write(START+RESERVED,fat)
        write(START+RESERVED+fat_sectors,fat)
        root = bytearray(CLUSTER_SECTORS*SECTOR)
        root[:11] = b'EMUFP_SD   '
        root[11] = 0x08
        write(START+RESERVED+2*fat_sectors,root)
    return {'bytes':total_sectors*SECTOR,'partition_start':START,
            'partition_sectors':sectors,'fat_sectors':fat_sectors,
            'clusters':clusters,'root_cluster':2}

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path',type=Path)
    args = parser.parse_args()
    print(create(args.path))
