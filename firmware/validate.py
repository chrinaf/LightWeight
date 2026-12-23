"""Validate the application image before publishing, without any GitHub credentials."""
import re
import sys
from pathlib import Path

def version(image):
    if not 24 <= len(image) <= 1310720 or image[0]!=0xe9 or image[12:14]!=b'\x05\0':
        raise ValueError('Expected ESP32-C3 application within the OTA slot size')
    matches=set(re.findall(rb'LIGHTWEIGHT_BEETLE_C3:([0-9]{1,6}\.[0-9]{1,6}\.[0-9]{1,6})\x00',image))
    if len(matches)!=1:
        raise ValueError('Missing or ambiguous board and version marker')
    raw=matches.pop().decode('ascii')
    nums=tuple(map(int,raw.split('.')))
    if '.'.join(map(str,nums))!=raw:
        raise ValueError('Use a canonical numeric version')
    return nums

if __name__=='__main__':
    nums=version(Path(__file__).with_name('firmware.bin').read_bytes())
    if len(sys.argv)>1:
        for tag in Path(sys.argv[1]).read_text().splitlines():
            if re.fullmatch(r'v\d+\.\d+\.\d+',tag) and tuple(map(int,tag[1:].split('.')))>=nums:
                raise ValueError('Release must increase the version')
    print('v'+'.'.join(map(str,nums)))
