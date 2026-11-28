#!/usr/bin/env python3
"""Send genuine QEMU input events to a retained EmuFP firmware session."""
import argparse
import json
from pathlib import Path
import socket
import time
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

class QMP:
    def __init__(self, run):
        self.run = Path(run).resolve()
        self.session = json.loads((self.run/'result.json').read_text())['live_session']
        self.sock = socket.socket(socket.AF_UNIX)
        self.sock.settimeout(10)
        self.sock.connect(self.session['qmp_socket'])
        self.stream = self.sock.makefile('rb')
        json.loads(self.stream.readline())
        self.serial = 0
        self.command('qmp_capabilities')
    def command(self, name, arguments=None):
        self.serial += 1
        request = {'execute':name, 'id':self.serial}
        if arguments is not None: request['arguments'] = arguments
        self.sock.sendall(json.dumps(request).encode()+b'\n')
        while True:
            reply = json.loads(self.stream.readline())
            if reply.get('id') == self.serial:
                if 'error' in reply: raise RuntimeError(reply['error'])
                return reply.get('return')
    def key(self, name, hold_ms):
        # QMP input-send-event is accepted but does not reach the EmuFP board's
        # unbound camera-input handler in this QEMU build. Legacy send-key uses
        # QEMU's queued keyboard path, which does reach the board scanner.
        return self.command('send-key', {
            'keys':[{'type':'qcode','data':name}], 'hold-time':hold_ms})
    def screenshot(self, path):
        target = Path(path).with_name(Path(path).name.replace('_copyrighted', '')).resolve()
        self.command('screendump', {'filename':str(target),'format':'png'})
        return target
    def close(self):
        self.stream.close()
        self.sock.close()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--switch', choices=['still','cine'], help='Move the physical STILL/CINE switch before other inputs')
    parser.add_argument('--power', choices=['on','off'], help='Move the physical power switch (after other inputs)')
    parser.add_argument('--key', action='append', default=[], help='QEMU key code, e.g. f7')
    parser.add_argument('--button', choices=['menu','up','down','left','right','ok','shutter-half','shutter','record','delete','play','display','qs','ael','tone','color','mode','still-cine'], action='append', default=[])
    parser.add_argument('--touch', help='Tap at firmware coordinates X,Y (1024 by 682)')
    parser.add_argument('--dial', type=int, default=0, help='Signed detents of GPIO dial 1')
    parser.add_argument('--dial2', type=int, default=0, help='Signed cycles of ADC dial 2')
    parser.add_argument('--hold', type=float, default=.2)
    parser.add_argument('--settle', type=float, default=1)
    parser.add_argument('--screenshot', type=Path)
    parser.add_argument('--pause', action='store_true')
    parser.add_argument('--quit', action='store_true', help='Close this retained emulator')
    args = parser.parse_args()
    if not 0 < args.hold <= 10 or not 0 <= args.settle <= 30:
        parser.error('hold must be in (0,10]; settle in [0,30]')
    qmp = QMP(args.run)
    try:
        if args.quit:
            qmp.command('quit')
            return
        if args.switch:
            qmp.command('qom-set', {'path':'/machine/camera-input','property':'still-mode','value':args.switch == 'still'})
            time.sleep(max(args.settle, 1))
        args.key.extend({'menu':'m','up':'up','down':'down','right':'right','left':'left','ok':'ret','shutter-half':'s','shutter':'spc','record':'r','delete':'delete','play':'p','display':'d','qs':'q','ael':'a','tone':'t','color':'c','mode':'o','still-cine':'v'}[name] for name in args.button)
        args.key.extend(['bracket_right' if args.dial > 0 else 'bracket_left'] * abs(args.dial))
        args.key.extend(['dot' if args.dial2 > 0 else 'comma'] * abs(args.dial2))
        if args.touch:
            x, y = [int(v) for v in args.touch.split(',')]
            if not 0 <= x <= 1023 or not 0 <= y <= 681:
                parser.error('touch coordinates must be 0..1023,0..681')
            events = [
                {'type':'abs','data':{'axis':'x','value':round(x*32767/1023)}},
                {'type':'abs','data':{'axis':'y','value':round(y*32767/681)}},
                {'type':'btn','data':{'button':'left','down':True}}]
            qmp.command('input-send-event', {'events':events})
            time.sleep(args.hold)
            qmp.command('input-send-event', {'events':[
                {'type':'btn','data':{'button':'left','down':False}}]})
            time.sleep(args.settle)
        for key in args.key:
            hold_ms = round(args.hold * 1000)
            qmp.key(key, hold_ms)
            time.sleep(args.hold)
            time.sleep(args.settle)
        if args.power:
            qmp.command('qom-set', {'path':'/machine/camera-input','property':'power-switch','value':args.power == 'on'})
            time.sleep(max(args.settle, 1))
        if args.screenshot: qmp.screenshot(args.screenshot)
        if args.pause: qmp.command('stop')
    finally:
        qmp.close()

if __name__ == '__main__':
    main()
