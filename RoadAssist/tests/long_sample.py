"""Extract the relevant RX channels from the local three-port archive for offline replay."""
import struct, sys
from pathlib import Path
base = Path(__file__).resolve().parents[4] / 'SMT32'
sys.path.insert(0,str(base/'gateway/host'))
import gw_proto as gp
parser = gp.FrameParser()
ids = {0x238,0x104,0x222,0x248,0x30a,0x132,0x243,0x2c1,0x3a1,0x239,0x247,0x24a,0x259,
       0x39b,0x286,0x3c2,0x679,0x3df,0x3f5}
first = None
with (base/'SANPO_VEHICLE_CAPTURES/20261129-live-usb/usb.raw').open('rb') as f:
    while chunk:=f.read(1048576):
        for kind, packet in parser.feed(chunk):
            if kind!='frame' or packet[0]!=gp.EVT_CAN_FRAME: continue
            event=packet[2]
            for t, ident, port, length, data in struct.iter_unpack('<IIBB8s',event[1:]):
                if ident not in ids or port not in (1,2,3): continue
                if first is None: first=t
                print(f'{(t-first)&0xffffffff},{port},{ident:X},{length},{data[:length].hex()}')
