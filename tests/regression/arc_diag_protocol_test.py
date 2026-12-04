from pathlib import Path
from tempfile import TemporaryDirectory
import struct
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
from arc_diag_protocol import ArcFramer,ArcCollector,HEADER,FAST,EXTRA,MAGIC,write_bundle
from classic_spp_rate_protocol import crc16

def frame(kind,seq,payload):
    data=HEADER.pack(MAGIC,1,kind,len(payload),42,seq)+payload
    return data+struct.pack("<H",crc16(data))

def main():
    raw=FAST.pack(1000,-23,24,100,20,30,40,500,501,200,-210,3,7,1)
    frames=[frame(1,0,struct.pack("<HHHIII",1,1,1,0,0,0)),
            frame(2,1,struct.pack("<BHHHBB",0,1,1,1,0,1)),
            frame(3,2,struct.pack("<BH",0,0)+raw),
            frame(4,3,struct.pack("<H",0)+raw+EXTRA.pack(*([0]*16))),
            frame(5,4,struct.pack("<I",4))]
    parser=ArcFramer(); collector=ArcCollector()
    text=[]; result=None
    stream=b"MAZE,RESULT,reason=DONE\r\n"+b"".join(frames)+b"SPP CONNECTED\r\n"
    for byte in stream:
        for kind,value in parser.feed(bytes([byte])):
            if kind=="line":text.append(value)
            elif kind=="frame":result=collector.feed(value) or result
            else:raise AssertionError(value)
    assert text==["MAZE,RESULT,reason=DONE","SPP CONNECTED"]
    assert result["transfer_ok"] and not result["capture_complete"]
    assert result["transition"][0]["enc_l"]==-23
    with TemporaryDirectory() as d:
        paths=write_bundle(Path(d)/"run.csv",result)
        assert len(paths)==3 and all(p.exists() for p in paths)
    parser=ArcFramer();collector=ArcCollector();result=None
    bad=bytearray(frames[2]);bad[-1]^=1
    for kind,value in parser.feed(b"".join(frames[:2])+bad+b"".join(frames[3:])):
        if kind=="frame":result=collector.feed(value) or result
        elif kind=="error":collector.error(value)
    assert result and not result["transfer_ok"]
    print("ARC_DIAG_PROTOCOL_PASS")
if __name__=="__main__":main()
