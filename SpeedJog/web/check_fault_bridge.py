"""Fake pipes/socket/select only: late keeps cannot kill a recoverable session."""
import io
import unittest
from unittest.mock import patch
import ipc_link as bridge


class RecoverableBridgeTests(unittest.TestCase):
    def test_late_keep_is_discarded_and_new_press_and_stop_pass(self):
        for reason in (4,5):
            for kind in ('jog','point','program'):
                with self.subTest(reason=reason,kind=kind):
                    def command(token,seq,stamp):
                        if kind=='jog':
                            return bridge.CMD.pack(60,bridge.MAGIC,2,0,token,seq,stamp,
                                                   1 if seq==1 else 2,0,0,1,1,0)
                        if kind=='point':
                            return bridge.CMD.pack(60,bridge.POINT_MAGIC,2,1,token,seq,stamp,*([0]*6))
                        return bridge.CMD.pack(60,bridge.PROGRAM_MAGIC,2,0,token,seq,stamp,25,0,0,0,0,0)
                    keep=command(1,2,1000000)
                    start=command(2,1,1040000)
                    stop=bridge.CMD.pack(60,bridge.MAGIC,2,0,2,2,0,3,0,0,1,1,0)
                    stream=io.BytesIO(keep+start+stop)
                    packets=[bridge.SAMPLE.pack(t,1,state,reason,quiet,1,*([0.]*9))
                             for t,state,quiet in ((1000000,3,0),(1040000,1,1))]
                    class Socket:
                        def __init__(self):self.sent=[]
                        def setblocking(self,_):pass
                        def recv(self,_):return packets.pop(0)
                        def send(self,data):self.sent.append(bytes(data));return len(data)
                    sock=Socket()
                    ready=iter(([sock],[9],[9],[sock],[9],[9],[9],[9],[]))
                    with patch.object(bridge.os,'set_blocking',create=True), \
                         patch.object(bridge.os,'read',side_effect=lambda fd,n:stream.read(n)), \
                         patch.object(bridge.os,'write',side_effect=lambda fd,data:len(data)), \
                         patch.object(bridge.select,'select',side_effect=lambda *args:(next(ready),[],[])), \
                         patch.object(bridge.time,'monotonic',return_value=1.):
                        bridge.relay(sock,9,10,point_move=True,program_move=True)
                    self.assertEqual(sock.sent,[start,stop])
                    self.assertEqual(stream.read(),b'')


if __name__=='__main__':unittest.main()
