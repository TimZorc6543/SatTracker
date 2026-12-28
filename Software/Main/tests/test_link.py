"""Integration test: real desktop socket thread against a small protocol peer.
This peer is test-only; the application has no simulation/demo mode.
"""
import socketserver
import sys
import threading
import time
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import mount
from connection import Link,FIELDS


class Peer(socketserver.StreamRequestHandler):
    def handle(self):
        c=self.server.cfg;status=dict.fromkeys(FIELDS,0)
        status.update(home=1,commissioned=1,mv=12000,imu_age=0,mag_age=0)
        status.update(zip(('rlo','rhi','dlo','dhi'),mount.bounds(c)))
        frames=[];due=0;ended=False
        for line in self.rfile:
            now=int(time.monotonic()*1000);status['ms']=now&0xffffffff
            if status['mode']==1 and now>=due:status['mode']=2
            if status['mode']==2:
                while frames and now>=due+100:
                    status['ra'],status['dec']=frames.pop(0);status['consumed']+=1;due+=100
                if not frames and ended:status['mode']=0
            cmd,*args=line.decode().split();status['err']=0
            self.server.commands.append(cmd)
            if cmd=='NEW':frames=[];ended=False;status['seq']=status['consumed']=0
            if cmd=='P':
                seq,ra,dec=map(int,args)
                if seq!=status['seq']:status['err']=8
                else:frames.append((ra,dec));status['seq']+=1
            if cmd=='END':ended=True
            if cmd=='GO':
                due=now+((int(args[0])-now)&0xffffffff);status['mode']=1
            if cmd=='STOP':status['mode']=0;frames=[]
            if cmd=='ESTOP':status.update(mode=0,home=0,fault=1);frames=[]
            status['queued']=len(frames)
            self.wfile.write(('ST1 '+' '.join(str(status[k]) for k in FIELDS)+'\n').encode())


class Integration(unittest.TestCase):
    def test_motion_and_stop(self):
        c=mount.DEFAULT.copy()
        server=socketserver.ThreadingTCPServer(('127.0.0.1',0),Peer);server.daemon_threads=True
        server.cfg=c;server.commands=[]
        t=threading.Thread(target=server.serve_forever,daemon=True);t.start()
        link=Link();link.connect(*server.server_address)
        def until(predicate,seconds=12):
            deadline=time.monotonic()+seconds
            while time.monotonic()<deadline:
                if predicate():return True
                time.sleep(.025)
            return False
        try:
            self.assertTrue(until(lambda:link.status is not None,3))
            path=mount.move([400,-300],[0,0],c)
            link.submit('move',lambda l:l.motion(path,c))
            self.assertTrue(until(lambda:not link.busy))
            self.assertEqual((link.status['ra'],link.status['dec']),(400,-300))
            self.assertIn('GO',server.commands);self.assertIn('END',server.commands)
            path=mount.move([12000,12000],[400,-300],c)
            link.submit('stop check',lambda l:l.motion(path,c))
            self.assertTrue(until(lambda:link.status['mode']==1,5));link.stop()
            self.assertTrue(until(lambda:not link.busy,3))
            self.assertIn('STOP',server.commands);self.assertEqual(link.status['mode'],0)
            link.estop();self.assertTrue(until(lambda:link.status['fault']==1,2))
            self.assertEqual(link.status['home'],0)
        finally:link.shutdown();server.shutdown();server.server_close()

if __name__=='__main__':unittest.main()
