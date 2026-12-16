"""Profile A on the existing connection; no raw motor override."""
from dataclasses import asdict
import threading
from .landing_client import LandingClient

class FirmwareLanding:
    def __init__(self,cf,event):
        self.client=LandingClient(cf);self.event=event;self.attempted=False;self.completed=False
        try:
            cap=self.client.capability()
            if cap.profile!=1 or cap.phase!=0 or cap.reason or cap.flags&(2|128):raise ValueError('landing A firmware idle capability required')
            event('LANDING_A_CAPABILITY',asdict(cap))
        except BaseException:self.client.close();raise
    def execute(self,radio,height):
        if self.attempted:raise RuntimeError('landing A already attempted')
        self.attempted=True;stop=threading.Event();errors=[]
        def keepalive():
            while not stop.wait(.05):
                try:
                    radio.send(dict(action='hover',mode='level_height',vx=0.,vy=0.,yaw_rate=0.,height=height),'LANDING_A_KEEPALIVE')
                    status=self.client.latest_status()
                    if status:self.event('LANDING_A_STATUS',asdict(status))
                except Exception as exc:errors.append(exc);return
        worker=threading.Thread(target=keepalive,daemon=True);worker.start()
        try:
            accepted=self.client.start(1);self.event('LANDING_A_ACCEPTED',asdict(accepted))
            done=self.client.wait_done()
            if errors:raise errors[0]
            self.completed=True;self.event('LANDING_A_DONE',dict(asdict(done),physical_landing_confirmed=False))
        except Exception as exc:
            self.event('LANDING_A_FAILED',dict(error=str(exc)));self.client.safe_stop();raise
        finally:stop.set();worker.join(timeout=.2)
    def close(self):self.client.close()
