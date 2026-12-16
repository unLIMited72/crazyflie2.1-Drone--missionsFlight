"""Shared-link M3 worker. No blocking radio requests on the command timer.
Operator-selected host-receive timestamps are observation references, not exposure times.
Only new valid marker poses are published; predictions never refresh observations.
"""
import queue
import threading
import time
from dataclasses import asdict
from .m3_host.m3_client import M3Client
from .m3_host.m3_protocol import Config,PadObservation,RoverMotion,Surface
from .pad_observation import PadObservationBuilder

class M3Runtime:
    def __init__(self,cf,c,logger,client_factory=M3Client):
        self.c=c; self.log=logger; self.client_factory=client_factory; self.cf=cf; self.client=client_factory(cf)
        self.builder=PadObservationBuilder(c); self.last_detection=None; self.start_ack_time=None; self.observations_sent=0; self.observation_reason="awaiting_marker"
        self.queue=queue.Queue(maxsize=2); self.done=threading.Event(); self.started=False
        self.report={'requested':False,'active':False,'observations_ready':False}
        self.thread=threading.Thread(target=self.work,name='m3-observation-worker',daemon=True); self.thread.start()
    def start_after_stabilized(self):
        if self.started: return
        self.started=True; self.report=dict(self.report,requested=True)
        self.queue.put_nowait(('start',None))
    def submit_detection(self,d,now):
        if not self.started or d['frame_id']==self.last_detection:return
        self.last_detection=d['frame_id']
        try:
            payload,diagnostics=self.builder.build(d,now)
            self.observation_reason='constructed'
            self.log.log('m3_observations',dict(stage='constructed',**diagnostics))
            self.submit(payload)
        except Exception as exc:
            self.observation_reason=str(exc)
            self.log.log('m3_observations',dict(stage='rejected',frame_id=d['frame_id'],reason=str(exc)))
    def submit(self,payload):
        if payload.get('frame_id')!='cf_world' or not (payload.get('observation_time_valid') is True or payload.get('capture_time_verified') is True):
            raise ValueError('valid observation timestamps and cf_world required')
        pad=PadObservation(**payload['pad']); motion=RoverMotion(**payload['rover'])
        try: self.queue.put_nowait(('observation',(pad,motion,payload.get('capture_uncertainty_s',0.),payload.get('time_reference','external_capture'))))
        except queue.Full: self.log.event('M3_OBSERVATION_REJECTED',{'reason':'worker_queue_full'})
    def work(self):
        while not self.done.is_set():
            try:
                try: kind,value=self.queue.get(timeout=.1)
                except queue.Empty: kind=None
                if kind=='start' and self.c.get('m3_start_requires_observation',True):
                    self.client.sync()
                    self.log.event('M3_READY_FOR_OBSERVATION',{'flight_guidance_waits':False})
                elif kind=='start':
                    self.client.start(Config(**self.c['m3_session']))
                    self.start_ack_time=time.monotonic()
                    self.log.event('M3_START_ACK',{'note':'not evidence of sensor fusion'})
                elif kind=='observation':
                    status=self.client.latest_status()
                    if status is None: status=self.client.sync()
                    if not status.active:
                        if status.surface!=Surface.BASE or status.flags&(2|64):
                            raise ValueError('M3 inactive with exposure risk/lock; do not restart')
                        had_session=self.start_ack_time is not None
                        self.client.close();self.client=self.client_factory(self.cf)
                        self.client.start(Config(**self.c['m3_session']))
                        self.start_ack_time=time.monotonic()
                        self.log.event('M3_RESTART_ACK' if had_session else 'M3_START_ACK',{'reason':'BASE session; await post-START observation'})
                    if self.start_ack_time is not None and value[0].captured_monotonic_s<=self.start_ack_time:
                        raise ValueError('observation predates START acknowledgement')
                    sequences=self.client.send_observation(*value[:3])
                    self.observations_sent+=1; self.observation_reason='sent'
                    self.log.log('m3_observations',dict(stage='sent',pad=asdict(value[0]),rover=asdict(value[1]),
                        time_reference=value[3],exposure_time_known=value[3]!='host_receive',capture_uncertainty_s=value[2],sequences=sequences,delivery_confirmed=False))
                status=self.client.latest_status()
                self.report=dict(observations_sent=self.observations_sent,observation_reason=self.observation_reason,requested=self.started,active=bool(status and status.active),
                    observations_ready=bool(status and status.observations_ready),
                    status=None if status is None else asdict(status),error=self.client.last_error)
                self.log.log('m3_status',self.report)
            except Exception as exc:
                self.report=dict(self.report,error=str(exc),observations_ready=False)
                self.log.event('M3_INTERFACE_ERROR',{'error':str(exc)})
        try: self.client.close()
        except Exception as exc: self.log.event('M3_CLOSE_ERROR',{'error':str(exc)})
    def close(self):
        self.done.set(); self.thread.join(timeout=5.)
