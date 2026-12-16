"""One command owner at a time; M2 prefetch has no radio authority."""
class MissionMux:
    def __init__(self,m3_enabled=False):self.m3_enabled=m3_enabled;self.m3_complete=False;self.owner='M1';self.landing=False;self.run_id=None;self.m2_complete=False;self.error=None
    def select(self,m1,m2,now,m3=None):
        if m1 is None:return None,None
        if self.run_id is None:self.run_id=m1.get('run_id')
        if m1.get('run_id')!=self.run_id:raise ValueError('flight session changed')
        ready=(m1.get('m1_status') or {}).get('handoff_ready',False)
        current=(m2 is not None and m2.get('valid') and m2.get('run_id')==self.run_id and
                 m2.get('source_epoch')==m1.get('source_epoch') and m2.get('stamp',now+1)<=now<m2.get('valid_until',0))
        if self.owner=='M1' and ready and current and not self.landing:self.owner='M2'
        land=None
        current3=(m3 is not None and m3.get('valid') and m3.get('run_id')==self.run_id and
                  m3.get('source_epoch')==m1.get('source_epoch') and m3.get('stamp',now+1)<=now<m3.get('valid_until',0))
        if self.m3_enabled and self.owner=='M2' and current and m2.get('m2_complete') and not m2.get('m2_error'):
            self.m2_complete=True
            if current3:self.owner='M3'
            else:return m2,None
        if self.owner=='M3':
            if current3:
                self.m3_complete=bool(m3.get('m3_complete'));self.error=m3.get('m3_error')
                return m3,None
            return None,None
        if self.owner=='M2' and current and (m2.get('m2_complete') or m2.get('m2_error')):
            self.landing=True;self.m2_complete=bool(m2.get('m2_complete'));self.error=m2.get('m2_error')
            land=dict(run_id=self.run_id,height=m2['height'])
            if self.error:land['error']=self.error
        if self.owner=='M2' and m1.get('phase') in ('LAND','STOPPING','DONE','FAULT'):
            self.owner='M1';self.landing=True
        selected=m2 if self.owner=='M2' else m1
        # Do not refresh the underlying producer timestamp: stale proposals must expire.
        if selected is None or not selected.get('stamp',now+1)<=now<selected.get('valid_until',0):return None,land
        return selected,land
