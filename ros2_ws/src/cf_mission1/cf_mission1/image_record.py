"""Bounded asynchronous raw-frame recording, never blocks the control loop."""
import json
import queue
import threading
from pathlib import Path
import cv2


class ImageRecorder:
    def __init__(self,path):
        self.path=Path(path);self.path.mkdir(parents=True,exist_ok=False)
        self.queue=queue.Queue(maxsize=16);self.dropped=0;self.written=0;self.error=None
        self.submitted=0
        self.closing=threading.Event();self.worker=threading.Thread(target=self._run,daemon=True)
        self.worker.start()

    def submit(self,pixels,metadata):
        if self.submitted>=6000 or self.error:
            self.dropped+=1;return
        self.submitted+=1
        try:self.queue.put_nowait((pixels.copy(),metadata))
        except queue.Full:self.dropped+=1

    def _run(self):
        try:
            with (self.path/'frames.jsonl').open('x') as log:
                while not self.closing.is_set() or not self.queue.empty():
                    try:pixels,data=self.queue.get(timeout=.1)
                    except queue.Empty:continue
                    name=f'{self.written:06d}.png'
                    if not cv2.imwrite(str(self.path/name),pixels):raise OSError('image write failed')
                    log.write(json.dumps(dict(file=name,**data),allow_nan=False)+'\n');log.flush()
                    self.written+=1
        except Exception as exc:self.error=str(exc)

    def close(self):
        self.closing.set();self.worker.join(timeout=2.)
