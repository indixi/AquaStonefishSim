"""Write-only telemetry. Nothing in the link consumes these diagnostic topics."""
import json
import os
import queue
import threading
import time
import uuid


class TracePublisher:
    def __init__(self, ros, robot):
        from std_msgs.msg import String
        from sensor_msgs.msg import CompressedImage
        self.ros, self.robot, self.String = ros, robot, String
        self.CompressedImage = CompressedImage
        self.enabled = ros.get_param('/multi_cooperate/communication_diagnostics/enabled', True)
        self.image_hz = float(ros.get_param('/multi_cooperate/communication_diagnostics/image_hz', 5.))
        self.boot = uuid.uuid4().hex
        self.session = os.environ.get('MULTI_COOPERATE_RUNTIME_OWNER', ros.get_param('/run_id', 'standalone'))
        self.seq = 0
        self.lock = threading.Lock()
        self.last_image = -float('inf')
        self.images = queue.Queue(maxsize=2)
        self.dropped_images = 0
        self.pub = ros.Publisher('~trace', String, queue_size=1000)
        self.config_pub = ros.Publisher('~trace_config', String, queue_size=1, latch=True)
        self.image_pub = ros.Publisher('~trace_image/compressed', CompressedImage, queue_size=4)
        config = dict(schema=1, kind='config', robot=robot, boot=self.boot, session=self.session,
                      stamp=ros.Time.now().to_sec(), mono=time.monotonic(),
                      parameters=ros.get_param('~', {}),
                      diagnostics=ros.get_param('/multi_cooperate/communication_diagnostics', {}))
        self.config_pub.publish(String(data=json.dumps(config)))
        if self.enabled and self.image_hz > 0:
            threading.Thread(target=self._images, daemon=True).start()

    def emit(self, kind, **data):
        if not self.enabled: return
        try:
            now = time.monotonic()
            mono = data.pop('mono', None)
            mono = now if mono is None else mono
            with self.lock:
                self.seq += 1
                event = dict(schema=1, robot=self.robot, boot=self.boot, session=self.session, seq=self.seq,
                             kind=kind, mono=mono,
                             stamp=self.ros.Time.now().to_sec() + mono - now, **data)
                self.pub.publish(self.String(data=json.dumps(event, separators=(',', ':'))))
        except Exception as error:
            self.ros.logwarn_throttle(10, 'Optical diagnostic publication failed: %s', error)

    def image(self, header, raw, mask, label):
        if not self.enabled or self.image_hz <= 0: return
        now = time.monotonic()
        if now-self.last_image < 1./self.image_hz: return
        self.last_image = now
        try:
            self.images.put_nowait((header, raw.copy(), None if mask is None else mask.copy(), label))
        except queue.Full:
            self.dropped_images += 1
            self.emit('image_drop', count=self.dropped_images, camera_stamp=header.stamp.to_sec())

    def _images(self):
        import cv2
        import numpy as np
        while not self.ros.is_shutdown():
            try: header, raw, mask, label = self.images.get(timeout=.5)
            except queue.Empty: continue
            try:
                canvas = np.concatenate((raw, np.zeros_like(raw) if mask is None else mask), axis=1)
                cv2.putText(canvas, 'RAW | MASK: '+label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX,
                            .5, (255, 255, 255), 1, cv2.LINE_AA)
                ok, encoded = cv2.imencode('.jpg', canvas, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if ok:
                    msg = self.CompressedImage(header=header, format='jpeg', data=encoded.tobytes())
                    self.image_pub.publish(msg)
            except Exception as error:
                self.emit('image_error', error=str(error))
