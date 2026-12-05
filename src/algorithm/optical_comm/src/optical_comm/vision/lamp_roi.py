"""Follower START lamp region learned from a successfully decoded light frame.

Consumes HueClassifier's accepted-pixel labels, without a second
color classifier. Static green scenery cannot qualify: pixels must have
changed between accepted BLUE and GREEN within a recent transmission.
The frozen region is used only for scene START, never data decoding.
"""
import numpy as np


class StartLampROI:
    def __init__(self,min_pixels=4):
        self.min_pixels=min_pixels
        self.reset()

    def reset(self):
        self.blue_at=self.green_at=self.switched_at=self.mask=None
        self.last_at=None;self.support_pixels=0

    @property
    def ready(self):return self.mask is not None

    @staticmethod
    def colors(display):
        return display==1,display==2

    def observe(self,display,now):
        if display is None:self.reset();return
        shape=display.shape[:2]
        if (self.blue_at is None or self.blue_at.shape!=shape
                or self.last_at is not None and now<self.last_at):
            self.reset()
            self.blue_at=np.full(shape,-np.inf);self.green_at=np.full(shape,-np.inf)
            self.switched_at=np.full(shape,-np.inf)
        blue,green=self.colors(display)
        switched=(blue&(now-self.green_at<=1.))|(green&(now-self.blue_at<=1.))
        self.switched_at[switched]=now
        self.blue_at[blue]=now;self.green_at[green]=now;self.last_at=now

    def lock(self,now):
        self.mask=None;self.support_pixels=0
        if self.switched_at is None:return False
        support=(now-self.switched_at>=0)&(now-self.switched_at<=12.)
        self.support_pixels=int(support.sum())
        if self.support_pixels<self.min_pixels:return False
        # Allow a few image pixels of camera/vehicle jitter; do not include the
        # entire bounding box (which would reintroduce scenery between lamps).
        padded=np.pad(support,2);height,width=support.shape
        self.mask=np.zeros_like(support)
        for y in range(5):
            for x in range(5):self.mask|=padded[y:y+height,x:x+width]
        return True

    def counts(self,display):
        if not self.ready or display is None or display.shape[:2]!=self.mask.shape:
            return {'BLUE':0,'GREEN':0}
        blue,green=self.colors(display)
        return {'BLUE':int((blue&self.mask).sum()),'GREEN':int((green&self.mask).sum())}
