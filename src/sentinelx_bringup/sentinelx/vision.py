# SPDX-License-Identifier: Apache-2.0
"""Frame-local observations. Scores describe contour quality, not probabilities."""
from collections import deque
import cv2
import numpy as np
from cv_bridge import CvBridge
import json
from std_msgs.msg import String
from sensor_msgs.msg import Image,CameraInfo,CompressedImage
from sentinelx_interfaces.msg import Detection,DetectionArray
from .common import Component,F,SENSOR,LATCH,stamp
from .settings import bounded

class Detector:
    def __init__(self,area=450):
        self.area=area
        self.dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        # OpenCV 4.6 crashes on DetectorParameters() and newer versions have no _create.
        old=hasattr(cv2.aruco,'DetectorParameters_create')
        tuned=cv2.aruco.DetectorParameters_create() if old else cv2.aruco.DetectorParameters()
        # The default of 7 lets sensor noise break up the border of a large, close marker.
        tuned.adaptiveThreshConstant=15
        self.find=(lambda img:cv2.aruco.detectMarkers(img,self.dictionary,parameters=tuned)) if old else cv2.aruco.ArucoDetector(self.dictionary,tuned).detectMarkers
        self.history=deque(maxlen=3)
    def detect(self,img,now,fx=None):
        h,w=img.shape[:2]
        hsv=cv2.cvtColor(img,cv2.COLOR_BGR2HSV)
        found=[]
        def add(kind,marker,rect,score,dist=-1.):
            x,y,a,b=map(int,rect)
            if x<1 or y<1 or x+a>=w-1 or y+b>=h-1:return
            error=(2*x+a-w)/w
            count=sum(any(m.kind==kind and m.marker==marker and abs(m.error-error)<.22 for m in hits) for t,hits in self.history if 0<now-t<.6)
            found.append(Detection(kind=kind,marker=marker,quality=float(min(score,1.)),box=[x,y,a,b],error=float(error),range_m=float(dist),confirmed=count>=2))
        for kind,bands in [('hazard',[(0,7),(171,179)]),('package',[(21,36)])]:
            mask=np.zeros((h,w),np.uint8)
            for lo,hi in bands:mask|=cv2.inRange(hsv,(lo,145,90),(hi,255,255))
            mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((5,5),np.uint8))
            for c in cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]:
                area=cv2.contourArea(c)
                x,y,a,b=cv2.boundingRect(c)
                if area>=self.area and area>.5*a*b:add(kind,'',(x,y,a,b),area/(a*b))
        # Camera noise breaks up the border of close markers. This blur raised detection from 91 to 100 % of 586 frames.
        gray=cv2.GaussianBlur(cv2.cvtColor(img,cv2.COLOR_BGR2GRAY),(3,3),0)
        seen={}
        # Each scale misses markers of some sizes, so one marker found does not mean that all were.
        for scale,view in [(2,cv2.resize(gray,None,fx=.5,fy=.5,interpolation=cv2.INTER_AREA)),(1,gray)]:
            corners,ids,_=self.find(view)
            if ids is not None:seen.update({int(i):c*scale for c,i in zip(corners,ids.flatten())})
        for i,c in seen.items():
            k={49:'dock',40:'restricted',30:'tagged'}.get(i,'rack' if f'R{i:02d}' in F['racks'] else None)
            if not k:continue
            lengths=np.linalg.norm(c[0]-np.roll(c[0],1,axis=0),axis=1)
            add(k,str(i),cv2.boundingRect(c),min(lengths)/max(lengths),.24*fx/max(lengths) if fx else -1.)
        self.history.append((now,found))
        return found

class Vision(Component):
    def __init__(self):
        super().__init__('perception')
        self.detector=Detector(self.declare_parameter('min_area',450).value)
        self.bridge=CvBridge()
        self.fx=None
        self.sub(CameraInfo,'/camera/camera_info',self.calibrate,SENSOR)
        self.sub(Image,'/camera/image_raw',self.frame,SENSOR)
        self.sub(String,'/sentinel/settings',self.configure,LATCH)
        self.results=self.pub(DetectionArray,'/sentinel/detections')
        self.images=[self.pub(CompressedImage,'/sentinel/'+k,2) for k in ('raw','annotated')]
    def configure(self,m):
        try:self.detector.area=bounded(json.loads(m.data)['settings'])['min_area']
        except (ValueError,KeyError) as exc:self.get_logger().error('Settings ignored: '+str(exc))
    def calibrate(self,m):
        if m.k[0]>0:self.fx=m.k[0]
    def frame(self,m):
        t=stamp(m.header.stamp)
        if abs(self.sim()-t)>.45:return
        try:
            img=self.bridge.imgmsg_to_cv2(m,'bgr8')
            hits=self.detector.detect(img,t,self.fx)
            for i,pub in enumerate(self.images):
                if i:
                    for d in hits:
                        x,y,a,b=d.box
                        color=(90,240,165) if d.confirmed else (255,195,120)
                        cv2.rectangle(img,(x,y),(x+a,y+b),color,2)
                        cv2.putText(img,f'{d.kind} {d.marker} {d.quality:.2f}',(x,max(y-6,16)),cv2.FONT_HERSHEY_SIMPLEX,.48,color,1,cv2.LINE_AA)
                pub.publish(CompressedImage(header=m.header,format='jpeg',data=cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,90])[1].tobytes()))
            self.results.publish(DetectionArray(header=m.header,detections=hits))
        except (cv2.error,ValueError,RuntimeError) as exc:self.get_logger().warning(str(exc),throttle_duration_sec=5)
