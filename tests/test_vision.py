# SPDX-License-Identifier: Apache-2.0
import cv2,numpy as np,pytest
from sentinelx.vision import Detector

def frame(color=None,at=(300,200,60,60),marker=None):
    im=np.full((480,640,3),120,np.uint8);x,y,w,h=at
    if color:im[y:y+h,x:x+w]=color
    if marker is not None:
        d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        t=(getattr(cv2.aruco,'generateImageMarker',None) or cv2.aruco.drawMarker)(d,marker,w)
        im[y-20:y+w+20,x-20:x+w+20]=255;im[y:y+w,x:x+w]=t[:,:,None]
    return im

def confirm(im,d=None,**k):
    d=d or Detector()
    for i in range(3):hits=d.detect(im,1+i*.1,**k)
    return hits

@pytest.mark.parametrize('bgr,kind',[((5,5,240),'hazard'),((25,5,235),'hazard'),((5,200,250),'package')])
def test_color_classes(bgr,kind):
    h=confirm(frame(bgr));assert [(x.kind,x.confirmed) for x in h]==[(kind,True)]
    assert abs(h[0].error-(330*2-640)/640)<.02

@pytest.mark.parametrize('bgr',[(200,80,20),(40,90,160),(120,120,120)])
def test_racks_and_pallets_are_ignored(bgr):assert confirm(frame(bgr))==[]

def test_single_frame_is_not_confirmed():assert not Detector().detect(frame((5,5,240)),1.)[0].confirmed

def test_old_history_does_not_confirm():
    d=Detector()
    for t in (1.,3.,5.):h=d.detect(frame((5,5,240)),t)
    assert not h[0].confirmed

def test_small_and_cut_off_targets_are_ignored():
    assert confirm(frame((5,5,240),(300,200,15,15)))==[]
    assert confirm(frame((5,5,240),(0,200,60,60)))==[]

@pytest.mark.parametrize('ident,kind',[(1,'rack'),(8,'rack'),(30,'tagged'),(40,'restricted'),(49,'dock')])
def test_marker_ranges(ident,kind):
    h=confirm(frame(at=(280,180,90,90),marker=ident),fx=530.)
    assert [(x.kind,x.marker,x.confirmed) for x in h]==[(kind,str(ident),True)]
    assert h[0].range_m==pytest.approx(.24*530/89,rel=.04)

def test_unassigned_marker_is_ignored():assert confirm(frame(at=(280,180,90,90),marker=22))==[]
def test_no_range_without_calibration():assert confirm(frame(at=(280,180,90,90),marker=1))[0].range_m==-1

def test_noisy_low_contrast_marker_up_close():
    """Gazebo's docking view: a large grey marker under pixel noise, missed with OpenCV's default threshold."""
    import cv2
    from sentinelx.common import SHARE
    tag=cv2.resize(cv2.imread(str(SHARE/'resources/49.png'),0),(150,150),interpolation=cv2.INTER_AREA)
    img=np.full((480,640),85.);img[150:300,245:395]=tag*.53
    noise=np.random.default_rng(1);d=Detector();seen=0
    for i in range(20):
        frame=np.clip(img+noise.normal(0,3,img.shape),0,255).astype(np.uint8)
        seen+=any(h.kind=='dock' for h in d.detect(cv2.cvtColor(frame,cv2.COLOR_GRAY2BGR),i*.1,530.))
    assert seen==20
