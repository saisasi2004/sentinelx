# SPDX-License-Identifier: Apache-2.0
import os,sys,tempfile
from pathlib import Path
import pytest
os.environ['SX_DATA']=tempfile.mkdtemp(prefix='sentinelx-test-')
root=Path(__file__).resolve().parents[1]
if (root/'.deps').is_dir():
    # Pytest plugins may already have loaded the older system copy of this shared dependency.
    sys.path.insert(0,str(root/'.deps'));sys.modules.pop('typing_extensions',None)

@pytest.fixture
def facility():
    from sentinelx.common import F
    F.pop('keepouts',None)
    yield F
    F.pop('keepouts',None)

def occupancy(array,resolution=.05,origin=(0.,0.,0.)):
    """An OccupancyGrid from rows listed south to north."""
    import numpy as np
    from nav_msgs.msg import OccupancyGrid
    from sentinelx.common import pose
    a=np.asarray(array,np.int8)
    m=OccupancyGrid();m.info.height,m.info.width=a.shape
    m.info.resolution=resolution;m.info.origin=pose(*origin);m.data=a.ravel().tolist()
    return m
