"""Offline SciPy oracle for the pinned upstream CNT data (no runtime dependency)."""
import bisect, json, struct, zlib
from pathlib import Path
import numpy as np
from scipy.interpolate import CubicHermiteSpline
from scipy.spatial.transform import Rotation
root = Path(__file__).resolve().parent
raw = zlib.decompress((root.parent / "ProjectMotionPlanning/calibration/calibrated_cnt_v3.bin").read_bytes()[4:])
length, = struct.unpack_from("<I", raw, 8)
meta = json.loads(raw[12:12+length])
offset = 12+length
windows = []
for window in meta["windows"]:
    nodes = []
    for node in window["nodes"]:
        shape = (len(node["speeds"]), meta["grid"], 6)
        count = int(np.prod(shape))
        values = np.frombuffer(raw, dtype="<f8", count=count*2, offset=offset).reshape((2,)+shape)
        offset += count*16
        nodes.append(CubicHermiteSpline(np.log(node["speeds"]), values[0], values[1], axis=0))
    windows.append(nodes)
assert offset == len(raw)
def frame(values):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler("xyz", values[3:], degrees=True).as_matrix()
    result[:3, 3] = np.asarray(values[:3])*.001
    return result
user_inv = np.linalg.inv(frame(meta["user_frame"]))
tool = frame(meta["tool"])
centers = np.array([[0,0,0],[.150,0,0],[.150,0,.870],[.150,0,1.040],[1.166,0,1.040],[1.166,0,1.040]])
axes = np.array([[0,0,1],[0,1,0],[0,-1,0],[-1,0,0],[0,-1,0],[-1,0,0]])
flange = frame([1341,0,1040,180,-90,0])
def forward(controller):
    chain = controller.copy()
    chain[2] += chain[1]
    result = np.eye(4)
    for center,axis,angle in zip(centers,axes,chain):
        step = np.eye(4)
        step[:3,:3] = Rotation.from_rotvec(axis*angle).as_matrix()
        step[:3,3] = center-step[:3,:3]@center
        result = result@step
    return user_inv@result@flange@tool
cases = []
for window in range(3):
    for speed,cnt in [(250,50),(500,75),(1500,100),(750,60),(1000,90),(800,67),(1100,83)]:
        b = bisect.bisect_left(meta["cnts"], cnt)
        a = b if meta["cnts"][b] == cnt else b-1
        weight = 0 if a==b else (cnt-meta["cnts"][a])/(meta["cnts"][b]-meta["cnts"][a])
        q = np.deg2rad((1-weight)*windows[window][a](np.log(speed)) + weight*windows[window][b](np.log(speed)))
        cases.append({"window":window,"speed":speed,"cnt":cnt,"points":[{"i":i,"q_rad":q[i].tolist(),"pose":forward(q[i]).tolist()} for i in [0,1,77,500,1000,1499,2300,3000]]})
(root / "cnt_scipy_oracle.json").write_text(json.dumps(cases,indent=2)+"\n",encoding="utf-8")
print(len(cases), "CNT cases generated with SciPy")
