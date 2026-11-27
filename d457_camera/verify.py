"""Validate real ROS/SSH camera output; never fabricates frames or measurements."""
import argparse
from collections import Counter
import json
from pathlib import Path
import time
import cv2
import numpy as np
from .transport import Transport, DEFAULT_HOST, DEFAULT_USER
from .wire import unpack_zlib

def main():
    parser=argparse.ArgumentParser();parser.add_argument("--duration",type=float,default=30.)
    parser.add_argument("--output",default="diagnostics/d457/remote_validation.json")
    parser.add_argument("--host",default=DEFAULT_HOST);parser.add_argument("--user",default=DEFAULT_USER)
    args=parser.parse_args();transport=Transport(host=args.host,user=args.user);counts=Counter();images={};last_state={};hello={};cloud=None
    started=time.monotonic();errors=[]
    try:
        transport.connect()
        while time.monotonic()-started<args.duration and not transport.eof:
            for header,payload in transport.poll(.05):
                kind=header["type"];key=header.get("topic",kind);counts[key]+=1
                if kind in ("state","hello"):
                    value=json.loads(unpack_zlib(payload))
                    if kind=="state":last_state=value
                    else:hello=value
                elif kind=="image":
                    data=cv2.imdecode(np.frombuffer(payload,np.uint8),cv2.IMREAD_UNCHANGED)
                    if data is None:raise ValueError("Failed to decode image "+key)
                    images[key]={"shape":list(data.shape),"dtype":str(data.dtype),"frame":header["frame"],
                        "stamp":header["stamp"],"nonzero_fraction":float(np.count_nonzero(data)/data.size)}
                elif kind=="cloud":
                    data=np.frombuffer(unpack_zlib(payload),"<f4").reshape(header["shape"])
                    if not np.isfinite(data).all():raise ValueError("Nonfinite cloud")
                    cloud={"points":len(data),"source_points":header["source_points"],"frame":header["frame"],
                        "first_point":data[0].tolist() if len(data) else None}
    except Exception as exc:errors.append(repr(exc))
    finally:transport.close()
    prefix="/camera/d457/"
    required=["color/image_raw","depth/image_rect_raw","infra1/image_rect_raw","infra2/image_rect_raw","aligned_depth_to_color/image_raw"]
    for suffix in required:
        if counts[prefix+suffix]<5:errors.append("Missing or insufficient frames: "+suffix)
    if not cloud or cloud["points"]<100:errors.append("No usable cloud")
    rates=last_state.get("rates",{})
    for suffix,minimum in [("color/image_raw",45.),("depth/image_rect_raw",20.),("gyro/sample",150.),("accel/sample",70.)]:
        actual=rates.get(prefix+suffix,{}).get("hz",0)
        if actual<minimum:errors.append(f"Rate below validation threshold: {suffix}: {actual:.1f} Hz")
    if len(last_state.get("parameters",{}))<30:errors.append("Camera parameter service unavailable")
    result={"passed":not errors,"duration":time.monotonic()-started,"errors":errors,"packet_counts":dict(counts),
        "images":images,"cloud":cloud,"state":last_state,"hello":hello,"ssh_stderr":transport.error}
    path=Path(args.output);path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps({"passed":result["passed"],"errors":errors,"packet_counts":dict(counts),"cloud":cloud,
        "rates":{k:round(v["hz"],2) for k,v in rates.items() if k.endswith(("image_raw","image_rect_raw","sample","/imu","/points"))},
        "parameters":len(last_state.get("parameters",{})),"report":str(path)},ensure_ascii=False,indent=2))
    return 0 if result["passed"] else 1

if __name__=="__main__":raise SystemExit(main())
