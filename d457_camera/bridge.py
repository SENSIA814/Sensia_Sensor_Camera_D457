"""S600 ROS subscriber -> bounded previews and complete telemetry over SSH stdio."""
import argparse
from collections import defaultdict, deque
import json
import os
from pathlib import Path
import queue
import signal
import sys
import threading
import time
import zlib

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
from .wire import packet, image_array, cloud_array

ROOT = Path(__file__).resolve().parent.parent
PREFIX = "/camera/d457/"
SENSOR_QOS = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
LOG_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL)

def clean(value):
    if isinstance(value, np.generic): return clean(value.item())
    if isinstance(value, np.ndarray): return clean(value.tolist())
    if isinstance(value, dict): return {str(k):clean(v) for k,v in value.items()}
    if isinstance(value, (list, tuple)): return [clean(v) for v in value]
    if isinstance(value, float) and not np.isfinite(value): return None
    return value

def json_packet(kind, value):
    raw=json.dumps(clean(value),ensure_ascii=False,separators=(",", ":")).encode()
    return packet({"type":kind,"codec":"json-zlib"},zlib.compress(raw,1))

def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

class Bridge(Node):
    def __init__(self, stop):
        super().__init__("d457_remote_"+str(os.getpid()))
        self.stop=stop
        self.lock=threading.RLock()
        self.subs={};self.latest={};self.details={};self.imu=defaultdict(lambda:deque(maxlen=1500))
        self.rates=defaultdict(lambda:deque(maxlen=1000));self.counts=defaultdict(int)
        self.topics={};self.params={};self.descriptors={};self.responses=deque(maxlen=30)
        self.driver_logs=deque(maxlen=100)
        self.commands=queue.Queue(maxsize=30)
        self.pc=AsyncParameterClient(self,"/camera/d457")
        self.params_pending=False
        self.create_timer(2.,self.discover)
        self.create_timer(.1,self.controls)
        self.discover()

    def discover(self):
        topics=dict(self.get_topic_names_and_types())
        self.topics={k:v for k,v in topics.items() if k.startswith(PREFIX)}
        for name,types in topics.items():
            if name in self.subs or not types: continue
            if not (name.startswith(PREFIX) or name in ("/diagnostics","/tf_static","/rosout")): continue
            kind=types[0]
            try:
                cls=get_message(kind)
                qos=LATCHED_QOS if "extrinsics/" in name or name=="/tf_static" or name.endswith("imu_info") else SENSOR_QOS
                if name=="/rosout": qos=LOG_QOS
                self.subs[name]=self.create_subscription(cls,name,lambda msg,n=name,k=kind:self.receive(n,k,msg),qos)
            except Exception as exc:
                self.responses.append({"ok":False,"message":f"Subscribe {name}: {exc}"})
        if not self.params and not self.params_pending and self.pc.services_are_ready():
            self.refresh_parameters()

    def receive(self,name,kind,msg):
        now=time.monotonic()
        if name=="/rosout":
            if msg.name=="camera.d457":
                with self.lock:
                    self.driver_logs.append({"stamp":msg.stamp.sec+msg.stamp.nanosec*1e-9,
                        "level":msg.level,"message":msg.msg})
            return
        with self.lock:
            self.counts[name]+=1;self.rates[name].append(now)
            if kind in ("sensor_msgs/msg/Image","sensor_msgs/msg/PointCloud2"):
                self.latest[name]=(self.counts[name],now,msg)
            elif kind=="sensor_msgs/msg/Imu":
                row={"stamp":stamp(msg),"arrival":now,"frame":msg.header.frame_id,
                     "gyro":[msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z],
                     "accel":[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z],
                     "orientation_available":bool(msg.orientation_covariance[0]!=-1.)}
                self.imu[name].append(row)
                self.details[name]=row
            else:
                self.details[name]=msg

    def refresh_parameters(self):
        self.params_pending=True
        future=self.pc.list_parameters()
        def listed(f):
            try:
                names=f.result().result.names
                self.pc.get_parameters(names).add_done_callback(lambda result:self.got_parameters(names,result))
                self.pc.describe_parameters(names).add_done_callback(lambda result:self.got_descriptors(names,result))
            except Exception as exc:
                self.responses.append({"ok":False,"message":str(exc)})
                self.params_pending=False
        future.add_done_callback(listed)

    def got_parameters(self,names,future):
        try:
            self.params=dict(zip(names,[parameter_value_to_python(v) for v in future.result().values]))
        finally:
            self.params_pending=False

    def got_descriptors(self,names,future):
        self.descriptors={n:message_to_ordereddict(d) for n,d in zip(names,future.result().descriptors)}

    def controls(self):
        while not self.commands.empty():
            command=self.commands.get_nowait()
            if command.get("op")=="refresh":
                self.refresh_parameters();continue
            if command.get("op")!="set": continue
            name=command.get("name","")
            if name not in self.params or self.descriptors.get(name,{}).get("read_only",False):
                self.responses.append({"ok":False,"message":"参数不存在或只读: "+name});continue
            try:
                future=self.pc.set_parameters([Parameter(name,value=command["value"])])
                future.add_done_callback(lambda f,c=command:self.parameter_set(c,f))
            except Exception as exc:
                self.responses.append({"ok":False,"message":str(exc)})

    def parameter_set(self,command,future):
        try:
            results=future.result().results
            ok=all(x.successful for x in results)
            message=command["name"]+": "+("已应用" if ok else "; ".join(x.reason for x in results))
            if ok and command.get("persist",False):
                import yaml
                path=Path(__file__).with_name("camera.yaml")
                config=yaml.safe_load(path.read_text())
                config[command["name"]]=command["value"]
                temp=path.with_suffix(".yaml.tmp")
                temp.write_text(yaml.safe_dump(config,allow_unicode=True,sort_keys=False))
                temp.replace(path)
                message+="，已保存为启动参数"
            self.responses.append({"ok":ok,"message":message})
            self.refresh_parameters()
        except Exception as exc:
            self.responses.append({"ok":False,"message":str(exc)})

    def state(self):
        now=time.monotonic()
        with self.lock:
            rates={}
            for name,times in self.rates.items():
                recent=[t for t in times if now-t<2.]
                rate=(len(recent)-1)/(recent[-1]-recent[0]) if len(recent)>1 else 0.
                rates[name]={"hz":rate,"count":self.counts[name],"age":now-times[-1]}
            details={}
            for name,msg in self.details.items():
                if isinstance(msg,dict): details[name]=msg;continue
                value=message_to_ordereddict(msg)
                if isinstance(value.get("json_data"),str):
                    try: value["json_data"]=json.loads(value["json_data"])
                    except ValueError: pass
                if name=="/diagnostics":
                    value["status"]=[s for s in value.get("status",[]) if "d457" in s.get("name","").lower()]
                    for status in value["status"]:
                        if isinstance(status.get("level"),str): status["level"]=ord(status["level"])
                if name=="/tf_static":
                    value["transforms"]=[t for t in value.get("transforms",[]) if "d457" in t.get("child_frame_id","")]
                details[name]=value
            batches={name:list(rows) for name,rows in self.imu.items()}
            for rows in self.imu.values(): rows.clear()
            responses=list(self.responses)
        return {"rates":rates,"details":details,"topics":self.topics,"parameters":self.params,
                "descriptors":self.descriptors,"imu_batches":batches,"responses":responses,
                "driver_logs":list(self.driver_logs),"board_monotonic":now}

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--preview-fps",type=float,default=10.)
    parser.add_argument("--cloud-points",type=int,default=18000)
    args=parser.parse_args()
    if not 1<=args.preview_fps<=20 or not 100<=args.cloud_points<=100000:
        parser.error("preview FPS or cloud point limit out of range")
    stop=threading.Event()
    outgoing=queue.Queue(maxsize=2)
    rclpy.init();node=Bridge(stop)
    executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
    ros_thread=threading.Thread(target=executor.spin,daemon=True);ros_thread.start()
    dropped=0
    def reader():
        try:
            for line in sys.stdin:
                if len(line)>16384: continue
                try: node.commands.put_nowait(json.loads(line))
                except (ValueError,queue.Full): pass
        finally: stop.set()
    def writer():
        try:
            while not stop.is_set():
                try: raw=outgoing.get(timeout=.2)
                except queue.Empty: continue
                sys.stdout.buffer.write(raw);sys.stdout.buffer.flush()
        except (BrokenPipeError,OSError): stop.set()
    threading.Thread(target=reader,daemon=True).start()
    threading.Thread(target=writer,daemon=True).start()
    signal.signal(signal.SIGTERM,lambda *_:stop.set())
    signal.signal(signal.SIGINT,lambda *_:stop.set())
    inventory_path=ROOT/"device_inventory.json"
    inventory=json.loads(inventory_path.read_text()) if inventory_path.exists() else {}
    outgoing.put(json_packet("hello",{"inventory":inventory,"namespace":PREFIX,"preview_fps":args.preview_fps,
        "cloud_limit":args.cloud_points,"camera_owner":"d457-camera.service","imu_units":{"gyro":"rad/s","accel":"m/s²"}}))
    last_sent={};last_state=last_cloud=0.
    try:
        while not stop.is_set():
            start=time.monotonic();bundle=[]
            with node.lock: latest=dict(node.latest)
            for name,(seq,received,msg) in latest.items():
                if last_sent.get(name)==seq or start-received>2.: continue
                if name.endswith("/points"):
                    if start-last_cloud<.2: continue
                    data=cloud_array(msg,args.cloud_points)
                    bundle.append(packet({"type":"cloud","topic":name,"seq":seq,"stamp":stamp(msg),
                        "frame":msg.header.frame_id,"shape":list(data.shape),"codec":"f32-zlib",
                        "source_points":msg.width*msg.height},zlib.compress(data.tobytes(),1)))
                    last_cloud=start
                elif hasattr(msg,"encoding"):
                    data=image_array(msg)
                    depth=msg.encoding.lower() in ("16uc1","mono16")
                    if msg.encoding.lower()=="rgb8": data=cv2.cvtColor(data,cv2.COLOR_RGB2BGR)
                    if depth: data=np.ascontiguousarray(data,dtype=np.uint16)
                    ext=".png" if depth else ".jpg"
                    options=[cv2.IMWRITE_PNG_COMPRESSION,1] if depth else [cv2.IMWRITE_JPEG_QUALITY,75]
                    ok,encoded=cv2.imencode(ext,data,options)
                    if not ok: continue
                    bundle.append(packet({"type":"image","topic":name,"seq":seq,"stamp":stamp(msg),
                        "frame":msg.header.frame_id,"encoding":msg.encoding,"codec":ext[1:],
                        "width":msg.width,"height":msg.height},encoded.tobytes()))
                last_sent[name]=seq
            if start-last_state>=.2:
                state=node.state();state["preview_bundles_dropped"]=dropped
                bundle.append(json_packet("state",state));last_state=start
            if bundle:
                if outgoing.full():
                    try: outgoing.get_nowait();dropped+=1
                    except queue.Empty: pass
                outgoing.put_nowait(b"".join(bundle))
            stop.wait(max(0.,1/args.preview_fps-(time.monotonic()-start)))
    finally:
        stop.set();executor.shutdown(timeout_sec=3.)
        node.destroy_node();rclpy.shutdown()

if __name__=="__main__": main()
