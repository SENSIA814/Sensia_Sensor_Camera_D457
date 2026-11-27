"""Read all available SDK information without streaming or changing firmware."""
import argparse
import json
import platform
from pathlib import Path
import pyrealsense2 as rs

def inventory(serial=""):
    devices = [d for d in rs.context().query_devices()
               if (d.get_info(rs.camera_info.serial_number)==serial if serial else
                   d.get_info(rs.camera_info.product_id).lower()=="0b5c")]
    if len(devices)>1:
        raise RuntimeError("Multiple D455/D457 cameras: set serial_no in camera.yaml")
    if not devices:
        raise RuntimeError("D457 is not connected or accessible: "+serial)
    device=devices[0]
    result={"host":platform.node(), "sdk":getattr(rs,"__version__","2.59.1"), "device":{}, "sensors":[], "extrinsics":[]}
    for key in rs.camera_info.__members__.values():
        try:
            if device.supports(key): result["device"][str(key)]=device.get_info(key)
        except RuntimeError:
            pass
    profiles=[]
    for sensor in device.query_sensors():
        entry={"name":sensor.get_info(rs.camera_info.name), "options":{}, "profiles":[]}
        for option in sensor.get_supported_options():
            try:
                span=sensor.get_option_range(option)
                entry["options"][str(option)]={"value":sensor.get_option(option),"min":span.min,"max":span.max,
                    "step":span.step,"default":span.default,"read_only":sensor.is_option_read_only(option),
                    "description":sensor.get_option_description(option)}
            except RuntimeError as exc:
                entry["options"][str(option)]={"error":str(exc)}
        chosen=set()
        for p in sensor.get_stream_profiles():
            row={"stream":str(p.stream_type()),"index":p.stream_index(),"format":str(p.format()),"fps":p.fps()}
            if p.is_video_stream_profile():
                v=p.as_video_stream_profile()
                row.update(width=v.width(),height=v.height())
                try:
                    intr=v.get_intrinsics()
                    row["intrinsics"]={"fx":intr.fx,"fy":intr.fy,"ppx":intr.ppx,
                        "ppy":intr.ppy,"model":str(intr.model),"coeffs":list(intr.coeffs)}
                except RuntimeError as exc: row["intrinsics_unavailable"]=str(exc)
            if p.is_motion_stream_profile():
                try:
                    mi=p.as_motion_stream_profile().get_motion_intrinsics()
                    row["motion_intrinsics"]={"data":[list(x) for x in mi.data],"noise_variances":list(mi.noise_variances),"bias_variances":list(mi.bias_variances)}
                except RuntimeError as exc: row["motion_intrinsics_unavailable"]=str(exc)
            entry["profiles"].append(row)
            key=(p.stream_type(),p.stream_index())
            if key not in chosen:
                chosen.add(key);profiles.append(p)
        result["sensors"].append(entry)
    for a in profiles:
        for b in profiles:
            if a==b: continue
            try:
                e=a.get_extrinsics_to(b)
                result["extrinsics"].append({"from":str(a.stream_type())+str(a.stream_index()),"to":str(b.stream_type())+str(b.stream_index()),"rotation":list(e.rotation),"translation_m":list(e.translation)})
            except RuntimeError:
                pass
    return result

def main():
    p=argparse.ArgumentParser();p.add_argument("--output");p.add_argument("--serial",default="");args=p.parse_args()
    result=inventory(args.serial)
    text=json.dumps(result,ensure_ascii=False,indent=2)
    if args.output: Path(args.output).write_text(text)
    print(json.dumps({"device":result["device"],"sensors":[{"name":s["name"],"profiles":len(s["profiles"]),"options":len(s["options"])} for s in result["sensors"]]},indent=2))

if __name__=="__main__": main()
