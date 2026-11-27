"""Wait for the physical USB 3 link before requesting full camera profiles."""
from pathlib import Path
import json
import sys
import time
import yaml
from .probe import inventory

def main():
    root=Path(__file__).resolve().parent.parent
    config=yaml.safe_load((root/"d457_camera/camera.yaml").read_text())
    serial=str(config["serial_no"]).lstrip("_")
    last=None
    while True:
        speeds=[]
        for device in Path("/sys/bus/usb/devices").iterdir():
            try:
                if (device/"idVendor").read_text().strip()=="8086" and (device/"idProduct").read_text().strip()=="0b5c":
                    speeds.append(float((device/"speed").read_text().strip()))
            except (OSError,ValueError):pass
        speed=max(speeds) if speeds else None
        if speed is not None and speed>=5000:
            result=inventory(serial)
            if result["device"].get("camera_info.usb_type_descriptor","").startswith("3"):
                break
        message="Waiting for D457 USB 3 (5000 Mb/s); current link: "+(str(speed)+" Mb/s" if speed else "disconnected")
        if message!=last:print(message,file=sys.stderr,flush=True);last=message
        time.sleep(2)
    path=root/"device_inventory.json";temp=path.with_suffix(".tmp")
    temp.write_text(json.dumps(result,ensure_ascii=False,indent=2));temp.replace(path)
    print("D457 USB 3 verified; starting ROS camera",file=sys.stderr,flush=True)

if __name__=="__main__":main()
