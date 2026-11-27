"""Install a system service for the invoking S600 user, then start capture."""
import argparse
import os
from pathlib import Path
import pwd
import re
import subprocess
import tempfile

def service_text(root,username,home):
    for value in (str(root),str(home)):
        if not re.fullmatch(r'/[A-Za-z0-9_./-]+',value):
            raise ValueError('Service paths must be absolute and contain no spaces or shell syntax')
    if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_-]*',username):raise ValueError('Invalid user')
    return f'''[Unit]
Description=D457 RGB depth infrared IMU ROS 2 camera
After=network.target systemd-modules-load.service

[Service]
Type=simple
User={username}
WorkingDirectory={root}
Environment=HOME={home}
Environment=ROS_DOMAIN_ID=99
ExecStart=/bin/bash {root}/d457_camera/run_camera.sh
Restart=on-failure
RestartSec=5
KillSignal=SIGINT
TimeoutStopSec=20

[Install]
WantedBy=multi-user.target
'''

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--dry-run',action='store_true');args=parser.parse_args()
    account=pwd.getpwuid(os.getuid())
    if account.pw_uid==0:raise SystemExit('Run as the camera user, without sudo; required actions use sudo individually.')
    root=Path(__file__).resolve().parent.parent
    text=service_text(root,account.pw_name,account.pw_dir)
    if args.dry_run:print(text);return
    if not Path('/opt/ros/jazzy/setup.bash').exists():raise SystemExit('ROS 2 Jazzy is required')
    if not list((root/'sdk/python').glob('pyrealsense2*.so')):raise SystemExit('Build the Python SDK first')
    for module in ('hid-sensor-accel-3d','hid-sensor-gyro-3d','hid-sensor-custom'):
        subprocess.run(['sudo','modprobe',module],check=True)
    subprocess.run(['sudo','install','-m','644',str(root/'d457_camera/d457-sensors.conf'),'/etc/modules-load.d/d457-sensors.conf'],check=True)
    with tempfile.NamedTemporaryFile(mode='w',suffix='.service') as f:
        f.write(text);f.flush()
        subprocess.run(['sudo','install','-m','644',f.name,'/etc/systemd/system/d457-camera.service'],check=True)
    subprocess.run(['sudo','systemctl','daemon-reload'],check=True)
    subprocess.run(['sudo','systemctl','enable','--now','d457-camera.service'],check=True)

if __name__=='__main__':main()
