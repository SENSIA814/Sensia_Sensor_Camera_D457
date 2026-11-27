"""Native PC transport. Authentication stays in OpenSSH; no stored passwords."""
from pathlib import Path
import os
import re
import select
import shlex
import subprocess
from .wire import Decoder

DEFAULT_HOST=os.environ.get("D457_HOST","s600.local")
DEFAULT_USER=os.environ.get("D457_USER","sunrise")

def ssh_args(host=DEFAULT_HOST,user=DEFAULT_USER):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.:-]{0,252}",host) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]{0,63}",user):
        raise ValueError("Invalid SSH host or username")
    args=["ssh","-T","-o","BatchMode=yes","-o","StrictHostKeyChecking=yes","-o","ConnectTimeout=6",
          "-o","ServerAliveInterval=3","-o","ServerAliveCountMax=2"]
    path=os.environ.get("D457_SSH_CONTROL")
    if path and Path(path).is_socket():
        check=subprocess.run(["ssh","-S",path,"-O","check",user+"@"+host],capture_output=True,timeout=2)
        if check.returncode==0: args += ["-S",path]
    return args+[user+"@"+host]

class Transport:
    def __init__(self,host=DEFAULT_HOST,user=DEFAULT_USER,preview_fps=10,cloud_points=18000):
        self.host,self.user=host,user
        self.preview_fps,self.cloud_points=preview_fps,cloud_points
        self.process=None;self.decoder=Decoder();self.bytes=0;self.error="";self.eof=False

    def connect(self):
        command='source "$HOME/d457_driver/d457_camera/env.sh"; exec python3 -u -m d457_camera.bridge '
        command+=shlex.join(["--preview-fps",str(self.preview_fps),"--cloud-points",str(self.cloud_points)])
        self.process=subprocess.Popen(ssh_args(self.host,self.user)+["bash -c "+shlex.quote(command)],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,bufsize=0)

    def poll(self,timeout=.05):
        p=self.process
        ready,_,_=select.select([p.stdout,p.stderr],[],[],timeout)
        result=[]
        for stream in ready:
            chunk=os.read(stream.fileno(),262144)
            if stream is p.stderr:
                self.error=(self.error+chunk.decode(errors="replace"))[-10000:]
            elif not chunk:
                self.eof=True;self.decoder.finish()
            else:
                self.bytes+=len(chunk);result.extend(self.decoder.feed(chunk))
        return result

    def send(self,command):
        import json
        self.process.stdin.write((json.dumps(command)+"\n").encode())

    def close(self):
        p=self.process
        if not p: return
        if not p.stdin.closed: p.stdin.close()
        try: p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.terminate()
            try: p.wait(timeout=2)
            except subprocess.TimeoutExpired: p.kill();p.wait()
        for f in (p.stdout,p.stderr): f.close()
