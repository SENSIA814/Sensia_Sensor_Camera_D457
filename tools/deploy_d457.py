"""Copy the camera package to S600 without replacing saved startup settings."""
import argparse
import io
from pathlib import Path
import subprocess
import tarfile
from d457_camera.transport import ssh_args, DEFAULT_HOST, DEFAULT_USER

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--host',default=DEFAULT_HOST)
    parser.add_argument('--user',default=DEFAULT_USER)
    parser.add_argument('--replace-config',action='store_true')
    args=parser.parse_args();ssh=ssh_args(args.host,args.user)
    remote='"$HOME/d457_driver"'
    check=subprocess.run(ssh+['test -f '+remote+'/d457_camera/camera.yaml'],capture_output=True,timeout=15)
    if check.returncode not in (0,1):raise RuntimeError(check.stderr.decode(errors='replace'))
    preserve=check.returncode==0 and not args.replace_config
    root=Path(__file__).resolve().parent.parent;archive=io.BytesIO()
    with tarfile.open(fileobj=archive,mode='w:gz') as tar:
        for directory in ('d457_camera','tools'):
            for path in (root/directory).rglob('*'):
                if not path.is_file() or '__pycache__' in path.parts or path.suffix=='.pyc':continue
                if path.name=='camera.yaml' and preserve:continue
                tar.add(path,arcname=str(path.relative_to(root)))
    subprocess.run(ssh+['mkdir -p '+remote+' && tar -xzf - -C '+remote],input=archive.getvalue(),check=True,timeout=30)
    print('Deployed to S600: ~/d457_driver')
    if preserve:print('Preserved existing camera.yaml')

if __name__=='__main__':main()
