"""Open native windows, even when the desktop session and Docker CLI are separate.

Forward only the active X11 display cookie over a one-shot same-UID Unix socket.
No X server access lists are changed. The cloud desktop needs no Docker access.
"""
import os
from pathlib import Path
import re
import socket
import struct
import subprocess
import sys


ADDRESS = Path(__file__).resolve().parents[1] / 'build/gazebo/display.sock'


def check_peer(connection):
    _, uid, _ = struct.unpack('3i',connection.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
    if uid != os.getuid():
        raise RuntimeError('desktop peer must be the same user')


def local_display():
    display = os.environ['DISPLAY']
    subprocess.run(['xdpyinfo','-display',display],stdout=subprocess.DEVNULL,check=True)
    data = subprocess.check_output(['xauth','nlist',display],text=True)
    # Change only the address family. The disposable container hostname differs.
    cookie = b''.join(bytes.fromhex('ffff'+line[4:]) for line in data.splitlines())
    if not cookie:
        raise RuntimeError('the desktop did not provide a local X11 cookie')
    return display,cookie


def desktop():
    with socket.socket(socket.AF_UNIX) as client:
        client.connect(str(ADDRESS))
        check_peer(client)
        display,cookie = local_display()
        client.sendall(display.encode()+b'\n'+cookie)


def wait_for_display():
    with socket.socket(socket.AF_UNIX) as server:
        os.umask(0o077)
        server.bind(str(ADDRESS))
        try:
            server.listen(1)
            server.settimeout(120)
            print('In a terminal on the shared desktop run:',flush=True)
            print(str(Path(__file__).resolve().parent/'drive.sh')+' display',flush=True)
            conn,_ = server.accept()
            with conn, conn.makefile('rb') as f:
                check_peer(conn)
                conn.settimeout(10)
                display = f.readline(30).strip().decode()
                cookie = f.read(4096)
                return display,cookie
        finally:
            ADDRESS.unlink(missing_ok=True)


def views(name, selection):
    kinds = ['gazebo','rviz'] if selection=='views' else [selection]
    processes = subprocess.check_output(['docker','exec',name,'ps','-e','-o','args='],text=True)
    patterns = {'gazebo':r'(^|/)ign gazebo -g(?: |$)','rviz':r'(^|/)rviz2 -d /(app/ros2|ws)/cedar.rviz'}
    missing = []
    for kind in kinds:
        if any(re.search(patterns[kind],line) for line in processes.splitlines()):
            print(kind+' window is already running')
        else:
            missing.append(kind)
    if not missing:
        return
    display,cookie = local_display() if os.getenv('DISPLAY') else wait_for_display()
    if not re.fullmatch(r':\d+(?:\.\d+)?',display) or not cookie:
        raise RuntimeError('expected authenticated local X display')
    for kind in missing:
        subprocess.run(['docker','exec','-i','-e','DISPLAY='+display,
                        '-e','QT_QPA_PLATFORM=xcb','-e','QT_X11_NO_MITSHM=1',
                        '-e','LP_NUM_THREADS=1',name,'bash','/scripts/window.sh',kind],
                       input=cookie,check=True)


if __name__ == '__main__':
    if sys.argv[1]=='display':
        desktop()
    else:
        views(sys.argv[1],sys.argv[2])
