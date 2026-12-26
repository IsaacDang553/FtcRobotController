"""Connection and read-only lifecycle monitor. No robot commands or app changes."""
import os
import re
import subprocess
import threading
import time
from pathlib import Path

WIFI='192.168.43.1:5555'
HUB=os.environ.get('FTC_HUB_SERIAL','').strip()
if not re.fullmatch(r'[A-Za-z0-9_-]{4,64}', HUB):
    raise RuntimeError('Set FTC_HUB_SERIAL privately before starting Lab Sync')
SDK=Path(os.environ['LOCALAPPDATA'])/'Android/Sdk/platform-tools/adb.exe'
ROOT=Path(__file__).resolve().parent


def devices():
    return {line.split()[0] for line in adb('devices','-l').splitlines()
            if re.match(r'^\S+\s+device\s',line)}


def adb(*args, timeout=12, guard=None):
    # Kill only our local client if the experiment starts during a scan.
    with subprocess.Popen([str(SDK),*args],stdout=subprocess.PIPE,stderr=subprocess.PIPE) as p:
        until=time.monotonic()+timeout
        try:
            while True:
                if guard:guard()
                try:
                    out,err=p.communicate(timeout=.25)
                    break
                except subprocess.TimeoutExpired:
                    if time.monotonic()>=until:raise
        except BaseException:
            p.kill()
            p.communicate()
            raise
    if p.returncode:raise RuntimeError(err.decode(errors='replace').strip() or 'ADB connection lost')
    return out.decode('utf8',errors='replace')


def connect():
    online=devices()
    for endpoint in (HUB,WIFI):
        if endpoint in online:
            try:
                if adb('-s',endpoint,'shell','getprop ro.serialno').strip()==HUB:return endpoint
            except (RuntimeError,subprocess.TimeoutExpired):
                if endpoint==WIFI:
                    adb("disconnect",WIFI)
                    online.discard(WIFI)
    if WIFI in online:raise RuntimeError('Unexpected wireless serial. Skipping this device.')
    print('No USB Hub. Connecting to paired Hub Wi-Fi...',flush=True)
    # The operator joins the correct network. Never change Windows profiles.
    adb('connect',WIFI)
    # Windows can briefly renegotiate after association or a second ADB client may reconnect.
    for attempt in range(5):
        time.sleep(1)
        try:
            if WIFI not in devices():adb('connect',WIFI)
            serial=adb('-s',WIFI,'shell','getprop ro.serialno').strip()
        except (RuntimeError,subprocess.TimeoutExpired):
            continue
        if serial!=HUB:raise RuntimeError('Unexpected Hub identity')
        return WIFI
    raise RuntimeError('Wireless transport not stable yet')


def signal(line,pid):
    parts=line.split(None,6)
    if len(parts)!=7 or parts[2]!=pid or parts[5]!='RobotCore:':return
    msg=parts[6].strip()
    if 'Attempting to switch to OpMode ' in msg:
        return 'idle' if msg.endswith('OpMode $Stop$Robot$') else 'active'
    if 'START - OPMODE' in msg:return 'active'
    # STOP of a previous mode can also be a transition to a new mode.
    if 'STOP - OPMODE' in msg:return 'ending'


class Monitor:
    def __init__(self,endpoint):
        self.endpoint=endpoint
        self.pid=self.process_id()
        self.state='unknown'
        self.changed=time.monotonic()
        self.manual=False
        self.epoch=0
        self.lock=threading.Lock()
        # Follow new lines before taking the snapshot so a transition cannot go unseen.
        self.reader=subprocess.Popen([str(SDK),'-s',endpoint,'logcat','-T','1','-v','threadtime','-s','RobotCore:I'],
                                     stdout=subprocess.PIPE,stderr=subprocess.DEVNULL)
        try:
            self.thread=threading.Thread(target=self.follow,daemon=True)
            self.thread.start()
            self.refresh()
        except BaseException:
            self.close()
            raise

    def process_id(self):
        pid=adb('-s',self.endpoint,'shell','pidof com.qualcomm.ftcrobotcontroller').strip()
        if not pid.isdigit():raise RuntimeError('No unique Robot Controller process')
        return pid

    def update(self,state):
        if state:
            self.manual=False
            self.state=state
            self.epoch+=1
            self.changed=time.monotonic()

    def follow(self):
        for raw in self.reader.stdout:
            line=raw.decode(errors='replace')
            state=signal(line,self.pid)
            if state:
                with self.lock:
                    if state!='ending' or self.state!='idle':self.update(state)

    def refresh(self):
        generation=self.epoch
        text=adb('-s',self.endpoint,'shell',
                 'logcat -d -v threadtime -s RobotCore:I | grep -i opmode | tail -40')
        last=None
        for line in text.splitlines():
            event=signal(line,self.pid)
            if event=='ending' and last=='idle':continue
            if event:last=event
        with self.lock:
            if generation==self.epoch and last!=self.state and last:
                self.update(last)

    def status(self):
        if self.reader.poll() is not None or not self.thread.is_alive():
            raise RuntimeError('ADB status stream ended')
        if self.state=='active':return 'active'
        if self.manual:return 'idle'
        if self.state in ('ending','idle') and time.monotonic()-self.changed<3:return 'settling'
        return self.state

    def close(self):
        if self.reader.poll() is None:self.reader.kill()
        self.reader.wait()
        if hasattr(self,'thread'):self.thread.join(timeout=2)
        self.reader.stdout.close()
