"""Offline regression checks, no real ADB commands or experimental writes."""
import json
import tempfile
import time
from pathlib import Path
from unittest.mock import patch
import zipfile
import os
os.environ['FTC_HUB_SERIAL']='test-hub'
os.environ.setdefault('LOCALAPPDATA',str(Path.home()))
import sync
import wireless as w

def fake(line,pid='88'):
    return w.signal('12-12 12:00:00.000 88 99 I RobotCore: '+line,pid)
assert fake('Attempting to switch to OpMode $Stop$Robot$')=='idle'
assert fake('Attempting to switch to OpMode HomeShotLab')=='active'
assert fake('***** START - OPMODE trial')=='active'
assert fake('***** STOP - OPMODE trial')=='ending'
assert fake('Attempting to switch to OpMode $Stop$Robot$','77') is None
with patch.object(w,'devices',return_value={w.HUB,w.WIFI}),patch.object(w,'adb',return_value=w.HUB):
    assert w.connect()==w.HUB
with patch.object(w,'devices',return_value={w.WIFI}),patch.object(w,'adb',return_value='other'):
    try:w.connect()
    except RuntimeError:pass
    else:raise AssertionError('Accepted foreign device')

with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    for name in ('sync.py','wireless.py','Start FTC Lab.cmd','template.html','README.md'):
        (root/name).write_bytes((sync.ROOT/name).read_bytes())
    sync.ROOT=root
    sync.RAW=root/'raw'
    sync.ZIP=root/'test.zip'
    sync.HTML=root/'report.html'
    name='trial sample.csv'
    b=b't_s,rpm\n0,1234\n'
    def listing():return {name:(len(b),1700000000,sync.md5(b))}
    def fakepull(*args,**kwargs):
        (Path(args[-1])/name).write_bytes(b)
    def guard():pass
    with patch.object(sync,'adb',side_effect=fakepull) as mock,patch.object(sync,'inventory',side_effect=lambda *a:listing()),patch.object(time,'sleep'):
        assert sync.transfer(w.HUB,guard,listing())==[name]
        sync.publish()
        first=sync.HTML.read_bytes()
        assert not sync.transfer(w.WIFI,guard,listing())
        assert mock.call_count==1
        b=b.replace(b'1234',b'5678')
        assert sync.transfer(w.WIFI,guard,listing())==[name]
        sync.publish()
        assert sync.HTML.read_bytes()!=first
        with zipfile.ZipFile(sync.ZIP) as z:
            assert len(json.loads(z.read('manifest.json')))==2 and z.testzip() is None
        b=b.replace(b'5678',b'9012')
        with patch.object(sync,'inventory',return_value={}):
            try:sync.transfer(w.HUB,guard,listing())
            except sync.Deferred:pass
            else:raise AssertionError('Changing file accepted')
        assert len(list(sync.verified()))==2
print('PASS lifecycle, identity, dual transport, revision, changed file, dashboard and ZIP')
