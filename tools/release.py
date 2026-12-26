"""Export and build only the reviewed diagnostic baseline. No ADB."""
from pathlib import Path
import hashlib, os, sys, tempfile, shutil, zipfile
import subprocess as sp

root = Path(__file__).resolve().parents[1]
os.chdir(root)
app = 'FTC_Robot_Project/FTCRobotController'
tag = 'team-v10.3.9'
rev = 'ba31df9cd0f511bd018dbf0246e3e09e84fb26c9'


def git(*args):
    return sp.check_output(['git', *args]).decode().strip()


if git('rev-parse', tag+'^{commit}') != rev or git('rev-parse', rev+':'+app+'/TeamCode') != 'ff2eb82a1c3f7825ff14d9c143b17a715c680111':
    raise SystemExit('Missing or unexpected baseline')
bt = Path(os.environ['ANDROID_HOME'])/'build-tools/35.0.0'
with tempfile.TemporaryDirectory() as d:
    work = Path(d)
    src = work/app
    git('archive', '--format=zip', '-o', str(work/'src.zip'), rev)
    with zipfile.ZipFile(work/'src.zip') as z:
        z.extractall(work)
    cmd = ['cmd.exe','/d','/c','gradlew.bat',':TeamCode:assembleDebug']
    sp.run(cmd + (['--offline'] if '--offline' in sys.argv else []), cwd=src, check=True)
    apk = src/'TeamCode/build/outputs/apk/debug/TeamCode-debug.apk'
    cert = sp.check_output([bt/'apksigner.bat','verify','--print-certs',apk]).decode()
    pkg = sp.check_output([bt/'aapt.exe','dump','badging',apk]).decode('utf8','replace')
    if 'c419cd70392ca2cc76738984044a651950aff15b50cd00085016162a236c84b3' not in cert or "name='com.qualcomm.ftcrobotcontroller' versionCode='63' versionName='12.0'" not in pkg:
        raise RuntimeError('Unexpected certificate or package')
    with zipfile.ZipFile(apk) as z:
        if z.testzip() or not any(b'V10.3.9 - Three Ball Timing' in z.read(n) for n in z.namelist() if n.endswith('.dex')):
            raise RuntimeError('Invalid APK or missing diagnostic label')
    out = work/'assets'
    out.mkdir()
    shutil.copyfile(apk, out/'V10.3.9-debug.apk')
    shutil.copyfile(root/'docs/RELEASES.md', out/'Release-notes.md')
    archive = out/'TeamCode-V10.3.9.zip'
    git('archive','--format=zip','-o',str(archive),rev+':'+app,'TeamCode/src','TeamCode/lib','TeamCode/build.gradle','TeamCode/ROAD_RUNNER_UPSTREAM_LICENSE.txt','LICENSE')
    with zipfile.ZipFile(archive) as z:
        if z.testzip() or not any(n.endswith('/HomeShotLab.java') for n in z.namelist()):
            raise RuntimeError('Invalid source ZIP')
    sums = ''.join(hashlib.sha256(f.read_bytes()).hexdigest()+'  '+f.name+'\n' for f in sorted(out.iterdir()))
    (out/'SHA256SUMS').write_text(sums,encoding='ascii')
    dest = root/'dist'/tag/hashlib.sha256(apk.read_bytes()).hexdigest()[:12]
    shutil.copytree(out,dest)
    print(dest)
