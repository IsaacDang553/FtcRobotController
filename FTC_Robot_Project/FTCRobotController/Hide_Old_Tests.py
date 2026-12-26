"""Run from project root: python Hide_Old_Tests.py . --apply
Preview by omitting --apply. Undo only this script's annotations with --undo --apply.
"""
import argparse, re, shutil
from pathlib import Path
from datetime import datetime
MARK='@com.qualcomm.robotcore.eventloop.opmode.Disabled // V93_MENU_CLEANUP'
# Explicit file names, no wildcards: never disable competition, Blocks, exporter or pose lab.
NAMES=set('FlywheelIdentificationLab ModelFlywheelLab CompetitionSpeedLab CompetitionSpeedAutoLab CompetitionHeadroomLab CompetitionTargetLab FlywheelRecoveryLab EncoderObservationLab AdaptiveFeedforwardLab FlywheelStabilityLab FlywheelRpmTest LauncherMotorEncoderTest ForwardCheckV3 OdometryDistanceAuto OdometryDriveTest DrivetrainCharacterization OdometryWheelTest RobotImuCheck RobotMotorCheck DriveCommissioningTest'.split())
def main():
    ap=argparse.ArgumentParser(description=__doc__); ap.add_argument('project',type=Path); ap.add_argument('--apply',action='store_true'); ap.add_argument('--undo',action='store_true'); a=ap.parse_args()
    root=a.project.resolve(); src=root/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode'
    if not src.is_dir(): ap.error('Choose the project folder containing TeamCode')
    backup=root/('V93_menu_backup_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    count=0
    for p in sorted(src.rglob('*.java')):
        if p.stem not in NAMES and p.stem != 'ConcurrentLoadLab': continue
        raw=p.read_bytes(); s=raw.decode('utf-8'); nl='\r\n' if '\r\n' in s else '\n'
        if p.stem == 'ConcurrentLoadLab':
            updated=s.replace(MARK+nl,'')
        elif a.undo:
            updated=s.replace(MARK+nl,'')
        else:
            if re.search(r'(?m)^\s*@(?:com\.qualcomm\.robotcore\.eventloop\.opmode\.)?Disabled\b',s): continue
            matches=list(re.finditer(r'(?m)^([ \t]*)@(?:com\.qualcomm\.robotcore\.eventloop\.opmode\.)?(?:TeleOp|Autonomous)\b',s))
            if len(matches)!=1 or not re.search(r'\bclass\s+'+re.escape(p.stem)+r'\b',s):
                print('SKIP unexpected structure:',p.relative_to(root)); continue
            m=matches[0]; updated=s[:m.start()]+m.group(1)+MARK+nl+s[m.start():]
        if updated==s: continue
        count+=1; print(('RESTORE ' if a.undo or p.stem == 'ConcurrentLoadLab' else 'HIDE ')+str(p.relative_to(root)))
        if a.apply:
            dest=backup/p.relative_to(root); dest.parent.mkdir(parents=True,exist_ok=True); shutil.copy2(p,dest); p.write_bytes(updated.encode('utf-8'))
    print(f'{count} file(s) '+('changed. Backups: '+str(backup) if a.apply and count else 'selected; preview only.' if not a.apply else 'changed.'))
if __name__=='__main__': main()
