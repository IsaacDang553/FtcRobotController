"""Run offline checks from a clean Windows checkout. Never start ADB."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / 'FTC_Robot_Project/FTCRobotController'
SYNC = ROOT / 'tools/lab-sync'
ADV = APP / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced'


def run(*cmd):
    subprocess.run(cmd, cwd=APP, check=True)


def main():
    args = argparse.ArgumentParser()
    args.add_argument('--archive', type=Path)
    options = args.parse_args()
    if not __debug__:
        raise RuntimeError('Assertions required')
    java = Path(os.environ['JAVA_HOME']) / 'bin'
    os.environ['FTC_LAB_PARSER'] = str(SYNC)
    os.environ['FTC_HUB_SERIAL'] = 'test-hub'
    checks = ['ControllerCheck', 'ThreeBallCheck', 'HomeWatchCheck']
    classes = ['HomeShotInput', 'HomeShotSequence', 'HomeLabVoltageController', 'HomeWatch']
    with tempfile.TemporaryDirectory() as folder:
        run(java / 'javac', '-encoding', 'UTF-8', '-d', folder,
            *(ADV / (name + '.java') for name in classes),
            *('validation/' + name + '.java' for name in checks))
        for name in checks:
            run(java / 'java', '-cp', folder, name)
    for script in [SYNC / 'test_wireless.py', 'validation/home_reliability.py', 'validation/model_check.py']:
        run(sys.executable, '-B', script)
    sys.path.insert(0, str(APP / 'research/offline'))
    import numpy as np
    import data
    import spin
    # A known plant with two excitation levels and irregular intervals.
    truth = np.array([540., 1.9, 2.4])
    trials = []
    for volts in (5., 6.):
        t = np.r_[0., np.cumsum(np.tile([.05, .09], 40))]
        v = np.full_like(t, 13.)
        d = np.full_like(t, volts / 13.)
        y = truth[0] * (volts - truth[1]) * (1 - np.exp(-t / truth[2]))
        trials.append(('synthetic', [t, y, d, v, d, np.diff(t, prepend=0)]))
    np.testing.assert_allclose(spin.fit(trials)[0], truth, rtol=1e-6)
    print('Synthetic first-order recovery passed')
    if options.archive:
        with tempfile.TemporaryDirectory() as tmp:
            data.OUT = Path(tmp)
            files = data.load(options.archive)
            assert (len(files), sum(map(len, files.values()))) == (396, 25915)
            train, test = spin.select(files)
            assert not {x[0] for x in train}.intersection(x[0] for x in test)
            fit, _ = spin.fit(train)
            scores = [np.sqrt(np.mean(np.concatenate([spin.err(r, p) for r in test])**2))
                      for p in (spin.HIST, spin.RETRO, fit)]
            np.testing.assert_allclose(scores, [115.544, 104.906, 48.569], atol=.00051)
            print('Verified private snapshot and replay RMSE (RPM)', scores)


if __name__ == '__main__':
    main()
