"""Check maintained navigation, native skill metadata and baseline identity."""
from pathlib import Path
import re
import yaml

root = Path(__file__).resolve().parents[1]
app = root/'FTC_Robot_Project/FTCRobotController'
skills = sorted(root.glob('.agents/skills/ftc-*/SKILL.md'))
if len(skills)!=12:
    raise SystemExit('Expected 12 FTC skills')
for file in skills:
    meta = yaml.safe_load(file.read_text(encoding='utf8').split('---',2)[1])
    if meta['name']!=file.parent.name or not meta['description']:
        raise SystemExit(str(file))
for file in [*skills,*root.glob('*.md'),*root.glob('docs/*.md'),*app.glob('research/**/*.md')]:
    for target in re.findall(r'\]\(([^)]+)\)',file.read_text(encoding='utf8')):
        if '://' not in target and not (file.parent/target.split('#')[0]).exists():
            raise SystemExit(f'Broken: {file.name} -> {target}')
source = next((app/'TeamCode/src/main/java').rglob('HomeShotLab.java'))
if 'V10.3.9 - Three Ball Timing' not in source.read_text(encoding='utf8'):
    raise SystemExit('Review baseline documentation')
yaml.safe_load((root/'.github/workflows/check.yml').read_text(encoding='utf8'))
print('Navigation, skill metadata, baseline label and workflow YAML passed')
