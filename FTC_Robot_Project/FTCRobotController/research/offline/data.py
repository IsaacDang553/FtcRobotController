"""Deterministic read-only input. No SDK, device or network access."""
import csv
import hashlib
import io
import json
from pathlib import Path
import zipfile
import numpy as np

OUT = Path(__file__).resolve().parent / 'results'
SHA = '31552803c9225b5401cce58d153337552df34309b9c8f5a28197f25f468cf27e'


def load(path=None):
    path = Path(path) if path else Path.home()/'Documents/FTC-CoreHex-31552803.zip'
    if hashlib.sha256(path.read_bytes()).hexdigest() != SHA:
        raise ValueError('Wrong snapshot. Expected '+SHA)
    files = {}
    with zipfile.ZipFile(path) as z:
        manifest = json.loads(z.read('manifest.json'))
        if len(manifest) != 414 or z.testzip():
            raise ValueError('Inventory/CRC failure')
        for item in sorted(manifest, key=lambda m:m['name']):
            name = item['name']
            b = z.read(item['path'])
            if hashlib.sha256(b).hexdigest() != item['sha256'] or name in files:
                raise ValueError(name)
            if name.endswith('.csv'):
                files[name] = list(csv.DictReader(io.StringIO(b.decode('utf-8-sig'), newline='')))
    OUT.mkdir(exist_ok=True)
    return files


def table(name, columns, rows):
    with (OUT/(name+'.csv')).open('w',encoding='utf8',newline='') as f:
        writer = csv.writer(f,lineterminator='\n')
        writer.writerow(columns.split())
        writer.writerows(rows)


def col(rows,k):
    return np.array([float(r[k]) for r in rows])


def rms(err):
    return np.sqrt(np.mean(np.square(err)))
