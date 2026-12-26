"""Read-only audit of the frozen FTC Lab recovery. Python 3.10+, no dependencies."""
import collections
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import re
import statistics
import sys
import zipfile

FROZEN = "0a5bba77b745829261947b748ad38dcff3b5959523d7e1d970095c3462a1e373"
ORIGINAL = (420.71446446, 1.06319777, 2.67401069)
REPORTED = (411.011, .973, 2.582)


def read_archive(path):
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    print(path.name, digest, "frozen" if digest == FROZEN else "different snapshot")
    files = {}
    with zipfile.ZipFile(path) as z:
        manifest = json.loads(z.read("manifest.json"))
        if z.testzip() or len(manifest) != len([n for n in z.namelist() if n.startswith("raw/")]):
            raise ValueError("Archive CRC or inventory mismatch")
        seen = set()
        for item in manifest:
            name = item["name"]
            data = z.read(item["path"])
            if hashlib.sha256(data).hexdigest() != item["sha256"] or name in seen:
                raise ValueError("Checksum mismatch or ambiguous revision: "+name)
            seen.add(name)
            if name.lower().endswith(".csv"):
                files[name] = list(csv.DictReader(io.StringIO(data.decode("utf-8-sig"), newline="")))
        print(len(seen), "verified entries,", len(files), "CSVs,", sum(map(len,files.values())), "records")
    return files


# Same input alignment and initial condition as analysis/fit_model.py pred().
def score(rows,pars):
    k,v0,tau=pars
    y=float(rows[0]['rpm'])
    sq=0
    for prev,r in zip(rows,rows[1:]):
        dt=float(r['t_s'])-float(prev['t_s'])
        eq=k*max(0,float(r['duty_applied'])*float(r['volts'])-v0)
        y=eq+(y-eq)*math.exp(-dt/tau)
        sq+=(y-float(r['rpm']))**2
    return math.sqrt(sq/len(rows))

def compare(files):
    ids = [rows for n,rows in files.items() if n.startswith("FlywheelID-")]
    print("ID status",collections.Counter(r[-1]["status"] for r in ids))
    for completed in (False,True):
        runs = [[x for x in r if float(x["duty_applied"])>0] for r in ids
                if not completed or r[-1]["status"]=="Duration reached"]
        for model in (ORIGINAL,REPORTED):
            errors = [score(r,model) for r in runs]
            pooled = math.sqrt(sum(e*e*len(r) for e,r in zip(errors,runs))/sum(map(len,runs)))
            print(len(runs), model, "mean / pooled RMSE",round(statistics.mean(errors),3),round(pooled,3))


def shooting(files):
    for code in ("1035","1036","1037"):
        prefix = "FlywheelLab-Cal"+code+"-"
        sessions = sorted(n for n in files if re.fullmatch(prefix+r"\d+\.csv",n))
        peaks = []
        for n in sessions:
            rows = files[n]
            peaks.append(max(float(r["rpm"]) for r in rows))
            print(n, rows[-1]["t_s"], peaks[-1], rows[-1]["status"])
        print(code,len(sessions),"sessions,",sum(v>=2350 for v in peaks),"at or above 2350 RPM")
        observations = [r for n in files if n.startswith(prefix+"Observation-") for r in files[n]
                        if r["sample_file"] in sessions]
        print("linked",len(observations),"confirmed",collections.Counter(r["operator_confirmed"] for r in observations))
        for r in observations:
            if r["operator_confirmed"]=="true":
                print(r["sample_file"],"exits",r["observed_exits"],"last command ms",r["last_command_ms"])
        if code=="1037":
            durations = []
            for n in sessions:
                starts = {}
                for e in files[n[:-4]+"-events.csv"]:
                    pulse = e["pulse"]
                    if e["event"]=="ON":
                        starts[pulse]=float(e["call_return_s"])
                    elif e["event"] in ("OFF","OFF_CLEANUP"):
                        ms = 1000*(float(e["call_return_s"])-starts.pop(pulse))
                        durations.append((round(ms,3),e["status"]))
                if starts:
                    raise ValueError("Unpaired ON in "+n)
            print("Return-to-return ms",durations)
            print("Command endings",collections.Counter(reason for _,reason in durations))


if __name__=="__main__":
    default = Path.home()/"Documents/FTC-Backup-V1037/Initial-Analysis.zip"
    archive = read_archive(Path(sys.argv[1]) if len(sys.argv)>1 else default)
    shooting(archive)
    compare(archive)
