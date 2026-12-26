"""Compare logged estimators; no independent tachometer ground truth. Usage: python compare.py LabExport.zip"""
import sys, zipfile, csv, io, math, statistics as st
with zipfile.ZipFile(sys.argv[1]) as z:
    for name in z.namelist():
        if not name.split('/')[-1].startswith('FlywheelLab-Encoder89-') or not name.endswith('.csv'): continue
        rows=list(csv.DictReader(io.StringIO(z.read(name).decode())))
        if not rows: continue
        steady=[r for r in rows if r['event']=='drive' and 11<=float(r['t_s'])<12]
        print(name, rows[-1]['status'], 'steady samples:',len(steady))
        for key in ('rpm','filtered_rpm','slope_rpm'):
            a=[float(r[key]) for r in steady if math.isfinite(float(r[key]))]
            if len(a)>1: print(key,'mean',round(st.mean(a),2),'sample SD',round(st.stdev(a),2))
        for key in ('rpm','filtered_rpm','slope_rpm'):
            crossing=next((float(r['t_s']) for r in rows if r['event']=='drive' and math.isfinite(float(r[key])) and float(r[key])>=2190),None)
            print(key,'first crossing of 2190 (not readiness):',crossing)
