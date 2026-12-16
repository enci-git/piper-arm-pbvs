"""Compare moving phases using stage 2 nearest timestamp / 120 ms rule."""
from pathlib import Path
import sys
from stats import read, a, np


def inspect(prefix):
    truth = read(prefix+'.truth.csv')
    stamps = a(truth,'sim').ravel()
    def moving(r):
        t = float(r['sim'])
        j = min(len(stamps)-1,np.searchsorted(stamps,t))
        if j and abs(t-stamps[j-1]) < abs(t-stamps[j]):
            j -= 1
        return abs(t-stamps[j]) <= .12 and truth[j]['phase']=='moving'
    controls = [r for r in read(prefix+'.servo.control.csv') if moving(r)]
    vision = [r for r in read(prefix+'.servo.csv') if moving(r)]
    t, image, commanded = a(controls,'sim image_sim commanded').T
    v = a(vision,'sim').ravel()
    age = (t-image)*1000
    gaps = np.diff(v)*1000
    groups = np.split(age, np.where(np.diff(age>150.0001))[0]+1)
    print(Path(prefix).name, len(t), int(sum(commanded)), int(sum(age>150.0001)),
          sum(g[0]>150.0001 for g in groups), *np.round(np.percentile(age,[50,95,100]),2),
          round((len(t)-1)/np.ptp(t),2), round((len(v)-1)/np.ptp(v),2),
          int(sum(gaps>150.0001)), round(max(gaps),2))


if __name__=='__main__':
    print('prefix ticks commands expired clusters age_ms_p50 p95 max ctrl_hz vision_records_hz gaps150 max_gap_ms')
    for name in sys.argv[1:]:
        inspect(name)
