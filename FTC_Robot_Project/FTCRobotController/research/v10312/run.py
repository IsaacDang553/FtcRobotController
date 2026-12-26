"""Offline-only V10.3.12 entrypoint. Use the original pinned environment."""
from common import *
import robust,planning,routine,visuals
from shadow import PACK,Sample,Shadow

def checks():
    for quant in (False,True):
        o=Shadow(quant)
        assert PACK.size==40 and o.observe(Sample(0,0,0)) is None
        assert o.observe(Sample(0,1,2)) is None
        assert o.observe(Sample(.01,float('nan'),2)) is None
        for i in range(1,150):
            packet=o.observe(Sample(.065*i,2250,6.05))
            assert len(packet)==40 and np.linalg.eigvalsh(o.f.C).min()>-1e-8
    for h in (.032,.065,.14):
        F=estimate.Filter.matrix(h)
        assert np.allclose(F,estimate.Filter.matrix(h/2)@estimate.Filter.matrix(h/2))
        O=np.array([np.linalg.matrix_power(F,k)[0] for k in range(3)])
        assert np.isclose(np.linalg.det(O),F[0,1]*F[0,2]*(F[2,2]-1))
    for name,n in [('runs',600),('arcs',864),('policies',9),('mechanisms',16),('archive',4),('plans',24)]:
        assert len(visuals.read(name))==n,name
    assert len({r['seed'] for r in visuals.read('arcs')})==36
    assert int(visuals.read('design')[-1]['rank'])==5
    assert all(0<=float(r['parked'])<=1 for r in visuals.read('policies'))
    assert (data.OUT/'overview.png').read_bytes().startswith(bytes.fromhex('89504e47'))
    assert 'DATA_HERE' not in (ROOT/'Dashboard.html').read_text(encoding='utf8')
    print('V10.3.12 checks passed')

if __name__=='__main__':
    files=data.load(*sys.argv[1:])
    robust.run(files)
    planning.run(files)
    routine.run(files)
    visuals.render()
    checks()
