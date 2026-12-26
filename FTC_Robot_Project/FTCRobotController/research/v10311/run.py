"""Rebuild the offline V10.3.11 research package."""
from base import *
import study,route,confirm,report,estimate
def checks():
    for h in (.032,.065,.10):
        F=estimate.Filter.matrix(h)
        assert np.allclose(F,estimate.Filter.matrix(h/2)@estimate.Filter.matrix(h/2))
        assert np.linalg.matrix_rank(np.vstack([np.eye(3)[0],F[0],(F@F)[0]]))==3
    for c in np.random.default_rng(11).normal(size=(100,3)):
        assert np.allclose(twin.unmix(twin.mix(*c)),c)
    r=report.read('replay')
    assert len(r)==14 and max(report.vec(r,'radius_max'))<1
    assert len(report.read('trials'))==1140
    assert len(report.read('paired'))==576
    assert len(report.read('route_trials'))==256
    assert len(report.read('coupled'))==12
    assert np.isclose(float(report.read('confirm')[0]['rpm']),17.422,atol=.001)
    assert np.isclose(float(report.read('confirm')[3]['rpm']),16.556,atol=.001)
    assert len(report.read('scores'))==114
    for name in ('motion','estimation'):
        assert (data.OUT/(name+'.png')).read_bytes().startswith(bytes.fromhex('89504e47'))
    assert 'DATA_HERE' not in (ROOT/'Dashboard.html').read_text(encoding='utf8')
    print('V10.3.11 research checks passed')

if __name__=='__main__':
    files=data.load(*sys.argv[1:])
    study.run(files)
    confirm.run(files)
    route.run(files)
    report.render()
    checks()
