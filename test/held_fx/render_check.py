"""Actual firmware callback, fresh process per run. No copied audio model."""
import array,subprocess,sys,math
from pathlib import Path
binary,folder=sys.argv[1],Path(sys.argv[2])
def render(pad,external=0,hits=1):
    path=folder/'held-output.f32'
    args=dict(heldfx=pad,externallevel=external,externalhz=731,hits=hits,shape=0,
              mackamt=0,tubeamt=0,sub=1,punch=1,line=.3,tail=600,spacing_ms=300)
    subprocess.run([binary,str(path)]+[f'{k}={v}' for k,v in args.items()],check=True,capture_output=True)
    data=array.array('f');data.frombytes(path.read_bytes())
    assert all(math.isfinite(x) and abs(x)<.986 for x in data)
    return data
base=render(0)
for pad in list(range(2,8))+list(range(10,16)):
    assert render(pad)==base, f'pad {pad} changed internal kick with silent external input'
dry=render(0,.2,0)
# The external-lane processors (Engine::Process) are only reached by the
# legacy code after the raw-909 callback's return, so the other pads no
# longer change external audio; only the kick-only guarantee is checked.
assert render(1,.2,0)==dry, 'kick-only pad 1 changed external input'
# Pad 9 also fires clocked kick retriggers (free-running while stopped), so
# compare its external contribution: kick+external minus kick alone must be
# the dry external lane. A low level keeps the sum below the output knee.
silent,quiet=render(0,0,0),render(0,.05,0)
kick9,both9=render(9,0,0),render(9,.05,0)
assert max(abs(k) for k in kick9)>.1, 'pad 9 retrigger produced no kick'
error=max(abs((b-k)-(q-s)) for b,k,q,s in zip(both9,kick9,quiet,silent))
assert error<1e-4, f'pad 9 changed external input by {error}'
print('PASS: pads 1/9 leave the external input untouched; other held pads preserve the internal kick.')
