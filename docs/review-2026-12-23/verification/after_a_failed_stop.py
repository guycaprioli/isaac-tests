import sys
ROOT=__import__('os').path.abspath(__file__).rsplit('/docs/',1)[0]; sys.path[:0]=[ROOT,ROOT+'/tests',ROOT+'/docs/review-2026-12-23/verification']
import io,contextlib,math
with contextlib.redirect_stdout(io.StringIO()): from probe_loop import *
from cell import guarded as GD
print("== 5b lost force feedback; the stop really happens but one position read fails, so it is 'not verified'")
a=mk(); a.ft_fn=lambda x:[0]*6 if x._position[2]>16 else [float('nan')]*6
s4=a.set_state; gp=a.get_position; f={'n':0}
def ss(state=0):
    c=s4(state)
    if state==0 and f['n']==0 and a._position[2]<20: f['n']=1
    return c
def pos(*x,**k):
    if f['n']==1: f['n']=2; return (3,[])
    return gp(*x,**k)
a.set_state=ss; a.get_position=pos; a.calls.clear(); L=[]
try: r=pick_and_place(a,ph(),PAD,0.,SortSettings(guarded_pick=True),log=L.append); print(" ",r.ok,r.note[:230])
except Exception as e: print(" ",type(e).__name__,str(e)[:260])
print("  moves z",[k['z'] for n,k in a.calls if n=='set_position'],[l[-40:] for l in L if 'stop verified' in l])
print("== M2 the person pauses / stops at the moment of contact")
for st in (3,4):
    a=mk(); a.set_position(400,0,30,*tool_down_rpy(0),wait=True); a.calls.clear(); fired={'v':False}
    def ft(x):
        if x._position[2]<=9 and not fired['v']: fired['v']=True; s4b(st)
        return [0,0,5.0 if x._position[2]<=9 else 0.0,0,0,0]
    s4b=a.set_state; a.ft_fn=ft
    g=GD.guarded_descent(a,400,0,2,0,speed=10,press_mm=2,press_max_n=10,confirm=1); print(f"  state {st} ({'pause' if st==3 else 'stop'}) with contact -> {g.outcome}; states sent after it {[k['state'] for n,k in a.calls if n=='set_state'][1:]}; pressed on {g.press_mm:.2f} mm; end z {g.z_stop_mm:.2f}")
