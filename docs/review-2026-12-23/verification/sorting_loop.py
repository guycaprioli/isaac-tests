import sys
ROOT=__import__('os').path.abspath(__file__).rsplit('/docs/',1)[0]; sys.path[:0]=[ROOT,ROOT+'/tests',ROOT+'/docs/review-2026-12-23/verification']
import io,contextlib,math
with contextlib.redirect_stdout(io.StringIO()): from probe_loop import *
from cell import guarded as GD, motion_outcome as MO, pile_top as PT
import cell.arm as A
def tr(a):
    out=[]; f=a.set_vacuum_gripper; b=a.set_position
    def g(on,**k):
        if not on: out.append(f"OFF at z {a.get_position()[1][2]:.1f}")
        return f(on,**k)
    a.set_vacuum_gripper=g; return out
def run(fn):
    try: r=fn(); return f"ok {r.ok} note {r.note[:90]!r}"
    except Exception as e: return f"{type(e).__name__}: {str(e)[:200]}"
print("== 5 sorting: lost force feedback + failed stop, then the arm answers")
a=mk(); a.ft_fn=lambda x:[0]*6 if x._position[2]>16 else [float('nan')]*6
s4=a.set_state; armed={'v':True}
a.set_state=lambda state=0:(1 if state==4 else s4(state)); a.calls.clear(); L=[]
s=SortSettings(guarded_pick=True)
print(run(lambda:pick_and_place(a,ph(),PAD,0.,s,log=L.append))); print("  moves z",[k['z'] for n,k in a.calls if n=='set_position'][-3:],[l[:150] for l in L if 'stop verified' in l])
print("== 8 stale pile detection as the held phone")
for name,lv in (("stale",lambda p:ph()),("none",None)):
    a=mk(); o=tr(a); print(" ",name,run(lambda:pick_and_place(a,ph(),PAD,0.,SortSettings(),live=lv)),o)
class PP(Perception):
    def __init__(s): s.n=0
    def find_phones(s): return [ph()] 
    def classify(s,d): return d.model
a=mk(); o=tr(a); r=sort_pile(a,PP(),Z,SortSettings(max_picks=1,cleanup=False),log=lambda m:None); print("  sort_pile, no live given, detection stays:",[(x.ok,x.note[:60]) for x in r],o)
print("== 9 a 500 N reading in the guarded set-down")
a=mk(); hit={'pad':False}
def ft(x):
    p=x._position; near=math.hypot(p[0]-PAD[0]*1000,p[1]-PAD[1]*1000)<5
    return [0,0,500.0 if near and p[2]<36 else 0.0,0,0,0]
a.ft_fn=ft; o=tr(a); L=[]; print(" ",run(lambda:pick_and_place(a,ph(),PAD,0.,SortSettings(guarded_setdown=True),log=L.append,stack_tops={})),o); print("  ",[l[:170] for l in L if 'mplausible' in l or 'target tcp' in l])
print("== 10 lift times out at pick height, still holding")
a=mk(); mp=a.set_position; st={'grip':False,'done':False}
gsv=a.set_vacuum_gripper
def sv(on,**k):
    if on: st['grip']=True
    return gsv(on,**k)
def sp(**k):
    if st['grip'] and not st['done'] and k.get('z',0)>100: st['done']=True; a.calls.append(('LIFT',k)); return 100
    a.calls.append(('MOVE_FROM',{'from':round(a._position[2],1),'to':(round(k['x']),round(k['y']),round(k['z'],1))})); return mp(**k)
a.set_vacuum_gripper=sv; a.set_position=sp; print(" ",run(lambda:pick_and_place(a,ph(),PAD,0.,SortSettings()))); i=[n for n,_ in a.calls].index('LIFT'); print("  after the lift:",[k for n,k in a.calls[i:] if n=='MOVE_FROM'][:3])
print("== 11 set-down returns 0 without moving")
a=mk(); o=tr(a); mp2=a.set_position
def sp2(**k):
    p=a._position
    if math.hypot(p[0]-PAD[0]*1000,p[1]-PAD[1]*1000)<5 and k['z']<100: return 0
    return mp2(**k)
a.set_position=sp2; print(" ",run(lambda:pick_and_place(a,ph(),PAD,0.,SortSettings())),o)
print("== 12 station rule when the preview fails")
def st_case(bad):
    a=mk(); jm=[]; a.ik_fn=lambda x,y,z,r,p,yw:(0,[math.degrees(math.atan2(y,x)),0,-90,0,90,0]); a.fk_fn=None
    a._angles=[-179.0 if False else 170.0,0,-90,0,90,0]
    return a
from cell.sorting import SortSettings as SS
src=open(ROOT+'/cell/sorting.py').read(); print("  code: preview failure returns None ->", 'if ck != 0 or q is None or cj != 0' in src, "; caller treats None as 'no station problem' and runs the plain swing")
print("== 13 pile height source returns None")
for v in (None,PT.PileTop(None,False,reason='x')):
    a=mk(); r=sort_pile(a,P(lambda:[ph()]),Z,SortSettings(max_picks=1,cleanup=False,pile_top_fn=lambda v=v:v),log=lambda m:None); print("  returns",'None' if v is None else 'invalid',"-> picks",len(r),"stop",r.stop_code)
import glob,re,subprocess
print(subprocess.run("grep -rn 'def .*pile_top\\|return None' cell/pile_top.py | head; grep -rn 'pile_top_fn *=' --include=*.py . | grep -v tests | cut -c1-150",shell=True,capture_output=True,text=True,cwd=ROOT).stdout)
print("== M4 mixed thickness"); a=mk(); o=[]
L=[]; print(" ",run(lambda:pick_and_place(a,ph(),PAD,7*.008,SortSettings(),log=L.append,stacks={'bravo':7},zones=Z)),[l[:120] for l in L if 'set-down at' in l])
print("== code 101",MO.classify(101)); 
print("== M5 uncertain pads and capacity"); print(subprocess.run("grep -n 'pads_uncertain\\|uncertain' cell/capacity.py | head -5",shell=True,capture_output=True,text=True,cwd=ROOT).stdout or "  capacity.py never looks at uncertain pads")
print("== live callback in the runners"); print(subprocess.run("grep -n 'live' cell/loop_detector.py | cut -c1-140 | head -12",shell=True,capture_output=True,text=True,cwd=ROOT).stdout)
