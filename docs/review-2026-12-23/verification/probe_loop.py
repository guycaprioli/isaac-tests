import sys, math
ROOT=__import__('os').path.abspath(__file__).rsplit('/docs/',1)[0]; sys.path.insert(0,ROOT)
from dataclasses import replace
from cell import geometry as G, sorting as SO
from cell.arm import *
from cell.arm_fake import FakeArm
from cell.arm_real import RealArm
from cell.perception import Detection, Perception
from cell.sorting import SortSettings, pick_and_place, sort_pile
def mk():
    a=FakeArm(); a.motion_enable(True); a.set_mode(0); a.set_state(0); a.object_under_cup=True; a.auto_recover_allowed=False; a.ft_reading=[0.]*6; return a
ph=lambda **k: replace(Detection("phone0","bravo",.5,0.,.008,.004,0.,True),**k)
PAD=G.drop_zones()["bravo"]
print("P0 RealArm has gripped_object:",hasattr(RealArm,'gripped_object'),"moves:",hasattr(RealArm,'moves') , "FakeArm gripped_object:",hasattr(FakeArm,'gripped_object'))
# P1: UFACTORY's rule: pump outputs off -> -1, whatever is on the cup. The phone stays stuck.
a=mk(); real=a.get_vacuum_gripper
a.get_vacuum_gripper=lambda *x,**k:(0,1) if a._vacuum_on else (0,-1)
r=pick_and_place(a,ph(),PAD,0.,SortSettings()); print("P1 stuck phone, SDK rule: ok",r.ok,"note",repr(r.note))
# P1b phone lost during the final descent (pump on, nothing held), only the set-down sees it
a=mk(); lost={'v':False}; sp=a.set_position
def spos(**k):
    c=sp(**k)
    x,y,z=a.get_position()[1][:3]
    if math.hypot(x-PAD[0]*1000,y-PAD[1]*1000)<5 and z<100: lost['v']=True
    return c
a.set_position=spos
a.get_vacuum_gripper=lambda *x,**k:(0,(0 if lost['v'] else 1) if a._vacuum_on else -1)
r=pick_and_place(a,ph(),PAD,0.,SortSettings()); print("P1b lost in the final descent: ok",r.ok,"lost",lost['v'],"dropped",r.dropped)
# P2 guards on, no contact, no seal: what moves go below the camera height, and how
a=mk(); a.object_under_cup=False; s=SortSettings(guarded_pick=True,guarded_setdown=True)
r=pick_and_place(a,ph(),PAD,0.,s)
print("P2 guarded, camera height 8 mm, nothing touched:",r.note[:60]); print("   descents:",[(round(k['z'],1),'guarded' if not k.get('wait') else 'plain') for n,k in a.calls if n=='set_position' and k['z']<40])
print("   vacuum calls",[(k.get('on'),k.get('hardware_version')) for n,k in a.calls if n=='set_vacuum_gripper'])
class P(Perception):
    def __init__(s,f): s.f=f
    def find_phones(s): return s.f()
    def classify(s,d): return d.model
Z=G.drop_zones()
# P4 max_picks end
a=mk(); n={'i':0}
def many(): n['i']+=1; return [ph(path=f"p{n['i']}")]
res=sort_pile(a,P(many),Z,SortSettings(max_picks=3,cleanup=False,park_mm=None),log=lambda m:None)
print("P4 max_picks reached with phones left: picks",len(res),"stop_reason",repr(res.stop_reason),"code",res.stop_code,"operator",res.operator_items)
print("P7 arm after the run:",[round(v) for v in a.get_position()[1][:3]],"pad bravo",[round(v*1000) for v in Z['bravo'][:2]])
# P5 camera refusals
class Refused(Exception):
    camera='cam1'; code='frame_timeout'
Refused.__name__='FrameRefused'
def boom(): raise Refused('no frame')
for where in ('pile','wrist at hover','held-phone look after lift','clean-up overhead','clean-up wrist','drop locator'):
    a=mk(); logs=[]; one={'left':1}
    def find(): return [ph()] if one['left'] else []
    kw={}; s=SortSettings(max_picks=2,park_mm=None,expected_phones=2,scan_settle_s=0,drop_locate_settle_s=0)
    if where=='pile': find=boom
    if where=='wrist at hover': kw['refine']=lambda d:boom()
    if where=='held-phone look after lift': kw['live']=lambda p:boom()
    if where=='clean-up overhead': kw['overhead_all']=boom; kw['scan_frame']=lambda:[]; one['left']=0
    if where=='clean-up wrist': kw['overhead_all']=lambda:[]; kw['scan_frame']=boom; one['left']=0
    if where=='drop locator':
        kw['scan_frame']=boom; kw['overhead_all']=lambda:[]; s.cleanup=False; s.max_picks=1
        st={'k':0}
        def gv(*x,**k): st['k']+=1; return (0,(1 if st['k']<2 else 0) if a._vacuum_on else -1)
        a.get_vacuum_gripper=gv
    try:
        res=sort_pile(a,P(find),Z,s,log=logs.append,**kw); out=f"run ENDS NORMALLY, stop_reason {res.stop_reason!r}, operator {res.operator_items}, drops {len(res.drops)}"
    except Exception as e: out=f"exception out of sort_pile ({type(e).__name__}), stop code {SO.stop_code_of(e)}, vacuum on {a._vacuum_on}, z {a.get_position()[1][2]:.0f}"
    print("P5",where,"->",out); 
    m=[l for l in logs if 'failed' in l]; print("     log:",m[:1])
# P6 a drop changes the pile, held phones stay held
L=SO.PhoneLedger(0); L.hold(ph(),3); print("P6 held while the success count stays 3:",L.held(ph(),3),"released at 4:",not L.held(ph(),4))
