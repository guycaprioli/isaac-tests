import sys, tempfile, pathlib, math, time
ROOT=__import__('os').path.abspath(__file__).rsplit('/docs/',1)[0]
ROOT=__import__('os').path.abspath(__file__).rsplit('/docs/',1)[0]; sys.path[:0]=[ROOT,ROOT+'/tests',ROOT+'/docs/review-2026-12-23/verification']
import test_pick_one as T
from cell import guarded as GD, pick_one as P
from cell.arm import *
import io, contextlib
def rig(**k): return T.Rig(pathlib.Path(tempfile.mkdtemp()),**k)
def go(r):
    e=None
    with contextlib.redirect_stdout(io.StringIO()):
        try: t=r.go()
        except BaseException as x: t=None; e=f"{type(x).__name__}: {x}"
    return ([x.outcome for x in t] if t else None), e
def suction_off_heights(r):
    out=[]; f=r.arm.set_vacuum_gripper
    def g(on,**k):
        if not on: out.append((round(r.arm.get_position()[1][2],1), r.arm.held))
        return f(on,**k)
    r.arm.set_vacuum_gripper=g; return out
print("== 1 one failed suction read while hanging")
r=rig(); off=suction_off_heights(r); f=r.arm.get_vacuum_gripper; st={'n':0,'hang':0}
def gv(hardware_version=1):
    c=f(hardware_version)
    if r.arm.held and abs(r.arm._position[2]-r.n.table_z_mm-r.n.lift_mm)<.01 and r.arm.state!=1:
        st['hang']+=1
        if st['hang']==3: return (3,None)
    return c
r.arm.get_vacuum_gripper=gv; print(go(r),"suction off at (z, phone held):",off)
print("== 1b two failed reads in the lift")
r=rig(); off=suction_off_heights(r); f2=r.arm.get_vacuum_gripper; k={'n':0}
def gv2(hardware_version=1):
    c=f2(hardware_version)
    if r.arm.held and r.arm.state==1 and r.arm._position[2]>50 and k['n']<2: k['n']+=1; return (3,None)
    return c
r.arm.get_vacuum_gripper=gv2; print(go(r),off)
print("== 2 slow answer to stop")
for lat in (0,.02,.1,.5):
    r=rig(); a=r.arm; a.set_position(400,0,60,*tool_down_rpy(0),wait=True); a.set_position(400,0,2,*tool_down_rpy(0),speed=25,wait=False); a.advance(.0)
    z0=a.get_position()[1][2]; s=a.set_state
    def ss(state=0,s=s,a=a,lat=lat):
        if state==4: a.advance(lat)
        return s(state)
    a.set_state=ss; ok=GD.stop_verified(a); print(f" latency {lat}s: verified {ok}, ran on {z0-a.get_position()[1][2]:.2f} mm at 25 mm/s")
print("== 3 hard contact 15 N, press limit 10 N")
r=rig(); a=r.arm; a.set_position(400,0,30,*tool_down_rpy(0),wait=True); a.calls.clear()
a.ft_fn=lambda arm:[0,0,15.0 if arm._position[2]<=9 else 0.0,0,0,0]; a.set_ft_sensor_enable(1) if hasattr(a,'set_ft_sensor_enable') else None
g=GD.guarded_descent(a,400,0,2,0,speed=10,press_mm=2,press_max_n=10); print(" outcome",g.outcome,"contact z",round(g.z_contact_mm,2),"moves z",[k['z'] for n,k in a.calls if n=='set_position'],"stopped",round(g.z_stop_mm,2),"peak",g.peak_n)
print("== 4 idle state on the first poll of the press")
r=rig(); a=r.arm; a.set_position(400,0,30,*tool_down_rpy(0),wait=True); a.calls.clear(); a.ft_fn=lambda arm:[0,0,max(0,9-arm._position[2])*4,0,0,0]
gs=a.get_state; f={'arm':0}; sp=a.set_position
def spos(**k):
    c=sp(**k); f['arm']+=1; f['first']=True; return c
def gst():
    c=gs()
    if f['arm']==2 and f['first']: f['first']=False; return (0,2)
    return c
a.set_position=spos; a.get_state=gst
g=GD.guarded_descent(a,400,0,2,0,speed=10,press_mm=2,press_max_n=10); print(" outcome",g.outcome,"press done",round(g.press_mm,2),"of 2.0; still moving:",a.state==1)
print("== 5 (guard) feedback lost, stop fails")
r=rig(); a=r.arm; a.set_position(400,0,30,*tool_down_rpy(0),wait=True); a.ft_fn=lambda arm:[0,0,0,0,0,0] if arm._position[2]>20 else [float('nan')]*6
s=a.set_state; a.set_state=lambda state=0:1 if state==4 else s(state)
g=GD.guarded_descent(a,400,0,2,0,speed=10); print(" outcome",g.outcome,"stop_ok",g.stop_ok,"note",g.note)
print("== 6 seal mode: position unreadable at the start / signal unreadable")
r=rig().set(touch="seal"); a=r.arm; gp=a.get_position; bad={'on':False,'n':0}
sv=a.set_vacuum_gripper
def sv2(on,**k):
    c=sv(on,**k)
    if on and a._position[2]<40: bad['on']=True
    return c
def gpos(*x,**k):
    if bad['on'] and bad['n']<1: bad['n']+=1; return (3,[])
    return gp(*x,**k)
a.set_vacuum_gripper=sv2; a.get_position=gpos; a.calls.clear(); res=go(r); print(" ",res,"last move z",[k['z'] for n,k in a.calls if n=='set_position'][-1])
r=rig().set(touch="seal"); a=r.arm; g0=a.get_vacuum_gripper; a.calls.clear()
low={'z':999}
def gv3(hardware_version=1):
    low['z']=min(low['z'],a._position[2]); 
    return (3,None) if a._position[2]<31 else g0(hardware_version)
a.get_vacuum_gripper=gv3; res=go(r); print("  signal never readable:",res,"lowest z",round(low['z'],1),"phone 9 mm thick; force there",round(3+4*max(0,9-low['z'])-3,1),"N")
print("== 7 phone lost in the last 15 mm")
for mode in ("force","seal"):
    r=rig().set(touch=mode); a=r.arm; g0=a.get_vacuum_gripper; off=suction_off_heights(r); seen={'lift':False}
    u=a._update
    def upd(a=a,u=u,seen=seen):
        if a.held and a._position[2]>90: seen['lift']=True
        if seen['lift'] and a.held and a._position[2]<20: a.held=False; a.present=False; a.sealing=False
        u()
    a._update=upd; print(" ",mode,go(r),"suction off (z, held)",off)
print("== M1 stopped within 2 mm of the goal")
r=rig(); a=r.arm; gs2=a.get_state; 
def st4():
    c=gs2(); return (0,4) if a._position[2]<31.5 and a._position[2]>30.2 else c
a.set_position(400,0,60,*tool_down_rpy(0),wait=True); a.get_state=st4; print(" timed_move returned",P.timed_move(a,r.n,400,0,30,0,40,"x"),"at z",round(a._position[2],2))
print("== M3 slow record write before the emergency stop")
r=rig(); a=r.arm; order=[]; rp=r.rec.record_pick; es=a.emergency_stop
def rec(*x,**k): order.append('record'); return rp(*x,**k)
def est(): order.append('emergency_stop'); return es()
r.rec.record_pick=rec; a.emergency_stop=est
def boom(*x,**k): raise KeyboardInterrupt()
P0=P.touch_down; P.touch_down=boom; print(go(r),order); P.touch_down=P0
