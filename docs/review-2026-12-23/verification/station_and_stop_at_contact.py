import sys
ROOT=__import__('os').path.abspath(__file__).rsplit('/docs/',1)[0]; sys.path[:0]=[ROOT,ROOT+'/tests',ROOT+'/docs/review-2026-12-23/verification']
import io,contextlib,math
with contextlib.redirect_stdout(io.StringIO()): from probe_loop import *; import test_sorting as TS, one_phone_and_guard as R
print("== 12")
for kk in (0,1,2,3,4):
    arm=TS.ready_fake(); arm.ik_fn=TS._azimuth_ik
    arm._angles=[-276.0,-20.,-50.,0.,-30.,0.]; arm._start_angles=list(arm._angles); arm._target_angles=list(arm._angles)
    zones=G.pad_layout(); det=Detection("/World/phones/p0","motorola",G.PILE_CENTRE[0],G.PILE_CENTRE[1],0.008,0.004,30.0,True)
    L=[]; g=arm.get_servo_angle; swings=[]; f={'on':False,'n':0}; v=arm.set_vacuum_gripper
    def vac(on,**k): f['on']=bool(on); return v(on,**k)
    def gsa(*a,**k):
        if f['on']:
            f['n']+=1
            if f['n']==kk: return (3,[])
        return g(*a,**k)
    jt=arm.move_joint_space_to_pose_mm
    def j(x,y,z,**k):
        swings.append((round(x),round(y),round(z),'held' if arm._vacuum_on else 'empty')); return jt(x,y,z,**k)
    arm.set_vacuum_gripper=vac; arm.get_servo_angle=gsa; arm.move_joint_space_to_pose_mm=j
    r=pick_and_place(arm,det,zones["motorola-1"],0.,SortSettings(),log=L.append)
    print("  failed joint read no.",kk,"ok",r.ok,"loaded swings",[s for s in swings if s[3]=='held'],"detour lines",sum('over the station' in l for l in L))
print("== M2 one-phone, stop/pause landing on the k-th reading over the touch force")
for st in (3,4):
    out=[]
    for kk in range(1,7):
        r=R.rig(); a=r.arm; ss=a.set_state; f={'n':0}; fo=a.force; n=r.n
        def force(arm=None):
            v=fo()
            if a._under_mm()*4>=n.touch_force_n and not a._vacuum_on:
                f['n']+=1
                if f['n']==kk: ss(st)
            return v
        a.ft_fn=force; a.calls.clear()
        with contextlib.redirect_stdout(io.StringIO()): res=R.go(r)
        out.append((kk,res[0] or res[1][:52]))
    print("  ",'pause' if st==3 else 'stop',out)
