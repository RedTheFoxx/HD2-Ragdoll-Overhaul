"""Run release ASI callbacks and the game's own x86 functions in Unicorn."""
from pathlib import Path
import math
import struct
import sys
import pefile
from unicorn.x86_const import UC_X86_REG_ESP, UC_X86_REG_EIP

plugin = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(plugin.parent/'controles'))
import sonder as s

s.load(Path(sys.argv[1]) if len(sys.argv)>1 else s.EXE)
exe_path = Path(sys.argv[1]) if len(sys.argv)>1 else s.EXE
ls3d_path = exe_path.parent / 'LS3DF.dll'
ls3d = pefile.PE(str(ls3d_path))
ls3d_base = 0x20000000
ls3d.relocate_image(ls3d_base)
s.u.mem_map(ls3d_base, (ls3d.OPTIONAL_HEADER.SizeOfImage + 0xFFF) & ~0xFFF)
s.write(ls3d_base, ls3d.get_memory_mapped_image())
s.put(0x80f2d8, 'I', ls3d_base + 0x2ec80)  # S_vector::RotateByMatrix

dll = pefile.PE(str(plugin/'dist/scripts/HD2.RagdollOverhaul.asi'))
assert dll.FILE_HEADER.Machine == 0x14c
assert any(e.name==b'InitializeASI' for e in dll.DIRECTORY_ENTRY_EXPORT.symbols)
imports={d.dll.decode().lower() for d in dll.DIRECTORY_ENTRY_IMPORT}
for imp in imports:
    assert imp in ('kernel32.dll','advapi32.dll','msvcrt.dll') or imp.startswith('api-ms-win-crt-'),imp
base = dll.OPTIONAL_HEADER.ImageBase
image = dll.get_memory_mapped_image()
s.u.mem_map(base,dll.OPTIONAL_HEADER.SizeOfImage)
s.write(base,image)

def locate(*words):
    raw=struct.pack('<%dI'%len(words),*words)
    assert image.count(raw)==1
    return base+image.index(raw)

# Locate the data structures in the stripped production build.
config=locate(0,40,35,12,1800,25,0,1,100,125,65,80)
options=locate(0,32,85,45,550,80,650,1,65,1600,65,80,300)
rb_config=locate(125,12,80,100,65,40,35,65,1800,45,550,80,650,80,75,85,300,1,1,65,1600,85)
def features(hybrid=0,handoff=32,carry=85,resistance=0,grip=0,reaction=0,
             hold=650,strength=65,reaction_ms=1600,joints=0,euphoria=0,foot_ms=0):
    s.put(options,'13I',hybrid,handoff,carry,resistance,550,grip,hold,
          reaction,strength,reaction_ms,joints,euphoria,foot_ms)
features()  # Isolate initial variation for base regression checks.
activate,integrate,animate,select_call=0x7b2f58,0x7c7d93,0x7a7ac7,0x74ec68
wake_shot,wake_blast,sim100,interp,apply_model=0x7b36c4,0x7b89dc,0x7a7c33,0x7a7ce9,0x7a7d2d
for addr,original in ((0x79c079,0x7c5600),(0x79c507,0x7c5600),(0x7c1219,0x7c5600),(0x7a18d9,0x7c4f40),(activate,0x7c6560),(wake_shot,0x7c6560),(wake_blast,0x7c6560),
                      (integrate,0x7c7e50),(sim100,0x7c7c40),(interp,0x7ce0f0),
                      (apply_model,0x7c5d10),(animate,0x7b40e0),(select_call,0x7b0d70)):
    hook=s.word(locate(addr,original)+8)
    assert s.read(addr,1)==b'\xe8' and addr+5+s.word(addr+1)==original
    s.put(addr+1,'I',hook-addr-5)
print('PASS PE32 headers, clean DLL imports, and all 13 CallSite preflight checks')

def invoke(addr,fmt,*args):
    # Execute the patched CALL itself, break on return, verify callee cleanup.
    s.put(s.stack,fmt,*args)
    s.u.reg_write(UC_X86_REG_ESP,s.stack)
    s.u.reg_write(s.UC_X86_REG_ECX,s.obj)
    s.u.reg_write(s.UC_X86_REG_FPCW,0x37f)
    try:
        s.u.emu_start(addr,addr+5,timeout=2000000)
    except Exception:
        print('EIP',hex(s.u.reg_read(UC_X86_REG_EIP)))
        raise
    assert s.u.reg_read(UC_X86_REG_EIP)==addr+5
    assert s.u.reg_read(UC_X86_REG_ESP)==s.stack+struct.calcsize('<'+fmt)

s.rig()
segs=s.get(s.obj+0x6848,'11I')
pts=s.get(s.obj+0x6874,'16I')
root=pts[0]
assert root==s.word(s.obj+0x68b8)
pose=[(0,0,0),(0,.3,0),(0,.6,0),(0,.82,0),
      (-.18,.6,0),(-.32,.37,.09),(-.29,.19,.3),
      (.18,.6,0),(.32,.37,.09),(.29,.19,.3),
      (-.12,0,0),(-.12,-.45,.04),(-.12,-.88,0),
      (.12,0,0),(.12,-.45,.04),(.12,-.88,0)]
def begin(mode=2,body=40,arms=35,bounce=25,delay=1800,drag=25,seed=123,inertia=95,
          gravity=100,hit=100,friction=0):
    s.put(config,'12I',mode,body,arms,bounce,delay,drag,seed,0,inertia,gravity,hit,friction)
    s.put(s.obj+0x6844,'I',0)
    s.put(s.obj+0x6744,'I',0)
    s.put(s.obj+0x68e0,'II',0,0)
    s.put(s.obj+0x6910,'3B',0,0,0)
    s.put(s.obj+0x68c0,'3f',0,0,0)
    for p,x in zip(pts,pose):
        for off in (0x30,0x40):
            s.put(p+off,'3f',*x)
    invoke(activate,'III',root,root+0x30,0)
    assert s.get(s.obj+0x68ec,'f')==(1.,)

def advance(h=.02):
    invoke(integrate,'If',root,h)
    return [s.get(p+0x70,'3f') for p in pts]

def impact(p,vy=-3,code=11,normal=(0,1,0),vx=2):
    x,y,z=s.get(p+0x30,'3f')
    s.put(p+0x40,'3f',x-.02*vx,y-.02*vy,z)
    s.put(p+0x120,'3f',*normal)
    s.put(p+0x154,'IB',code,1)

def close(x,y,tol=1e-5):
    assert math.isclose(x,y,abs_tol=tol),(x,y)

# 1. Observation and neutral baseline parity
begin(mode=1)
impact(root)
observation=advance()
close(observation[0][1],1.5)
assert s.get(s.obj+0x68ec,'f')==(1.,)
begin(body=0,arms=0,bounce=100,delay=1000,drag=0,inertia=100)
impact(root)
assert advance()==observation
print('PASS observation and neutral profile, including stack cleanup')

# 2. Surface rebound & rest delay
for code,factor in [(0,1),(11,.5),(21,.25),(31,.75)]:
    for vy in (-3,3):
        begin(body=0,arms=0,bounce=70,delay=1150,drag=0,inertia=100)
        impact(root,vy,code)
        x,y,z=advance()[0]
        close(x,2)
        close(y,3 if vy>0 else 3*factor*.7)
        close(s.get(s.obj+0x68ec,'f')[0],1.15)
print('PASS 4 surface codes, both directions, rest timer')

# 3. Contexts and animation bypass
for reason in (0x6844,0x6744,0x6912):
    begin(mode=1)
    s.put(s.obj+reason,"B",1)
    impact(root)
    reference=advance()
    begin(bounce=70,delay=1150,inertia=100)
    s.put(s.obj+reason,'B',1)
    impact(root)
    assert advance()==reference
    close(s.get(s.obj+0x68ec,'f')[0],1)
print('PASS special contexts and animation bypass')

# 4. Hand drag expiry
begin(arms=0,body=0,drag=50,bounce=70,delay=1150,inertia=100)
impact(pts[6],vy=-.5,vx=1)
close(advance()[6][0],.88)
begin(arms=0,body=0,drag=50,bounce=70,delay=1150,inertia=100)
for _ in range(32):
    advance()
impact(pts[6],vy=-.5,vx=1)
close(advance()[6][0],1)
print('PASS hand friction expires')

# 5. Grounded archetype diversity across 128 falls + Euphoria step evolution
features(euphoria=0)
seen=set()
max_speeds=[]
for k in range(128):
    begin(body=55,arms=45,inertia=100)
    h=.1/(3+k%4)
    velocities=advance(h)
    assert velocities[0]==(0,0,0)
    assert all(math.hypot(*v)<1.801 for v in velocities)
    assert all(math.hypot(*v)>.001 for v in (velocities[i] for i in [3,6,9,12,15]))
    max_speeds.append(max(math.hypot(*v) for v in velocities))
    seen.add(velocities[6])
    # Without Euphoria, following substep preserves velocities
    v_ft=advance(h)
    for a,b in zip(velocities,v_ft):
        for x,y in zip(a,b):
            close(x,y)
assert len(seen)==128
assert max(max_speeds)>.6
# With Euphoria enabled, substep 2 drives active arm/knee torque
features(euphoria=95,foot_ms=360)
begin(body=55,arms=45,inertia=100)
v0=advance(.02)
v1=advance(.02)
assert any(not math.isclose(v0[6][c],v1[6][c],abs_tol=1e-4) for c in range(3))
features()
print('PASS 128 distinct grounded profiles (<1.8 u/s), non-flail, and Euphoria active torque')

# 6. Horizontal inertia adjustment (raised limit 1.8)
for inertia,vx,delta in [(60,1,-.40),(100,1,0),(150,1,.50),(150,5,1.80)]:
    begin(body=0,arms=0,inertia=inertia)
    for p,(x,y,z) in zip(pts,pose):
        s.put(p+0x40,'3f',x-vx*.02,y-.02,z)
    for x,y,z in advance():
        close(x,vx+delta)
        close(y,1)
        close(z,0)
print('PASS expanded horizontal inertia (1.8 u/s clamp) and unchanged vertical input')

# 7. Missing slot and wall bypass for vertical rebound
begin(bounce=65)
s.put(s.obj+0x6874+3*4,'I',0)
close(math.hypot(*advance()[3]),0)
s.put(s.obj+0x6874+3*4,'I',pts[3])
begin(bounce=65)
impact(root,normal=(1,0,0))
wall=advance()
begin(mode=1)
impact(root,normal=(1,0,0))
assert wall[0]==advance()[0]
print('PASS missing slot and wall rebound bypass')

# 8. Compare Observation callback with direct call to original routine (zero writes)
begin(mode=1)
impact(pts[6],vy=-.5,vx=1)
def snapshot():
    return bytes(s.read(0x120000,0x60000))

before=snapshot()
on_entry=[]
def capture(uc,addr,size,user):
    if not on_entry:
        on_entry.append(snapshot())
handle=s.u.hook_add(s.UC_HOOK_CODE,capture,begin=0x7c7e50,end=0x7c7e50)
s.u.ctl_flush_tb()
advance()
s.u.hook_del(handle)
assert on_entry==[before]
after=snapshot()
s.write(0x120000,before)
s.run(0x7c7e50,s.stop,'If',root,.02)
padding={p+offset+b for p in pts for offset in (0x5c,0x6c,0x7c) for b in range(4)}
diff={i+0x120000 for i,(x,y) in enumerate(zip(after,snapshot())) if x!=y}
assert diff<=padding, [hex(i-root) for i in sorted(diff-padding)][:20]
print('PASS observation writes nothing before native integration, same XYZ and flags')

# 9. Native contact response after 6 s tracking window expires
begin(body=0,arms=0,bounce=65,delay=1800)
for _ in range(305):
    advance()
impact(root)
close(advance()[0][1],1.5)
print('PASS native contact response after 6 s window')

# 10. Replay determinism
def first_sequence():
    result=[]
    for _ in range(5):
        begin(seed=914,inertia=100)
        result.append(advance())
    return result

s.write(base,image)
first=first_sequence()
s.write(base,image)
assert first==first_sequence()
print('PASS replay of 5 profiles from identical seed and activation order')

# 11. Joint damping starts after t=0.07s, conserves pair movement and fades out
features(resistance=60)
begin(body=0,arms=0,inertia=100)
for _ in range(4):
    advance(.02)  # t -> 0.08 s
s.put(pts[3]+0x40,'f',-.02)
v=advance(.02)
assert .7<v[3][0]<1 and v[2][0]>0
close(v[3][0]+v[2][0],1)
begin(body=0,arms=0,inertia=100)
for _ in range(30):
    advance(.02)
s.put(pts[3]+0x40,'f',-.02)
close(advance(.02)[3][0],1)
print('PASS joint damping conserves pair movement and fades out')

# 12. Segment limit variation, baseline non-compounding, AND real 0x7CA8D0 joint solver
vanilla_arm3_b = s.get(segs[3]+0x1b0,'3f')
vanilla_arm3_d = s.get(segs[3]+0x1d0,'3f')
corr0,corr1=0x210000,0x211000
features(joints=90)
saw_cross_chest=False
saw_tuck=False
for k in range(20):
    begin(seed=500+k*77)
    arm3_d=s.get(segs[3]+0x1d0,'3f')
    arm5_b=s.get(segs[5]+0x1b0,'3f')
    thigh7_d=s.get(segs[7]+0x1d0,'3f')
    if arm3_d[0]>0.05 and arm5_b[0]<-0.05:
        saw_cross_chest=True
    if thigh7_d[2]>-0.05:
        saw_tuck=True
    for idx,seg in enumerate(segs):
        tlen=s.get(seg+0x184,'f')[0]
        b=s.get(seg+0x1b0,'3f')
        bs=s.get(seg+0x1c0,'3f')
        d=s.get(seg+0x1d0,'3f')
        ds=s.get(seg+0x1e0,'3f')
        for a in range(3):
            if not math.isnan(b[a]):
                close(bs[a],math.sqrt(1.0-b[a]*b[a]),tol=1e-4)
            if not math.isnan(d[a]):
                close(ds[a],math.sqrt(1.0-d[a]*d[a]),tol=1e-4)
        # Execute real 0x7CA8D0 with tilted segment vector
        if idx>0:
            s.put(seg+0x200,'3f',0.577,-0.577,0.577)
            s.put(seg+0x270,'f',tlen)
            s.put(corr0,'4f',0,0,0,0)
            s.put(corr1,'4f',0,0,0,0)
            s.run(0x7ca8d0,s.stop,'III',seg,corr0,corr1)
            c0=s.get(corr0,'3f')
            c1=s.get(corr1,'3f')
            assert all(math.isfinite(x) for x in c0+c1)
            p_child=s.word(seg+0x1f4)
            s.put(p_child+0x158,'B',0)
assert saw_cross_chest and saw_tuck
# Verify baseline restore when JointVariety switches back to 0 on same controller
features(joints=0)
begin(seed=999)
assert s.get(segs[3]+0x1d0,'3f')==vanilla_arm3_d
print('PASS joint limit variation, zero baseline drift, and real 0x7CA8D0 checks')

# 13. Wall & ledge surface grip + floor rejection
def ledge(grip,height=.14,hold=600,normal=(0,1,0),vx_pelvis=0,vx_hand=1):
    features(grip=grip,hold=hold)
    begin(body=0,arms=0,inertia=100,drag=0)
    s.put(root+0x40,'3f',-vx_pelvis*.02,.02,0)
    s.put(pts[6]+0x34,'f',height)
    impact(pts[6],vy=0,vx=vx_hand,normal=normal)
    return advance()[6][0]

close(ledge(0),1)
close(ledge(75,.02),1)  # too close to pelvis height -> rejected
assert .30<ledge(75,.14)<.85
# Break hold by stretch then check no reacquisition
s.put(pts[6]+0x30,'3f',-.29,.14,.70)
impact(pts[6],vy=0,vx=1)
close(advance()[6][0],1)
s.put(pts[6]+0x30,'3f',-.29,.14,.30)
impact(pts[6],vy=0,vx=1)
close(advance()[6][0],1)
# Vertical wall hold
features(grip=95,hold=600)
begin(body=0,arms=0,inertia=100,drag=0)
s.put(root+0x40,'3f',-1.2*.02,0,0)
impact(pts[6],vy=-1.0,vx=0,normal=(1,0,0))
assert advance()[6][1] > -1.0  # held against downward fall!
# Prone flat body rejected
begin(body=0,arms=0,inertia=100,drag=0)
for p,(x,y,z) in zip(pts,pose):
    s.put(p+0x30,'3f',x,0,z)
    s.put(p+0x40,'3f',x,0,z)
impact(pts[6],vy=0,vx=1,normal=(0,1,0))
close(advance()[6][0],1)
print('PASS wall & ledge hold, flat-floor rejection, release by stretch')

# 14. Grounded reactions under heavy gravity -16.65 + real 0x7CD690 sleep settling
actor=0x190000
s.put(s.obj,'I',actor)
def health(hp,maximum=1000):
    s.put(actor+0xec,'i',hp)
    s.put(actor+0x11c,'i',maximum)

def response(hp,mode):
    health(hp)
    features(reaction=mode,strength=85,reaction_ms=2200)
    begin(body=0,arms=0,inertia=100,delay=2600,drag=0)
    for _ in range(52):
        v=advance()
    assert s.word(actor+0xec)==hp and s.word(actor+0x11c)==1000
    return max(math.hypot(*v[i]) for i in [6,9])

assert response(500,0)==response(1000,1)==response(0,1)==0
assert response(0,2)>.05 and response(500,1)>.05
# Grounded lying body with supportCount=14 and heavy gravity -16.65
health(0)
features(reaction=2,strength=85,reaction_ms=2200)
begin(body=0,arms=0,inertia=100,delay=2600,drag=0,gravity=185)
s.put(s.obj+0x68c0,'3f',0,-16.65,0)
s.put(s.obj+0x68d0,'f',1.0)
s.put(s.obj+0x6910,'B',14)
for p,(x,y,z) in zip(pts,pose):
    s.put(p+0x30,'3f',x,0,z)
    s.put(p+0x40,'3f',x,0,z)
    s.put(p+0x120,'3f',0,1,0)
    s.put(p+0x154,'IB',11,1)
s.put(s.obj+0x6740,'B',1)
max_lift=0.0
for step_idx in range(180):
    v=advance(.02)
    max_lift=max(max_lift,v[6][1],v[9][1],v[11][1],v[14][1])
    s.put(s.obj+0x68f8,'f',.02)
    s.put(pts[0]+0xe4,'f',0.0)
    s.put(pts[0]+0x24,'f',0.8)
    s.run(0x7cd690,s.stop,'I',pts[0])
    s.put(s.obj+0x6910,'B',14)
    for i,p in enumerate(pts):
        x,y,z=s.get(p+0x30,'3f')
        s.put(p+0x34,'f',0.0)
        s.put(p+0x158,'B',1)
assert max_lift>.05, max_lift
assert s.get(s.obj+0x68ec,'f')[0]<0.0
assert s.get(s.obj+0x68d0,'f')[0]<1.0
print('PASS grounded reactions lift limbs under -16.65 gravity/damping, then rest timer decays globalG')

# 15. Production 0x74EC68 combat hybrid arming + 0x7A7AC7 handoff with real ABI
clip,table,duration=0x1a0000,0x1a0100,0x1a0200
s.put(clip,'I',table)
s.put(table+8,'I',duration)
s.write(duration,b'\xb8\xe8\x03\x00\x00\xc2\x04\x00')  # stdcall length 1000
frame=0x1b0000
for i in range(23):
    node=frame+0x100*(22-i)
    s.put(s.obj+0x14+0x440*i,'I',node)
    s.put(node+0xe0,'B',0x20)
assert s.word(s.obj+0x2654)==frame+0x100*(22-9)
s.put(s.obj+0x68dc,'I',0x1c0000)
s.put(s.obj+0x62fc,'I',frame)
s.put(s.obj+0x8,'I',frame)
s.put(0x982100,'B',2)
s.put(s.obj+0x6304,'I',0x200)
s.put(s.obj+0x62b4,'I',20)
s.put(s.obj+0x6748,'H',3)
s.put(frame+0xe0,'B',0x20)
callback=s.word(locate(activate,0x7c6560)+8)
stub=0x1e0000
s.write(stub,b'\x6a\x00\x68'+struct.pack('<I',root+0x30)+b'\x68'+
        struct.pack('<I',root)+b'\xb8'+struct.pack('<I',callback)+b'\xff\xd0\xc2\x14\x00')
calls=[]
selected_modes=[]
def simulate(uc,addr,size,user):
    sp=uc.reg_read(UC_X86_REG_ESP)
    assert uc.reg_read(s.UC_X86_REG_ECX)==s.obj
    calls.append(addr)
    if addr==0x7b40e0:
        s.put(s.obj+0x674c,'I',s.word(s.obj+0x674c)+30)
        s.put(frame+0x70,'3f',.02,0,0)
        if native:
            s.put(s.obj+0x6744,'I',0)
        uc.reg_write(UC_X86_REG_EIP,s.word(sp))
        uc.reg_write(UC_X86_REG_ESP,sp+4)
    else:
        mask,vec,anim,mode,context=s.get(sp+4,'5I')
        selected_modes.append((mask,anim,mode,context))
        if mode==3:
            s.put(s.obj+0x6744,'I',anim)
            s.put(s.obj+0x6748,'H',3)
            s.put(s.obj+0x674c,'I',0)
            uc.reg_write(UC_X86_REG_EIP,s.word(sp))
            uc.reg_write(UC_X86_REG_ESP,sp+0x18)
        elif mode in (0,2):
            uc.reg_write(UC_X86_REG_EIP,s.word(sp))
            uc.reg_write(UC_X86_REG_ESP,sp+0x18)
        else:
            assert (mask,anim,mode,context)==(0x1000,0,4,0)
            assert s.get(vec,'4f')==(0.,)*4
            s.put(s.obj+0x6744,'I',0)
            uc.reg_write(UC_X86_REG_EIP,stub)

handles=[s.u.hook_add(s.UC_HOOK_CODE,simulate,begin=addr,end=addr)
         for addr in [0x7b40e0,0x7b0d70]]
s.u.ctl_flush_tb()
def animated_fall(hp=0,prior=360,chance=100,engine=False,mode=2,context=0):
    global native
    native=engine
    calls.clear()
    begin(mode=mode,body=0,arms=0,inertia=100)
    health(hp)
    features(hybrid=chance,handoff=38)
    s.put(s.obj+0x6844,'I',context)
    s.put(s.obj+0x6744,'I',clip)
    s.put(s.obj+0x674c,'I',prior)
    s.put(frame+0x70,'3f',0,0,0)
    invoke(animate,'')
    return list(calls)

for args in [dict(hp=500),dict(prior=150),dict(prior=420),dict(chance=0),
             dict(engine=True),dict(mode=1),dict(context=123)]:
    assert animated_fall(**args)==[0x7b40e0]
s.put(s.obj+0x14,'I',0)
assert animated_fall()==[0x7b40e0]
s.put(s.obj+0x14,'I',frame+0x100*22)
assert animated_fall()==[0x7b40e0,0x7b0d70]
close(advance()[0][0],.85)

# Now test 0x74EC68 combat selector hooking: mode=0 + clip!=0 -> arms mode=3,
# while vehicle mode=2 or clip=0 passes straight through untouched.
begin(mode=2,body=0,arms=0,inertia=100)
s.put(s.obj+0x6304,'I',0x200)
s.put(s.obj+0x62b4,'I',20)
s.put(s.obj+0x68dc,'I',0x1c0000)
selected_modes.clear()
vec_buf=0x1d0000
s.put(vec_buf,'4f',0,0,0,0)
features(hybrid=0)
invoke(select_call,'IIIII',0x1000,vec_buf,clip,2,0)
assert selected_modes[-1]==(0x1000,clip,2,0)
features(hybrid=100,handoff=35,carry=75)
invoke(select_call,'IIIII',0x1000,vec_buf,0,0,0)
assert selected_modes[-1]==(0x1000,0,0,0)
s.put(s.obj+0x6844,'I',0)
invoke(select_call,'IIIII',0x1000,vec_buf,clip,0,0)
assert selected_modes[-1]==(0x1000,clip,3,0)
# Advance clip until armed hybrid fires mode=4 cleanly even with random threshold
health(0)
calls.clear()
native=False
for step_idx in range(35):
    s.put(frame+0x70,'3f',0,0,0)
    invoke(animate,'')
    if 0x7b0d70 in calls:
        break
assert selected_modes[-1]==(0x1000,0,4,0)
close(advance()[0][0],.75)

for handle in handles:
    s.u.hook_del(handle)
print('PASS 0x74EC68 combat hybrid arming, 0x7A7AC7 handoff, vehicle bypass, and motion carry')

# 16. Hit impulse sanitization (real 0x7CDB90 + 0x7C7E50): strips HD2 +Y bullet lift bug
features()
begin(body=0,arms=0,inertia=100,drag=0,gravity=100,hit=55)
imp_buf,imp2_buf=0x1f0000,0x1f0200
s.write(imp_buf,bytes(0x180))
s.write(imp2_buf,bytes(0x60))
s.put(s.obj+0x68e0,'II',imp_buf,imp2_buf)
s.put(s.obj+0x68d0,'f',1.0)
s.put(pts[2]+0x80,'3f',0,0,0)
# Native gunshot hit on chest: (+30, +25, +10) for 250 ms
s.put(imp_buf,'I',pts[2])
s.put(imp_buf+0x10,'3f',30.0,25.0,10.0)
s.put(imp_buf+0x20,'ff',0.250,0.250)
s.run(0x7cdb90,s.stop,'f',0.02)
v=advance(.02)
san_a=s.get(imp_buf+0x10,'3f')
san_rem,san_mark=s.get(imp_buf+0x20,'ff')
assert san_a[1]<=1.1 and san_a[0]>10.0  # +Y bullet lift stripped, horiz punch kept!
assert san_rem<=0.086 and san_mark==-1.0
assert v[2][1]<0.05 and v[2][0]>0.20    # chest does not launch upward!
# Second 0x7cdb90 + advance keeps marker=-1 and does not double-scale
s.run(0x7cdb90,s.stop,'f',0.02)
advance(.02)
assert s.get(imp_buf+0x10,'3f')==san_a
# Blast impulse (|a|=300) preserves punchy scatter over 0.14s
s.write(imp_buf,bytes(0x180))
s.put(pts[2]+0x80,'3f',0,0,0)
s.put(imp_buf,'I',pts[2])
s.put(imp_buf+0x10,'3f',220.0,180.0,120.0)
s.put(imp_buf+0x20,'ff',0.200,0.200)
s.run(0x7cdb90,s.stop,'f',0.02)
advance(.02)
assert s.get(imp_buf+0x10,'3f')[1]>60.0 and s.get(imp_buf+0x20,'f')[0]<=0.141
s.put(s.obj+0x68e0,'II',0,0)
print('PASS hit impulse sanitization strips +Y bullet lift via real 0x7CDB90 without breaking blasts')

# 17. Heavy gravity (-16.65) + core torso mass + dead-thud rebound & ground friction
features()
begin(body=0,arms=0,bounce=15,friction=75,drag=0,inertia=100,gravity=185)
s.put(s.obj+0x68c0,'3f',0,-9.0,0)
s.put(s.obj+0x68d0,'f',1.0)
v_grav=advance(.02)
close(s.get(s.obj+0x68c4,'f')[0],-16.65)
assert v_grav[0][1]<v_grav[6][1]<-.181  # torso core heavier than limbs and heavier than -9.0
# Ground thud & tangential bite
begin(body=0,arms=0,bounce=15,friction=75,drag=0,inertia=100,gravity=100)
impact(root,vy=-3.0,code=0,vx=2.0)
v_thud=advance(.02)
close(v_thud[0][1],0.45)  # 15% of 3.0
close(v_thud[0][0],1.10)  # 2.0 * (1 - 0.45)
print('PASS heavy gravity -16.65, torso core mass, 15% dead-thud rebound, and ground friction')

# 18. Hit-zone Euphoria divergence captured from real 0x74EC68 (headless mock of 0x7b0d70)
vec_buf=0x1d0000
s.put(vec_buf,'4f',0,0,0,0)
callback=s.word(locate(activate,0x7c6560)+8)
stub_hitz=0x1e0400
s.write(stub_hitz,b'\x6a\x00\x68'+struct.pack('<I',root+0x30)+b'\x68'+
        struct.pack('<I',root)+b'\xb8'+struct.pack('<I',callback)+b'\xff\xd0\xc2\x14\x00')
def hz_sim(uc,addr,size,user):
    uc.reg_write(UC_X86_REG_EIP,stub_hitz)
h_sel=s.u.hook_add(s.UC_HOOK_CODE,hz_sim,begin=0x7b0d70,end=0x7b0d70)
s.u.ctl_flush_tb()

def hit_fall(mask,euphoria=95,foot_ms=360):
    features(hybrid=0,euphoria=euphoria,foot_ms=foot_ms,reaction=2,strength=85,reaction_ms=2200)
    s.put(config,'12I',2,0,0,15,2600,0,123,0,100,185,55,75)
    s.put(s.obj+0x6844,'I',0)
    s.put(s.obj+0x6744,'I',0)
    s.put(s.obj+0x68e0,'II',0,0)
    s.put(s.obj+0x6910,'3B',0,0,0)
    s.put(s.obj+0x68c0,'3f',0,-16.65,0)
    s.put(s.obj+0x68d0,'f',1.0)
    for p,x in zip(pts,pose):
        for off in (0x30,0x40):
            s.put(p+off,'3f',*x)
        s.put(p+0x158,'B',0)
    invoke(select_call,'IIIII',mask,vec_buf,0,0,0)

# Headshot (mask=1): knee unlocks downward, feet stay free, no ground agony after 1s
hit_fall(1)
vh=advance(.02)
assert vh[11][1]<-0.33 and vh[11][2]>0.0
for p in pts:
    s.put(p+0x34,'f',0); s.put(p+0x44,'f',0); s.put(p+0x120,'3f',0,1,0); s.put(p+0x154,'IB',11,1)
s.put(s.obj+0x6910,'B',14)
for _ in range(45):
    v_late=advance(.02)
assert v_late[6][1]<=0.0  # headshots never trigger agony contractions!

# Torso shot (mask=8): elbow-out + hand-inward clutch, foot anchor resists slip, anti-flail damps upward hand
hit_fall(8)
vt0=advance(.02)
assert vt0[6][0]>0.05 and vt0[5][0]<0.0  # elbow-out vs hand-inward!
s.put(pts[12]+0x38,'f',0.15)  # foot displaced +Z
s.put(pts[12]+0x48,'f',0.15)
s.put(pts[9]+0x34,'f',0.72)   # hand B raised above chest
s.put(pts[9]+0x44,'f',0.72-3.0*.02)
vt1=advance(.02)
assert vt1[12][2]<0.0         # foot anchor pulls back against slip
assert vt1[9][1]<2.85         # anti-flail damps +3.0 upward launch

# Leg A shot (mask=16): hurt leg A lacks anchor & buckles downward; healthy foot B holds
hit_fall(16)
vl0=advance(.02)
assert vl0[11][1]<vl0[14][1]
s.put(pts[12]+0x38,'f',0.15); s.put(pts[12]+0x48,'f',0.15)
s.put(pts[15]+0x38,'f',0.15); s.put(pts[15]+0x48,'f',0.15)
vl1=advance(.02)
assert vl1[15][2]<0.0 and vl1[12][2]>=0.0
s.u.hook_del(h_sel)
print('PASS hit-zone Euphoria divergence via real 0x74EC68 (head limp, torso clutch/brace/flail, leg buckle)')

# 19. End-to-End Mode=3 (17-Rigid-Body XPBD + Active Euphoria + 23-Bone Skinning) in real HD2_SabreSquadron.exe
from unicorn.x86_const import UC_X86_REG_EAX, UC_X86_REG_ECX
actor_buf = 0x240000
root_frame = 0x241000
visual_obj = 0x241800
frames_base = 0x242000
parents_base = 0x246000
vtable_addr = 0x247000
hit_struct = 0x247200
setpos_stub = 0x247300
update_stub = 0x247320

s.write(actor_buf, bytes(0x200))
s.write(visual_obj, bytes(0x200))
s.put(s.obj+0x00, 'I', actor_buf)
s.put(s.obj+0x04, 'I', visual_obj)
s.put(s.obj+0x08, 'I', root_frame)
s.put(s.obj+0x6304, 'I', 0x200)
s.put(s.obj+0x62b4, 'I', 16)
s.put(s.obj+0x6414, 'I', 0)
s.put(0x8cb480+0x3e4, 'I', 1)

# Skeleton bone topology matching #death3.4ds
parents_4ds = [2,3,10,11,8,4,5,13,7,22,22,22,9,12,8,8,14,15,16,17,18,19,-1]
init_pos_23 = [
    (-0.100,0.045,-0.020),(0.100,0.045,-0.020),(-0.100,0.425,0.045),(0.100,0.425,0.045),
    (-0.001,1.416,0.020),(0.000,1.512,0.046),(0.000,1.512,0.046),(0.002,1.128,-0.012),
    (0.002,1.128,-0.012),(0.001,0.881,-0.044),(-0.097,0.846,0.024),(0.096,0.847,0.024),
    (0.000,0.986,-0.027),(0.000,0.986,-0.027),(0.087,1.336,0.011),(-0.092,1.336,0.009),
    (0.181,1.342,0.023),(-0.185,1.344,0.013),(0.240,1.098,0.090),(-0.235,1.098,0.090),
    (0.210,0.908,0.280),(-0.210,0.908,0.280),(0.000,0.807,0.000)
]

s.write(vtable_addr, bytes(0x60))
s.put(vtable_addr+0x08, 'I', setpos_stub)
s.put(vtable_addr+0x24, 'I', update_stub)

def init_frame(addr, wpos):
    s.write(addr, bytes(0x100))
    s.put(addr+0x00, 'I', vtable_addr)
    # World & local rotation = Identity, pos = wpos (or localPos below)
    s.put(addr+0x40, '16f', 1,0,0,0, 0,1,0,0, 0,0,1,0, wpos[0],wpos[1],wpos[2],1)
    s.put(addr+0x80, '16f', 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1)
    s.put(addr+0xd0, '4f', 1,1,1,0)
    s.put(addr+0xe0, 'I', 0x20)

init_frame(root_frame, (0.0, 0.0, 0.0))
local_pos_saved = {}
frame_ptrs = []
for g in range(23):
    fa = frames_base + g*0x120
    frame_ptrs.append(fa)
    init_frame(fa, init_pos_23[g])
    par = parents_4ds[g]
    if par >= 0:
        px,py,pz = init_pos_23[par]
        lp = (init_pos_23[g][0]-px, init_pos_23[g][1]-py, init_pos_23[g][2]-pz)
        s.put(fa+0xb0, '3f', *lp)
        local_pos_saved[g] = s.get(fa+0xb0, '3f')
        pe_addr = parents_base + g*0x20
        s.write(pe_addr, bytes(0x20))
        s.put(pe_addr+4, 'I', frames_base + par*0x120)
        s.put(s.obj+0x2c8+0x440*g, 'I', pe_addr)
    else:
        s.put(fa+0xb0, '3f', *init_pos_23[g])
        local_pos_saved[g] = s.get(fa+0xb0, '3f')
        s.put(s.obj+0x2c8+0x440*g, 'I', 0)
    s.put(s.obj+0x14+0x440*g, 'I', fa)

def reset_frames_23(root_y=0.0):
    init_frame(root_frame, (0.0, root_y, 0.0))
    for g in range(23):
        wx, wy, wz = init_pos_23[g]
        fa = frame_ptrs[g]
        init_frame(fa, (wx, wy + root_y, wz))
        s.put(fa+0xb0, '3f', *local_pos_saved[g])

counters = {'setpos':0, 'update':0, 'sweep':0, 'thud':0, 'native_sim':0, 'native_interp':0, 'native_apply':0}
blood_calls = []
sweep_cfg = {'flags': (21 << 24) | 0x40, 'frame': 0, 'floor_y': 0.0}

def matmul3(A, B):
    # row-major A * B
    return tuple(
        sum(A[r*3+k]*B[k*3+c] for k in range(3))
        for r in range(3) for c in range(3)
    )

def recompute_world(g):
    fa = frame_ptrs[g]
    par = parents_4ds[g]
    paddr = frame_ptrs[par] if par >= 0 else root_frame
    pw = s.get(paddr+0x40, '16f')
    lm = s.get(fa+0x80, '16f')
    pR = (pw[0],pw[1],pw[2], pw[4],pw[5],pw[6], pw[8],pw[9],pw[10])
    lR = (lm[0],lm[1],lm[2], lm[4],lm[5],lm[6], lm[8],lm[9],lm[10])
    wR = matmul3(lR, pR)
    lx,ly,lz = lm[12],lm[13],lm[14]
    wx = pw[12] + lx*pw[0] + ly*pw[4] + lz*pw[8]
    wy = pw[13] + lx*pw[1] + ly*pw[5] + lz*pw[9]
    wz = pw[14] + lx*pw[2] + ly*pw[6] + lz*pw[10]
    s.put(fa+0x40, '16f', wR[0],wR[1],wR[2],0, wR[3],wR[4],wR[5],0, wR[6],wR[7],wR[8],0, wx,wy,wz,1)
    s.put(fa+0xe0, 'I', s.word(fa+0xe0) | 0x20)

frame_to_idx = {fa: g for g, fa in enumerate(frame_ptrs)}

def h_setpos(uc, a, size, user):
    sp = uc.reg_read(UC_X86_REG_ESP)
    ret = s.word(sp)
    fr, pPtr = s.get(sp+4, 'II')
    nx, ny, nz = s.get(pPtr, '3f')
    assert fr == root_frame
    s.put(fr+0x70, '3f', nx, ny, nz)
    s.put(fr+0xb0, '3f', nx, ny, nz)
    counters['setpos'] += 1
    uc.reg_write(UC_X86_REG_ESP, sp + 12)
    uc.reg_write(UC_X86_REG_EIP, ret)

def h_update(uc, a, size, user):
    sp = uc.reg_read(UC_X86_REG_ESP)
    ret = s.word(sp)
    fr = s.word(sp+4)
    if fr in frame_to_idx:
        recompute_world(frame_to_idx[fr])
    elif fr == root_frame:
        s.put(fr+0xe0, 'I', s.word(fr+0xe0) | 0x20)
    counters['update'] += 1
    uc.reg_write(UC_X86_REG_ESP, sp + 8)
    uc.reg_write(UC_X86_REG_EIP, ret)

def h_refresh(uc, a, size, user):
    sp = uc.reg_read(UC_X86_REG_ESP)
    ret = s.word(sp)
    fr = uc.reg_read(UC_X86_REG_ECX)
    s.put(fr+0xe0, 'I', s.word(fr+0xe0) | 0x20)
    uc.reg_write(UC_X86_REG_ESP, sp + 4)
    uc.reg_write(UC_X86_REG_EIP, ret)

def h_sweep(uc, a, size, user):
    sp = uc.reg_read(UC_X86_REG_ESP)
    ret = s.word(sp)
    assert uc.reg_read(UC_X86_REG_ECX) == 0x8cb480
    stPtr, dtPtr, rad, safePtr, normPtr, incF, excF = s.get(sp+4, 'IIfIIII')
    assert stPtr % 16 == 0 and dtPtr % 16 == 0 and safePtr % 16 == 0 and normPtr % 16 == 0
    assert incF == 0xcc002 and excF in (0x220000, 0x230000)
    sx, sy, sz = s.get(stPtr, '3f')
    dx, dy, dz = s.get(dtPtr, '3f')
    ex, ey, ez = sx+dx, sy+dy, sz+dz
    counters['sweep'] += 1
    floor_y = sweep_cfg['floor_y']
    if ey - floor_y < rad:
        t_hit = max(0.0, min(1.0, (sy - floor_y - rad) / max(1e-6, sy - ey))) if sy > floor_y + rad else 0.0
        hx = sx + dx * t_hit
        hz = sz + dz * t_hit
        s.put(safePtr, '4f', hx, floor_y + rad, hz, 0.0)
        s.put(normPtr, '4f', 0.0, 1.0, 0.0, 0.0)
        s.put(hit_struct, 'II', sweep_cfg['flags'], sweep_cfg['frame'])
        uc.reg_write(UC_X86_REG_EAX, hit_struct)
    else:
        uc.reg_write(UC_X86_REG_EAX, 0)
    uc.reg_write(UC_X86_REG_ESP, sp + 4 + 28)
    uc.reg_write(UC_X86_REG_EIP, ret)

def h_thud(uc, a, size, user):
    sp = uc.reg_read(UC_X86_REG_ESP)
    counters['thud'] += 1
    uc.reg_write(UC_X86_REG_ESP, sp + 12)
    uc.reg_write(UC_X86_REG_EIP, s.word(sp))

def h_native_sim(uc, a, size, user):
    sp = uc.reg_read(UC_X86_REG_ESP)
    counters['native_sim'] += 1
    uc.reg_write(UC_X86_REG_ESP, sp + 8)
    uc.reg_write(UC_X86_REG_EIP, s.word(sp))

def h_native_8(key):
    def _fn(uc, a, size, user):
        sp = uc.reg_read(UC_X86_REG_ESP)
        counters[key] += 1
        uc.reg_write(UC_X86_REG_ESP, sp + 12)
        uc.reg_write(UC_X86_REG_EIP, s.word(sp))
    return _fn

def h_rand(uc, a, size, user):
    sp = uc.reg_read(UC_X86_REG_ESP)
    uc.reg_write(UC_X86_REG_EAX, 0x4000)
    uc.reg_write(UC_X86_REG_ESP, sp + 4)
    uc.reg_write(UC_X86_REG_EIP, s.word(sp))

def h_blood(uc, a, size, user):
    sp = uc.reg_read(UC_X86_REG_ESP)
    assert uc.reg_read(UC_X86_REG_ECX) == visual_obj
    pos_ptr, norm_ptr, flag = s.get(sp + 4, 'III')
    assert flag == 0
    blood_calls.append((s.get(pos_ptr, '3f'), s.get(norm_ptr, '3f')))
    uc.reg_write(UC_X86_REG_ESP, sp + 16)
    uc.reg_write(UC_X86_REG_EIP, s.word(sp))

rb_hooks = [
    s.u.hook_add(s.UC_HOOK_CODE, h_setpos, begin=setpos_stub, end=setpos_stub),
    s.u.hook_add(s.UC_HOOK_CODE, h_update, begin=update_stub, end=update_stub),
    s.u.hook_add(s.UC_HOOK_CODE, h_refresh, begin=0x7e5296, end=0x7e5296),
    s.u.hook_add(s.UC_HOOK_CODE, h_sweep, begin=0x718900, end=0x718900),
    s.u.hook_add(s.UC_HOOK_CODE, h_thud, begin=0x7ce260, end=0x7ce260),
    s.u.hook_add(s.UC_HOOK_CODE, h_native_sim, begin=0x7c7c40, end=0x7c7c40),
    s.u.hook_add(s.UC_HOOK_CODE, h_native_8('native_interp'), begin=0x7ce0f0, end=0x7ce0f0),
    s.u.hook_add(s.UC_HOOK_CODE, h_native_8('native_apply'), begin=0x7c5d10, end=0x7c5d10),
    s.u.hook_add(s.UC_HOOK_CODE, h_rand, begin=0x7e6393, end=0x7e6393),
    s.u.hook_add(s.UC_HOOK_CODE, h_blood, begin=0x787570, end=0x787570),
    s.u.hook_add(s.UC_HOOK_CODE, hz_sim, begin=0x7b0d70, end=0x7b0d70),
]
s.u.ctl_flush_tb()

# Configure Mode=3 (17-body XPBD), set up bullet hit + pelvis carry
s.put(config, '12I', 3, 40, 35, 12, 1800, 25, 333, 0, 100, 125, 65, 80)
s.put(rb_config, '22I', 125, 12, 80, 100, 65, 40, 35, 65, 1800, 45, 550, 80, 650, 80, 75, 85, 300, 1, 3, 90, 3900, 85)
s.put(s.obj+0x6844, 'I', 0)
s.put(s.obj+0x6744, 'I', 0)
s.put(s.obj+0x6740, 'B', 0)
s.put(segs[0]+0x18c, 'f', 0.12)
s.put(segs[1]+0x18c, 'f', 0.125)
s.put(s.obj+0x6910, '3B', 0, 0, 0)
s.put(s.obj+0x6914, 'i', -1)
s.put(s.obj+0x63d0, '3f', 0.0, 0.0, 1.5)
s.write(imp_buf, bytes(0x180))
s.write(imp2_buf, bytes(0x60))
s.put(s.obj+0x68e0, 'II', imp_buf, imp2_buf)

# Fire chest hit + activate via 0x74EC68 -> 0x7b0d70 -> 0x7c6560
invoke(select_call, 'IIIII', 8, vec_buf, 0, 0, 0)
# Queue a native +Y bullet slot into C+0x68e0
s.put(imp_buf, 'I', pts[2])
s.put(imp_buf+0x10, '3f', 25.0, 30.0, 40.0)
s.put(imp_buf+0x20, 'ff', 0.25, 0.25)

# Synthetic non-identity bone binds exercise the save-compatible live pose.
for i,b in enumerate((22,8,6,17,19,16,18,10,2,11,3)):
    buf=0x2d0000+i*0x100
    s.put(segs[i]+0x1a4,'III',1,buf,buf+16)
    s.put(buf,'I',b)
    s.put(buf+16,'16f',1,0,0,0, 0,0,1,0, 0,-1,0,0, 0,0,0,1)
ran_frames = 0
for frm in range(600):
    if frm % 6 == 0:
        invoke(sim100, 'I', 100)
    invoke(interp, 'If', s.word(s.obj+0x68b4), 0.5)
    invoke(apply_model, 'If', s.word(s.obj+0x68b4), 1.0)
    ran_frames += 1
    if ran_frames >= 240 and s.get(s.obj+0x68d0, 'f')[0] == 0.0:
        break

assert counters['native_sim'] == 0 and counters['native_interp'] == 0 and counters['native_apply'] == 0
assert counters['sweep'] > 100 and counters['thud'] >= 1
assert counters['setpos'] == ran_frames and counters['update'] >= 23 * ran_frames
assert s.word(imp_buf) == 0  # hit slot consumed cleanly

for i,pt in enumerate((0,1,2,4,5,7,8,10,11,13,14)):
    assert s.get(segs[i]+0x90,'3f') == s.get(pts[pt]+0x30,'3f')
    assert s.read(segs[i]+0x20,64)==s.read(segs[i]+0xb0,64)==s.read(segs[i]+0xf0,64)
    assert s.read(segs[i]+0xa0,16)==s.read(segs[i]+0x130,16)==s.read(segs[i]+0x140,16)
print('PASS live XPBD native segment origins and interpolation caches')
# Verify all 23 graphic frames have orthonormal localMat, untouched localPos, and proper flags
for g in range(23):
    fa = frame_ptrs[g]
    assert s.get(fa+0xb0, '3f') == local_pos_saved[g]
    assert s.word(fa+0xe0) & 0x40000014 == 0x40000014
    lm = s.get(fa+0x80, '16f')
    r0, r1 = lm[0:3], lm[4:7]
    assert abs(sum(x*x for x in r0) - 1.0) < 1e-4
    assert abs(sum(a*b for a, b in zip(r0, r1))) < 1e-4

assert s.get(actor_buf+0x30, '3f') == s.get(root_frame+0x70, '3f')
px, py, pz = s.get(pts[0]+0x30, '3f')
assert 0.05 <= py <= 0.28 and pz > 0.10
assert s.get(s.obj+0x68d0, 'f')[0] == 0.0  # settled asleep!
assert len(blood_calls) == 1 and s.read(s.obj + 0x6740, 1)[0] == 1
bpos, bnorm = blood_calls[0]
assert all(math.isfinite(v) for v in bpos + bnorm)
assert -0.15 <= bpos[1] <= 0.35 and bnorm[1] > 0.90

# Verify sleeping corpse wake on hit via 0x7b36c4!
s.put(imp_buf, 'I', pts[2])
s.put(imp_buf+0x10, '3f', 90.0, 15.0, 0.0)
s.put(imp_buf+0x20, 'ff', 0.25, 0.25)
invoke(wake_shot, 'III', root, root+0x30, 1)
assert s.get(s.obj+0x68d0, 'f')[0] == 1.0
for frm in range(30):
    invoke(interp, 'If', s.word(s.obj+0x68b4), 0.5)
    invoke(apply_model, 'If', s.word(s.obj+0x68b4), 1.0)
assert math.dist(s.get(pts[0]+0x30, '3f'), (px, py, pz)) > 0.01
for frm in range(150):
    invoke(interp, 'If', s.word(s.obj+0x68b4), 0.5)
    invoke(apply_model, 'If', s.word(s.obj+0x68b4), 1.0)
    if s.get(s.obj+0x68d0, 'f')[0] == 0.0:
        break
assert len(blood_calls) == 1
print('PASS Mode=3 native blood pool spawn via real 0x7B3C20 on settle (synced torso normal, c+0x6740=1, no duplicate on wake)')

# Verify initial fatal shot and mid-fall 2nd shot both consume cleanly into live XPBD and settle asleep
reset_frames_23(0.0)
s.put(s.obj + 0x6844, 'I', 0)
s.put(s.obj + 0x6744, 'I', 0)
s.put(s.obj + 0x6910, '3B', 0, 0, 0)
s.put(s.obj + 0x6914, 'i', -1)
s.put(s.obj + 0x63d0, '3f', 0.0, 0.0, 0.0)
s.write(imp_buf, bytes(0x180))
s.write(imp2_buf, bytes(0x60))
invoke(select_call, 'IIIII', 8, vec_buf, 0, 0, 0)
# Initial fatal bullet written by 0x7B341D right after 0x7B2F58
s.put(imp_buf, 'I', pts[2])
s.put(imp_buf+0x10, '3f', 18.0, 20.0, 35.0)
s.put(imp_buf+0x20, 'ff', 0.25, 0.25)
for _ in range(12):
    invoke(interp, 'If', s.word(s.obj+0x68b4), 0.5)
    invoke(apply_model, 'If', s.word(s.obj+0x68b4), 1.0)
assert s.word(imp_buf) == 0
# Mid-fall follow-up bullet is consumed cleanly into live XPBD
s.put(imp_buf, 'I', pts[2])
s.put(imp_buf+0x10, '3f', -55.0, 10.0, -45.0)
s.put(imp_buf+0x20, 'ff', 0.20, 0.20)
for _ in range(600):
    invoke(interp, 'If', s.word(s.obj+0x68b4), 0.5)
    invoke(apply_model, 'If', s.word(s.obj+0x68b4), 1.0)
    if s.get(s.obj+0x68d0, 'f')[0] == 0.0:
        break
assert s.word(imp_buf) == 0
py_after_2nd = s.get(pts[0]+0x30, '3f')[1]
assert 0.05 <= py_after_2nd <= 0.28 and s.get(s.obj+0x68d0, 'f')[0] == 0.0
print(f'PASS Mode=3 live XPBD consumes initial + mid-fall 2nd bullet cleanly to settled pose (y={py_after_2nd:.3f})')

# Verify static geometry hit + self-mount skip regression (HD2_SabreSquadron.RPT second-kill crash)
static_bsp = 0x248000
dyn_frame = 0x248200
owner_holder = 0x248400
s.write(static_bsp, bytes(0x100))
s.put(static_bsp + 0xEC, 'I', 0xBD69070E)  # Exact unmapped float value from crash register ECX
s.write(dyn_frame, bytes(0x100))
s.write(owner_holder, bytes(0x20))
s.put(dyn_frame + 0xEC, 'I', owner_holder)
s.put(s.obj + 0x6414, 'I', 0xDEADBEEF)

def run_sweep_case(flags, frame_ptr, owner_val, root_y, num_frames):
    reset_frames_23(root_y)
    s.put(s.obj + 0x6304, 'I', 0x210)  # set bit 0x10 matching crashed kill #2
    s.put(s.obj + 0x6844, 'I', 0)
    s.put(s.obj + 0x6744, 'I', 0)
    s.put(s.obj + 0x6910, '3B', 0, 0, 0)
    s.put(s.obj + 0x6914, 'i', -1)
    s.put(s.obj + 0x63d0, '3f', 0.0, 0.0, 0.0)
    s.write(imp_buf, bytes(0x180))
    s.write(imp2_buf, bytes(0x60))
    if owner_val is not None:
        s.put(owner_holder, 'I', owner_val)
    sweep_cfg['flags'] = flags
    sweep_cfg['frame'] = frame_ptr
    sweep_cfg['floor_y'] = 0.0
    invoke(select_call, 'IIIII', 8, vec_buf, 0, 0, 0)
    for _ in range(num_frames):
        invoke(interp, 'If', s.word(s.obj + 0x68b4), 0.5)
        invoke(apply_model, 'If', s.word(s.obj + 0x68b4), 1.0)
    return s.get(pts[0] + 0x30, '3f')[1]

# Case A: Static BSP hit (flags=0x22000005, bit 0x40 == 0) with c+0x6304&0x10 set must not deref BSP ptr
prev_sweeps = counters['sweep']
py_static = run_sweep_case(0x22000005, static_bsp, None, 0.0, 40)
assert counters['sweep'] > prev_sweeps + 20
assert py_static >= 0.05

# Case B: Dynamic I3D_frame hit (bit 0x40 == 1) matching c+0x6414 skips own mount cleanly
py_own = run_sweep_case(0x22000045, dyn_frame, 0xDEADBEEF, -0.75, 15)
assert py_own < 0.0

# Case C: Dynamic I3D_frame hit (bit 0x40 == 1) with different owner collides solidly
py_other = run_sweep_case(0x22000045, dyn_frame, 0xCAFEBABE, 0.0, 60)
assert py_other >= 0.05

# Case D: Dynamic I3D_frame hit (bit 0x40 == 1) with invalid/small ownerPtr (<0x10000) avoids crash
s.put(dyn_frame + 0xEC, 'I', 0x00000005)
py_bad = run_sweep_case(0x22000045, dyn_frame, None, 0.0, 20)
assert py_bad >= 0.05

s.put(s.obj + 0x6304, 'I', 0x200)
sweep_cfg['flags'] = (21 << 24) | 0x40
sweep_cfg['frame'] = 0
print('PASS static hit (flags=0x22000005) with c+0x6304&0x10 does not dereference BSP ptr; dynamic mount skip honors 0x40')

# Exercise the release calls with a stub for the native memory allocator.
released=[]
def release_stub(uc,addr,size,user):
    sp=uc.reg_read(UC_X86_REG_ESP)
    released.append((uc.reg_read(s.UC_X86_REG_ECX),s.word(sp+4)))
    uc.reg_write(UC_X86_REG_EIP,s.word(sp))
    uc.reg_write(UC_X86_REG_ESP,sp+8)
release_hook=s.u.hook_add(s.UC_HOOK_CODE,release_stub,begin=0x7c5600,end=0x7c5600)
s.u.ctl_flush_tb()
for site in (0x79c079,0x79c507,0x7c1219):
    run_sweep_case(0x22000005,static_bsp,None,0.0,1)
    n=counters['native_sim']
    invoke(sim100,'I',100)
    assert counters['native_sim']==n
    invoke(site,'I',segs[0])
    assert released[-1]==(s.obj,segs[0])
    invoke(sim100,'I',100)
    assert counters['native_sim']==n+1
s.u.hook_del(release_hook)
counters['native_sim']=0
run_sweep_case(0x22000005,static_bsp,None,0.0,1)
print('PASS all three release paths discard the old rig before address reuse')

# Verify vehicle / reduced rig gracefully delegates to native HD2 functions
s.put(s.obj+0x6844, 'I', 0x12345)
invoke(sim100, 'I', 100)
invoke(interp, 'If', s.word(s.obj+0x68b4), 0.5)
invoke(apply_model, 'If', s.word(s.obj+0x68b4), 1.0)
assert counters['native_sim'] == 1 and counters['native_interp'] == 1 and counters['native_apply'] == 1

for hk in rb_hooks:
    s.u.hook_del(hk)

# Verify Mode=3 native clip bypass (HybridPercent=0 strips canned base-game death clips)
pure_calls = []
def pure_rec(uc, addr, size, user):
    sp = uc.reg_read(UC_X86_REG_ESP)
    if addr == 0x7b40e0:
        pure_calls.append(('animate',))
        uc.reg_write(UC_X86_REG_EIP, s.word(sp))
        uc.reg_write(UC_X86_REG_ESP, sp + 4)
    else:
        mask, vec, anim, md, ctx = s.get(sp + 4, '5I')
        pure_calls.append(('select', mask, anim, md, ctx))
        uc.reg_write(UC_X86_REG_EIP, s.word(sp))
        uc.reg_write(UC_X86_REG_ESP, sp + 0x18)

pure_hooks = [
    s.u.hook_add(s.UC_HOOK_CODE, pure_rec, begin=0x7b0d70, end=0x7b0d70),
    s.u.hook_add(s.UC_HOOK_CODE, pure_rec, begin=0x7b40e0, end=0x7b40e0),
]
s.u.ctl_flush_tb()
features(hybrid=0)
s.put(s.obj + 0x6844, 'I', 0)
s.put(s.obj + 0x6912, 'B', 0)
s.put(s.obj + 0x6304, 'I', 0x210)  # infantry rifle-aim (bit 0x10) must NOT block pure ragdoll!
s.put(0x982100, 'B', 2)
s.put(actor_buf + 0xec, 'i', 0)
s.put(actor_buf + 0x11c, 'i', 1000)

pure_calls.clear()
invoke(select_call, 'IIIII', 8, vec_buf, clip, 0, 0)
assert pure_calls[-1] == ('select', 8, 0, 4, 0)
invoke(select_call, 'IIIII', 8, vec_buf, clip, 3, 0)
assert pure_calls[-1] == ('select', 8, 0, 4, 0)
invoke(select_call, 'IIIII', 8, vec_buf, clip, 2, 0)
assert pure_calls[-1] == ('select', 8, clip, 2, 0)

pure_calls.clear()
s.put(s.obj + 0x6744, 'I', clip)
s.put(s.obj + 0x6748, 'H', 0)
s.put(s.obj + 0x674c, 'I', 0)
invoke(animate, '')
assert ('animate',) not in pure_calls
assert pure_calls == [('select', 0x1000, 0, 4, 0)]
s.put(s.obj + 0x6744, 'I', 0)

for hk in pure_hooks:
    s.u.hook_del(hk)
print('PASS Mode=3 native clip bypass (strips base death clips at 0x74EC68 & 0x7A7AC7, preserves vehicle mode=2)')
print('PASS Mode=3 end-to-end Unicorn x86: 13 hooks, 17-RB XPBD, 23-bone FK/root sync, 0x718900 sweep, wake-on-shot & fallback!')
