"""Offline regression using an explicitly supplied copy of a quicksave. No writes."""
from pathlib import Path
import sys,re
sample=Path(sys.argv.pop(1)).read_bytes()
src=Path(__file__).with_name('integration.py').read_text()
exec(src.split('pose=[(0,0,0)')[0])
for entry in ls3d.DIRECTORY_ENTRY_EXPORT.symbols:
    for name,iat in [(b'?SetRot3@S_matrix',0x80f2d0),(b'?Slerp@S_quat',0x80f30c),(b'??DS_matrix@@',0x80f2e8)]:
        if entry.name and entry.name.startswith(name):
            s.put(iat,'I',ls3d_base+entry.address)
stream=0x1d0000
s.put(stream,'B',1)
s.put(config,'12I',3,40,35,12,1800,25,333,0,100,125,65,80)
for i,a in enumerate(segs):
    buf=0x1e0000+i*0x400
    s.put(a+0x1a8,'II',buf,buf+64)
def read_stream(uc,a,size,user):
    global cursor
    sp=uc.reg_read(UC_X86_REG_ESP)
    ret,_,dst,n=s.get(sp,'4I')
    assert 0<n<=64 and cursor+n<=len(sample)
    s.write(dst,sample[cursor:cursor+n])
    cursor+=n
    uc.reg_write(UC_X86_REG_ESP,sp+16)
    uc.reg_write(UC_X86_REG_EIP,ret)
s.u.hook_add(s.UC_HOOK_CODE,read_stream,begin=0x7e539e,end=0x7e539e)
def memory_writer(uc,a,size,user):
    sp=uc.reg_read(UC_X86_REG_ESP)
    ret,_,src,n=s.get(sp,'4I')
    assert 0<n<=64
    output.extend(s.read(src,n))
    uc.reg_write(UC_X86_REG_ESP,sp+16)
    uc.reg_write(UC_X86_REG_EIP,ret)
s.u.hook_add(s.UC_HOOK_CODE,memory_writer,begin=0x7e5392,end=0x7e5392)
count=0
def mat(a):
    return [s.get(a+16*i,'3f') for i in range(4)]
def error(a,b):
    return max(math.dist(x,y) for x,y in zip(a,b))
for m in re.finditer(struct.pack('<6I',5,22,9,12,13,7),sample):
    cursor=m.start()-388
    s.run(0x7c42a0,s.stop,'II',stream,segs[0])
    before=[mat(a+0x60) for a in segs]
    start=cursor
    invoke(0x7a18d9,'II',stream,root)
    end=cursor
    after=[mat(a+0x60) for a in segs]
    assert error(after[0],before[0])>.1
    assert math.dist(after[0][3],s.get(root+0x30,'3f'))<.0001
    for i,pt in enumerate([4,5,7,8,10,11,13,14],3):
        v=[b-a for a,b in zip(s.get(pts[pt]+0x30,'3f'),s.get(pts[pt+1]+0x30,'3f'))]
        assert math.dist(after[i][2],[x/math.hypot(*v) for x in v])<.08
    cursor=start
    invoke(0x7a18d9,'II',stream,root)
    assert end==cursor and after==[mat(a+0x60) for a in segs]
    for alpha in (0.,.5,1.):
        s.run(0x7ce0f0,s.stop,'If',segs[0],alpha)
        for i,a in enumerate(segs):
            err=error(mat(a+0x60),after[i])
            if err>.001:print(after[i],mat(a+0x60),s.get(a+0xa0,"4f"))
            assert err<.001,(i,err)
    s.run(0x7c5e20,s.stop,'I',segs[0])
    for i,bone in enumerate([22,8,6,17,19,16,18,10,2,11,3]):
        err=error(mat(s.obj+0x50+0x440*bone)[:3],before[i][:3])
        assert err<.005,(i,err)
    output=bytearray()
    s.put(stream+8,'B',1)
    s.run(0x7c3c90,s.stop,'II',stream,segs[0])
    s.run(0x7c4a70,s.stop,'II',stream,root)
    s.put(stream+8,'B',0)
    assert len(output)==end-(m.start()-388)
    original=sample
    sample=bytes(output)
    cursor=0
    s.run(0x7c42a0,s.stop,'II',stream,segs[0])
    invoke(0x7a18d9,'II',stream,root)
    assert cursor==len(sample)
    s.run(0x7ce0f0,s.stop,'If',segs[0],.37)
    assert all(error(mat(a+0x60),after[i])<.001 for i,a in enumerate(segs))
    sample=original
    count+=1
    print('PASS native read, conversion, repeat, interpolation bone reconstruction and memory round trip',count)
assert count
