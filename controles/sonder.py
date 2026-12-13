"""Contrôles x86 en mémoire sur le client GOG identifié, sans Wine ni écriture du jeu."""
from hashlib import sha256
from pathlib import Path
import math
import json
import struct
import sys
import pefile
from unicorn import Uc, UC_ARCH_X86, UC_MODE_32, UC_HOOK_CODE
from unicorn.x86_const import (UC_X86_REG_EAX, UC_X86_REG_ESP, UC_X86_REG_ECX,
                               UC_X86_REG_EIP, UC_X86_REG_FPCW)

EXE = Path.home() / ('Games/gog/hidden-dangerous-2-courage-under-fire/drive_c/'
                     'GOG Games/Hidden and Dangerous 2/HD2_SabreSquadron.exe')
DIGEST = '1eebde4710f800f712a05b1ecee2ba862c144f478df89b58e54c912e857ee78c'
obj, stack, stop = 0x120000, 0x110000, 0x101000
u = Uc(UC_ARCH_X86, UC_MODE_32)
u.mem_map(0x400000, 0x800000)
u.mem_map(0x100000, 0x200000)
read, write = u.mem_read, u.mem_write

def get(a, fmt='I'):
    return struct.unpack('<'+fmt, read(a, struct.calcsize('<'+fmt)))

def word(a):
    return get(a)[0]

def put(a, fmt, *values):
    write(a, struct.pack('<'+fmt, *values))

def run(a, end=stop, args='', *values):
    put(stack, 'I'+args, end, *values)
    u.reg_write(UC_X86_REG_ESP, stack)
    u.reg_write(UC_X86_REG_ECX, obj)
    u.reg_write(UC_X86_REG_FPCW, 0x37f)
    u.emu_start(a, end, timeout=15000000)
    if u.reg_read(UC_X86_REG_EIP) != end:
        raise RuntimeError('Arrêt inattendu')

def load(path):
    data = path.read_bytes()
    if sha256(data).hexdigest() != DIGEST:
        raise ValueError('Version du jeu différente, analyse interrompue')
    write(0x400000, pefile.PE(data=data).get_memory_mapped_image())
    # Arrêt avant la résolution des imports. Aucune API de l’hôte.
    run(0xbba950, 0xbbaa6e)

def rig():
    # Géométrie synthétique. Conserver les constructeurs et les écritures
    # de paramètres, remplacer les allocations et les accès à la scène.
    heap = 0x160000
    axes, binds = {}, {}
    def stub(uc, a, size, user):
        nonlocal heap
        sp = uc.reg_read(UC_X86_REG_ESP)
        x, y, z = get(sp+4, 'III')
        if a in (0x7e53c2, 0x7e566f):
            uc.reg_write(UC_X86_REG_EAX, heap)
            heap += (x+15) & ~15
            n = 0
        elif a == 0x7e5320:
            put(x, '16f', *(float(i%5 == 0) for i in range(16)))
            n = 1
        elif a == 0x7c5740:
            axes[x] = [y, z]
            binds[x] = []
            put(x+0x184, 'fff', 1, 0, .2)
            n = 6
        else:
            binds[x].append(y)
            n = 2
        uc.reg_write(UC_X86_REG_ESP, sp+4+4*n)
        uc.reg_write(UC_X86_REG_EIP, word(sp))
    handles = [u.hook_add(UC_HOOK_CODE, stub, begin=a, end=a)
               for a in (0x7e53c2, 0x7e566f, 0x7e5320, 0x7c5740, 0x7c5a80)]
    run(0x7c11f0, 0x7c2564, 'I', 0)
    for h in handles:
        u.hook_del(h)
    seg = get(obj+0x6848,'11I')
    pts = get(obj+0x6874,'16I')
    def idx(seq, a):
        return seq.index(a) if a else None
    def triplet(a):
        return [None if math.isnan(v) else round(v,5) for v in get(a,'3f')]
    segments = [dict(id=i, parent=idx(seg,word(a+4)), axe=axes[a], noeuds=binds[a],
                     points=[idx(pts,k) for k in get(a+0x1f0,'2I')],
                     seuils_B=triplet(a+0x1b0), seuils_D=triplet(a+0x1d0),
                     facteur_184=round(get(a+0x184,'f')[0],5),
                     facteur_18c=round(get(a+0x18c,'f')[0]*5,5),
                     coef_198=get(a+0x198,'f')[0]) for i,a in enumerate(seg)]
    points = [dict(id=i, parent=idx(pts,word(a+0x14)),
                   segments=[idx(seg,k) for k in get(a+4,'4I') if k])
              for i,a in enumerate(pts)]
    assert len(set(seg)) == 11 and len(set(pts)) == 16 and sum(len(binds[a]) for a in seg)==23
    names = [bytes(read(0x816d18+12*i, 8)).split(b'\0')[0].decode('ascii') for i in range(23)]
    for segm in segments:
        segm['noms'] = [names[k] for k in segm['noeuds']]
    return segments, points

def free_point():
    p = 0x140000
    out=[]
    for vy, special, n in [(0,0,0),(3,0,0),(3,1,0),(30,0,0),(-30,0,0),(3,0,4)]:
        write(p,bytes(0x160))
        put(obj+0x68c0,'3f',0,-9,0)
        put(obj+0x68d0,'f',1)
        put(obj+0x6910,'3B',n,0,special)
        put(p+0x30,'3f',0,0,0)
        put(p+0x40,'3f',0,-vy*.02,0)
        run(0x7c7e50,stop,'If',p,.02)
        y, v = get(p+0x34,'f')[0], get(p+0x74,'f')[0]
        expected = min(20,vy*(.9 if special else 1)-9*.02)*(1-.0375*n)
        assert abs(v-expected)<1e-5 and abs(y-.02*v)<1e-6
        out.append(dict(vy_entree=vy,flag_6912=special,compteur_6910=n,
                        vy_sortie=round(v,5),y_sortie=round(y,7)))
    return out

def cadence():
    """Conserver le pilote et neutraliser ses appels pour compter les passes."""
    flags = 0x150000
    put(obj+4,'I',flags)
    counts={}
    def skip(uc,a,size,user):
        sp = uc.reg_read(UC_X86_REG_ESP)
        counts.setdefault(a,[]).append(word(obj+0x68fc))
        uc.reg_write(UC_X86_REG_ESP,sp+4+4*argc[a])
        uc.reg_write(UC_X86_REG_EIP,word(sp))
    argc = {0x7cdb90:1,0x7c7e50:2,0x7c8540:3,0x7c8f70:2,0x7cbf40:0,
            0x7cc1b0:1,0x7cd690:1}
    hooks=[u.hook_add(UC_HOOK_CODE,skip,begin=a,end=a) for a in argc]
    u.ctl_flush_tb()
    result=[]
    for mask,n in [(0,6),(16,6),(32,5),(64,5),(128,4),(256,4),(512,3),(1008,3)]:
        counts.clear()
        put(flags+0x22c,'I',mask)
        run(0x7c7c40,stop,'I',100)
        h = get(obj+0x68f8,'f')[0]
        passes=counts[0x7cc1b0]
        assert len(counts[0x7c7e50])==n and abs(h-.1/n)<1e-7
        assert passes==[i for i in range(n) if i%2 or i==n-1]
        result.append(dict(masque=hex(mask), N=n, h=h, contacts=passes))
    for handle in hooks:
        u.hook_del(handle)
    return result

def distribution():
    """Utiliser le générateur du jeu avec un état local artificiel."""
    pts=get(obj+0x6874,'16I')
    buf,vec,tls=0x200000,0x201000,0x202000
    put(obj+0x68e0,'I',buf)
    put(vec,'4f',1,0,0,0)
    def thread(uc,a,size,user):
        sp=uc.reg_read(UC_X86_REG_ESP)
        uc.reg_write(UC_X86_REG_EAX,tls)
        uc.reg_write(UC_X86_REG_ESP,sp+4)
        uc.reg_write(UC_X86_REG_EIP,word(sp))
    hook=u.hook_add(UC_HOOK_CODE,thread,begin=0x7eb511,end=0x7eb511)
    out=[]
    for mask in [1,2,4,8,16,32,0,3]:
        write(buf,bytes(0x180))
        put(tls+0x14,'I',1)
        run(0x7b36d0,stop,'III',mask,vec,250)
        weights={pts.index(word(k)): round(get(k+16,'f')[0],6)
                 for k in range(buf,buf+0x180,0x30) if word(k)}
        out.append(dict(masque=hex(mask),repartition=weights))
    u.hook_del(hook)
    assert [sorted(r['repartition']) for r in out] == [
        [2,3], [5,6], [8,9], [0,1,2], [11,12], [14,15], [1], [1]]
    assert all(abs(sum(r['repartition'].values())-1)<1e-5 for r in out)
    return out

def rest():
    """Un point racine, normale verticale, contact et vitesse imposés."""
    p=0x140000
    put(obj+0x6740,'B',1)
    put(obj+0x6912,'B',0)
    put(obj+0x68f8,'f',.02)
    out=[]
    for q,vy,t in [(.9,0,-1),(.8,0,-1),(.8,1,-1),(.8,0,1)]:
        write(p,bytes(0x160))
        put(p+0x24,'f',q)
        put(p+0x74,'f',vy)
        put(p+0x124,'f',1)
        put(p+0x158,'B',1)
        put(obj+0x68d0,'f',.9)
        put(obj+0x68ec,'ff',t,4)
        run(0x7cd690,stop,'I',p)
        out.append(dict(q=q,vy=vy,minuteur=t,q_apres=round(get(p+0x24,'f')[0],6),
                        facteur_apres=round(get(obj+0x68d0,'f')[0],6)))
    assert [r['facteur_apres'] for r in out] == [.91,.879,.879,.9]
    return out

def contact():
    """Un contact déjà signalé. Ni scène 3D, ni détection des collisions."""
    p=0x140000
    put(obj+0x68c0,'3f',0,0,0)
    put(obj+0x68d0,'f',1)
    put(obj+0x6910,'3B',0,0,0)
    out=[]
    for code,e in [(0,1), (11,.5), (21,.25), (31,.75)]:
        for vx,vy in [(2,-3),(0,-3),(2,3)]:
            write(p,bytes(0x160))
            put(p+0x24,'f',1)
            put(p+0x40,'3f',-vx*.02,-vy*.02,0)
            put(p+0x124,'f',1)
            put(p+0x154,'IB',code,1)
            run(0x7c7e50,stop,'If',p,.02)
            assert abs(get(p+0x74,"f")[0] - (vy if vy>0 else -e*vy))<1e-5
            out.append(dict(code=code,entree=[vx,vy],
                            sortie=[round(v,5) for v in get(p+0x70,'2f')]))
    return out

def lengths():
    """Correction locale de longueur, axe +X. NaN signale une sortie intacte."""
    a,b,c=0x210000,0x211000,0x212000
    put(a+0x184,'f',1)
    put(a+0x200,'3f',1,0,0)
    out=[]
    for length in (1,1.0005,1.002,1.2,.8):
        put(a+0x270,'f',length)
        put(b,'f',math.nan)
        put(c,'f',math.nan)
        run(0x7ca7f0,stop,'III',a,b,c)
        values=[get(k,'f')[0] for k in (b,c)]
        if abs(length-1)<.001:
            assert all(math.isnan(x) for x in values)
        else:
            assert abs(values[0]-(length-1)/2)<1e-6 and values[0]==-values[1]
        out.append(dict(longueur=length, corrections=[None if math.isnan(x) else round(x,6) for x in values]))
    return out

def weighted():
    """Combiner deux corrections à un point commun, avec ou sans appui."""
    p,a,b=0x140000,0x210000,0x211000
    put(obj+0x6874,'16I',p,*([0]*15))
    put(a+0x198,'f',2)
    put(b+0x198,'f',1)
    out=[]
    for active,flag in [(0,0),(1,0),(1,1)]:
        write(p,bytes(0x160))
        put(p+4,'2I',a,b)
        put(p+0xa0,'3f',3,0,0)
        put(p+0xb0,'3f',0,-3,0)
        put(p+0x124,'f',1)
        put(p+0x158,'B',flag)
        put(obj+0x6911,'B',active)
        run(0x7cbf40)
        delta=get(p+0x30,'3f')
        assert delta==(2,0 if active and flag else -1,0)
        out.append(dict(passe_contacts=active,appui=flag,deplacement=delta))
    return out

if __name__ == '__main__':
    load(Path(sys.argv[1]) if len(sys.argv)>1 else EXE)
    s,p = rig()
    print(json.dumps(dict(sha256=DIGEST, segments=s, points=p, tests=free_point(),
                          cadence=cadence(), distribution=distribution(), repos=rest(),
                          contact=contact(), longueurs=lengths(),
                          ponderation=weighted()),
                     indent=2, allow_nan=False))
