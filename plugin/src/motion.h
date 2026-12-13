#pragma once
#include <stdint.h>
#include <math.h>

namespace motion {
struct Config {
    int mode, body, arms, rebound, restMs, handDrag, seed, trace, inertia;
    int gravity, hitForce, groundFriction;
};
struct Vec { float x, y, z; };
inline Vec operator+(Vec a, Vec b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
inline Vec operator-(Vec a, Vec b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
inline Vec operator*(Vec a, float s) { return {a.x*s,a.y*s,a.z*s}; }
inline float dot(Vec a, Vec b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec cross(Vec a, Vec b) {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
inline bool valid(Vec a) {
    return fabsf(a.x)<100000.f && fabsf(a.y)<100000.f && fabsf(a.z)<100000.f;
}
inline Vec limit(Vec v, float max) {
    float q=dot(v,v);
    return q>max*max ? v*(max/sqrtf(q)) : v;
}
inline float clampf(float x, float lo, float hi) {
    return x<lo ? lo : x>hi ? hi : x;
}
enum HitZone : uint8_t {
    HIT_UNKNOWN = 0,
    HIT_HEAD    = 1,
    HIT_TORSO   = 2,
    HIT_ARM_A   = 3,
    HIT_ARM_B   = 4,
    HIT_LEG_A   = 5,
    HIT_LEG_B   = 6,
    HIT_BLAST   = 7
};
inline HitZone classifyHit(uint32_t mask) {
    if (mask&0x4000u) return HIT_BLAST;
    if (mask&1u) return HIT_HEAD;
    if (mask&16u) return HIT_LEG_A;
    if (mask&32u) return HIT_LEG_B;
    if (mask&2u) return HIT_ARM_A;
    if (mask&4u) return HIT_ARM_B;
    if (mask&8u) return HIT_TORSO;
    return HIT_UNKNOWN;
}
struct Sample {
    Vec pos, prev, normal;
    bool present, contact;
};
enum Archetype : uint8_t {
    ARCH_BUCKLE = 0,
    ARCH_TWIST = 1,
    ARCH_STUMBLE = 2,
    ARCH_FOLD = 3,
    ARCH_LIMP = 4
};
struct Profile {
    Vec body, shoulder[2], hip[2];
    Vec kneePush[2];   // extra buckle/tuck velocity in body frame (right, up<=0, fwd)
    Vec torsoCurl;     // extra chest/head curl velocity in body frame (right, up<=0, fwd)
    uint8_t archetype;
    float asymmetry;   // -1..+1 left/right bias
};
struct Random {
    uint32_t state;
    float signedUnit() {
        state ^= state<<13;
        state ^= state>>17;
        state ^= state<<5;
        return float(state>>8)*(1.f/8388608.f)-1.f;
    }
    float unit01() { return 0.5f*(signedUnit()+1.f); }
    Vec axis() { return limit({signedUnit(),signedUnit(),signedUnit()},1.f); }
};
inline Profile generate(uint32_t seed, const Config& cfg) {
    Random r{seed ? seed : 1};
    r.signedUnit();
    Profile p{};
    p.archetype=uint8_t((r.state>>3)%5);
    p.asymmetry=r.signedUnit();
    float bodyScale=cfg.body*.018f;
    float armScale=cfg.arms*.028f;
    float hipScale=cfg.body*.024f;
    float kneeScale=cfg.body*.016f;
    float curlScale=cfg.body*.014f;
    float sign=p.asymmetry>=0.f ? 1.f : -1.f;
    p.body=r.axis()*bodyScale;
    p.shoulder[0]=r.axis()*armScale;
    p.shoulder[1]=r.axis()*armScale;
    p.hip[0]=r.axis()*hipScale;
    p.hip[1]=r.axis()*hipScale;
    if (cfg.body==0 && cfg.arms==0) return p;

    switch (p.archetype) {
        case ARCH_BUCKLE: {
            p.body=p.body*.70f;
            p.body.y*=.40f;
            float s0=.65f+.55f*r.unit01();
            float s1=.65f+.55f*r.unit01();
            p.kneePush[0]={(.22f*p.asymmetry-.18f)*kneeScale*s0, -.35f*kneeScale*s0, .90f*kneeScale*s0};
            p.kneePush[1]={(.22f*p.asymmetry+.18f)*kneeScale*s1, -.35f*kneeScale*s1, .90f*kneeScale*s1};
            p.torsoCurl={.30f*p.asymmetry*curlScale, -.55f*curlScale, .75f*curlScale};
            break;
        }
        case ARCH_TWIST: {
            float yaw=(.55f+.45f*r.unit01())*bodyScale*sign;
            p.body.y=yaw;
            p.body.x*=.55f;
            p.body.z*=.55f;
            p.hip[0].y-=sign*hipScale*.40f;
            p.hip[1].y+=sign*hipScale*.25f;
            p.kneePush[0]={-.15f*sign*kneeScale, -.20f*kneeScale, .35f*kneeScale};
            p.kneePush[1]={+.15f*sign*kneeScale, -.20f*kneeScale, .35f*kneeScale};
            p.torsoCurl={.45f*sign*curlScale, -.30f*curlScale, .35f*curlScale};
            break;
        }
        case ARCH_STUMBLE: {
            p.body=r.axis()*(1.05f*bodyScale);
            p.body.y*=.50f;
            int kick=(p.asymmetry>=0.f) ? 1 : 0;
            p.hip[kick]=r.axis()*(1.15f*hipScale);
            p.hip[1-kick]=r.axis()*(.45f*hipScale);
            p.kneePush[kick]={.40f*sign*kneeScale, -.15f*kneeScale, .70f*kneeScale};
            p.kneePush[1-kick]={-.18f*sign*kneeScale, -.25f*kneeScale, .30f*kneeScale};
            p.shoulder[kick]=p.shoulder[kick]*1.15f;
            p.torsoCurl={.45f*sign*curlScale, -.25f*curlScale, .45f*curlScale};
            break;
        }
        case ARCH_FOLD: {
            p.body=p.body*.60f;
            p.torsoCurl={.25f*p.asymmetry*curlScale, -.65f*curlScale, .95f*curlScale};
            p.kneePush[0]={.20f*kneeScale, -.30f*kneeScale, .85f*kneeScale};
            p.kneePush[1]={-.20f*kneeScale, -.30f*kneeScale, .75f*kneeScale};
            p.shoulder[0]=p.shoulder[0]*.85f;
            p.shoulder[1]=p.shoulder[1]*.85f;
            break;
        }
        default: { // ARCH_LIMP
            p.body=p.body*.60f;
            float leftMul=p.asymmetry>=0.f ? 1.20f : .65f;
            float rightMul=2.f-leftMul;
            p.shoulder[0]=p.shoulder[0]*leftMul;
            p.shoulder[1]=p.shoulder[1]*rightMul;
            p.hip[0]=p.hip[0]*rightMul;
            p.hip[1]=p.hip[1]*leftMul;
            p.kneePush[0]={0.f, -.20f*kneeScale, .25f*kneeScale};
            p.kneePush[1]={0.f, -.20f*kneeScale, .25f*kneeScale};
            p.torsoCurl={.35f*p.asymmetry*curlScale, -.60f*curlScale, .35f*curlScale};
            break;
        }
    }
    return p;
}
inline Vec orientLocal(const Sample* points, Vec local) {
    if (!points[0].present || !points[2].present || !points[4].present || !points[7].present ||
        !valid(points[0].pos) || !valid(points[2].pos) ||
        !valid(points[4].pos) || !valid(points[7].pos))
        return local;
    Vec up=points[2].pos-points[0].pos;
    Vec across=points[7].pos-points[4].pos;
    float uq=dot(up,up), aq=dot(across,across);
    if (uq<1.e-4f || aq<1.e-4f) return local;
    up=up*(1.f/sqrtf(uq));
    across=across*(1.f/sqrtf(aq));
    Vec fwd=cross(across,up);
    float fq=dot(fwd,fwd);
    if (fq<1.e-4f) return local;
    fwd=fwd*(1.f/sqrtf(fq));
    Vec right=cross(up,fwd);
    return right*local.x + up*local.y + fwd*local.z;
}
inline Vec archetypeKick(const Profile& profile, const Sample* points, int i) {
    if (i<0 || i>=16 || !points[0].present || !valid(points[0].pos)) return {};
    Vec rel=points[i].pos-points[0].pos;
    if (dot(rel,rel)>6.25f) return {};
    Vec v=cross(profile.body,rel);
    int armSide=(i==5 || i==6) ? 0 : (i==8 || i==9) ? 1 : -1;
    if (armSide>=0) {
        const Sample& shoulder=points[4+3*armSide];
        if (shoulder.present && valid(shoulder.pos)) {
            Vec arm=points[i].pos-shoulder.pos;
            if (dot(arm,arm)<2.25f) v=v+cross(profile.shoulder[armSide],arm);
        }
    }
    int legSide=(i==11 || i==12) ? 0 : (i==14 || i==15) ? 1 : -1;
    if (legSide>=0) {
        const Sample& hip=points[10+3*legSide];
        if (hip.present && valid(hip.pos)) {
            Vec leg=points[i].pos-hip.pos;
            if (dot(leg,leg)<2.25f) v=v+cross(profile.hip[legSide],leg);
        }
    }
    if (i==11 || i==14)
        v=v+orientLocal(points,profile.kneePush[i==14 ? 1 : 0]);
    if (i==2 || i==3)
        v=v+orientLocal(points,profile.torsoCurl)*(i==3 ? 1.15f : .75f);
    return v;
}
// Return true only if three floats at P+0x40 need to change.
inline bool modify(const Config& cfg, const Profile& profile, const Sample* points,
                   int i, float h, float age, Vec& result) {
    const Sample& p=points[i];
    if (cfg.mode!=2 || !p.present || !(h>=.01f && h<=.04f) ||
        !valid(p.pos) || !valid(p.prev)) return false;
    Vec d=p.pos-p.prev;
    if (dot(d,d)>1600.f*h*h) return false;
    Vec change{};
    if (!p.contact && age==0.f && points[0].present && valid(points[0].pos)) {
        Vec rel=p.pos-points[0].pos;
        if (dot(rel,rel)>6.25f) return false;
        Vec v=archetypeKick(profile,points,i);
        if (points[0].contact) v=v*.35f;
        // Never fling arms upward at t=0.
        if ((i==5 || i==6 || i==8 || i==9) && v.y>.35f) v.y=.35f;
        // Preserve the starting translation by default. Apply the same
        // horizontal adjustment to all free points, based on the pelvis.
        if (cfg.inertia!=100 && valid(points[0].prev) && !points[0].contact) {
            Vec travel=points[0].pos-points[0].prev;
            travel.y=0.f;
            if (dot(travel,travel)<=100.f*h*h)
                v=v+limit(travel*((cfg.inertia-100)*.01f/h),1.8f);
        }
        change=limit(v,1.8f)*h;
    } else if (p.contact && valid(p.normal) && p.normal.y>.3f) {
        float q=dot(p.normal,p.normal);
        if (!(q>.95f && q<1.05f)) return false;
        Vec n=p.normal*(1.f/sqrtf(q));
        float vn=dot(d,n);
        // Only attenuate incoming motion. Let the game apply its own material.
        if (vn<0) change=n*(vn*((cfg.rebound-100)*.01f));
        float tangDrag=0.f;
        if (cfg.groundFriction>0 && n.y>.50f && vn<=.05f*h)
            tangDrag+=clampf(cfg.groundFriction*.006f,0.f,.55f);
        // Optional brief friction on an already supported, slow-moving hand.
        if (cfg.handDrag && (i==6 || i==9) && age<.6f && n.y>.55f &&
            vn<=0 && vn>-1.5f*h && dot(d,d)<4.f*h*h)
            tangDrag+=cfg.handDrag*.12f*h*(1.f-age/.6f);
        if (tangDrag>0.f) {
            tangDrag=clampf(tangDrag,0.f,.85f);
            change=change-(d-n*vn)*tangDrag;
        }
    }
    if (!(dot(change,change)>1.e-16f)) return false;
    result=p.prev-change;
    return valid(result);
}

inline bool isNaNLimit(float f) { return isnan(f); }
inline float clampLimit(float f) { return f<-.96f ? -.96f : f>.96f ? .96f : f; }
struct SegLimits {
    float weight;
    float minB[3], sqrtB[3], maxD[3], sqrtD[3];
};
inline void varySegment(int slot, uint32_t seed, int variety, uint8_t archetype,
                        const SegLimits& base, SegLimits& out) {
    out=base;
    if (variety<=0 || slot<0 || slot>=11) return;
    float v=clampf(variety*.01f,0.f,1.f);
    uint32_t mixed=seed ^ uint32_t((slot+1)*0x9e3779b9u) ^ uint32_t((archetype+1)*0x85ebca6bu);
    Random r{mixed ? mixed : 1};
    r.signedUnit();
    if (isfinite(base.weight) && base.weight>0.f)
        out.weight=clampf(base.weight*(1.f+r.signedUnit()*.25f*v),.5f,3.5f);

    float foldBias=(archetype==ARCH_FOLD || archetype==ARCH_BUCKLE) ? .10f*v : 0.f;
    switch (slot) {
        case 1: // spine: p1->p2
            if (!isNaNLimit(out.minB[0])) out.minB[0]-=.18f*r.unit01()*v;
            if (!isNaNLimit(out.maxD[0])) out.maxD[0]+=.18f*r.unit01()*v;
            if (!isNaNLimit(out.minB[2]))
                out.minB[2]=(.05f+.29f*r.unit01()-foldBias)*v + out.minB[2]*(1.f-v);
            break;
        case 2: // neck: p2->p3
            if (!isNaNLimit(out.minB[2]))
                out.minB[2]=(.35f+.33f*r.unit01()-foldBias)*v + out.minB[2]*(1.f-v);
            break;
        case 3: // upper arm A: p4->p5 (allow crossing chest: maxD.x > 0)
            if (!isNaNLimit(out.maxD[0])) out.maxD[0]+=(.08f+.34f*r.unit01())*v;
            if (!isNaNLimit(out.maxD[1])) out.maxD[1]+=r.signedUnit()*.15f*v;
            if (!isNaNLimit(out.maxD[2]))
                out.maxD[2]=(.62f+.30f*r.unit01())*v + out.maxD[2]*(1.f-v);
            break;
        case 4: // forearm A: p5->p6
            if (!isNaNLimit(out.minB[0])) out.minB[0]-=.18f*r.unit01()*v;
            if (!isNaNLimit(out.minB[2]))
                out.minB[2]=(-.58f-.30f*r.unit01()-foldBias*.4f)*v + out.minB[2]*(1.f-v);
            if (!isNaNLimit(out.maxD[1]))
                out.maxD[1]=(.05f+.21f*r.unit01())*v + out.maxD[1]*(1.f-v);
            break;
        case 5: // upper arm B: p7->p8 (independent RNG, mirror)
            if (!isNaNLimit(out.minB[0])) out.minB[0]-=(.08f+.34f*r.unit01())*v;
            if (!isNaNLimit(out.maxD[1])) out.maxD[1]+=r.signedUnit()*.15f*v;
            if (!isNaNLimit(out.maxD[2]))
                out.maxD[2]=(.62f+.30f*r.unit01())*v + out.maxD[2]*(1.f-v);
            break;
        case 6: // forearm B: p8->p9
            if (!isNaNLimit(out.maxD[0])) out.maxD[0]+=.18f*r.unit01()*v;
            if (!isNaNLimit(out.minB[2]))
                out.minB[2]=(-.58f-.30f*r.unit01()-foldBias*.4f)*v + out.minB[2]*(1.f-v);
            if (!isNaNLimit(out.maxD[1]))
                out.maxD[1]=(.05f+.21f*r.unit01())*v + out.maxD[1]*(1.f-v);
            break;
        case 7: // thigh A: p10->p11
            if (!isNaNLimit(out.minB[0]))
                out.minB[0]=(-.68f+.30f*r.unit01())*v + out.minB[0]*(1.f-v);
            if (!isNaNLimit(out.maxD[0])) out.maxD[0]+=.22f*r.unit01()*v;
            if (!isNaNLimit(out.maxD[2])) out.maxD[2]+=(.18f+.35f*r.unit01())*v + foldBias;
            break;
        case 8: // shin A: p11->p12 (keep maxD.y == 0 hinge-safe)
            if (!isNaNLimit(out.minB[0])) out.minB[0]=-.06f*r.unit01()*v + out.minB[0]*(1.f-v);
            if (!isNaNLimit(out.maxD[0])) out.maxD[0]=.06f*r.unit01()*v + out.maxD[0]*(1.f-v);
            if (!isNaNLimit(out.minB[2]))
                out.minB[2]=(-.94f+.16f*r.unit01()-foldBias*.4f)*v + out.minB[2]*(1.f-v);
            break;
        case 9: // thigh B: p13->p14 (independent RNG)
            if (!isNaNLimit(out.minB[0])) out.minB[0]-=.22f*r.unit01()*v;
            if (!isNaNLimit(out.maxD[0]))
                out.maxD[0]=(.38f+.30f*r.unit01())*v + out.maxD[0]*(1.f-v);
            if (!isNaNLimit(out.maxD[2])) out.maxD[2]+=(.18f+.35f*r.unit01())*v + foldBias;
            break;
        case 10: // shin B: p14->p15 (keep maxD.y == 0 hinge-safe)
            if (!isNaNLimit(out.minB[0])) out.minB[0]=-.06f*r.unit01()*v + out.minB[0]*(1.f-v);
            if (!isNaNLimit(out.maxD[0])) out.maxD[0]=.06f*r.unit01()*v + out.maxD[0]*(1.f-v);
            if (!isNaNLimit(out.minB[2]))
                out.minB[2]=(-.94f+.16f*r.unit01()-foldBias*.4f)*v + out.minB[2]*(1.f-v);
            break;
        default:
            break;
    }

    for (int a=0;a<3;++a) {
        bool hasB=!isNaNLimit(out.minB[a]);
        bool hasD=!isNaNLimit(out.maxD[a]);
        if (hasB) out.minB[a]=clampLimit(out.minB[a]);
        if (hasD) out.maxD[a]=clampLimit(out.maxD[a]);
        if (hasB && hasD && out.minB[a]>out.maxD[a]) {
            float mid=.5f*(out.minB[a]+out.maxD[a]);
            out.minB[a]=mid;
            out.maxD[a]=mid;
        }
        if (hasB) out.sqrtB[a]=sqrtf(1.f-out.minB[a]*out.minB[a]);
        if (hasD) out.sqrtD[a]=sqrtf(1.f-out.maxD[a]*out.maxD[a]);
    }
}
}
