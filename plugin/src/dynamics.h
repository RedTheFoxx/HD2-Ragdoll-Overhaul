#pragma once
#include "motion.h"

namespace motion {
// Times in seconds, distances in game units. No pointers to game memory.
struct Options {
    int hybrid, handoff, carry, resistance, relaxMs;
    int grip, holdMs, reactions, strength, reactionMs, jointVariety;
    int euphoria, footPlantMs;
};
struct Grip {
    Vec anchor, normal;
    float elapsed, lost;
    int hand;  // 0 = available, 6/9 = holding, -1 = spent
};
struct Transfer {
    Vec velocity[16];
    unsigned mask;
};
struct FootAnchor {
    Vec pos;
    float elapsed, duration;
    bool active, spent;
};
struct Dynamics {
    Grip grip;
    Transfer transfer;
    FootAnchor foot[2]; // 0 = footA (p12), 1 = footB (p15)
    Vec hitDir;         // normalized impact direction
    float braceHeld[2]; // duration handA/handB braced ground impact
    unsigned pattern;
    uint8_t hitZone;
    bool reacted, stopped;
};
inline float unit(float x) { return x<0 ? 0 : x>1 ? 1 : x; }
inline float smooth(float x) {
    x=unit(x);
    return x*x*(3.f-2.f*x);
}
inline bool usable(const Sample& p, float h) {
    if (!p.present || !valid(p.pos) || !valid(p.prev)) return false;
    Vec d=p.pos-p.prev;
    return dot(d,d)<=1600.f*h*h;
}
inline Vec velocity(const Sample& p,float h) { return (p.pos-p.prev)*(1.f/h); }
inline float supportComp(unsigned supportCount) {
    float n=float(supportCount<16u ? supportCount : 16u);
    float keep=1.f-.0375f*n;
    return 1.f/(keep<.35f ? .35f : keep);
}
inline bool gripNormalOk(const Sample& p) {
    float q=dot(p.normal,p.normal);
    return p.contact && valid(p.normal) && p.normal.y>-.25f && q>.95f && q<1.05f;
}
inline bool chain(const Sample* p,int hand,float h) {
    if (!usable(p[hand],h) || !usable(p[hand-1],h) || !usable(p[hand-2],h)) return false;
    Vec a=p[hand-1].pos-p[hand-2].pos, b=p[hand].pos-p[hand-1].pos;
    return dot(a,a)>.0025f && dot(a,a)<.49f && dot(b,b)>.0025f && dot(b,b)<.49f;
}
inline bool bodyBasis(const Sample* p, Vec& right, Vec& up, Vec& fwd) {
    if (p[0].present && p[2].present && p[4].present && p[7].present &&
        valid(p[0].pos) && valid(p[2].pos) && valid(p[4].pos) && valid(p[7].pos)) {
        Vec u=p[2].pos-p[0].pos;
        Vec ac=p[7].pos-p[4].pos;
        float uq=dot(u,u), aq=dot(ac,ac);
        if (uq>1.e-4f && aq>1.e-4f) {
            up=u*(1.f/sqrtf(uq));
            Vec across=ac*(1.f/sqrtf(aq));
            Vec f=cross(across,up);
            float fq=dot(f,f);
            if (fq>1.e-4f) {
                fwd=f*(1.f/sqrtf(fq));
                right=cross(up,fwd);
                return true;
            }
        }
    }
    right={1,0,0};
    up={0,1,0};
    fwd={0,0,1};
    return false;
}
inline Vec applyPointPD(const Sample& pt,const Sample& pivotPt,Vec target,float h,
                        float kp,float kd,float maxAcc,float liftAcc,float weight,
                        float comp,Vec curDv,Vec* dvPivot) {
    Vec delta=target-pt.pos;
    if (dot(delta,delta)>4.f) return {};
    Vec vi=velocity(pt,h);
    Vec rel=vi-velocity(pivotPt,h);
    Vec acc=limit(delta*kp-rel*kd,maxAcc);
    bool grounded=false;
    Vec n{};
    float factor=weight*h;
    if (pt.contact && valid(pt.normal) && pt.normal.y>.3f) {
        float q=dot(pt.normal,pt.normal);
        if (q>.95f && q<1.05f) {
            n=pt.normal*(1.f/sqrtf(q));
            acc=acc+n*liftAcc;
            grounded=true;
            factor*=comp;
        }
    }
    Vec imp=acc*factor;
    if (grounded) {
        Vec vAfter=vi+curDv+imp;
        float vnAfter=dot(vAfter,n);
        if (vnAfter<.05f && dot(vi,n)>-.35f)
            imp=imp+n*(.05f-vnAfter);
    }
    imp=limit(imp,44.f*h);
    if (dvPivot) {
        if (!pivotPt.contact) {
            *dvPivot=*dvPivot-imp*.16f;
        } else if (valid(pivotPt.normal)) {
            float pq=dot(pivotPt.normal,pivotPt.normal);
            if (pq>.95f && pq<1.05f) {
                Vec pn=pivotPt.normal*(1.f/sqrtf(pq));
                Vec c=imp*.16f;
                *dvPivot=*dvPivot-(c-pn*dot(c,pn));
            }
        }
    }
    return imp;
}
// Pulls hand toward wound target while simultaneously pushing elbow OUTWARD & FORWARD
// so the upper/forearm bend rather than locking collinearly.
inline void driveArmClutch(const Sample* p,int side,Vec target,float h,
                           float kp,float kd,float gain,float comp,float liftAcc,Vec* dv) {
    int hand=6+3*side, elbow=hand-1, shoulder=hand-2;
    if (!chain(p,hand,h) || !usable(p[2],h) || !usable(p[0],h)) return;
    Vec right,up,fwd;
    bodyBasis(p,right,up,fwd);
    float sideSign=(side==0) ? -1.f : 1.f;
    Vec impH=applyPointPD(p[hand],p[2],target,h,kp,kd,22.f,liftAcc,gain,comp,dv[hand],&dv[2]);
    dv[hand]=dv[hand]+impH;
    Vec mid=p[shoulder].pos*.55f+target*.45f;
    Vec elbowTarget=mid+right*(sideSign*.26f)+fwd*.22f;
    if (liftAcc>0.f && p[elbow].contact) elbowTarget.y+=.08f;
    Vec impE=applyPointPD(p[elbow],p[2],elbowTarget,h,kp*.85f,kd,18.f,liftAcc*.70f,
                          gain*.72f,comp,dv[elbow],&dv[2]);
    dv[elbow]=dv[elbow]+impE;
}

// Active Euphoria biomechanical PD reflexes (t in [0, 1.4 s]):
// - Headshot (HIT_HEAD): instant dead-weight drop, 0 muscle tone.
// - Yielding foot anchors so torso pivots/staggers over planted feet before slipping free.
// - Hit-zone knee buckle, torso hunch, neck stabilization, and true elbow-out wound clutch.
// - Dynamic downward ground-bracing reflex & anti-flail upward damping.
inline void euphoriaMotors(const Options& o,Dynamics& state,const Sample* p,float h,float t,
                           unsigned supportCount,float globalG,Vec* dv) {
    if (o.euphoria<=0 || t<0.f || t>=1.4f || globalG<.5f) return;
    if (!usable(p[0],h) || !usable(p[2],h)) return;
    float comp=supportComp(supportCount);
    float eup=o.euphoria*.01f;
    uint8_t zone=state.hitZone;

    if (zone==HIT_HEAD) {
        if (t<.25f) {
            float drop=smooth(1.f-t/.25f)*eup*h;
            Vec kL=orientLocal(p,{-.14f,-.45f,.90f})*(1.4f*drop);
            Vec kR=orientLocal(p,{+.14f,-.45f,.90f})*(1.4f*drop);
            if (usable(p[11],h) && !p[11].contact) dv[11]=dv[11]+kL;
            if (usable(p[14],h) && !p[14].contact) dv[14]=dv[14]+kR;
            const int coreIds[]={0,2,3};
            for (int cId:coreIds) {
                if (usable(p[cId],h) && !p[cId].contact)
                    dv[cId].y-=2.2f*drop;
            }
        }
        return;
    }

    if (zone==HIT_BLAST) {
        float tone=smooth(1.f-t/.40f)*eup*.35f;
        if (tone>.04f && !p[2].contact) {
            Vec target=(usable(p[3],h) ? p[3].pos*.45f+p[2].pos*.55f : p[2].pos)+Vec{0,.08f,0};
            for (int s=0;s<2;++s) {
                if (state.grip.hand!=6+3*s)
                    driveArmClutch(p,s,target,h,16.f,3.0f,tone,comp,0.f,dv);
            }
        }
        return;
    }

    float toneDur=.78f+.05f*((state.pattern>>3)&7);
    float muscleTone=smooth(1.f-t/toneDur)*eup;

    // A. Yielding Foot-Planting Stagger (only while standing/crouching above feet)
    if (o.footPlantMs>0) {
        if (t==0.f) {
            int pri=(zone==HIT_LEG_A) ? 1 : (zone==HIT_LEG_B) ? 0 : int(state.pattern&1);
            for (int s=0;s<2;++s) {
                int fid=12+3*s;
                bool deadLeg=(zone==HIT_LEG_A && s==0) || (zone==HIT_LEG_B && s==1);
                if (!deadLeg && usable(p[fid],h) && p[fid].pos.y<p[0].pos.y-.35f) {
                    float dur=(o.footPlantMs*.001f)*(s==pri ? 1.f : .62f);
                    state.foot[s]={p[fid].pos,0.f,dur,true,false};
                } else {
                    state.foot[s]={};
                    state.foot[s].spent=true;
                }
            }
        }
        for (int s=0;s<2;++s) {
            FootAnchor& fa=state.foot[s];
            int fid=12+3*s;
            if (!fa.active) continue;
            if (!usable(p[fid],h) || fa.elapsed>=fa.duration) {
                fa.active=false; fa.spent=true; continue;
            }
            Vec off=fa.pos-p[fid].pos;
            float horizSq=off.x*off.x+off.z*off.z;
            if (horizSq>.14f || p[fid].pos.y>fa.pos.y+.30f) {
                fa.active=false; fa.spent=true; continue;
            }
            if (off.y>0.f) off.y=0.f;
            Vec vf=velocity(p[fid],h);
            Vec imp=limit((off*220.f-vf*20.f)*h*comp,26.f*h)*(.40f+.60f*muscleTone);
            if (p[fid].contact && imp.y<0.f) imp.y=0.f;
            dv[fid]=dv[fid]+imp;
            fa.elapsed+=h;
        }
    }

    Vec right,up,fwd;
    bodyBasis(p,right,up,fwd);

    // B. Hit-Zone Active Knee Buckle, Spine Hunch & Head Stabilization
    if (t<.48f && muscleTone>.25f) {
        float kg=smooth(1.f-t/.48f)*muscleTone;
        float asymBias=(state.pattern&2) ? 1.f : -1.f;
        if (zone==HIT_LEG_A || zone==HIT_LEG_B) {
            int hurtKnee=(zone==HIT_LEG_A) ? 11 : 14;
            int okKnee=25-hurtKnee;
            if (usable(p[hurtKnee],h) && !p[hurtKnee].contact)
                dv[hurtKnee]=dv[hurtKnee]+(fwd*.95f-up*.75f)*(2.2f*kg*h);
            if (usable(p[okKnee],h) && !p[okKnee].contact)
                dv[okKnee]=dv[okKnee]+(fwd*.35f-up*.25f)*(.9f*kg*h);
            if (!p[2].contact) {
                float lat=(zone==HIT_LEG_A) ? -.25f : .25f;
                dv[2]=dv[2]+(fwd*.65f-up*.55f+right*lat)*(1.5f*kg*h);
            }
        } else {
            if (usable(p[11],h) && !p[11].contact)
                dv[11]=dv[11]+(right*(.12f*asymBias)-up*.55f+fwd*.75f)*(1.8f*kg*h);
            if (usable(p[14],h) && !p[14].contact)
                dv[14]=dv[14]+(right*(-.12f*asymBias)-up*.45f+fwd*.55f)*(1.5f*kg*h);
            if (!p[2].contact)
                dv[2]=dv[2]+(right*(.15f*asymBias)-up*.50f+fwd*.65f)*(1.3f*kg*h);
            if (zone==HIT_ARM_A || zone==HIT_ARM_B) {
                float twistDir=(zone==HIT_ARM_A) ? 1.f : -1.f;
                if (usable(p[4],h) && !p[4].contact) dv[4]=dv[4]+fwd*(.7f*twistDir*kg*h);
                if (usable(p[7],h) && !p[7].contact) dv[7]=dv[7]-fwd*(.7f*twistDir*kg*h);
            }
        }
        if (usable(p[3],h) && !p[3].contact) {
            Vec headRel=velocity(p[3],h)-velocity(p[2],h);
            dv[3]=dv[3]-limit(headRel*(1.6f*kg*h),4.f*h);
        }
    }

    // C & D. Wound Clutching vs Dynamic Ground-Bracing Reflex
    if (muscleTone>.16f) {
        float spineH=p[2].pos.y-p[0].pos.y;
        Vec vp=velocity(p[0],h);
        bool fallingHard=(spineH<.42f || vp.y<-.75f);
        Vec fallDir={vp.x,0.f,vp.z};
        float fdSq=dot(fallDir,fallDir);
        if (fdSq<.04f) {
            Vec spineXZ={p[2].pos.x-p[0].pos.x,0.f,p[2].pos.z-p[0].pos.z};
            float sSq=dot(spineXZ,spineXZ);
            fallDir=(sSq>.01f) ? spineXZ*(1.f/sqrtf(sSq)) : Vec{fwd.x,0.f,fwd.z};
            fdSq=dot(fallDir,fallDir);
        }
        fallDir=(fdSq>1.e-4f) ? fallDir*(1.f/sqrtf(fdSq)) : Vec{0,0,1};

        bool clutch[2]{};
        Vec clutchTarget[2]{};
        if (zone==HIT_ARM_A) {
            if (t<.85f && muscleTone>.22f && usable(p[4],h)) {
                clutch[1]=true; clutchTarget[1]=p[4].pos+fwd*.10f;
            }
        } else if (zone==HIT_ARM_B) {
            if (t<.85f && muscleTone>.22f && usable(p[7],h)) {
                clutch[0]=true; clutchTarget[0]=p[7].pos+fwd*.10f;
            }
        } else if (zone==HIT_LEG_A) {
            if (t<.65f && muscleTone>.22f && usable(p[11],h)) {
                clutch[1]=true; clutchTarget[1]=p[11].pos*.45f+p[0].pos*.55f+Vec{0,.12f,0};
            }
        } else if (zone==HIT_LEG_B) {
            if (t<.65f && muscleTone>.22f && usable(p[14],h)) {
                clutch[0]=true; clutchTarget[0]=p[14].pos*.45f+p[0].pos*.55f+Vec{0,.12f,0};
            }
        } else {
            int pri=(state.pattern&2) ? 0 : 1, sec=1-pri;
            Vec chestWound=p[2].pos*.62f+p[0].pos*.38f+fwd*.18f;
            clutch[pri]=(t<.85f && muscleTone>.22f);
            clutchTarget[pri]=chestWound;
            clutch[sec]=(!fallingHard && t<.55f && muscleTone>.28f);
            clutchTarget[sec]=chestWound;
        }

        for (int s=0;s<2;++s) {
            int hand=6+3*s, elb=hand-1, sh=hand-2;
            if (state.grip.hand==hand) continue;
            bool limpArm=(zone==HIT_ARM_A && s==0) || (zone==HIT_ARM_B && s==1);
            if (clutch[s]) {
                driveArmClutch(p,s,clutchTarget[s],h,24.f,4.0f,muscleTone,comp,0.f,dv);
            } else if (!limpArm && fallingHard && chain(p,hand,h)) {
                if (!p[hand].contact) {
                    Vec sideVec=right*(s==0 ? -.22f : .22f);
                    Vec braceTarget=p[sh].pos+fallDir*.36f+sideVec+Vec{0,-.52f,0};
                    Vec delta=braceTarget-p[hand].pos;
                    if (dot(delta,delta)<4.f) {
                        Vec vh=velocity(p[hand],h);
                        Vec imp=limit((delta*45.f-vh*6.f)*h,24.f*h)*muscleTone;
                        dv[hand]=dv[hand]+imp;
                        if (usable(p[elb],h)) {
                            Vec elTarget=p[sh].pos*.5f+braceTarget*.5f+right*(s==0 ? -.10f : .10f)-fallDir*.08f;
                            dv[elb]=dv[elb]+limit((elTarget-p[elb].pos)*(20.f*h),12.f*h)*muscleTone;
                        }
                    }
                } else if (p[hand].normal.y>.45f && state.braceHeld[s]<.30f) {
                    Vec vs=velocity(p[sh],h);
                    if (vs.y<-.1f) {
                        float fade=smooth(1.f-state.braceHeld[s]/.30f);
                        float pushUp=clampf((-vs.y)*9.5f*fade*muscleTone,0.f,14.f)*h;
                        dv[sh].y+=pushUp*.70f;
                        if (!p[2].contact) dv[2].y+=pushUp*.45f;
                    }
                    state.braceHeld[s]+=h;
                }
            }
        }
    }

    // E. Anti-Flail Guard: prevent arms whipping higher than chest during initial impact
    if (t<.90f) {
        const int armIds[]={5,6,8,9};
        for (int i:armIds) {
            if (!usable(p[i],h) || p[i].contact) continue;
            if (p[i].pos.y>p[2].pos.y-.05f) {
                float vy=velocity(p[i],h).y;
                if (vy>.65f)
                    dv[i].y-=clampf((vy-.65f)*8.f*h,0.f,18.f*h);
            }
        }
    }
}

// A spring-damper holds ONE observed surface contact (wall, crate, railing, ledge).
inline void hold(const Options& o,Dynamics& state,const Sample* p,float h,float t,
                 unsigned supportCount,Vec* dv) {
    Grip& g=state.grip;
    if (!o.grip || g.hand<0) return;
    if (!g.hand && t<1.8f && usable(p[0],h) && usable(p[2],h)) {
        Vec vp=velocity(p[0],h);
        float pHorizSq=vp.x*vp.x+vp.z*vp.z;
        const int first=(state.pattern&1) ? 6 : 9;
        for (int k=0;k<2;++k) {
            int i=k ? 15-first : first;
            if (!chain(p,i,h) || !gripNormalOk(p[i])) continue;
            Vec v=velocity(p[i],h);
            if (p[i].normal.y>.55f) {
                if (fabsf(p[2].pos.y-p[0].pos.y)<.14f ||
                    p[i].pos.y-p[0].pos.y<.08f ||
                    (vp.y>-.08f && pHorizSq<.42f)) continue;
            } else {
                if (p[i].pos.y-p[0].pos.y<-.15f || dot(vp,vp)<.12f) continue;
            }
            if (dot(v,v)>20.f || dot(v,p[i].normal)>.45f) continue;
            g={p[i].pos,p[i].normal,0,0,i};
            break;
        }
    }
    int i=g.hand;
    if (i<=0) return;
    float duration=o.holdMs*.001f;
    if (!chain(p,i,h) || !usable(p[0],h) || g.elapsed>=duration) {
        g.hand=-1;
        return;
    }
    Vec offset=g.anchor-p[i].pos, reach=g.anchor-p[i-2].pos;
    Vec upper=p[i-1].pos-p[i-2].pos, lower=p[i].pos-p[i-1].pos;
    float length=sqrtf(dot(upper,upper))+sqrtf(dot(lower,lower));
    Vec v=velocity(p[i],h);
    g.lost=gripNormalOk(p[i]) ? 0.f : g.lost+h;
    if (g.lost>.12f || (p[i].contact && (!gripNormalOk(p[i]) || dot(p[i].normal,g.normal)<.65f)) ||
        dot(offset,offset)>.0784f || dot(reach,reach)>length*length*1.12f ||
        dot(v,v)>36.f || dot(v,g.normal)>1.8f) {
        g.hand=-1;
        return;
    }
    if (dot(offset,offset)>.0016f) {
        float slip=1.8f*h;
        if (slip>.25f) slip=.25f;
        g.anchor=g.anchor+(p[i].pos-g.anchor)*slip;
        offset=g.anchor-p[i].pos;
    }
    float gain=o.grip*.01f*smooth((duration-g.elapsed)/.14f);
    float comp=supportComp(supportCount);
    Vec correction=limit((offset*400.f-v*28.f)*h*comp,42.f*h)*gain;
    float incoming=dot(correction,g.normal);
    if (incoming<0) correction=correction-g.normal*(incoming/dot(g.normal,g.normal));
    dv[i]=dv[i]+correction;
    g.elapsed+=h;
}
// Transient resistance against relative angular motion. Starts after initial kick.
inline void soften(const Options& o,const Sample* p,float h,float t,Vec* dv) {
    float relaxS=o.relaxMs*.001f;
    if (!o.resistance || t<.07f || t>=relaxS) return;
    float span=(relaxS-.07f)>.05f ? (relaxS-.07f) : .05f;
    float gain=o.resistance*.045f*h*smooth(1.f-(t-.07f)/span);
    const int ends[]={1,2,3,5,6,8,9,11,12,14,15};
    for (int b:ends) {
        int a=b-1;
        if (!usable(p[a],h) || !usable(p[b],h) || p[a].contact || p[b].contact) continue;
        Vec axis=p[b].pos-p[a].pos;
        float q=dot(axis,axis);
        if (q<.0025f || q>1.f) continue;
        Vec rel=velocity(p[b],h)-velocity(p[a],h);
        Vec torque=limit((rel-axis*(dot(rel,axis)/q))*gain,4.f*h);
        dv[a]=dv[a]+torque;
        dv[b]=dv[b]-torque;
    }
}
inline float effort(float x) {
    return smooth(x/.28f)*smooth((1.f-x)/.72f);
}
// Post-fall agony waves using true elbow-out torque and gravity-scaled lift.
// Disabled for headshots so headshots drop completely limp.
inline void react(const Options& o,Dynamics& state,const Sample* p,float h,float t,
                  int hp,int maximum,unsigned supportCount,float globalG,float gravityY,Vec* dv) {
    if (state.hitZone==HIT_HEAD) return;
    if (!o.reactions || !o.strength || state.stopped || globalG<.5f) return;
    if (o.reactions==1 && !(hp>0 && hp<maximum)) {
        if (state.reacted) state.stopped=true;
        return;
    }
    float start=.65f+.03f*((state.pattern>>4)&7);
    float elapsed=(t-start)/(o.reactionMs*.001f);
    if (elapsed>=1.f) { state.stopped=true; return; }
    if (elapsed<=0.f || !usable(p[0],h) || !usable(p[2],h)) return;
    int hand=(state.pattern&2) ? 6 : 9;
    if (!chain(p,hand,h) || hand==state.grip.hand) hand=15-hand;
    if (!chain(p,hand,h) || hand==state.grip.hand) return;

    float w2=(state.pattern&4) ? .65f : .80f;
    float envelope=effort(elapsed/.42f)+w2*effort((elapsed-.46f)/.32f)+.38f*effort((elapsed-.80f)/.20f);
    if (envelope<=1.e-5f) return;

    float strength=o.strength*.01f;
    float comp=supportComp(supportCount);
    float gravMag=fabsf(gravityY)>1.f ? fabsf(gravityY) : 9.f;
    float liftAcc=gravMag+3.5f;
    int side=(hand==6) ? 0 : 1;
    unsigned gest=(state.pattern>>8)%3;
    int knee=(gest==1 && (state.pattern&8)) ? (hand==6 ? 11 : 14) : (hand==6 ? 14 : 11);
    int otherKnee=25-knee;

    Vec right,up,fwd;
    bodyBasis(p,right,up,fwd);
    Vec handTarget{};
    if (gest==0) {
        handTarget=p[2].pos*.72f+p[0].pos*.28f+Vec{0,.14f,0};
    } else if (gest==1) {
        Vec headBase=usable(p[3],h) ? (p[3].pos*.55f+p[2].pos*.45f) : p[2].pos;
        handTarget=headBase+Vec{0,.14f,0};
    } else {
        Vec midBase=usable(p[1],h) ? p[1].pos : (p[0].pos*.5f+p[2].pos*.5f);
        handTarget=midBase*.5f+p[2].pos*.5f+Vec{0,.12f,0};
    }

    // Elbow-out + hand-inward arm curl so grounded arms fold across torso cleanly.
    driveArmClutch(p,side,handTarget,h,26.f,4.5f,envelope*strength,comp,liftAcc,dv);

    if (usable(p[knee],h)) {
        Vec kt=p[0].pos*.50f+p[2].pos*.50f+Vec{0,.24f,0};
        Vec ik=applyPointPD(p[knee],p[0],kt,h,26.f,4.5f,18.f,liftAcc,
                            envelope*strength*.95f,comp,dv[knee],&dv[0]);
        dv[knee]=dv[knee]+ik;
    }
    if (gest==2 && usable(p[otherKnee],h)) {
        Vec kt2=p[0].pos*.60f+p[2].pos*.40f+Vec{0,.16f,0};
        Vec ik2=applyPointPD(p[otherKnee],p[0],kt2,h,22.f,4.5f,14.f,liftAcc*.55f,
                             envelope*strength*.45f,comp,dv[otherKnee],&dv[0]);
        dv[otherKnee]=dv[otherKnee]+ik2;
    }
    if ((gest==0 || gest==1) && usable(p[3],h)) {
        int sh=gest==0 ? (hand==6 ? 4 : 7) : (hand==6 ? 7 : 4);
        if (usable(p[sh],h)) {
            Vec ht=p[sh].pos+Vec{0,.09f,0};
            Vec ih=applyPointPD(p[3],p[2],ht,h,16.f,4.0f,12.f,liftAcc*.45f,
                                envelope*strength*.35f,comp,dv[3],&dv[2]);
            dv[3]=dv[3]+ih;
        }
    }
    state.reacted=true;
}
inline void dynamics(const Options& o,Dynamics& state,const Sample* p,float h,
                     float t,int hp,int maximum,unsigned supportCount,
                     float globalG,float gravityY,Vec* dv) {
    if (!(h>=.01f && h<=.04f) || !(t>=0.f && t<6.f)) return;
    euphoriaMotors(o,state,p,h,t,supportCount,globalG,dv);
    soften(o,p,h,t,dv);
    hold(o,state,p,h,t,supportCount,dv);
    react(o,state,p,h,t,hp,maximum,supportCount,globalG,gravityY,dv);
    for (int i=0;i<16;++i) {
        if (!usable(p[i],h)) { dv[i]={}; continue; }
        dv[i]=limit(dv[i],56.f*h);
        if (t==0.f && !p[i].contact && (state.transfer.mask&(1u<<i))) {
            Vec inherited=state.transfer.velocity[i]-velocity(p[i],h);
            dv[i]=dv[i]+limit(inherited,4.5f)*(o.carry*.01f);
        }
    }
}
}
