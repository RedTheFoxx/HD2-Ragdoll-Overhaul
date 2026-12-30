#pragma once
// Included inside rb after WorldSweepFn. This phase owns the pose before XPBD.
inline void planFall(Rig& r, int chance) {
    XorRng rng{r.pattern ^ 0xa43d719bu};
    auto& a=r.opening;
    a.variant=unsigned(rng.unit01()*3.f);
    a.dir=quatInvRotate(r.bodies[B_PELVIS].q,r.hitDir);
    unsigned pick=unsigned(100.f*rng.unit01());
    bool head=r.hitZone==HIT_HEAD, blast=r.hitZone==HIT_BLAST;
    r.gesture=head ? (pick<40 ? STILL : pick<64 ? EXTEND : pick<84 ? CLENCH : FLEX)
             : blast ? (pick<20 ? STILL : pick<42 ? CLUTCH : pick<62 ? CURL :
                        pick<78 ? ROLL : pick<88 ? DRAW : pick<94 ? CLENCH : EXTEND)
             : pick<8 ? STILL : pick<34 ? CLUTCH : pick<54 ? ROLL : pick<72 ? CURL :
               pick<82 ? DRAW : pick<91 ? CLENCH : pick<96 ? FLEX : EXTEND;
    float height=r.bodies[B_THORAX].x.y-fminf(r.bodies[B_FOOT_L].x.y,r.bodies[B_FOOT_R].x.y);
    if (rng.unit01()*100.f>=chance || height<.86f || r.wokenFromSleep || r.inWater) return;
    a.duration=(head ? .19f : r.hitZone==HIT_BLAST ? .16f : .32f)+.12f*rng.unit01()+.04f*a.variant;
    a.active=true;
    for (int i=0;i<NUM_BODIES;i++) {
        a.x[i]=r.bodies[i].x;
        a.q[i]=r.bodies[i].q;
        a.v[i]=r.bodies[i].v;
        a.w[i]=r.bodies[i].omega;
    }
}

inline bool animateOpening(Rig& r,const RbConfig& cfg,float h,WorldSweepFn sweep,void* ctx) {
    auto& a=r.opening;
    a.guided=false;
    if (!a.active) return false;
    if (r.wokenFromSleep || r.inWater) {a.active=false; return false;}
    float u=clampf((a.time+h)/a.duration,0,1);
    float recoil=effortWave(u/.85f), sink=u*u, reach=smoothStep((u-.14f)/.72f);
    float gain=.85f+.14f*a.variant;
    Vec3 d=a.dir;
    int z=r.hitZone;
    bool head=z==HIT_HEAD, arm=z==HIT_ARM_A||z==HIT_ARM_B, leg=z==HIT_LEG_A||z==HIT_LEG_B;
    bool blast=z==HIT_BLAST;
    int lead=(z==HIT_ARM_A||z==HIT_LEG_A)?0:(z==HIT_ARM_B||z==HIT_LEG_B)?1:(d.x<0?0:1);
    float side=lead ? 1.f : -1.f;
    // Three timings: direct recoil, delayed counterbalance, twisting collapse.
    float counter=a.variant==1 ? effortWave((u-.24f)/.72f) : 0.f;
    float spiral=a.variant==2 ? smoothStep((u-.32f)/.68f) : 0.f;
    float turn=side*(.29f*spiral-.24f*counter)+(arm?.44f:leg?.13f:.21f)*side*(.6f*recoil+reach);
    float tilt=(.17f*recoil+.24f*reach)*gain;
    float bow=(z==HIT_TORSO?.39f:leg?.23f:blast?-.17f:.09f)*reach;
    Vec3 angle[NUM_BODIES]{};
    angle[B_PELVIS]={.09f*reach,turn*.38f,-.11f*d.x*reach};
    angle[B_ABDOMEN]={bow*.48f+tilt*d.z*.6f,turn*.7f,-tilt*d.x*.57f};
    angle[B_THORAX]={bow+tilt*d.z-.12f*d.y*recoil-.18f*counter,turn,-tilt*d.x-.11f*side*sink};
    angle[B_HEAD]=angle[B_THORAX]+Vec3{(head?.38f:.15f)*recoil*d.z-.15f*d.y*reach,
                (head?.4f:-.09f)*recoil*side,-(head?.38f:.12f)*d.x*recoil};
    angle[B_NECK]=(angle[B_HEAD]+angle[B_THORAX])*.5f;
    for(int s=0;s<2;s++) {
        float sign=s?1.f:-1.f;
        bool struck=s==lead;
        float bend=(leg&&struck?1.12f:leg?.46f:blast?.25f:.54f+.14f*(struck?1.f:0.f))*sink;
        int thigh=s?B_THIGH_R:B_THIGH_L, upper=s?B_UARM_R:B_UARM_L;
        angle[thigh]={-bend,sign*.08f*reach,sign*.09f*reach};
        angle[thigh+1]={bend*.87f,sign*.08f*reach,sign*.05f*reach};
        angle[thigh+2]={0,sign*.08f*reach,0};
        float spread=blast?.92f:arm&&struck?.74f:head?.44f:a.variant==1?.38f:.16f;
        float clutch=arm&&!struck?.85f:z==HIT_TORSO?.69f:leg&&struck?.49f:.18f;
        angle[upper]=angle[B_THORAX]*.6f+Vec3{-clutch*reach,sign*.17f*recoil,
                          sign*(spread*recoil-.14f*reach+.45f*counter+(struck?.29f:0.f)*spiral)};
        angle[upper+1]=angle[upper]+Vec3{-(clutch+.25f)*reach,-sign*clutch*reach,sign*.13f*recoil};
        angle[upper+2]=angle[upper+1];
    }
    Quat q[NUM_BODIES];
    Vec3 x[NUM_BODIES]{};
    for(int i=0;i<NUM_BODIES;i++) {
        Vec3 world=quatRotate(a.q[B_PELVIS],angle[i]);
        q[i]=quatNormalize(quatMul(quatFromRotVec(world),a.q[i]));
    }
    x[0]=a.x[0];
    for(const Joint& j:r.joints)
        x[j.child]=x[j.parent]+quatRotate(q[j.parent],j.rParent)-quatRotate(q[j.child],j.rChild);
    Vec3 left=a.x[B_FOOT_L]-x[B_FOOT_L],right=a.x[B_FOOT_R]-x[B_FOOT_R];
    Vec3 shift=lead?left:right;
    shift.y=fmaxf(left.y,right.y);
    Vec3 drift=limitVec({a.v[0].x,0,a.v[0].z},1.6f);
    shift+=drift*(a.duration*u*(1.f-.65f*u));
    for(auto& p:x) p+=shift;
    // Once a limb hits, keep integrating dynamically, advancing only the
    // target rotations of the unblocked chains. Never teleport back to FK.
    if(!a.blocked && sweep) {
        for(auto& p:r.probes) {
            int i=p.bodyId;
            Vec3 end=x[i]+quatRotate(q[i],p.localOffset);
            Vec3 delta=end-p.safePos;
            if(lenSq(delta)<1.e-8f) continue;
            auto hit=sweep(ctx,p.safePos,delta,p.radius,p.checkWater);
            if(!hit.hit) continue;
            float initialY=a.x[i].y+quatRotate(a.q[i],p.localOffset).y;
            bool planted=(i==B_FOOT_L || i==B_FOOT_R) && hit.normal.y>.65f &&
                         end.y>=initialY-.002f && hit.safePos.y<=initialY+.105f;
            if(!hit.water && (dot(delta,hit.normal)>=-.00015f || planted)) continue;
            int chain=chainOf(i);
            a.blocked|=1u<<chain;
            if(hit.water || chain==0) {a.active=false;return false;}
            p.inContact=true;
            p.normal=hit.normal;
            p.safePos=hit.safePos;
        }
        // Check the load-bearing foot for a drop, including a descending stair.
        int foot=lead?B_FOOT_L:B_FOOT_R;
        int idx=lead?17:22;
        Vec3 ankle=x[foot]+quatRotate(q[foot],r.probes[idx].localOffset);
        auto floor=sweep(ctx,ankle+Vec3{0,.05f,0},{0,-.19f,0},.035f,true);
        if(floor.hit && !floor.water && floor.normal.y>.55f) a.supported=1;
        else if(a.supported || floor.water) {a.blocked|=1u; a.active=false;return false;}
    }
    if(a.blocked) {
        for(int i=0;i<NUM_BODIES;i++) a.goal[i]=q[i];
        a.time+=h;
        a.active=u<1.f;
        a.guided=true;
        return false;
    }
    float carry=cfg.motionCarry*.01f;
    for(int i=0;i<NUM_BODIES;i++) {
        auto& b=r.bodies[i];
        b.prevX=b.x; b.prevQ=b.q;
        b.x=x[i]; b.q=q[i];
        b.v=limitVec((b.x-b.prevX)*(carry/h)+a.v[i]*.32f,6.f);
        b.omega=limitVec(quatToRotVec(quatMul(b.q,quatConj(b.prevQ)))*(carry/h)+a.w[i]*.32f,10.f);
    }
    for(auto& p:r.probes) p.safePos=x[p.bodyId]+quatRotate(q[p.bodyId],p.localOffset);
    a.time+=h;
    a.active=u<1.f;
    return true;
}

// Contacts on the head, spine or pelvis end the opening entirely.
// Hands can still use the short-lived grip constraint on walls or ledges.
inline void guideFreeJoints(Rig& r) {
    auto& a=r.opening;
    if(r.inWater || r.wokenFromSleep) {a.active=a.guided=false;return;}
    for(int k=0;k<r.numContacts;k++) {
        const auto& c=r.contacts[k];
        int i=c.bodyId;
        if((i==B_FOOT_L || i==B_FOOT_R) && c.normal.y>.65f) continue;
        a.blocked|=1u<<chainOf(i);
    }
    if(a.blocked&1u) {a.active=a.guided=false;return;}
    float fade=smoothStep((a.duration-a.time)/.12f);
    for(auto& j:r.joints) {
        if(a.blocked&(1u<<chainOf(j.child))) {
            j.motorActive=false;
            continue;
        }
        if(r.grip.handBody && chainOf(j.child)==chainOf(r.grip.handBody)) continue;
        Quat parent=quatMul(a.goal[j.parent],j.qParentRef);
        Quat child=quatMul(a.goal[j.child],j.qChildRef);
        setMotor(j,quatMul(quatConj(parent),child),88.f*fade,44.f*fade);
    }
}
