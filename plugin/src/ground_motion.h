#pragma once
// Called after impact control, using the previous substep's support planes.
// Dying movements: a few slow contractions of some limbs, each followed by a
// release, weaker every time. Between two of them the body is completely limp.
inline void groundMotion(Rig& r,const RbConfig& cfg) {
    if(cfg.reactionMode!=3 || !cfg.reactionStrength || r.stopped || r.wokenFromSleep || r.asleep) return;
    if(r.inWater || r.gesture==STILL) {r.stopped=true;return;}
    for(int i=0;i<r.numContacts;i++) {
        const auto& c=r.contacts[i];
        if(c.bodyId<=B_THORAX && c.normal.y>.55f) {
            r.lastSupport=r.age;
            if(!r.landed) r.landed=r.age;
        }
    }
    if(!r.landed) return;
    float delay=.35f+.04f*((r.pattern>>9)&7);
    float t=r.age-r.landed-delay;
    // Finish before the 7.5 s cap so the last release is never cut short.
    float span=fminf(clampf(cfg.reactionMs*.001f,.35f,5.5f)*(.92f+.025f*((r.pattern>>15)&7)),
                     7.4f-r.landed-delay);
    if(t>=span || r.age>7.5f) {r.stopped=true;return;}
    if(t<=0 || r.age-r.lastSupport>.18f) return;

    constexpr float start[3]={0,.50f,.83f}, length[3]={.42f,.27f,.17f}, force[3]={1,.65f,.38f};
    float u=t/span;
    int k=u<start[1]?0:u<start[2]?1:2;
    float x=(u-start[k])/length[k];
    if(x>=1) return;
    if(r.bout!=k+1) {
        for(int i=0;i<NUM_JOINTS;i++) {
            const Joint& j=r.joints[i];
            r.rest[i]=quatMul(quatConj(quatMul(r.bodies[j.parent].q,j.qParentRef)),
                              quatMul(r.bodies[j.child].q,j.qChildRef));
            if(r.rest[i].w<0.f) r.rest[i]={-r.rest[i].x,-r.rest[i].y,-r.rest[i].z,-r.rest[i].w};
        }
        r.bout=uint8_t(k+1);
    }
    // Contraction rises over 40 % of the bout, holds, then releases over half of it.
    float pull=smoothStep(x/.4f)*smoothStep((1.f-x)/.5f)*force[k];
    float tone=smoothStep(x/.15f)*smoothStep((1.f-x)/.25f)*cfg.reactionStrength*.01f;

    // Trunk, leading arm, other arm, leading leg, other leg.
    static constexpr float WEIGHTS[7][3][5]={
        {},
        {{.7f, 1,  0, .8f,0}, {.3f,0,  .9f,0,  .3f},{0,.6f,0,  0,  0}},   // ROLL
        {{.2f, 0,.3f,   1,0}, {0,  0,  0,  0,  .9f},{0,.7f,0,  .4f,0}},   // DRAW
        {{.7f,.9f,.9f,  0,0}, {.3f,.5f,0,  .8f,0},  {0,0,  .8f,0,  0}},   // CLENCH
        {{.4f, 1,  0,   0,.2f},{.2f,0, .9f,0,  0},  {0,.7f,0,  0,  0}},   // FLEX
        {{ 1, .8f,.5f,  0,0}, {.3f,0,  0,  0,  .9f},{0,.8f,0,  0,  0}},   // EXTEND
        {{ 1, .3f,.3f,.6f,.6f},{.4f,.8f,.8f,0, 0},  {0,0,  0,  .7f,0}},   // CURL
    };
    const float* weight=WEIGHTS[r.gesture][k];
    auto drive=[&](int j,float x1,float z,float y,float stiffness,float share) {
        if(share<=0) return;
        Quat swing,twist;
        swingTwistDecompose(r.rest[j],{0,1,0},swing,twist);
        Vec3 sw=quatToRotVec(swing);
        float tw=2.f*atan2f(clampf(twist.y,-1.f,1.f),clampf(twist.w,-1.f,1.f));
        float a=pull*share;
        // A limb left fully bent (or straight) by the fall tenses the other way.
        float room=x1>0?r.joints[j].swingXMax-sw.x:sw.x-r.joints[j].swingXMin;
        if(room<.5f*fabsf(x1*share)) x1=-x1;
        setMotorEuler(r.joints[j],sw.x+x1*a,sw.z+z*a,tw+y*a,stiffness*tone,.67f*stiffness*tone);
        r.reacted=true;
    };
    int leadSide=int(r.pattern&1);
    float side=leadSide?1.f:-1.f;
    bool roll=r.gesture==ROLL,extend=r.gesture==EXTEND;
    // Joint torques alone cannot turn a lying torso without a flail: ease it over,
    // about the flank it rolls onto, never faster than 2.5 rad/s.
    if(roll && !k) {
        Vec3 axis=quatRotate(r.bodies[B_THORAX].q,{0,1,0});
        axis.y=0;
        axis=normalizeSafe(axis,{0,0,1})*side;
        Vec3 pivot=(r.bodies[B_PELVIS].x+r.bodies[B_THORAX].x)*.5f
                   -cross({0,1,0},axis)*.18f-Vec3{0,.1f,0};
        float rate=2.5f*pull*cfg.reactionStrength*.01f;
        for(int i=0;i<=B_THORAX;i++) {
            auto& b=r.bodies[i];
            float lack=rate-dot(b.omega,axis);
            if(lack>0) b.omega+=axis*(lack*.3f);
            Vec3 goal=cross(axis*rate,b.x-pivot);
            float speed=len(goal);
            if(speed<1.e-4f) continue;
            Vec3 dir=goal*(1.f/speed);
            lack=speed-dot(b.v,dir);
            if(lack>0) b.v+=dir*(lack*.3f);
        }
        r.reacted=true;
    }
    float fold=extend?-.15f:.2f, turn=roll && !k?side:0;
    drive(J_SPINE_LOW,fold,.2f*turn,.4f*turn,118,weight[0]);
    drive(J_SPINE_MID,fold,.25f*turn,.45f*turn,115,weight[0]);
    drive(J_NECK,fold*.7f,0,.3f*turn,32,weight[0]);
    drive(J_HEAD,fold*.5f,0,.2f*turn,19,weight[0]);
    for(int s=0;s<2;s++) {
        bool lead=s==leadSide;
        float inward=s?-1.f:1.f;
        int hip=s?J_HIP_R:J_HIP_L, sh=s?J_SHLDR_R:J_SHLDR_L;
        float leg=weight[lead?3:4], arm=weight[lead?1:2];
        drive(hip,extend?.15f:-.6f,turn?-.3f*side:0,0,124,leg);
        drive(hip+1,extend?-.7f:.95f,0,0,100,leg);
        drive(hip+2,extend?.4f:-.3f,0,0,42,leg);
        if(r.grip.handBody==(s?B_HAND_R:B_HAND_L)) continue;
        bool across=roll && lead && !k;
        drive(sh,extend?-.2f:across?.9f:.45f,inward*(extend?-.3f:across?.55f:.3f),-inward*.25f,74,arm);
        drive(sh+1,extend?-.9f:across?.4f:1.1f,0,0,60,arm);
        drive(sh+2,extend?-.45f:.5f,0,0,20,arm);
    }
}
