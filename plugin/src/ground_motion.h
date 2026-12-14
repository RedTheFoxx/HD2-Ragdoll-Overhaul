#pragma once
// Called after impact control, using the previous substep's support planes.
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
    float t=r.age-r.landed-.07f-.025f*((r.pattern>>9)&7);
    float span=clampf(cfg.reactionMs*.001f,.35f,5.5f)*(.72f+.04f*((r.pattern>>15)&7));
    if(t>=span || r.age>7.5f) {r.stopped=true;return;}
    if(t<=0 || r.age-r.lastSupport>.18f) return;
    float u=t/span;
    float env=smoothStep(t/.16f)*smoothStep((1.f-u)/.32f)*cfg.reactionStrength*.01f;
    float side=(r.pattern&1)?1.f:-1.f;
    float phase=t*(10.f+float((r.pattern>>5)&7))+1.1f*sinf(t*3.f);
    float pulse=effortWave(u/.38f)+.76f*effortWave((u-.41f)/.31f)+.48f*effortWave((u-.77f)/.23f);
    bool roll=r.gesture==ROLL,kick=r.gesture==KICK,spasm=r.gesture==SPASM;
    bool flex=r.gesture==FLEX,extend=r.gesture==EXTEND;
    float twitch=spasm?pulse*(.5f+.5f*sinf(phase*1.72f)):0;
    float twist=roll?side*smoothStep(t/.43f)*smoothStep((1.f-u)/.42f):.16f*side*pulse;
    float fold=extend?-.19f:flex?.19f:spasm?-.15f+.4f*twitch:.08f+.19f*pulse;
    auto drive=[&](int j,float x,float z,float y,float strength) {
        setMotorEuler(r.joints[j],x,z,y,strength*env,.67f*strength*env);
    };
    drive(J_SPINE_LOW,fold,.17f*twist,.31f*twist,118);
    drive(J_SPINE_MID,fold,.21f*twist,.38f*twist,115);
    drive(J_NECK,fold,.09f*twist,.28f*twist,32);
    drive(J_HEAD,fold*.6f,0,.18f*twist,19);
    for(int s=0;s<2;s++) {
        float sign=s?1.f:-1.f;
        bool lead=sign==side;
        float cycle=.5f+.5f*sign*sinf(phase);
        float pull=kick?(.08f+1.48f*cycle):roll?(lead?1.56f:.20f):spasm?.12f+1.03f*twitch:
                   flex||extend?.04f:(lead?1.58f:.76f)*pulse;
        int hip=s?J_HIP_R:J_HIP_L, sh=s?J_SHLDR_R:J_SHLDR_L;
        drive(hip,-.78f*pull,roll?-.38f*side:sign*.16f,-.21f*twist,124);
        drive(hip+1,pull,0,0,100);
        drive(hip+2,kick?.36f-.72f*cycle:extend?.36f:-.15f,0,0,42);
        if(r.grip.handBody==(s?B_HAND_R:B_HAND_L)) continue;
        float reach=roll?(lead?1.38f:.38f):extend?-.24f:flex?.75f:spasm?.21f+twitch:.45f+.51f*pulse;
        float elbow=extend?.04f:flex?1.94f:spasm?.12f+1.48f*twitch:roll?(lead?.39f:1.55f):1.f+.73f*pulse;
        drive(sh,reach,roll?side*.64f:-sign*(extend?.16f:.49f),sign*(extend?.69f:-.55f),74);
        drive(sh+1,elbow,0,sign*.28f,60);
        drive(sh+2,flex?.62f:extend?-.51f:.19f,0,0,20);
    }
    r.reacted=true;
}
