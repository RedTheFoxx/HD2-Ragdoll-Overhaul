#include "../src/dynamics.h"
#include <cassert>
#include <cmath>
#include <cstdio>
using namespace motion;

static void standingPose(Sample* p, float h) {
    Vec pos[16]={
        {0,0,0},{0,.3f,0},{0,.6f,0},{0,.82f,0},
        {-.18f,.6f,0},{-.32f,.37f,.09f},{-.29f,.19f,.3f},
        {.18f,.6f,0},{.32f,.37f,.09f},{.29f,.19f,.3f},
        {-.12f,0,0},{-.12f,-.45f,.04f},{-.12f,-.88f,0},
        {.12f,0,0},{.12f,-.45f,.04f},{.12f,-.88f,0}
    };
    (void)h;
    for (int i=0;i<16;++i) p[i]={pos[i],pos[i],{0,1,0},true,i==12 || i==15};
}

// Standalone numerical tests. No game code or assets required.
int main() {
    Random rng{0x19a27u};
    Config cfg{2,100,100,0,4500,100,0,0,150,250,120,100};
    Options opt{100,32,100,100,1500,100,1500,2,100,3800,100,100,600};
    unsigned samples=0;
    for (unsigned trial=0; trial<640; ++trial) {
        Dynamics state{};
        state.pattern=rng.state;
        state.hitZone=uint8_t(trial%8);
        auto profile=generate(rng.state,cfg);
        float h=.1f/(3+trial%4);
        for (int step=0; step<300; ++step) {
            Sample p[16]{};
            for (int i=0;i<16;++i) {
                Vec pos=rng.axis();
                p[i]={pos,pos-rng.axis()*(h*4.f),{0,1,0},rng.signedUnit()>-.95f,rng.signedUnit()>.75f};
            }
            if (trial%5==1) p[6].prev.x=NAN;
            if (trial%5==2) p[0].pos.z=INFINITY;
            if (trial%5==3) p[3].normal={0,3,0};
            if (trial%5==4) p[5].pos=p[4].pos;
            Vec dv[16]{};
            float t=step*h;
            unsigned sup=(trial+step)%17;
            float gscale=(trial%7==0 && step>150) ? .2f : 1.f;
            dynamics(opt,state,p,h,t,50,100,sup,gscale,-22.5f,dv);
            for (int i=0;i<16;++i) {
                assert(valid(dv[i]));
                assert(dot(dv[i],dv[i])<=(56.f*h)*(56.f*h)+.0001f);
                if (!usable(p[i],h) || t>=6.f) assert(dot(dv[i],dv[i])==0);
                Vec prev{};
                if (modify(cfg,profile,p,i,h,t,prev)) {
                    assert(usable(p[i],h) && valid(prev));
                    if (!p[i].contact) assert(t==0.f);
                }
            }
            ++samples;
        }
    }

    // Verify varySegment preserves NaNs, valid intervals, and sqrt(1-b^2) across all 11 HD2 slots.
    const SegLimits vanilla[11]={
        {2.0f,{NAN,NAN,NAN},{0,0,0},{NAN,NAN,NAN},{0,0,0}},
        {2.0f,{-0.5f,-0.7f,0.3f},{0.866025f,0.714143f,0.953939f},{0.5f,0.7f,NAN},{0.866025f,0.714143f,0}},
        {1.0f,{NAN,NAN,0.707107f},{0,0,0.707107f},{NAN,NAN,NAN},{0,0,0}},
        {1.0f,{NAN,NAN,NAN},{0,0,0},{0.0f,0.707107f,0.8f},{1.0f,0.707107f,0.6f}},
        {1.0f,{0.0f,NAN,-0.5f},{1.0f,0,0.866025f},{NAN,0.1f,NAN},{0,0.994987f,0}},
        {1.0f,{0.0f,NAN,NAN},{1.0f,0,0},{NAN,0.707107f,0.8f},{0,0.707107f,0.6f}},
        {1.0f,{NAN,NAN,-0.5f},{0,0,0.866025f},{0.0f,0.1f,NAN},{1.0f,0.994987f,0}},
        {2.5f,{-0.5f,NAN,NAN},{0.866025f,0,0},{0.0f,0.707107f,-0.15f},{1.0f,0.707107f,0.988686f}},
        {2.0f,{0.0f,NAN,-0.707107f},{1.0f,0,0.707107f},{0.0f,0.0f,NAN},{1.0f,1.0f,0}},
        {2.5f,{0.0f,NAN,NAN},{1.0f,0,0},{0.5f,0.707107f,-0.15f},{0.866025f,0.707107f,0.988686f}},
        {2.0f,{0.0f,NAN,-0.707107f},{1.0f,0,0.707107f},{0.0f,0.0f,NAN},{1.0f,1.0f,0}},
    };
    for (uint32_t seed=1; seed<=200; ++seed) {
        uint8_t arch=uint8_t(seed%5);
        for (int s=0; s<11; ++s) {
            SegLimits out{};
            varySegment(s,seed*0x9e3779b9u,100,arch,vanilla[s],out);
            assert(out.weight>=0.5f && out.weight<=3.5f);
            for (int a=0; a<3; ++a) {
                assert(std::isnan(out.minB[a])==std::isnan(vanilla[s].minB[a]));
                assert(std::isnan(out.maxD[a])==std::isnan(vanilla[s].maxD[a]));
                if (!std::isnan(out.minB[a])) {
                    assert(out.minB[a]>=-0.9601f && out.minB[a]<=0.9601f);
                    float expected=std::sqrt(1.f-out.minB[a]*out.minB[a]);
                    assert(std::fabs(out.sqrtB[a]-expected)<1e-5f);
                }
                if (!std::isnan(out.maxD[a])) {
                    assert(out.maxD[a]>=-0.9601f && out.maxD[a]<=0.9601f);
                    float expected=std::sqrt(1.f-out.maxD[a]*out.maxD[a]);
                    assert(std::fabs(out.sqrtD[a]-expected)<1e-5f);
                }
                if (!std::isnan(out.minB[a]) && !std::isnan(out.maxD[a]))
                    assert(out.minB[a]<=out.maxD[a]+1e-6f);
            }
        }
    }

    // Hit-zone Euphoria differentiation checks
    {
        float h=.02f;
        Sample st[16]{};
        standingPose(st,h);

        // HIT_HEAD: no foot plant, instant downward/forward knee unlock, zero ground agony
        Dynamics hd{}; hd.hitZone=HIT_HEAD;
        Vec dvh[16]{};
        dynamics(opt,hd,st,h,0.f,0,100,2,1.f,-16.65f,dvh);
        assert(!hd.foot[0].active && !hd.foot[1].active);
        assert(dvh[11].y<0.f && dvh[11].z>0.f);
        Sample proneH[16]{};
        standingPose(proneH,h);
        for (int i=0;i<16;++i) { proneH[i].pos.y=0; proneH[i].prev.y=0; proneH[i].contact=true; }
        Vec dvh2[16]{};
        react(opt,hd,proneH,h,1.0f,0,100,14,1.f,-16.65f,dvh2);
        assert(!hd.reacted && dot(dvh2[6],dvh2[6])==0.f);

        // HIT_TORSO: feet anchor, primary hand clutches inward while elbow torques outward, anti-flail
        Dynamics td{}; td.hitZone=HIT_TORSO; td.pattern=2; // pri side 0 (left arm p5/p6)
        Vec dvt0[16]{};
        dynamics(opt,td,st,h,0.f,0,100,2,1.f,-16.65f,dvt0);
        assert(td.foot[0].active && td.foot[1].active);
        assert(dvt0[6].x>0.f && dvt0[5].x<0.f); // hand pulls toward center (+x), elbow pushes outward (-x)

        // Move pelvis & foot A forward: anchor pulls foot A back
        Sample moved[16]{};
        standingPose(moved,h);
        moved[12].pos.z+=.15f; moved[12].prev.z+=.15f;
        // Raise hand B above chest with upward flail
        moved[9].pos.y=.72f; moved[9].prev.y=.72f-3.f*h; moved[9].contact=false;
        Vec dvt1[16]{};
        dynamics(opt,td,moved,h,.1f,0,100,1,1.f,-16.65f,dvt1);
        assert(dvt1[12].z<0.f);
        assert(dvt1[9].y<0.f);

        // HIT_LEG_A: foot A immediately spent while foot B anchors
        Dynamics ld{}; ld.hitZone=HIT_LEG_A;
        Vec dvl[16]{};
        dynamics(opt,ld,st,h,0.f,0,100,2,1.f,-16.65f,dvl);
        assert(ld.foot[0].spent && !ld.foot[0].active && ld.foot[1].active);
        assert(dvl[11].y<dvl[14].y);
    }

    // Grip works on low ledges, vertical walls, rejects flat ground, and releases cleanly.
    for (int n=3; n<=6; ++n) {
        Sample points[16]{};
        float h=.1f/n;
        auto at=[&](int i,Vec pos,bool touching=false) {
            points[i]={pos,pos,{0,1,0},true,touching};
        };
        at(0,{0,0,0}); points[0].prev.y=h;
        at(2,{0,.55f,0});
        at(4,{.12f,.52f,0}); at(5,{.33f,.37f,0}); at(6,{.5f,.12f,0},true);
        at(7,{-.12f,.52f,0}); at(8,{-.33f,.37f,0}); at(9,{-.5f,.12f,0},true);
        Dynamics d{};
        Vec dv[16]{};
        hold(opt,d,points,h,0,2,dv);
        assert(d.grip.hand==9);
        points[9].contact=false;
        for (int k=1; k<=10; ++k) hold(opt,d,points,h,k*h,2,dv);
        assert(d.grip.hand==-1);

        // Vertical wall with pelvis sliding sideways/down
        Sample wall[16]{};
        auto wat=[&](int i,Vec pos,bool touching=false) {
            wall[i]={pos,pos,{1,0,0},true,touching};
        };
        wat(0,{0,0,0}); wall[0].prev={-1.2f*h,0,0};
        wat(2,{0,.55f,0});
        wat(4,{.12f,.52f,0}); wat(5,{.33f,.37f,0}); wat(6,{.5f,.05f,0},true);
        wat(7,{-.12f,.52f,0}); wat(8,{-.33f,.37f,0}); wat(9,{-.5f,.05f,0},true);
        Dynamics dw{};
        Vec dvw[16]{};
        hold(opt,dw,wall,h,.2f,2,dvw);
        assert(dw.grip.hand==9);

        // Prone flat floor rejected
        Sample flat[16]{};
        auto fat=[&](int i,Vec pos,bool touching=true) {
            flat[i]={pos,pos,{0,1,0},true,touching};
        };
        fat(0,{0,0,0}); fat(2,{0,0,.55f});
        fat(4,{.18f,0,.55f}); fat(5,{.35f,0,.40f}); fat(6,{.48f,0,.25f});
        fat(7,{-.18f,0,.55f}); fat(8,{-.35f,0,.40f}); fat(9,{-.48f,0,.25f});
        Dynamics df{};
        Vec dvf[16]{};
        hold(opt,df,flat,h,0,8,dvf);
        assert(df.grip.hand==0);
    }

    // Grounded reaction lifts and curls limbs with elbow outward under -16.65 gravity & supportCount=14.
    {
        Sample prone[16]{};
        auto pat=[&](int i,Vec pos) { prone[i]={pos,pos,{0,1,0},true,true}; };
        pat(0,{0,0,0}); pat(1,{0,0,.3f}); pat(2,{0,0,.6f}); pat(3,{0,0,.82f});
        pat(4,{-.18f,0,.6f}); pat(5,{-.35f,0,.42f}); pat(6,{-.48f,0,.25f});
        pat(7,{.18f,0,.6f}); pat(8,{.35f,0,.42f}); pat(9,{.48f,0,.25f});
        pat(10,{-.12f,0,0}); pat(11,{-.12f,0,-.45f}); pat(12,{-.12f,0,-.88f});
        pat(13,{.12f,0,0}); pat(14,{.12f,0,-.45f}); pat(15,{.12f,0,-.88f});
        Dynamics dr{};
        Vec dvr[16]{};
        react(opt,dr,prone,.02f,1.05f,0,100,14,1.f,-16.65f,dvr);
        assert(dr.reacted);
        assert(dvr[6].y>.05f || dvr[9].y>.05f);
        assert(dvr[11].y>.05f || dvr[14].y>.05f);
        Vec dvZero[16]{};
        Dynamics ds=dr;
        react(opt,ds,prone,.02f,1.05f,0,100,14,.2f,-16.65f,dvZero);
        assert(dot(dvZero[6],dvZero[6])==0.f);
    }

    std::printf("PASS %u synthetic frames, Euphoria hit-zones, elbow torque, joint limits, grips\n",samples);
}
