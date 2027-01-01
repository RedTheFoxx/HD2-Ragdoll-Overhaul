#pragma once
// In namespace rb, after WorldHit. Only sleeping rigs in the current scene
// contribute support. They stay stationary and cannot wake each other in a loop.
struct NearbyBodies {
    const Rig* rigs[64]{};
    unsigned count=0;
    void add(const Rig& moving,const Rig& other) {
        if (&moving!=&other && other.asleep && !other.inWater && count<64 &&
            lenSq(moving.bodies[0].x-other.bodies[0].x)<12.25f) rigs[count++]=&other;
    }
    WorldHit sweep(WorldHit best, Vec3 start, Vec3 delta,float radius) const {
        float dd=lenSq(delta);
        if (!count || dd<1.e-10f || best.water) return best;
        float limit=best.hit?clampf(dot(best.safePos-start,delta)/dd,0,1):1.f;
        float travel=sqrtf(dd);
        for(unsigned k=0;k<count;k++) for(const auto& b:rigs[k]->bodies) {
            float reach=b.boundR+radius+travel;
            if(lenSq(start-b.x)>reach*reach) continue;
            float size=radius+b.radius;
            Vec3 a=bodyEndpointWorld(b,false,false),z=bodyEndpointWorld(b,true,false);
            Vec3 p{},q{};
            closestPointsSegments(start,start+delta*limit,a,z,p,q);
            if(lenSq(p-q)>=size*size) continue;
            // Bisect the approaching half of the segment, including thin limbs.
            float lo=0,hi=clampf(dot(p-start,delta)/dd,0,limit);
            Vec3 axis=z-a;
            float inv=1.f/fmaxf(1.e-10f,lenSq(axis));
            auto offset=[&](float t){
                Vec3 rel=start+delta*t-a;
                return rel-axis*clampf(dot(rel,axis)*inv,0,1);
            };
            for(int j=0;j<9;j++) {
                float mid=(lo+hi)*.5f;
                if(lenSq(offset(mid))<size*size) hi=mid; else lo=mid;
            }
            Vec3 sep=offset(lo);
            Vec3 n=normalizeSafe(sep,{0,1,0});
            if(dot(delta,n)>=0) continue;
            float push=clampf(size-len(sep),0,.012f);
            best={true,false,21,start+delta*lo+n*(push+.0005f),n};
            limit=lo;
        }
        return best;
    }
};

inline int chainOf(int b) {
    return b<B_UARM_L ? 0 : 1+(b-B_UARM_L)/3;
}

// Reject only motor torques that would push the contact point farther
// into the surface. Keep the opposite limb and separating rotations free.
inline void yieldToContacts(Rig& r) {
    for(int k=0;k<r.numContacts;k++) {
        const auto& c=r.contacts[k];
        const auto& b=r.bodies[c.bodyId];
        Vec3 point=b.x+quatRotate(b.q,c.localAnchor);
        if(dot(point-c.planePoint,c.normal)>.012f) continue;
        int child=c.bodyId;
        for(int i=NUM_JOINTS-1;i>=0 && child!=B_PELVIS;i--) {
            auto& j=r.joints[i];
            if(j.child!=child) continue;
            child=j.parent;
            if(!j.motorActive) continue;
            const auto& par=r.bodies[j.parent];
            Vec3 pivot=par.x+quatRotate(par.q,j.rParent);
            Quat target=quatMul(quatMul(par.q,j.qParentRef),j.targetRelQ);
            Quat now=quatMul(r.bodies[j.child].q,j.qChildRef);
            Vec3 correction=quatToRotVec(quatMul(target,quatConj(now)));
            float inward=-dot(cross(correction,point-pivot),c.normal);
            if(inward>.004f) {
                float keep=1.f-smoothStep((inward-.004f)/.055f);
                if(r.agonyActive && c.normal.y>.65f && r.gesture!=SIGH && r.gesture!=SPRAWL) {
                    // During active ground agony, allow realistic floor leverage instead of disabling limbs.
                    keep=fmaxf(keep,.50f);
                    j.motorMaxTorque=fminf(j.motorMaxTorque,fmaxf(keep*160.f,j.motorMaxTorque*.55f));
                } else {
                    j.motorMaxTorque=fminf(j.motorMaxTorque,keep*80.f);
                    if(keep<.01f) j.motorActive=false;
                }
            }
        }
    }
}
