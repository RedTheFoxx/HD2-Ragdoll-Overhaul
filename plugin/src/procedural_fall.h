#pragma once
// Included inside rb after WorldSweepFn and obstacles.h.
// Delegates opening choreography synthesis to death_choreography.h.
#include "death_choreography.h"

// Contacts on the head, spine or pelvis end the opening entirely.
// Hands can still use the short-lived grip constraint on walls or ledges.
inline void guideFreeJoints(Rig& r) {
    auto& a = r.opening;
    if (r.inWater || r.wokenFromSleep) { a.active = a.guided = false; return; }
    for (int k = 0; k < r.numContacts; k++) {
        const auto& c = r.contacts[k];
        int i = c.bodyId;
        if ((i == B_FOOT_L || i == B_FOOT_R) && c.normal.y > .65f) continue;
        a.blocked |= 1u << chainOf(i);
    }
    if (a.blocked & 1u) { a.active = a.guided = false; return; }
    float fade = smoothStep((a.duration - a.time) / .12f);
    for (auto& j : r.joints) {
        if (a.blocked & (1u << chainOf(j.child))) {
            j.motorActive = false;
            continue;
        }
        if (r.grip.handBody && chainOf(j.child) == chainOf(r.grip.handBody)) continue;
        Quat parent = quatMul(a.goal[j.parent], j.qParentRef);
        Quat child = quatMul(a.goal[j.child], j.qChildRef);
        setMotor(j, quatMul(quatConj(parent), child), 88.f * fade, 44.f * fade);
    }
}
