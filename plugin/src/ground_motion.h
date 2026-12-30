#pragma once
// Called after impact control, using the previous substep's support planes.
// Dying movements: up to three distinct, diminishing contractions (wound clutch,
// torso roll, fetal curl, leg draw, arm clench, flex, extend), each fading out
// passively so gravity and tendons release the limbs naturally.
inline void groundMotion(Rig& r, const RbConfig& cfg) {
    r.agonyActive = false;
    if (cfg.reactionMode != 3 || !cfg.reactionStrength || r.stopped || r.wokenFromSleep || r.asleep) return;
    if (r.inWater || r.gesture == STILL) { r.stopped = true; return; }
    for (int i = 0; i < r.numContacts; i++) {
        const auto& c = r.contacts[i];
        bool floorCore = c.bodyId == B_PELVIS ||
                         (c.bodyId <= B_THORAX &&
                          fabsf(r.bodies[B_THORAX].x.y - r.bodies[B_PELVIS].x.y) < 0.22f);
        if (floorCore && c.normal.y > .55f) {
            r.lastSupport = r.age;
            if (!r.landed) r.landed = r.age;
        }
    }
    if (!r.landed) return;
    float delay = .24f + .04f * float((r.pattern >> 9) & 7u);
    float t = r.age - r.landed - delay;
    // Finish before the 7.5 s cap so the last release is never cut short.
    float span = fminf(clampf(cfg.reactionMs * .001f, .35f, 5.5f) * (.92f + .025f * float((r.pattern >> 15) & 7u)),
                       7.4f - r.landed - delay);
    if (t >= span || r.age > 7.5f) { r.stopped = true; return; }
    if (t <= 0 || r.age - r.lastSupport > .22f) return;

    constexpr float start[3] = {0.f, .48f, .81f};
    constexpr float length[3] = {.42f, .28f, .18f};
    constexpr float force[3] = {1.f, .70f, .42f};
    float u = t / span;
    int k = u < start[1] ? 0 : u < start[2] ? 1 : 2;
    float x = (u - start[k]) / length[k];
    if (x >= 1.f) return;

    Vec3 thorFwd = normalizeSafe(quatRotate(r.bodies[B_THORAX].q, {0, 0, 1}), {0, 0, 1});
    if (r.bout != k + 1) {
        for (int i = 0; i < NUM_JOINTS; i++) {
            const Joint& j = r.joints[i];
            r.rest[i] = quatMul(quatConj(quatMul(r.bodies[j.parent].q, j.qParentRef)),
                                quatMul(r.bodies[j.child].q, j.qChildRef));
            if (r.rest[i].w < 0.f) r.rest[i] = {-r.rest[i].x, -r.rest[i].y, -r.rest[i].z, -r.rest[i].w};
        }
        if (k == 0) r.rollStartFwd = thorFwd;
        r.bout = uint8_t(k + 1);
    }

    // Move target into the gesture pose and hold it while tone fades out passively.
    float strength = cfg.reactionStrength * .01f;
    float prog = smoothStep(x / .64f);
    float tone = smoothStep(x / .18f) * smoothStep((1.f - x) / .35f) * force[k] * strength;
    r.agonyActive = (x < .78f);

    bool prone = thorFwd.y < -.35f;
    bool supine = thorFwd.y > .35f;
    int z = r.hitZone;
    int leadSide = (z == HIT_ARM_A || z == HIT_LEG_A) ? 0
                 : (z == HIT_ARM_B || z == HIT_LEG_B) ? 1
                 : int(r.pattern & 1u);
    float side = leadSide ? 1.f : -1.f;

    auto handGripping = [&](int s) {
        return r.grip.handBody == (s ? B_HAND_R : B_HAND_L);
    };
    auto driveTo = [&](int j, float tx, float tz, float ty, float stiff, float maxT, float share = 1.f) {
        if (share <= 0.f || tone <= 1.e-4f) return;
        Quat swing, twist;
        swingTwistDecompose(r.rest[j], {0, 1, 0}, swing, twist);
        Vec3 sw = quatToRotVec(swing);
        float tw = 2.f * atan2f(clampf(twist.y, -1.f, 1.f), clampf(twist.w, -1.f, 1.f));
        float a = clampf(prog * share, 0.f, 1.f);
        float gx = sw.x + (tx - sw.x) * a;
        float gz = sw.z + (tz - sw.z) * a;
        float gy = tw   + (ty - tw)   * a;
        setMotorEuler(r.joints[j], gx, gz, gy, stiff * tone, maxT * tone);
        r.reacted = true;
    };
    auto driveArm = [&](int s, float shX, float shZ, float shY, float elX, float wrX, float share = 1.f) {
        if (handGripping(s) || share <= 0.f) return;
        int sh = s ? J_SHLDR_R : J_SHLDR_L;
        driveTo(sh,     shX, shZ, shY, 82.f, 54.f, share);
        driveTo(sh + 1, elX, 0.f, 0.f, 70.f, 44.f, share);
        driveTo(sh + 2, wrX, 0.f, 0.f, 24.f, 14.f, share);
    };
    auto driveLeg = [&](int s, float hpX, float hpZ, float hpY, float knX, float akX, float share = 1.f) {
        if (share <= 0.f) return;
        int hp = s ? J_HIP_R : J_HIP_L;
        driveTo(hp,     hpX, hpZ, hpY,  88.f, 58.f, share);
        driveTo(hp + 1, knX, 0.f, 0.f,  72.f, 46.f, share);
        driveTo(hp + 2, akX, 0.f, 0.f,  38.f, 22.f, share);
    };
    auto assistRoll = [&](float targetRate, float goalDot, float rollSide) {
        float curDot = dot(r.rollStartFwd, thorFwd);
        if (curDot <= goalDot) return;
        float remain = smoothStep((curDot - goalDot) / .35f);
        Vec3 axis = quatRotate(r.bodies[B_THORAX].q, {0, 1, 0});
        axis.y = 0.f;
        axis = normalizeSafe(axis, {0, 0, 1}) * rollSide;
        Vec3 pivot = (r.bodies[B_PELVIS].x + r.bodies[B_THORAX].x) * .5f
                   - cross({0, 1, 0}, axis) * .18f - Vec3{0, .1f, 0};
        float rate = targetRate * smoothStep(x / .22f) * smoothStep((1.f - x) / .38f) * strength * remain;
        for (int i = 0; i <= B_THORAX; i++) {
            auto& b = r.bodies[i];
            float lack = rate - dot(b.omega, axis);
            if (lack > 0.f) b.omega += axis * (lack * .35f);
            Vec3 goal = cross(axis * rate, b.x - pivot);
            float speed = len(goal);
            if (speed < 1.e-4f) continue;
            Vec3 dir = goal * (1.f / speed);
            lack = speed - dot(b.v, dir);
            if (lack > 0.f) b.v += dir * (lack * .35f);
        }
        r.reacted = true;
    };

    switch (r.gesture) {
        case CLUTCH: {
            bool armHit = (z == HIT_ARM_A || z == HIT_ARM_B);
            bool legHit = (z == HIT_LEG_A || z == HIT_LEG_B);
            if (armHit) {
                int inj = leadSide, oth = 1 - leadSide;
                float inInj = inj ? -1.f : 1.f;
                float inOth = oth ? -1.f : 1.f;
                float sMain = k == 0 ? 1.f : k == 1 ? .85f : .60f;
                driveTo(J_SPINE_LOW, .28f, .16f * side, -.24f * side, 128.f, 88.f, sMain);
                driveTo(J_SPINE_MID, .30f, .20f * side, -.28f * side, 124.f, 84.f, sMain);
                driveTo(J_NECK, .24f, 0.f, .30f * side, 36.f, 22.f, sMain);
                driveTo(J_HEAD, .28f, 0.f, .40f * side, 24.f, 14.f, sMain);
                // Injured arm tucks against ribs while the opposite hand reaches across to grasp it.
                driveArm(inj, .38f, .58f * inInj, -.45f * inInj, 1.25f, .35f, sMain);
                driveArm(oth, prone ? .60f : .85f, .85f * inOth, -1.05f * inOth, prone ? 1.55f : 1.95f, .40f, sMain);
                if (k <= 1) driveLeg(oth, -.65f, -.14f * inOth, 0.f, 1.10f, -.22f, k == 0 ? .85f : .55f);
            } else if (legHit) {
                int inj = leadSide, oth = 1 - leadSide;
                float inInj = inj ? -1.f : 1.f;
                float inOth = oth ? -1.f : 1.f;
                float sMain = k == 0 ? 1.f : k == 1 ? .82f : .58f;
                float abd = prone ? -.42f * inInj : -.16f * inInj;
                driveTo(J_SPINE_LOW, .36f, .18f * side, .22f * side, 132.f, 92.f, sMain);
                driveTo(J_SPINE_MID, .38f, .20f * side, .26f * side, 128.f, 88.f, sMain);
                driveTo(J_NECK, .28f, 0.f, .22f * side, 38.f, 24.f, sMain);
                driveTo(J_HEAD, .32f, 0.f, .26f * side, 24.f, 14.f, sMain);
                driveLeg(inj, -1.18f, abd, 0.f, 1.68f, -.30f, sMain);
                if (k == 1) driveLeg(oth, -.55f, -.12f * inOth, 0.f, .92f, -.15f, .72f);
                // Same-side arm (and supporting arm on bout 0) reaches down toward thigh/knee.
                driveArm(inj, .68f, .52f * inInj, -.40f * inInj, .72f, .25f, sMain);
                if (k == 0) driveArm(oth, .58f, .62f * inOth, -.75f * inOth, .92f, .25f, .80f);
            } else {
                // Torso / blast / unknown: both hands pull firmly across chest/abdomen.
                float sMain = k == 0 ? 1.f : k == 1 ? .86f : .62f;
                driveTo(J_SPINE_LOW, .34f, .12f * side, .18f * side, 132.f, 92.f, sMain);
                driveTo(J_SPINE_MID, .36f, .14f * side, .22f * side, 128.f, 88.f, sMain);
                driveTo(J_NECK, .26f, 0.f, -.22f * side, 38.f, 24.f, sMain);
                driveTo(J_HEAD, .32f, 0.f, -.28f * side, 24.f, 14.f, sMain);
                float shX = prone ? .55f : .88f;
                float elX = prone ? 1.65f : 1.95f;
                for (int s = 0; s < 2; s++) {
                    float inS = s ? -1.f : 1.f;
                    float share = (k == 2 && s != leadSide) ? .0f : sMain;
                    driveArm(s, shX, .76f * inS, -1.00f * inS, elX, .45f, share);
                }
                int legA = k == 1 ? (1 - leadSide) : leadSide;
                float inLeg = legA ? -1.f : 1.f;
                if (k <= 1) driveLeg(legA, -.75f, prone ? -.38f * inLeg : -.14f * inLeg, 0.f, 1.25f, -.22f, k == 0 ? .90f : .72f);
            }
            break;
        }
        case ROLL: {
            int lead = leadSide, trail = 1 - leadSide;
            float inLead = lead ? -1.f : 1.f;
            float inTrail = trail ? -1.f : 1.f;
            if (k == 0) assistRoll(3.2f, -.55f, side);
            else if (k == 1) assistRoll(2.2f, -.65f, side);
            float sMain = k == 0 ? 1.f : k == 1 ? .82f : .52f;
            driveTo(J_SPINE_LOW, .22f, .24f * side, .52f * side, 134.f, 94.f, sMain);
            driveTo(J_SPINE_MID, .24f, .28f * side, .58f * side, 130.f, 90.f, sMain);
            driveTo(J_NECK, .18f, 0.f, .38f * side, 38.f, 24.f, sMain);
            driveTo(J_HEAD, .18f, 0.f, .44f * side, 24.f, 14.f, sMain);
            if (k == 0) {
                driveArm(lead, 1.10f, .72f * inLead, -.88f * inLead, 1.35f, .35f, 1.f);
                driveArm(trail, .65f, -.35f * inTrail, 0.f, 1.15f, .20f, .88f);
                driveLeg(lead, -.95f, -.26f * side, 0.f, 1.45f, -.28f, 1.f);
            } else if (k == 1) {
                driveArm(trail, .82f, .52f * inTrail, -.62f * inTrail, 1.45f, .35f, .85f);
                driveLeg(trail, -.52f, -.16f * side, 0.f, .88f, -.16f, .70f);
            } else {
                driveArm(lead, .68f, .48f * inLead, -.52f * inLead, 1.32f, .30f, .62f);
            }
            break;
        }
        case CURL: {
            if (k == 0 && (supine || prone)) assistRoll(2.2f, .15f, side);
            float sMain = k == 0 ? 1.f : k == 1 ? .85f : .58f;
            float sLeg = k == 0 ? 1.f : k == 1 ? .80f : .55f;
            driveTo(J_SPINE_LOW, .46f, .18f * side, .12f * side, 165.f, 125.f, sMain);
            driveTo(J_SPINE_MID, .44f, .18f * side, .14f * side, 160.f, 120.f, sMain);
            driveTo(J_NECK, .36f, 0.f, .16f * side, 40.f, 24.f, sMain);
            driveTo(J_HEAD, .44f, 0.f, .22f * side, 26.f, 15.f, sMain);
            for (int s = 0; s < 2; s++) {
                float inS = s ? -1.f : 1.f;
                float legAbd = prone ? -.42f * inS : -.16f * inS;
                float hpX = (s == leadSide) ? -1.38f : -1.18f;
                float knX = (s == leadSide) ?  1.92f :  1.72f;
                driveLeg(s, hpX, legAbd, 0.f, knX, -.34f, k == 2 && s != leadSide ? 0.f : sLeg);
                driveArm(s, .92f, .66f * inS, -.90f * inS, 2.02f, .52f, k == 2 && s != leadSide ? .50f : sMain);
            }
            break;
        }
        case DRAW: {
            int lead = leadSide, oth = 1 - leadSide;
            float inLead = lead ? -1.f : 1.f;
            float inOth = oth ? -1.f : 1.f;
            if (k == 0) {
                driveTo(J_SPINE_LOW, .24f, .10f * side, 0.f, 122.f, 82.f, .85f);
                driveTo(J_SPINE_MID, .22f, .10f * side, 0.f, 118.f, 80.f, .85f);
                driveLeg(lead, -1.25f, prone ? -.40f * inLead : -.18f * inLead, 0.f, 1.78f, -.32f, 1.f);
                driveArm(oth, .74f, .58f * inOth, -.75f * inOth, 1.55f, .35f, .92f);
            } else if (k == 1) {
                driveLeg(oth, -1.05f, prone ? -.36f * inOth : -.14f * inOth, 0.f, 1.52f, -.26f, .92f);
                driveArm(lead, .55f, .42f * inLead, -.45f * inLead, 1.25f, .30f, .65f);
            } else {
                driveLeg(lead, -.72f, -.12f * inLead, 0.f, 1.15f, -.20f, .65f);
                driveArm(lead, .48f, .38f * inLead, -.42f * inLead, 1.18f, .25f, .60f);
            }
            break;
        }
        case CLENCH: {
            float sMain = k == 0 ? 1.f : k == 1 ? .80f : .58f;
            driveTo(J_SPINE_LOW, .26f, -.14f * side, -.18f * side, 126.f, 86.f, sMain);
            driveTo(J_SPINE_MID, .28f, -.14f * side, -.22f * side, 122.f, 82.f, sMain);
            driveTo(J_NECK, .18f, 0.f, -.32f * side, 36.f, 22.f, sMain);
            driveTo(J_HEAD, .20f, 0.f, -.40f * side, 24.f, 14.f, sMain);
            if (k == 0) {
                for (int s = 0; s < 2; s++) {
                    float inS = s ? -1.f : 1.f;
                    driveArm(s, .76f, .52f * inS, -.68f * inS, 2.10f, .68f, 1.f);
                }
            } else if (k == 1) {
                float inLead = leadSide ? -1.f : 1.f;
                driveArm(leadSide, .68f, .48f * inLead, -.58f * inLead, 1.95f, .62f, .88f);
                driveLeg(leadSide, -.78f, -.16f * inLead, 0.f, 1.28f, -.22f, .85f);
            } else {
                int oth = 1 - leadSide;
                float inOth = oth ? -1.f : 1.f;
                driveArm(oth, .58f, .44f * inOth, -.52f * inOth, 1.72f, .52f, .68f);
            }
            break;
        }
        case FLEX: {
            int active = (k == 1) ? (1 - leadSide) : leadSide;
            float inAct = active ? -1.f : 1.f;
            float sMain = k == 0 ? 1.f : k == 1 ? .82f : .60f;
            driveTo(J_SPINE_LOW, .26f, .10f * side, .14f * side, 124.f, 84.f, sMain);
            driveTo(J_SPINE_MID, .28f, .12f * side, .16f * side, 120.f, 80.f, sMain);
            driveTo(J_NECK, .20f, 0.f, -.28f * inAct, 36.f, 22.f, sMain);
            driveTo(J_HEAD, .24f, 0.f, -.36f * inAct, 24.f, 14.f, sMain);
            driveArm(active, 1.30f, .48f * inAct, -.58f * inAct, 1.72f, .46f, sMain);
            if (k == 0) driveLeg(1 - active, -.48f, 0.f, 0.f, .82f, -.16f, .65f);
            break;
        }
        case EXTEND: {
            float sMain = k == 0 ? 1.f : k == 1 ? .78f : .56f;
            driveTo(J_SPINE_LOW, -.20f, 0.f, 0.f, 134.f, 92.f, sMain);
            driveTo(J_SPINE_MID, -.18f, 0.f, 0.f, 130.f, 88.f, sMain);
            driveTo(J_NECK, -.26f, 0.f, 0.f, 40.f, 24.f, sMain);
            driveTo(J_HEAD, -.34f, 0.f, 0.f, 26.f, 15.f, sMain);
            for (int s = 0; s < 2; s++) {
                float outS = s ? 1.f : -1.f;
                if (k == 0) {
                    driveLeg(s, .20f, .12f * outS, 0.f, .06f, .58f, 1.f);
                    driveArm(s, -.18f, .42f * outS, .25f * outS, .14f, -.45f, 1.f);
                } else if (k == 1 && s != leadSide) {
                    driveLeg(s, .16f, .10f * outS, 0.f, .08f, .52f, .82f);
                } else if (k == 2 && s == leadSide) {
                    driveArm(s, -.14f, .34f * outS, .18f * outS, .18f, -.38f, .62f);
                }
            }
            break;
        }
        default:
            break;
    }
}
