#pragma once
// Called after impact control, using the previous substep's support planes.
// Dying movements: up to three distinct, diminishing contractions (wound clutch,
// torso roll, fetal curl, leg draw, arm clench, flex, extend), each fading out
// passively so gravity and tendons release the limbs naturally.
inline void groundMotion(Rig& r, const RbConfig& cfg) {
    r.agonyActive = false;
    if (cfg.reactionMode != 3 || !cfg.reactionStrength || r.stopped || r.wokenFromSleep || r.asleep) return;
    if (r.inWater) { r.stopped = true; return; }

    // Follow-up shot recoil flinch during ground agony (before expiring).
    if (r.flinchTimer > 0.f) {
        r.flinchTimer = fmaxf(0.f, r.flinchTimer - (1.f / 120.f));
        float fEnv = smoothStep(r.flinchTimer / 0.14f) * (cfg.reactionStrength * 0.01f);
        r.agonyActive = true;
        r.reacted = true;
        setMotorEuler(r.joints[J_SPINE_LOW], 0.36f, 0.18f * r.asymmetry, 0.20f * r.asymmetry, 160.f * fEnv, 105.f * fEnv);
        setMotorEuler(r.joints[J_SPINE_MID], 0.38f, 0.20f * r.asymmetry, 0.22f * r.asymmetry, 158.f * fEnv, 102.f * fEnv);
        setMotorEuler(r.joints[J_NECK],      0.26f, 0.f, -0.32f * r.asymmetry, 65.f * fEnv, 38.f * fEnv);
        setMotorEuler(r.joints[J_HEAD],      0.32f, 0.f, -0.40f * r.asymmetry, 48.f * fEnv, 28.f * fEnv);
        for (int s = 0; s < 2; ++s) {
            float inS = s ? -1.f : 1.f;
            setMotorEuler(r.joints[s ? J_SHLDR_R : J_SHLDR_L], 0.72f, 0.56f * inS, -0.65f * inS, 120.f * fEnv, 78.f * fEnv);
            setMotorEuler(r.joints[s ? J_ELBOW_R : J_ELBOW_L], 1.75f, 0.f, 0.f, 110.f * fEnv, 68.f * fEnv);
        }
        if (r.flinchTimer <= 0.f && r.bout >= r.agonyBouts) {
            r.stopped = true;
        }
        return;
    }

    if (r.gesture == STILL) { r.stopped = true; return; }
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
    // Finish before the 7.5 s cap so the last release is never cut short (and never compress bouts).
    float span = fminf(clampf(cfg.reactionMs * .001f, .35f, 5.5f) * (.92f + .025f * float((r.pattern >> 15) & 7u)),
                       fmaxf(0.5f, 7.2f - r.opening.time - r.landed - delay));
    if (t >= span || r.age > 7.5f) { r.stopped = true; return; }
    if (t <= 0 || r.age - r.lastSupport > .22f) return;

    constexpr float start[4]  = {0.00f, 0.32f, 0.60f, 0.82f};
    constexpr float length[4] = {0.30f, 0.25f, 0.20f, 0.16f};
    constexpr float force[4]  = {1.00f, 0.88f, 0.72f, 0.54f};
    bool testOverride = (uint8_t(r.gesture) != r.plannedGesture);
    int maxBouts = testOverride ? 3 : int(r.agonyBouts);
    if (maxBouts <= 0) { r.stopped = true; return; }
    if (maxBouts > 4) maxBouts = 4;

    float u = t / span;
    int k = (u < start[1]) ? 0 : (u < start[2]) ? 1 : (u < start[3]) ? 2 : 3;
    if (k >= maxBouts) { r.stopped = true; return; }
    float x = (u - start[k]) / length[k];
    float strength = cfg.reactionStrength * .01f;
    float gravComp = clampf(cfg.gravityPercent * .01f, .85f, 1.55f);

    // Continuous living breathing / tremor micro-layer during pauses between bouts
    // (keeps agonyActive=false so quiet friction stays high and limbs stay settled).
    if (x >= 1.f) {
        if (k + 1 < maxBouts && r.bout > 0) {
            float bEnv = (1.f - u) * strength * 0.58f;
            float wave = sinf(t * 3.8f + r.breathPhase);
            auto breathDrive = [&](int j, float bx, float stiff, float maxT) {
                Quat swing, twist;
                swingTwistDecompose(r.rest[j], {0, 1, 0}, swing, twist);
                Vec3 sw = quatToRotVec(swing);
                float tw = 2.f * atan2f(clampf(twist.y, -1.f, 1.f), clampf(twist.w, -1.f, 1.f));
                setMotorEuler(r.joints[j], sw.x + bx, sw.z, tw, stiff * bEnv * gravComp, maxT * bEnv * gravComp);
            };
            breathDrive(J_SPINE_MID, 0.08f * wave, 28.f, 12.f);
            breathDrive(J_NECK,      0.09f * wave, 18.f,  8.f);
        }
        return;
    }
    if (k >= 1 && x < 0.05f && r.age + r.opening.time > 5.8f) { r.stopped = true; return; }

    Vec3 thorFwd = normalizeSafe(quatRotate(r.bodies[B_THORAX].q, {0, 0, 1}), {0, 0, 1});
    Vec3 thorRight = normalizeSafe(quatRotate(r.bodies[B_THORAX].q, {1, 0, 0}), {1, 0, 0});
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

    // Move target into the gesture pose quickly enough to hold a painful peak, then fade out passively.
    float painTremor = sinf(t * 9.5f + r.breathPhase) * 0.045f * smoothStep(x / 0.25f) * smoothStep((1.f - x) / 0.30f);
    float prog = smoothStep(x / .60f) + painTremor;
    prog = clampf(prog, 0.f, 1.f);
    float tone = smoothStep(x / .16f) * smoothStep((1.f - x) / .32f) * force[k] * strength;
    r.agonyActive = (x < .80f);

    bool prone = thorFwd.y < -.35f;
    bool supine = thorFwd.y > .35f;
    bool onLeftFlank = thorRight.y > .35f;
    bool onRightFlank = thorRight.y < -.35f;
    int z = r.hitZone;
    int leadSide = (z == HIT_ARM_A || z == HIT_LEG_A) ? 0
                 : (z == HIT_ARM_B || z == HIT_LEG_B) ? 1
                 : int(r.pattern & 1u);
    int freeArm = onLeftFlank ? 1 : onRightFlank ? 0 : leadSide;
    float side = leadSide ? 1.f : -1.f;
    Gesture curG = testOverride ? r.gesture : Gesture(r.agonyChain[k]);

    auto handGripping = [&](int s) {
        return r.grip.handBody == (s ? B_HAND_R : B_HAND_L);
    };
    float effGravComp = (curG == SIGH || curG == SPRAWL) ? 1.0f : gravComp;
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
        setMotorEuler(r.joints[j], gx, gz, gy, stiff * tone * effGravComp, maxT * tone * effGravComp);
        r.reacted = true;
    };
    auto driveArm = [&](int s, float shX, float shZ, float shY, float elX, float wrX, float share = 1.f) {
        if (handGripping(s) || share <= 0.f) return;
        int sh = s ? J_SHLDR_R : J_SHLDR_L;
        driveTo(sh,     shX, shZ, shY, 122.f, 82.f, share);
        driveTo(sh + 1, elX, 0.f, 0.f, 106.f, 68.f, share);
        driveTo(sh + 2, wrX, 0.f, 0.f,  36.f, 20.f, share);
    };
    auto driveLeg = [&](int s, float hpX, float hpZ, float hpY, float knX, float akX, float share = 1.f) {
        if (share <= 0.f) return;
        int hp = s ? J_HIP_R : J_HIP_L;
        driveTo(hp,     hpX, hpZ, hpY, 96.f, 74.f, share);
        driveTo(hp + 1, knX, 0.f, 0.f, 84.f, 60.f, share);
        driveTo(hp + 2, akX, 0.f, 0.f, 44.f, 26.f, share);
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
    auto assistCrawl = [&](float targetSpeed) {
        if (!prone) return;
        Vec3 fwdXZ = quatRotate(r.bodies[B_THORAX].q, {0, 1, 0});
        fwdXZ.y = 0.f;
        if (lenSq(fwdXZ) < 1.e-4f) return;
        fwdXZ = normalizeSafe(fwdXZ, {0, 0, 1});
        float spd = clampf(targetSpeed * effortWave(x) * strength, 0.f, 0.34f);
        if (spd <= 1.e-4f) return;
        for (int i = 0; i <= B_THORAX; ++i) {
            auto& b = r.bodies[i];
            float lack = spd - dot(b.v, fwdXZ);
            if (lack > 0.f) b.v += fwdXZ * (lack * 0.22f);
        }
        r.reacted = true;
    };
    auto aimArmAtEnvSurface = [&](int s, float share) -> bool {
        if (!r.hasEnvSurface || handGripping(s) || share <= 0.f || tone <= 1.e-4f) return false;
        const RigidBody& thor = r.bodies[B_THORAX];
        if (r.envSurfacePos.y < thor.x.y - 0.10f) return false;
        int jSh = s ? J_SHLDR_R : J_SHLDR_L;
        Vec3 shPivot = thor.x + quatRotate(thor.q, r.joints[jSh].rParent);
        Vec3 toSurf = r.envSurfacePos - shPivot;
        float d2 = lenSq(toSurf);
        if (d2 < 0.01f || d2 > 0.72f * 0.72f) return false;
        Quat qShRefW = quatMul(thor.q, r.joints[jSh].qParentRef);
        Vec3 dirLocal = quatInvRotate(qShRefW, normalizeSafe(toSurf, {0, 1, 0}));
        Quat qAim = quatFromTo({0, 1, 0}, dirLocal);
        Quat qSw, qTw;
        swingTwistDecompose(qAim, {0, 1, 0}, qSw, qTw);
        Vec3 sw = quatToRotVec(qSw);
        float tw = 2.f * atan2f(clampf(qTw.y, -1.f, 1.f), clampf(qTw.w, -1.f, 1.f));
        driveTo(jSh, sw.x, sw.z, tw, 118.f, 76.f, share);
        driveTo(jSh + 1, 0.58f, 0.f, 0.f, 92.f, 58.f, share);
        driveTo(jSh + 2, -0.35f, 0.f, 0.f, 34.f, 18.f, share);
        return true;
    };

    switch (curG) {
        case CLUTCH: {
            bool armHit = (z == HIT_ARM_A || z == HIT_ARM_B);
            bool legHit = (z == HIT_LEG_A || z == HIT_LEG_B);
            if (armHit) {
                int inj = leadSide, oth = 1 - leadSide;
                float inInj = inj ? -1.f : 1.f;
                float inOth = oth ? -1.f : 1.f;
                float sMain = k == 0 ? 1.f : k == 1 ? .85f : .60f;
                driveTo(J_SPINE_LOW, .32f, .18f * side, -.28f * side, 168.f, 118.f, sMain);
                driveTo(J_SPINE_MID, .34f, .22f * side, -.32f * side, 164.f, 114.f, sMain);
                driveTo(J_NECK, .28f, 0.f, .36f * side, 62.f, 38.f, sMain);
                driveTo(J_HEAD, .32f, 0.f, .46f * side, 44.f, 26.f, sMain);
                // Injured arm tucks against ribs while the opposite hand reaches high across to the shoulder.
                driveArm(inj, .38f, .58f * inInj, -.45f * inInj, 1.25f, .35f, sMain);
                driveArm(oth, prone ? .60f : .85f, .85f * inOth, -1.05f * inOth, prone ? 1.55f : 1.95f, .40f, sMain);
                if (k <= 1) driveLeg(oth, -.65f, -.14f * inOth, 0.f, 1.10f, -.22f, k == 0 ? .85f : .55f);
            } else if (legHit) {
                int inj = leadSide, oth = 1 - leadSide;
                float inInj = inj ? -1.f : 1.f;
                float inOth = oth ? -1.f : 1.f;
                float sMain = k == 0 ? 1.f : k == 1 ? .82f : .58f;
                float abd = prone ? -.42f * inInj : -.16f * inInj;
                driveTo(J_SPINE_LOW, .40f, .22f * side, .26f * side, 174.f, 122.f, sMain);
                driveTo(J_SPINE_MID, .42f, .24f * side, .30f * side, 170.f, 118.f, sMain);
                driveTo(J_NECK, .32f, 0.f, .28f * side, 62.f, 38.f, sMain);
                driveTo(J_HEAD, .36f, 0.f, .32f * side, 44.f, 26.f, sMain);
                driveLeg(inj, -1.24f, abd, 0.f, 1.76f, -.32f, sMain);
                if (k == 1) driveLeg(oth, -.55f, -.12f * inOth, 0.f, .92f, -.15f, .72f);
                // Same-side arm (and supporting arm on bout 0) reaches down toward thigh/knee.
                driveArm(inj, .68f, .52f * inInj, -.40f * inInj, .72f, .25f, sMain);
                if (k == 0) driveArm(oth, .58f, .62f * inOth, -.75f * inOth, .92f, .25f, .80f);
            } else {
                // Torso / blast / unknown: both hands pull firmly across chest/abdomen.
                float sMain = k == 0 ? 1.f : k == 1 ? .86f : .62f;
                driveTo(J_SPINE_LOW, .38f, .14f * side, .22f * side, 174.f, 122.f, sMain);
                driveTo(J_SPINE_MID, .40f, .16f * side, .26f * side, 170.f, 118.f, sMain);
                driveTo(J_NECK, .30f, 0.f, -.28f * side, 62.f, 38.f, sMain);
                driveTo(J_HEAD, .36f, 0.f, -.34f * side, 44.f, 26.f, sMain);
                float shX = prone ? .55f : .88f;
                float elX = prone ? 1.65f : 1.95f;
                for (int s = 0; s < 2; s++) {
                    float inS = s ? -1.f : 1.f;
                    float share = (k == 2 && s != leadSide) ? .0f : sMain;
                    driveArm(s, shX, .76f * inS, -1.00f * inS, elX, .45f, share);
                }
                if (k <= 1 && (r.pattern & 8u)) {
                    int legA = k == 1 ? (1 - leadSide) : leadSide;
                    float inLeg = legA ? -1.f : 1.f;
                    driveLeg(legA, -.55f, prone ? -.36f * inLeg : -.24f * inLeg, 0.f, .95f, -.18f, k == 0 ? .82f : .64f);
                }
            }
            break;
        }
        case ROLL: {
            int lead = leadSide, trail = 1 - leadSide;
            float inLead = lead ? -1.f : 1.f;
            float inTrail = trail ? -1.f : 1.f;
            if (k == 0) assistRoll(3.9f, -.55f, side);
            else if (k == 1) assistRoll(2.8f, -.65f, side);
            float sMain = k == 0 ? 1.f : k == 1 ? .82f : .52f;
            driveTo(J_SPINE_LOW, .26f, .26f * side, .56f * side, 178.f, 126.f, sMain);
            driveTo(J_SPINE_MID, .28f, .30f * side, .62f * side, 174.f, 122.f, sMain);
            driveTo(J_NECK, .22f, 0.f, .44f * side, 62.f, 38.f, sMain);
            driveTo(J_HEAD, .24f, 0.f, .52f * side, 44.f, 26.f, sMain);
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
            if (k == 0 && (supine || prone)) assistRoll(3.4f, .05f, side);
            float sMain = k == 0 ? 1.f : k == 1 ? .85f : .58f;
            float sLeg = k == 0 ? 1.f : k == 1 ? .80f : .55f;
            driveTo(J_SPINE_LOW, .48f, .20f * side, .16f * side, 210.f, 155.f, sMain);
            driveTo(J_SPINE_MID, .46f, .20f * side, .18f * side, 204.f, 150.f, sMain);
            driveTo(J_NECK, .38f, 0.f, .20f * side, 62.f, 38.f, sMain);
            driveTo(J_HEAD, .46f, 0.f, .28f * side, 44.f, 26.f, sMain);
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
                driveTo(J_SPINE_LOW, .30f, .14f * side, 0.f, 168.f, 118.f, .92f);
                driveTo(J_SPINE_MID, .28f, .14f * side, 0.f, 164.f, 114.f, .92f);
                driveLeg(lead, -1.32f, prone ? -.42f * inLead : -.18f * inLead, 0.f, 1.86f, -.34f, 1.f);
                driveArm(oth, .82f, .62f * inOth, -.80f * inOth, 1.65f, .38f, .95f);
            } else if (k == 1) {
                driveLeg(oth, -1.14f, prone ? -.38f * inOth : -.14f * inOth, 0.f, 1.62f, -.28f, .95f);
                driveArm(lead, .62f, .46f * inLead, -.48f * inLead, 1.32f, .32f, .72f);
            } else {
                driveLeg(lead, -.82f, -.12f * inLead, 0.f, 1.24f, -.22f, .72f);
                driveArm(lead, .54f, .42f * inLead, -.46f * inLead, 1.24f, .28f, .65f);
            }
            break;
        }
        case CLENCH: {
            float sMain = k == 0 ? 1.f : k == 1 ? .80f : .58f;
            driveTo(J_SPINE_LOW, .30f, -.16f * side, -.22f * side, 168.f, 118.f, sMain);
            driveTo(J_SPINE_MID, .32f, -.16f * side, -.26f * side, 164.f, 114.f, sMain);
            driveTo(J_NECK, .22f, 0.f, -.38f * side, 62.f, 38.f, sMain);
            driveTo(J_HEAD, .24f, 0.f, -.48f * side, 44.f, 26.f, sMain);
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
            int active = (prone || onLeftFlank || onRightFlank) ? freeArm
                       : (k == 1) ? (1 - leadSide) : leadSide;
            float inAct = active ? -1.f : 1.f;
            float sMain = k == 0 ? 1.f : k == 1 ? .82f : .60f;
            if (prone || onLeftFlank || onRightFlank) {
                driveTo(J_SPINE_LOW, -.14f, .10f * side, .14f * side, 118.f, 78.f, sMain);
                driveTo(J_SPINE_MID, -.14f, .12f * side, .16f * side, 114.f, 74.f, sMain);
                driveTo(J_NECK, -.20f, 0.f, -.24f * inAct, 36.f, 22.f, sMain);
                driveTo(J_HEAD, -.22f, 0.f, -.32f * inAct, 24.f, 14.f, sMain);
                if (!aimArmAtEnvSurface(active, sMain)) {
                    driveArm(active, 0.92f, .32f * inAct, -.22f * inAct, 0.55f, -0.75f, sMain);
                }
                if (k == 0) driveLeg(1 - active, -.48f, 0.f, 0.f, .82f, -.16f, .65f);
            } else {
                driveTo(J_SPINE_LOW, .26f, .10f * side, .14f * side, 124.f, 84.f, sMain);
                driveTo(J_SPINE_MID, .28f, .12f * side, .16f * side, 120.f, 80.f, sMain);
                driveTo(J_NECK, .20f, 0.f, -.28f * inAct, 36.f, 22.f, sMain);
                driveTo(J_HEAD, .24f, 0.f, -.36f * inAct, 24.f, 14.f, sMain);
                driveArm(active, 1.30f, .48f * inAct, -.58f * inAct, 1.72f, .46f, sMain);
                if (k == 0) driveLeg(1 - active, -.48f, 0.f, 0.f, .82f, -.16f, .65f);
            }
            break;
        }
        case EXTEND: {
            float sMain = k == 0 ? 1.f : k == 1 ? .78f : .56f;
            driveTo(J_SPINE_LOW, -.24f, 0.f, 0.f, 178.f, 124.f, sMain);
            driveTo(J_SPINE_MID, -.22f, 0.f, 0.f, 174.f, 120.f, sMain);
            driveTo(J_NECK, -.30f, 0.f, 0.f, 62.f, 38.f, sMain);
            driveTo(J_HEAD, -.38f, 0.f, 0.f, 44.f, 26.f, sMain);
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
        case SPRAWL: {
            float sMain = k == 0 ? 1.f : k == 1 ? .76f : .52f;
            driveTo(J_SPINE_LOW, -.06f, .06f * side, .12f * side, 82.f, 52.f, sMain);
            driveTo(J_SPINE_MID, -.04f, .08f * side, .16f * side, 78.f, 48.f, sMain);
            driveTo(J_NECK, .08f, 0.f, .38f * side, 30.f, 18.f, sMain);
            driveTo(J_HEAD, .10f, 0.f, .50f * side, 22.f, 12.f, sMain);
            for (int s = 0; s < 2; s++) {
                float inS = s ? -1.f : 1.f;
                driveLeg(s, .06f, -.34f * inS, 0.f, .08f, .18f, sMain);
                driveArm(s, .14f, -.62f * inS, .22f * inS, .24f, -.18f, k == 2 && s != leadSide ? .45f : sMain);
            }
            break;
        }
        case SIGH: {
            float sMain = k == 0 ? 1.f : k == 1 ? .70f : .45f;
            float sighScale = prone ? .45f : 1.f;
            driveTo(J_SPINE_MID, (k == 0 ? .10f : -.06f), .06f * side, .10f * side, 72.f * sighScale, 42.f * sighScale, sMain);
            driveTo(J_NECK, .14f, .06f * side, .36f * side, 28.f, 16.f, sMain);
            driveTo(J_HEAD, .18f, .08f * side, .48f * side, 22.f, 12.f, sMain);
            if (k <= 1 && !prone) {
                int s = (k == 0) ? leadSide : (1 - leadSide);
                float inS = s ? -1.f : 1.f;
                driveArm(s, .28f, -.28f * inS, 0.f, .45f, -.10f, sMain * .75f);
            }
            break;
        }
        case REACH: {
            int lead = leadSide, oth = 1 - leadSide;
            float inLead = lead ? -1.f : 1.f;
            float inOth = oth ? -1.f : 1.f;
            float sMain = k == 0 ? 1.f : k == 1 ? .85f : .62f;
            driveTo(J_SPINE_LOW, .18f, -.16f * side, -.24f * side, 152.f, 106.f, sMain);
            driveTo(J_SPINE_MID, .20f, -.18f * side, -.28f * side, 148.f, 102.f, sMain);
            driveTo(J_NECK, .22f, 0.f, -.42f * side, 56.f, 34.f, sMain);
            driveTo(J_HEAD, .26f, 0.f, -.52f * side, 40.f, 24.f, sMain);
            if (!aimArmAtEnvSurface(lead, sMain)) {
                driveArm(lead, 1.32f, -.25f * inLead, 0.f, .24f, -.42f, sMain);
            }
            driveArm(oth, .32f, -.46f * inOth, 0.f, .44f, -.16f, sMain * .75f);
            if (k == 0) driveLeg(oth, -.65f, -.16f * inOth, 0.f, 1.12f, -.22f, .78f);
            break;
        }
        case WRITHE: {
            // Whole-body counter-torsion, alternating side on subsequent bouts.
            float ws = ((k & 1) ? -1.f : 1.f) * side;
            if (k <= 1) assistRoll(2.2f, .25f, ws);
            int drawLeg = (ws > 0.f) ? 1 : 0;
            int braceArm = 1 - drawLeg;
            float inDraw = drawLeg ? -1.f : 1.f;
            float inBrace = braceArm ? -1.f : 1.f;
            float sMain = k == 0 ? 1.f : k == 1 ? .88f : .66f;
            driveTo(J_SPINE_LOW, .32f, .28f * ws, -.58f * ws, 178.f, 128.f, sMain);
            driveTo(J_SPINE_MID, .34f, .30f * ws,  .62f * ws, 174.f, 124.f, sMain);
            driveTo(J_NECK, .26f, -.18f * ws, -.52f * ws, 62.f, 38.f, sMain);
            driveTo(J_HEAD, .30f, -.20f * ws, -.64f * ws, 44.f, 26.f, sMain);
            driveLeg(drawLeg, -1.18f, prone ? -.38f * inDraw : -.24f * inDraw, .22f * ws, 1.68f, -.32f, sMain);
            driveLeg(1 - drawLeg, -.22f, .14f * inDraw, 0.f, .45f, .18f, sMain * .70f);
            driveArm(drawLeg, .88f, .64f * inDraw, -.82f * inDraw, 1.85f, .44f, sMain);
            driveArm(braceArm, .42f, -.52f * inBrace, .25f * inBrace, .72f, -.38f, sMain * .88f);
            break;
        }
        case PROP: {
            // Weak attempt to prop up / turn onto one elbow, then heavy passive collapse.
            int propArm = leadSide, othArm = 1 - leadSide;
            float inProp = propArm ? -1.f : 1.f;
            float inOth = othArm ? -1.f : 1.f;
            if (k == 0 && (supine || prone)) assistRoll(2.6f, .25f, side);
            float sMain = k == 0 ? 1.f : k == 1 ? .82f : .58f;
            driveTo(J_SPINE_LOW, prone ? -.24f : .34f, .22f * side, .36f * side, 185.f, 134.f, sMain);
            driveTo(J_SPINE_MID, prone ? -.26f : .38f, .24f * side, .40f * side, 180.f, 130.f, sMain);
            driveTo(J_NECK, prone ? -.30f : .26f, 0.f, .38f * side, 62.f, 38.f, sMain);
            driveTo(J_HEAD, prone ? -.34f : .30f, 0.f, .46f * side, 44.f, 26.f, sMain);
            driveArm(propArm, .96f, -.28f * inProp, -.24f * inProp, 1.18f, -.45f, sMain);
            if (!aimArmAtEnvSurface(othArm, sMain * .85f)) {
                driveArm(othArm, .78f, .62f * inOth, -.74f * inOth, 1.62f, .32f, sMain * .85f);
            }
            driveLeg(othArm, -1.05f, prone ? -.36f * inOth : -.18f * inOth, 0.f, 1.56f, -.28f, sMain * .90f);
            break;
        }
        case CRAWL: {
            // Slow prone crawl attempt: reach forward, bend opposite leg, drag torso a few cm, then collapse.
            int reachArm = leadSide, pushLeg = 1 - leadSide;
            int dragArm = 1 - leadSide;
            float inReach = reachArm ? -1.f : 1.f;
            float inDrag = dragArm ? -1.f : 1.f;
            float inPush = pushLeg ? -1.f : 1.f;
            if (!prone && k == 0) {
                assistRoll(3.6f, -.25f, side);
            } else if (prone) {
                assistCrawl(0.32f);
            }
            float sMain = k == 0 ? 1.f : k == 1 ? .82f : .56f;
            float pullEl = 0.35f + 0.72f * smoothStep((x - 0.30f) / 0.50f);
            driveTo(J_SPINE_LOW, prone ? -.16f : .20f, .14f * side, .22f * side, 152.f, 108.f, sMain);
            driveTo(J_SPINE_MID, prone ? -.18f : .22f, .16f * side, .26f * side, 148.f, 104.f, sMain);
            driveTo(J_NECK, prone ? -.24f : .18f, 0.f, .28f * side, 56.f, 34.f, sMain);
            driveTo(J_HEAD, prone ? -.26f : .22f, 0.f, .34f * side, 40.f, 24.f, sMain);
            driveArm(reachArm, 1.38f, -.22f * inReach, -.16f * inReach, pullEl, -.38f, sMain);
            driveArm(dragArm, .45f, .48f * inDrag, -.32f * inDrag, 1.15f, .18f, sMain * .75f);
            driveLeg(pushLeg, -.95f, prone ? -.38f * inPush : -.18f * inPush, 0.f, 1.48f, -.28f, sMain * .92f);
            break;
        }
        default:
            break;
    }

    // "Dernier souffle": final bout release gently lolls head, wrists, ankles, and any arm pinned on chest.
    if (k == maxBouts - 1 && x >= 0.68f && x < 1.0f && curG != STILL) {
        float lb = smoothStep((x - 0.68f) / 0.24f) * smoothStep((1.f - x) / 0.12f) * strength;
        if (lb > 1.e-4f) {
            setMotorEuler(r.joints[J_NECK], 0.14f, 0.08f * (r.headRestTurn >= 0.f ? 1.f : -1.f),
                          r.headRestTurn * 0.55f, 28.f * lb, 16.f * lb);
            setMotorEuler(r.joints[J_HEAD], 0.24f, 0.10f * (r.headRestTurn >= 0.f ? 1.f : -1.f),
                          r.headRestTurn, 28.f * lb, 16.f * lb);
            for (int s = 0; s < 2; ++s) {
                setMotorEuler(r.joints[s ? J_WRIST_R : J_WRIST_L], r.wristRestCurl[s], 0.f, 0.f, 22.f * lb, 10.f * lb);
                setMotorEuler(r.joints[s ? J_ANKLE_R : J_ANKLE_L], 0.12f + r.ankleRestTilt[s], 0.f, r.ankleRestTilt[s] * 0.5f, 22.f * lb, 10.f * lb);
                if (!handGripping(s)) {
                    int hId = s ? B_HAND_R : B_HAND_L;
                    Vec3 dChest = r.bodies[hId].x - r.bodies[B_THORAX].x;
                    float horizDistSq = dChest.x * dChest.x + dChest.z * dChest.z;
                    if (horizDistSq < 0.24f * 0.24f && dChest.y > -0.05f) {
                        float outS = s ? 1.f : -1.f;
                        setMotorEuler(r.joints[s ? J_SHLDR_R : J_SHLDR_L], 0.18f, 0.45f * outS, 0.f, 24.f * lb, 14.f * lb);
                        setMotorEuler(r.joints[s ? J_ELBOW_R : J_ELBOW_L], 0.35f, 0.f, 0.f, 20.f * lb, 12.f * lb);
                    }
                }
            }
        }
    }
}
