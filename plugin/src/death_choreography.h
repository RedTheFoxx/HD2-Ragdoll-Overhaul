#pragma once
// Composable, environment-aware procedural death choreography framework.
// Included inside namespace rb after WorldSweepFn and obstacles.h.

struct ChoreoHistory {
    ChoreoType choreos[3]{};
    int choreoCount = 0;
    ArmStyle arms[2]{};
    int armCount = 0;

    void reset() {
        choreoCount = 0;
        armCount = 0;
    }

    bool hasRecentChoreo(ChoreoType c, int window) const {
        int n = (window < choreoCount) ? window : choreoCount;
        for (int i = 0; i < n; ++i) {
            if (choreos[i] == c) return true;
        }
        return false;
    }

    bool hasRecentArm(ArmStyle a, int window) const {
        int n = (window < armCount) ? window : armCount;
        for (int i = 0; i < n; ++i) {
            if (arms[i] == a) return true;
        }
        return false;
    }

    void recordChoreo(ChoreoType c) {
        choreos[2] = choreos[1];
        choreos[1] = choreos[0];
        choreos[0] = c;
        if (choreoCount < 3) ++choreoCount;
    }

    void recordArm(ArmStyle a) {
        arms[1] = arms[0];
        arms[0] = a;
        if (armCount < 2) ++armCount;
    }
};

inline ChoreoHistory& choreoHistory() {
    static ChoreoHistory h{};
    return h;
}

inline ChoreoType pickChoreo(const ChoreoType* pool, int n, XorRng& rng, ChoreoHistory& hist) {
    int window = (n - 1 < 3) ? (n - 1) : 3;
    ChoreoType cands[NUM_CHOREO_TYPES]{};
    int nc = 0;
    for (int i = 0; i < n; ++i) {
        if (!hist.hasRecentChoreo(pool[i], window)) {
            cands[nc++] = pool[i];
        }
    }
    ChoreoType chosen = (nc > 0) ? cands[unsigned(rng.unit01() * float(nc)) % unsigned(nc)]
                                 : pool[unsigned(rng.unit01() * float(n)) % unsigned(n)];
    hist.recordChoreo(chosen);
    return chosen;
}

inline ArmStyle pickArmStyle(XorRng& rng, ChoreoHistory& hist) {
    ArmStyle cands[NUM_ARM_STYLES]{};
    int nc = 0;
    for (int i = 0; i < NUM_ARM_STYLES; ++i) {
        ArmStyle a = ArmStyle(i);
        if (!hist.hasRecentArm(a, 2)) cands[nc++] = a;
    }
    ArmStyle chosen = (nc > 0) ? cands[unsigned(rng.unit01() * float(nc)) % unsigned(nc)]
                               : ArmStyle(unsigned(rng.unit01() * float(NUM_ARM_STYLES)) % unsigned(NUM_ARM_STYLES));
    hist.recordArm(chosen);
    return chosen;
}

inline float signedYawBetween(Vec3 fromXZ, Vec3 toXZ) {
    float d = clampf(dot(fromXZ, toXZ), -1.f, 1.f);
    return atan2f(fromXZ.z * toXZ.x - fromXZ.x * toXZ.z, d);
}

inline void senseChoreoEnvironment(Rig& r, WorldSweepFn sweep, void* ctx) {
    auto& a = r.opening;
    a.envProbed = true;
    if (!sweep || r.hitZone == HIT_HEAD || r.hitZone == HIT_BLAST || a.stance == STANCE_KNEEL) return;

    float chestY = a.x[B_PELVIS].y + 0.35f;
    Vec3 origin{a.x[B_PELVIS].x, chestY, a.x[B_PELVIS].z};
    float bestDist = 1.66f;
    bool foundWall = false;
    Vec3 bestPt{}, bestN{};

    // Probe 6 horizontal directions around chest height and confirm head height
    // so tables/railings/crates are not mistaken for full-height walls.
    for (int k = 0; k < 6; ++k) {
        float ang = float(k) * (2.f * PI_F / 6.f) + a.tremorPhase * 0.25f;
        Vec3 dir{cosf(ang), 0.f, sinf(ang)};
        Vec3 delta = dir * 1.65f;
        WorldHit hit = sweep(ctx, origin, delta, 0.14f, false);
        if (!hit.hit || hit.water || fabsf(hit.normal.y) >= 0.35f) continue;
        float dist = len(hit.safePos - origin);
        if (dist < 0.22f || dist > 1.55f || dist >= bestDist) continue;

        Vec3 candN = normalizeSafe({hit.normal.x, 0.f, hit.normal.z}, {-dir.x, 0.f, -dir.z});
        float perpDist = dot(origin - hit.safePos, candN);
        if (perpDist < 0.22f || perpDist > 1.55f || perpDist >= bestDist) continue;

        Vec3 perpDelta = candN * -(perpDist + 0.25f);
        Vec3 tang{-candN.z, 0.f, candN.x};
        WorldHit centerHit = sweep(ctx, origin, perpDelta, 0.12f, false);
        WorldHit headHit   = sweep(ctx, {origin.x, origin.y + 0.35f, origin.z}, perpDelta, 0.12f, false);
        WorldHit sideL     = sweep(ctx, origin - tang * 0.35f, perpDelta, 0.12f, false);
        WorldHit sideR     = sweep(ctx, origin + tang * 0.35f, perpDelta, 0.12f, false);
        auto validFace = [&](const WorldHit& wh) {
            return wh.hit && !wh.water && dot(wh.normal, candN) > 0.80f;
        };
        if (!validFace(centerHit) || !validFace(headHit) || !validFace(sideL) || !validFace(sideR)) {
            continue;
        }

        bestDist = perpDist;
        bestPt = centerHit.safePos;
        bestN = candN;
        foundWall = true;
    }

    if (!foundWall) return;
    a.hasWall = true;
    a.wallPoint = bestPt;
    a.wallNormal = bestN;
    a.wallDist = bestDist;

    Vec3 intoWall{-bestN.x, 0.f, -bestN.z};
    float align = dot(a.moveDirWorld, intoWall);
    XorRng rng{(r.pattern ^ 0x7a2b51c3u ^ r.seed) | 1u};
    float roll = rng.unit01();
    float wallChance = (bestDist < 0.95f && align > -0.25f) ? 0.85f : 0.65f;

    Vec3 pelvFwd = quatRotate(a.q[B_PELVIS], {0.f, 0.f, 1.f});
    Vec3 pelvFwdXZ = normalizeSafe({pelvFwd.x, 0.f, pelvFwd.z}, {0.f, 0.f, 1.f});
    if (a.choreo == CHOREO_FLEE_FALTER && bestDist < 0.65f && align > 0.35f) {
        // Deflect escape path along the wall tangent instead of running face-first into it.
        Vec3 tang{-bestN.z, 0.f, bestN.x};
        if (dot(tang, a.moveDirWorld) < 0.f) tang = tang * -1.f;
        a.moveDirWorld = normalizeSafe(tang, a.moveDirWorld);
        a.moveDirLocal = normalizeSafe(quatInvRotate(a.q[B_PELVIS], a.moveDirWorld), {0.f, 0.f, 1.f});
        a.yawAlign = clampf(signedYawBetween(pelvFwdXZ, a.moveDirWorld), -1.1f, 1.1f);
    } else if (roll < wallChance && a.choreo != CHOREO_INSTANT_DROP) {
        a.choreo = CHOREO_WALL_SLIDE;
        a.moveDirWorld = intoWall;
        a.moveDirLocal = normalizeSafe(quatInvRotate(a.q[B_PELVIS], intoWall), {0.f, 0.f, 1.f});
        a.yawAlign = clampf(signedYawBetween(pelvFwdXZ, a.moveDirWorld), -1.1f, 1.1f);
        a.duration = 1.45f + 0.95f * rng.unit01();
        a.stepCount = uint8_t(bestDist > 0.70f ? 2 : 1);
    }
}

inline void planFall(Rig& r, int chance) {
    uint32_t h = (r.pattern ^ 0xa43d719bu ^ (r.seed * 0x85ebca6bu));
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    XorRng rng{h | 1u};

    auto& a = r.opening;
    a.variant = unsigned(rng.unit01() * 3.f);
    a.dir = quatInvRotate(r.bodies[B_PELVIS].q, r.hitDir);

    // Keep initRigFromGraphicBones as the single source of truth for r.gesture, r.agonyBouts,
    // and the distinct non-repeating r.agonyChain[0..3].
    bool head = (r.hitZone == HIT_HEAD), blast = (r.hitZone == HIT_BLAST);
    if (head && r.vitality > 0.f) {
        r.vitality = 0.f;
        r.agonyBouts = 0;
        r.gesture = STILL;
        r.plannedGesture = uint8_t(STILL);
    }

    float footMinY = fminf(r.bodies[B_FOOT_L].x.y, r.bodies[B_FOOT_R].x.y);
    float kneeMinY = fminf(bodyEndpointWorld(r.bodies[B_SHIN_L], false, false).y,
                           bodyEndpointWorld(r.bodies[B_SHIN_R], false, false).y);
    float supportMinY = fminf(footMinY, kneeMinY);
    float thoraxH = r.bodies[B_THORAX].x.y - supportMinY;
    float pelvH   = r.bodies[B_PELVIS].x.y - supportMinY;
    if (rng.unit01() * 100.f >= chance || thoraxH < 0.48f || r.wokenFromSleep || r.inWater) return;

    Vec3 pelvV = r.bodies[B_PELVIS].v;
    float vHoriz = sqrtf(pelvV.x * pelvV.x + pelvV.z * pelvV.z);
    float footDiffY = fabsf(r.bodies[B_FOOT_L].x.y - r.bodies[B_FOOT_R].x.y);
    float footSpreadXZ = len({r.bodies[B_FOOT_L].x.x - r.bodies[B_FOOT_R].x.x, 0.f,
                              r.bodies[B_FOOT_L].x.z - r.bodies[B_FOOT_R].x.z});
    if (pelvH < 0.48f) a.stance = STANCE_KNEEL;
    else if (pelvH < 0.64f) a.stance = STANCE_CROUCH;
    else if (vHoriz > 1.05f || footDiffY > 0.18f || footSpreadXZ > 0.46f) a.stance = STANCE_RUN;
    else a.stance = STANCE_STAND;
    a.crouched = (a.stance == STANCE_KNEEL || a.stance == STANCE_CROUCH);
    a.runSpeed = (a.stance == STANCE_RUN) ? fmaxf(vHoriz, 2.15f) : vHoriz;

    ChoreoHistory& hist = choreoHistory();
    if (r.id <= 1) hist.reset();

    // Mix hit direction into a secondary hash so identical seeds with different shot vectors diversify cleanly.
    uint32_t dirHash = uint32_t(int(a.dir.x * 100.f)) * 0x9e3779b9u
                     ^ uint32_t(int(a.dir.y * 100.f)) * 0x85ebca6bu
                     ^ uint32_t(int(a.dir.z * 100.f)) * 0xc2b2ae35u;
    XorRng cr{(h ^ dirHash ^ uint32_t(r.hitZone * 0x27d4eb2du)) | 1u};

    Vec3 pelvFwd = normalizeSafe(quatRotate(r.bodies[B_PELVIS].q, {0.f, 0.f, 1.f}), {0.f, 0.f, 1.f});
    Vec3 pelvFwdXZ = normalizeSafe({pelvFwd.x, 0.f, pelvFwd.z}, {0.f, 0.f, 1.f});
    Vec3 hitXZ = normalizeSafe({r.hitDir.x, 0.f, r.hitDir.z}, pelvFwdXZ);

    if (blast) {
        a.choreo = CHOREO_BLAST_FLING;
        hist.recordChoreo(a.choreo);
    } else if (head) {
        if (a.stance == STANCE_KNEEL) {
            static const ChoreoType headKneelPool[] = {CHOREO_LIMP_COLLAPSE, CHOREO_DOUBLE_OVER};
            a.choreo = pickChoreo(headKneelPool, 2, cr, hist);
        } else {
            a.choreo = (cr.unit01() < 0.55f) ? CHOREO_INSTANT_DROP : CHOREO_LIMP_COLLAPSE;
            hist.recordChoreo(a.choreo);
        }
    } else if (a.stance == STANCE_RUN) {
        static const ChoreoType runPool[] = {
            CHOREO_RUN_TRIP_DIVE, CHOREO_RUN_STAGGER_SLIDE,
            CHOREO_FLEE_FALTER, CHOREO_WOUND_STAGGER_SPIN
        };
        a.choreo = pickChoreo(runPool, 4, cr, hist);
    } else if (a.stance == STANCE_KNEEL) {
        static const ChoreoType kneelPool[] = {
            CHOREO_KNEEL_COLLAPSE, CHOREO_DOUBLE_OVER, CHOREO_WOUND_STAGGER_SPIN,
            CHOREO_BRACE_AND_TOPPLE, CHOREO_DRAMATIC_REACH
        };
        a.choreo = pickChoreo(kneelPool, 5, cr, hist);
    } else if (a.stance == STANCE_CROUCH) {
        static const ChoreoType crouchPool[] = {
            CHOREO_KNEEL_COLLAPSE, CHOREO_DOUBLE_OVER, CHOREO_LIMP_COLLAPSE,
            CHOREO_WOUND_STAGGER_SPIN, CHOREO_DRAMATIC_REACH, CHOREO_BRACE_AND_TOPPLE
        };
        a.choreo = pickChoreo(crouchPool, 6, cr, hist);
    } else if (r.hitZone == HIT_LEG_A || r.hitZone == HIT_LEG_B) {
        static const ChoreoType legPool[] = {
            CHOREO_KNEEL_COLLAPSE, CHOREO_STUMBLE_STEPS, CHOREO_LIMP_COLLAPSE,
            CHOREO_BRACE_AND_TOPPLE, CHOREO_DRAMATIC_REACH, CHOREO_FLEE_FALTER
        };
        a.choreo = pickChoreo(legPool, 6, cr, hist);
    } else if (r.hitZone == HIT_ARM_A || r.hitZone == HIT_ARM_B) {
        static const ChoreoType armPool[] = {
            CHOREO_WOUND_STAGGER_SPIN, CHOREO_STUMBLE_STEPS, CHOREO_BACKPEDAL_FALL,
            CHOREO_FLEE_FALTER, CHOREO_DRAMATIC_REACH, CHOREO_DOUBLE_OVER
        };
        a.choreo = pickChoreo(armPool, 6, cr, hist);
    } else {
        bool frontalHit = (dot(hitXZ, pelvFwdXZ) < -0.35f);
        if (frontalHit && !hist.hasRecentChoreo(CHOREO_BACKPEDAL_FALL, 2) && cr.unit01() < 0.25f) {
            a.choreo = CHOREO_BACKPEDAL_FALL;
            hist.recordChoreo(a.choreo);
        } else {
            static const ChoreoType torsoPool[] = {
                CHOREO_STUMBLE_STEPS, CHOREO_KNEEL_COLLAPSE, CHOREO_FLEE_FALTER,
                CHOREO_DOUBLE_OVER, CHOREO_BRACE_AND_TOPPLE, CHOREO_LIMP_COLLAPSE,
                CHOREO_WOUND_STAGGER_SPIN, CHOREO_BACKPEDAL_FALL, CHOREO_DRAMATIC_REACH
            };
            a.choreo = pickChoreo(torsoPool, 9, cr, hist);
        }
    }

    a.armStyle    = pickArmStyle(cr, hist);
    a.headStyle   = uint8_t(unsigned(cr.unit01() * 5.f) % 5u);
    a.finishStyle = uint8_t(unsigned(cr.unit01() * 5.f) % 5u);
    a.stepCount   = uint8_t((a.choreo == CHOREO_FLEE_FALTER || a.choreo == CHOREO_RUN_STAGGER_SLIDE ||
                             a.choreo == CHOREO_BACKPEDAL_FALL)
                            ? (2 + int(cr.unit01() * 3.f))
                            : (1 + int(cr.unit01() * 3.f)));
    if (a.stepCount > 4) a.stepCount = 4;

    float uDur = cr.unit01();
    switch (a.choreo) {
        case CHOREO_INSTANT_DROP:
        case CHOREO_BLAST_FLING:
            a.duration = 0.18f + 0.10f * uDur;
            break;
        case CHOREO_RUN_TRIP_DIVE:
            a.duration = 0.85f + 0.65f * uDur;
            break;
        case CHOREO_RUN_STAGGER_SLIDE:
            a.duration = 1.15f + 0.85f * uDur;
            break;
        case CHOREO_WOUND_STAGGER_SPIN:
            a.duration = 1.05f + 0.80f * uDur;
            break;
        case CHOREO_LIMP_COLLAPSE:
            a.duration = 1.00f + 0.80f * uDur;
            break;
        case CHOREO_BRACE_AND_TOPPLE:
            a.duration = 1.15f + 0.85f * uDur;
            break;
        case CHOREO_DOUBLE_OVER:
            a.duration = 1.20f + 0.90f * uDur;
            break;
        case CHOREO_STUMBLE_STEPS:
            a.duration = 1.15f + 0.90f * uDur;
            break;
        case CHOREO_BACKPEDAL_FALL:
            a.duration = 1.15f + 0.90f * uDur;
            break;
        case CHOREO_DRAMATIC_REACH:
            a.duration = 1.30f + 0.90f * uDur;
            break;
        case CHOREO_KNEEL_COLLAPSE:
            a.duration = (a.stance == STANCE_KNEEL) ? (1.15f + 0.90f * uDur) : (1.35f + 0.95f * uDur);
            break;
        case CHOREO_FLEE_FALTER:
            a.duration = 1.25f + 1.00f * uDur;
            break;
        case CHOREO_WALL_SLIDE:
            a.duration = 1.45f + 0.95f * uDur;
            break;
    }

    a.leanSide    = (cr.unit01() < 0.5f ? -1.f : 1.f) * (0.45f + 0.55f * cr.unit01());
    a.tempoSkew   = -0.25f + 0.50f * cr.unit01();
    a.tremorPhase = cr.unit01() * 2.f * PI_F;
    a.tremorFreq  = 6.f + 9.f * cr.unit01();
    a.strideLen   = 0.34f + 0.32f * cr.unit01();
    a.kneelDepth  = 0.55f + 0.40f * cr.unit01();
    float turnSign = (r.hitZone == HIT_ARM_A || r.hitZone == HIT_LEG_A) ? -1.f
                   : (r.hitZone == HIT_ARM_B || r.hitZone == HIT_LEG_B) ?  1.f
                   : (a.leanSide >= 0.f ? 1.f : -1.f);
    a.turnTotal = turnSign * ((a.choreo == CHOREO_WOUND_STAGGER_SPIN)
                              ? (1.15f + 1.05f * cr.unit01())
                              : (0.18f + 0.72f * cr.unit01()));

    // Travel direction aligned to stance & momentum.
    bool frontalHitDir = (dot(hitXZ, pelvFwdXZ) < -0.35f);
    if (a.stance == STANCE_RUN) {
        a.moveDirWorld = (vHoriz > 0.65f) ? normalizeSafe({pelvV.x, 0.f, pelvV.z}, pelvFwdXZ) : pelvFwdXZ;
    } else if (a.choreo == CHOREO_BACKPEDAL_FALL) {
        a.moveDirWorld = normalizeSafe(pelvFwdXZ * -0.85f + hitXZ * 0.45f, pelvFwdXZ * -1.f);
    } else if (a.stance == STANCE_KNEEL) {
        a.moveDirWorld = hitXZ;
    } else if (a.choreo == CHOREO_FLEE_FALTER) {
        float fleeYaw = cr.signedUnit() * 0.85f;
        Vec3 away = normalizeSafe({hitXZ.x + pelvFwdXZ.x * 0.55f, 0.f, hitXZ.z + pelvFwdXZ.z * 0.55f}, pelvFwdXZ);
        a.moveDirWorld = normalizeSafe(quatRotate(quatFromAxisAngle({0.f, 1.f, 0.f}, fleeYaw), away), pelvFwdXZ);
    } else if (frontalHitDir && (a.choreo == CHOREO_DOUBLE_OVER || a.choreo == CHOREO_KNEEL_COLLAPSE ||
                                 a.choreo == CHOREO_LIMP_COLLAPSE || a.choreo == CHOREO_DRAMATIC_REACH ||
                                 a.choreo == CHOREO_BRACE_AND_TOPPLE)) {
        Vec3 lat = cross({0.f, 1.f, 0.f}, pelvFwdXZ) * (a.leanSide >= 0.f ? 1.f : -1.f);
        float du = cr.unit01();
        if (du < 0.38f) {
            a.moveDirWorld = normalizeSafe(pelvFwdXZ * 0.85f + lat * 0.35f, pelvFwdXZ);
        } else if (du < 0.72f) {
            a.moveDirWorld = normalizeSafe(lat * 0.90f + pelvFwdXZ * 0.25f, lat);
        } else {
            a.moveDirWorld = normalizeSafe(hitXZ * 0.55f + lat * 0.75f, hitXZ);
        }
    } else if (a.choreo == CHOREO_BRACE_AND_TOPPLE || a.choreo == CHOREO_KNEEL_COLLAPSE) {
        Vec3 lat = cross({0.f, 1.f, 0.f}, hitXZ) * (a.leanSide * 0.45f);
        a.moveDirWorld = normalizeSafe(hitXZ * 0.70f + lat, pelvFwdXZ);
    } else {
        Vec3 lat = cross({0.f, 1.f, 0.f}, hitXZ) * (cr.signedUnit() * 0.35f);
        a.moveDirWorld = normalizeSafe(hitXZ + lat, pelvFwdXZ);
    }
    a.moveDirLocal = normalizeSafe(quatInvRotate(r.bodies[B_PELVIS].q, a.moveDirWorld), {0.f, 0.f, 1.f});

    bool steerForward = (a.choreo == CHOREO_FLEE_FALTER || a.choreo == CHOREO_RUN_TRIP_DIVE ||
                         a.choreo == CHOREO_RUN_STAGGER_SLIDE ||
                         (a.choreo == CHOREO_STUMBLE_STEPS && dot(pelvFwdXZ, a.moveDirWorld) > -0.15f));
    a.yawAlign = (a.stance == STANCE_KNEEL || a.choreo == CHOREO_BACKPEDAL_FALL || !steerForward)
               ? 0.f
               : clampf(signedYawBetween(pelvFwdXZ, a.moveDirWorld), -1.1f, 1.1f);

    a.envProbed = false;
    a.hasWall = false;
    a.wallPoint = {};
    a.wallNormal = {0.f, 0.f, 1.f};
    a.wallDist = 0.f;
    a.rootDisp = {};
    a.active = true;
    for (int i = 0; i < NUM_BODIES; ++i) {
        a.x[i] = r.bodies[i].x;
        a.q[i] = r.bodies[i].q;
        a.v[i] = r.bodies[i].v;
        a.w[i] = r.bodies[i].omega;
    }
    a.groundY = supportMinY;
    for (int jIdx = 0; jIdx < NUM_JOINTS; ++jIdx) {
        const Joint& j = r.joints[jIdx];
        Quat qJA = quatMul(a.q[j.parent], j.qParentRef);
        Quat qJB = quatMul(a.q[j.child], j.qChildRef);
        Quat qr = quatMul(quatConj(qJA), qJB);
        if (qr.w < 0.f) qr = {-qr.x, -qr.y, -qr.z, -qr.w};
        a.initRelQ[jIdx] = quatNormalize(qr);
    }
}

inline bool animateOpening(Rig& r, const RbConfig& cfg, float h, WorldSweepFn sweep, void* ctx) {
    auto& a = r.opening;
    a.guided = false;
    if (!a.active) return false;
    if (r.wokenFromSleep || r.inWater) {
        a.active = false;
        return false;
    }

    if (!a.envProbed && sweep) {
        senseChoreoEnvironment(r, sweep, ctx);
    }

    float nextTime = a.time + h;
    float u = clampf(nextTime / fmaxf(a.duration, 0.05f), 0.f, 1.f);
    // Warp timeline gently by tempoSkew so identical choreographies never play at the same rhythm.
    float uw = clampf(u + a.tempoSkew * u * (1.f - u), 0.f, 1.f);
    float blendIn = smoothStep(u / 0.14f);
    float recoil  = effortWave(uw / 0.55f);
    float midWave = smoothStep((uw - 0.18f) / 0.45f);
    float collapse = smoothStep((uw - 0.48f) / 0.52f);
    float tremor = sinf(nextTime * a.tremorFreq + a.tremorPhase) * (1.f - collapse * 0.6f);
    float side = (a.leanSide >= 0.f) ? 1.f : -1.f;
    float yawSteer = a.yawAlign * smoothStep(uw / 0.35f);

    Vec3 d = a.dir;
    int z = r.hitZone;
    bool armHit = (z == HIT_ARM_A || z == HIT_ARM_B);
    bool legHit = (z == HIT_LEG_A || z == HIT_LEG_B);
    bool headHit = (z == HIT_HEAD);
    int lead = (z == HIT_ARM_A || z == HIT_LEG_A) ? 0
             : (z == HIT_ARM_B || z == HIT_LEG_B) ? 1
             : (a.leanSide >= 0.f ? 1 : 0);

    // 1. Joint-local Euler targets (sx, sz, tw) initialized to 0 (canonical rest).
    float sx[NUM_JOINTS]{}, sz[NUM_JOINTS]{}, tw[NUM_JOINTS]{};
    float pelvYaw = 0.f, pelvPitch = 0.f, pelvRoll = 0.f;
    float stepSpeed = 0.f;
    float forwardDot = clampf(dot(a.moveDirLocal, {0.f, 0.f, 1.f}), -1.f, 1.f);
    float stepDirSign = (forwardDot >= -0.15f) ? 1.f : -1.f;

    // Continuous hit-direction signature (guarantees distinct poses for every (hitZone, hitDir)).
    float dirFlex = 0.18f * d.z * (0.4f + 0.6f * midWave);
    float dirLat  = -0.10f * d.x * (0.3f + 0.7f * collapse);
    float dirYaw  = 0.14f * d.x * recoil + 0.10f * d.y * midWave;

    auto addBipedalStep = [&](float phase, float amp, float limpLeg, float crouch, float dirSign) {
        for (int s = 0; s < 2; ++s) {
            float p = phase + (s ? PI_F : 0.f);
            float swing = sinf(p);
            float lift = fmaxf(0.f, cosf(p));
            float limpScale = (legHit && s == lead) ? 0.45f : 1.f;
            float hipBase = -0.16f - 0.34f * crouch;
            float kneeBase = 0.24f + 0.56f * crouch;
            int jHip = s ? J_HIP_R : J_HIP_L;
            int jKnee = s ? J_KNEE_R : J_KNEE_L;
            int jAnk = s ? J_ANKLE_R : J_ANKLE_L;
            float abd = (s ? 0.10f : -0.10f) + (s ? 0.06f : -0.06f) * crouch;
            sx[jHip]  = hipBase - dirSign * swing * amp * limpScale;
            sz[jHip]  = abd + 0.03f * tremor * side;
            tw[jHip]  = (s ? 0.05f : -0.05f) * swing;
            sx[jKnee] = kneeBase + (lift * 0.68f + (limpLeg > 0.f && s == lead ? 0.35f : 0.f)) * amp;
            sx[jAnk]  = -0.18f * lift * amp + 0.14f * crouch;
        }
    };

    switch (a.choreo) {
        case CHOREO_INSTANT_DROP: {
            pelvPitch = 0.18f * uw * d.z + 0.12f * side * uw;
            pelvRoll  = -0.14f * d.x * uw;
            pelvYaw   = a.turnTotal * 0.45f * uw;
            sx[J_SPINE_LOW] = 0.22f * uw + dirFlex;
            sx[J_SPINE_MID] = 0.20f * uw + dirFlex * 0.8f;
            sz[J_SPINE_LOW] = dirLat + 0.06f * side * uw;
            for (int s = 0; s < 2; ++s) {
                sx[s ? J_HIP_R : J_HIP_L]   = -0.42f * uw;
                sx[s ? J_KNEE_R : J_KNEE_L] =  0.72f * uw;
                sx[s ? J_ANKLE_R : J_ANKLE_L] = 0.12f * uw;
            }
            stepSpeed = 0.6f;
            break;
        }
        case CHOREO_BLAST_FLING: {
            pelvPitch = -0.24f * uw * (d.z >= 0.f ? 1.f : -0.8f);
            pelvRoll  = -0.18f * d.x * uw;
            pelvYaw   = a.turnTotal * 0.65f * uw;
            sx[J_SPINE_LOW] = -0.18f * recoil + 0.16f * collapse + dirFlex;
            sx[J_SPINE_MID] = -0.16f * recoil + 0.18f * collapse + dirFlex;
            sz[J_SPINE_LOW] = dirLat * 1.2f;
            for (int s = 0; s < 2; ++s) {
                float out = s ? 1.f : -1.f;
                sx[s ? J_HIP_R : J_HIP_L]   = -0.22f * uw;
                sz[s ? J_HIP_R : J_HIP_L]   = 0.24f * out * recoil;
                sx[s ? J_KNEE_R : J_KNEE_L] = 0.36f * uw;
            }
            stepSpeed = 1.6f;
            break;
        }
        case CHOREO_STUMBLE_STEPS: {
            float phase = uw * float(a.stepCount) * PI_F;
            float amp = 0.58f * (1.f - 0.35f * collapse);
            addBipedalStep(phase, amp, legHit ? 1.f : 0.f, 0.28f * midWave + 0.55f * collapse, stepDirSign);
            pelvYaw   = yawSteer + a.turnTotal * 0.45f * uw + 0.08f * sinf(phase) + dirYaw;
            pelvPitch = 0.16f * midWave + 0.26f * collapse + 0.08f * d.z;
            pelvRoll  = 0.07f * side * midWave + 0.28f * side * collapse + 0.04f * tremor + dirLat;
            sx[J_SPINE_LOW] = 0.24f * midWave + 0.18f * collapse + dirFlex;
            sx[J_SPINE_MID] = 0.22f * midWave + 0.16f * collapse + dirFlex * 0.7f;
            sz[J_SPINE_LOW] = 0.08f * side * midWave + 0.10f * side * collapse + dirLat;
            tw[J_SPINE_MID] = 0.18f * side * sinf(phase * 0.5f) + dirYaw;
            stepSpeed = 1.05f * (1.f - 0.55f * collapse);
            break;
        }
        case CHOREO_FLEE_FALTER: {
            float speed = fmaxf(a.runSpeed, 1.85f);
            float runPhase = (uw * a.duration * speed / 0.56f) * PI_F;
            float falter = smoothStep((uw - 0.62f) / 0.38f);
            float amp = 0.74f * (1.f - 0.45f * falter);
            addBipedalStep(runPhase, amp, legHit ? 1.f : 0.f, 0.20f + 0.75f * falter, 1.f);
            pelvYaw   = yawSteer + a.turnTotal * 0.30f * uw + 0.08f * sinf(runPhase) + dirYaw;
            pelvPitch = 0.22f * (1.f - falter) + 0.40f * falter + 0.06f * d.z;
            pelvRoll  = 0.06f * sinf(runPhase) + 0.28f * side * falter + dirLat;
            sx[J_SPINE_LOW] = 0.26f + 0.22f * falter + dirFlex;
            sx[J_SPINE_MID] = 0.22f + 0.18f * falter + dirFlex * 0.7f;
            sz[J_SPINE_LOW] = 0.08f * side * falter + dirLat;
            tw[J_SPINE_MID] = 0.22f * sinf(runPhase) + dirYaw;
            stepSpeed = speed * (1.f - 0.58f * falter);
            break;
        }
        case CHOREO_KNEEL_COLLAPSE: {
            float drop = smoothStep(uw / 0.42f);
            float pause = smoothStep((uw - 0.42f) / 0.26f);
            float tip = smoothStep((uw - 0.68f) / 0.32f);
            int kneeLeg = legHit ? lead : (a.leanSide >= 0.f ? 1 : 0);
            int braceLeg = 1 - kneeLeg;
            sx[kneeLeg ? J_HIP_R : J_HIP_L]   = (-0.12f + 0.28f * drop) * a.kneelDepth;
            sx[kneeLeg ? J_KNEE_R : J_KNEE_L] = (1.65f * drop + 0.15f * pause) * a.kneelDepth;
            sx[kneeLeg ? J_ANKLE_R : J_ANKLE_L] = 0.40f * drop;
            sx[braceLeg ? J_HIP_R : J_HIP_L]   = -0.95f * drop + 0.20f * tip;
            sx[braceLeg ? J_KNEE_R : J_KNEE_L] = 1.48f * drop - 0.10f * tip;
            sx[braceLeg ? J_ANKLE_R : J_ANKLE_L] = -0.15f * drop;
            pelvYaw   = a.turnTotal * 0.40f * uw + dirYaw;
            pelvPitch = 0.12f * drop + 0.36f * tip * (a.finishStyle == 1 ? -1.f : 1.f) + 0.06f * d.z;
            pelvRoll  = 0.07f * side * pause + 0.34f * side * tip + dirLat;
            sx[J_SPINE_LOW] = 0.22f * drop + 0.16f * pause + 0.14f * tip + dirFlex;
            sx[J_SPINE_MID] = 0.20f * drop + 0.10f * tremor * pause + dirFlex;
            sz[J_SPINE_LOW] = 0.08f * side * pause + 0.14f * side * tip + dirLat;
            stepSpeed = (a.stance == STANCE_KNEEL) ? 0.f : (0.55f * (1.f - drop));
            break;
        }
        case CHOREO_WALL_SLIDE: {
            float reachWall = smoothStep(uw / 0.34f);
            float slideDown = smoothStep((uw - 0.34f) / 0.66f);
            addBipedalStep(uw * float(a.stepCount) * PI_F * 0.85f, 0.36f * (1.f - slideDown), 0.f, slideDown * 0.95f, 1.f);
            for (int s = 0; s < 2; ++s) {
                sx[s ? J_HIP_R : J_HIP_L]   = -0.25f * reachWall - 0.92f * slideDown;
                sx[s ? J_KNEE_R : J_KNEE_L] =  0.30f * reachWall + 1.42f * slideDown;
                sx[s ? J_ANKLE_R : J_ANKLE_L] = -0.12f * slideDown;
            }
            pelvYaw   = yawSteer * 0.65f + a.turnTotal * 0.28f * slideDown + dirYaw;
            pelvPitch = 0.16f * reachWall - 0.10f * slideDown + 0.06f * d.z;
            pelvRoll  = 0.10f * side * slideDown + dirLat;
            sx[J_SPINE_LOW] = 0.18f * reachWall + 0.26f * slideDown + dirFlex;
            sx[J_SPINE_MID] = 0.16f * slideDown + 0.06f * tremor + dirFlex;
            sz[J_SPINE_LOW] = 0.10f * side * slideDown + dirLat;
            stepSpeed = (a.hasWall ? a.wallDist : 0.70f) * (1.f - slideDown);
            break;
        }
        case CHOREO_WOUND_STAGGER_SPIN: {
            float spinPhase = smoothStep(uw / 0.82f);
            float speed = (a.stance == STANCE_RUN) ? fmaxf(a.runSpeed, 1.6f) : 0.85f;
            addBipedalStep(uw * 2.f * PI_F, 0.42f * (1.f - collapse), legHit ? 1.f : 0.f, 0.45f * collapse, 1.f);
            pelvYaw   = a.turnTotal * spinPhase + dirYaw;
            pelvPitch = 0.14f * recoil + 0.22f * collapse + 0.08f * d.z;
            pelvRoll  = 0.10f * side * sinf(spinPhase * PI_F) + 0.26f * side * collapse + dirLat;
            sx[J_SPINE_LOW] = 0.18f * midWave + 0.16f * collapse + dirFlex;
            sx[J_SPINE_MID] = 0.20f * midWave + dirFlex * 0.8f;
            sz[J_SPINE_MID] = 0.12f * side * spinPhase + dirLat;
            tw[J_SPINE_LOW] = 0.30f * side * spinPhase;
            tw[J_SPINE_MID] = 0.32f * side * spinPhase;
            stepSpeed = speed * (1.f - 0.58f * collapse);
            break;
        }
        case CHOREO_DOUBLE_OVER: {
            float hunch = smoothStep(uw / 0.36f);
            float phase = uw * float(a.stepCount) * PI_F * 0.75f;
            addBipedalStep(phase, 0.38f * (1.f - collapse), 0.f, 0.32f * hunch + 0.52f * collapse, stepDirSign);
            pelvYaw   = a.turnTotal * 0.35f * uw + dirYaw;
            pelvPitch = 0.26f * hunch + 0.26f * collapse + 0.06f * d.z;
            pelvRoll  = 0.06f * side * midWave + 0.28f * side * collapse + dirLat;
            sx[J_SPINE_LOW] = 0.42f * hunch + 0.10f * tremor + dirFlex;
            sx[J_SPINE_MID] = 0.38f * hunch + dirFlex * 0.6f;
            sz[J_SPINE_LOW] = 0.08f * side * hunch + dirLat;
            stepSpeed = 0.75f * (1.f - 0.60f * collapse);
            break;
        }
        case CHOREO_BRACE_AND_TOPPLE: {
            float brace = smoothStep(uw / 0.45f);
            float topple = smoothStep((uw - 0.45f) / 0.55f);
            for (int s = 0; s < 2; ++s) {
                float out = s ? 1.f : -1.f;
                sx[s ? J_HIP_R : J_HIP_L]   = (s == lead ? -0.35f : -0.18f) * brace - 0.25f * topple;
                sz[s ? J_HIP_R : J_HIP_L]   = 0.24f * out * brace;
                sx[s ? J_KNEE_R : J_KNEE_L] = (s == lead ? 0.58f : 0.34f) * brace + 0.42f * topple;
            }
            pelvYaw   = a.turnTotal * 0.45f * uw + dirYaw;
            pelvPitch = 0.10f * d.z + 0.32f * topple * (a.finishStyle == 1 ? -1.f : 1.f);
            pelvRoll  = 0.08f * side * brace + 0.36f * side * topple + dirLat;
            sx[J_SPINE_LOW] = 0.18f * brace + 0.12f * topple + dirFlex;
            sx[J_SPINE_MID] = 0.16f * brace + 0.08f * tremor + dirFlex;
            sz[J_SPINE_MID] = 0.10f * side * brace + 0.14f * side * topple + dirLat;
            stepSpeed = 0.60f * (1.f - 0.45f * topple);
            break;
        }
        case CHOREO_LIMP_COLLAPSE: {
            float sag1 = smoothStep(uw / 0.48f);
            float sag2 = smoothStep((uw - 0.32f) / 0.68f);
            for (int s = 0; s < 2; ++s) {
                sx[s ? J_HIP_R : J_HIP_L]   = -0.26f * sag1 - 0.46f * sag2;
                sz[s ? J_HIP_R : J_HIP_L]   = (s ? 0.08f : -0.08f) * sag1;
                sx[s ? J_KNEE_R : J_KNEE_L] =  0.48f * sag1 + 0.78f * sag2;
            }
            pelvYaw   = a.turnTotal * 0.42f * uw + dirYaw;
            pelvPitch = 0.16f * sag1 + 0.22f * sag2 * (d.z >= 0.f ? 1.f : -0.7f);
            pelvRoll  = 0.06f * side * sag1 + 0.28f * side * sag2 + dirLat;
            sx[J_SPINE_LOW] = 0.24f * sag1 + 0.14f * sag2 + dirFlex;
            sx[J_SPINE_MID] = 0.22f * sag1 + 0.12f * sag2 + dirFlex * 0.7f;
            sz[J_SPINE_LOW] = 0.08f * side * sag2 + dirLat;
            stepSpeed = 0.55f * (1.f - sag2);
            break;
        }
        case CHOREO_BACKPEDAL_FALL: {
            float phase = uw * float(a.stepCount) * PI_F;
            float amp = 0.56f * (1.f - 0.35f * collapse);
            addBipedalStep(phase, amp, legHit ? 1.f : 0.f, 0.18f * midWave + 0.40f * collapse, -1.f);
            pelvYaw   = a.turnTotal * 0.25f * uw + 0.06f * sinf(phase) + dirYaw;
            pelvPitch = -0.18f * recoil - 0.30f * collapse;
            pelvRoll  = 0.18f * side * collapse + 0.04f * tremor + dirLat;
            sx[J_SPINE_LOW] = -0.16f * recoil + 0.10f * collapse;
            sx[J_SPINE_MID] = -0.14f * recoil + 0.08f * collapse;
            sz[J_SPINE_LOW] = 0.08f * side * collapse + dirLat;
            stepSpeed = 1.15f * (1.f - 0.55f * collapse);
            break;
        }
        case CHOREO_RUN_TRIP_DIVE: {
            float speed = fmaxf(a.runSpeed, 2.0f);
            float phase = (uw * a.duration * speed / 0.52f) * PI_F;
            float amp = 0.85f * (1.f - 0.40f * collapse);
            addBipedalStep(phase, amp, legHit ? 1.f : 0.f, 0.24f + 0.48f * collapse, 1.f);
            pelvYaw   = yawSteer + 0.15f * side * collapse;
            pelvPitch = 0.24f + 0.42f * collapse;
            pelvRoll  = 0.08f * sinf(phase) + 0.22f * side * collapse;
            sx[J_SPINE_LOW] = 0.32f + 0.22f * collapse + dirFlex;
            sx[J_SPINE_MID] = 0.26f + 0.18f * collapse + dirFlex * 0.7f;
            sz[J_SPINE_LOW] = 0.06f * side * collapse + dirLat;
            tw[J_SPINE_MID] = 0.18f * sinf(phase);
            stepSpeed = speed * (1.f - 0.45f * collapse);
            break;
        }
        case CHOREO_RUN_STAGGER_SLIDE: {
            float speed = fmaxf(a.runSpeed, 1.85f);
            float phase = (uw * a.duration * speed / 0.56f) * PI_F;
            float amp = 0.72f * (1.f - 0.55f * collapse);
            addBipedalStep(phase, amp, legHit ? 1.f : 0.f, 0.22f + 0.65f * collapse, 1.f);
            pelvYaw   = yawSteer + a.turnTotal * 0.65f * uw;
            pelvPitch = 0.16f + 0.26f * collapse;
            pelvRoll  = 0.08f * side * midWave + 0.34f * side * collapse;
            sx[J_SPINE_LOW] = 0.30f * midWave + 0.18f * collapse + dirFlex;
            sx[J_SPINE_MID] = 0.24f * midWave + 0.14f * collapse + dirFlex * 0.7f;
            sz[J_SPINE_LOW] = 0.10f * side * collapse + dirLat;
            tw[J_SPINE_MID] = 0.32f * side * midWave;
            stepSpeed = speed * (1.f - 0.68f * collapse);
            break;
        }
        case CHOREO_DRAMATIC_REACH: {
            float phase = uw * float(a.stepCount) * PI_F * 0.65f;
            addBipedalStep(phase, 0.34f * (1.f - collapse), 0.f, 0.30f * midWave + 0.65f * collapse, stepDirSign);
            pelvYaw   = a.turnTotal * 0.45f * uw + dirYaw;
            pelvPitch = -0.10f * recoil + 0.22f * collapse;
            pelvRoll  = 0.10f * side * midWave + 0.34f * side * collapse;
            sx[J_SPINE_LOW] = -0.08f * recoil + 0.24f * collapse + dirFlex;
            sx[J_SPINE_MID] = -0.06f * recoil + 0.22f * collapse + dirFlex * 0.7f;
            sz[J_SPINE_MID] = 0.14f * side * midWave + dirLat;
            tw[J_SPINE_MID] = 0.35f * side * midWave;
            stepSpeed = 0.55f * (1.f - 0.70f * collapse);
            break;
        }
    }

    // 2. Head & Neck style overlay
    float hs = 0.45f + 0.55f * midWave;
    if (a.choreo == CHOREO_DRAMATIC_REACH) {
        sx[J_NECK] = -0.26f * recoil + 0.28f * collapse;
        sx[J_HEAD] = -0.32f * recoil + 0.36f * collapse;
        tw[J_HEAD] = 0.30f * side * hs;
    } else {
        switch (a.headStyle) {
            case 0: // Snap back then droop
                sx[J_NECK] = -0.22f * recoil + 0.26f * collapse + 0.14f * d.z;
                sx[J_HEAD] = -0.28f * recoil + 0.34f * collapse + 0.16f * d.z;
                tw[J_HEAD] = 0.32f * side * uw;
                break;
            case 1: // Turn toward shot/wound
                sx[J_NECK] = 0.14f * hs;
                sx[J_HEAD] = 0.18f * hs;
                tw[J_NECK] = -0.28f * side * hs;
                tw[J_HEAD] = -0.36f * side * hs;
                break;
            case 2: // Deep chin tuck
                sx[J_NECK] = 0.30f * hs;
                sx[J_HEAD] = 0.42f * hs;
                sz[J_NECK] = 0.14f * side * hs;
                break;
            case 3: // Lateral slump
                sx[J_NECK] = 0.10f * hs;
                sz[J_NECK] = 0.24f * side * hs;
                sz[J_HEAD] = 0.28f * side * hs;
                tw[J_HEAD] = 0.22f * side * hs;
                break;
            default: // Slight tracking tremor
                sx[J_NECK] = 0.16f * hs + 0.06f * tremor;
                sx[J_HEAD] = 0.20f * hs;
                tw[J_NECK] = 0.20f * side * hs;
                break;
        }
    }

    // 3. Independent Upper-Body / Arm style overlay
    auto setArm = [&](int s, float shX, float shZ, float shY, float elX, float wrX) {
        int jSh = s ? J_SHLDR_R : J_SHLDR_L;
        sx[jSh]     = shX;
        sz[jSh]     = shZ;
        tw[jSh]     = shY;
        sx[jSh + 1] = elX;
        sx[jSh + 2] = wrX;
    };

    if (headHit || a.choreo == CHOREO_BLAST_FLING) {
        for (int s = 0; s < 2; ++s) {
            float out = s ? 1.f : -1.f;
            float spread = (a.choreo == CHOREO_BLAST_FLING) ? 0.92f : 0.34f;
            setArm(s, 0.25f * recoil + 0.15f * d.z, out * spread * recoil, 0.f, 0.32f + 0.20f * uw, -0.15f);
        }
    } else if (a.choreo == CHOREO_WALL_SLIDE) {
        float reach = smoothStep(uw / 0.42f);
        for (int s = 0; s < 2; ++s) {
            float out = s ? 1.f : -1.f;
            setArm(s, 0.85f * reach + 0.12f * s, out * 0.24f * reach, 0.f, 0.42f + 0.35f * collapse, -0.45f * reach);
        }
    } else if (a.choreo == CHOREO_DRAMATIC_REACH) {
        int reachSide = (a.leanSide >= 0.f) ? 1 : 0;
        int clutchSide = 1 - reachSide;
        float outR = reachSide ? 1.f : -1.f;
        float inC  = clutchSide ? -1.f : 1.f;
        setArm(reachSide, 1.38f * midWave, outR * 0.36f * midWave, 0.f, 0.18f, -0.25f * midWave);
        setArm(clutchSide, 0.74f * midWave, inC * 0.65f * midWave, -0.68f * inC * midWave, 1.62f * midWave, 0.30f * midWave);
    } else if (a.choreo == CHOREO_RUN_TRIP_DIVE && uw > 0.55f) {
        float dive = smoothStep((uw - 0.55f) / 0.45f);
        for (int s = 0; s < 2; ++s) {
            float out = s ? 1.f : -1.f;
            setArm(s, 0.95f + 0.28f * dive, out * (0.28f + 0.16f * dive), 0.f, 0.26f + 0.20f * dive, -0.48f * dive);
        }
    } else {
        switch (a.armStyle) {
            case ARMS_WOUND_ONE: {
                int reachSide = armHit ? (1 - lead) : lead;
                int otherSide = 1 - reachSide;
                float inR = reachSide ? -1.f : 1.f;
                float outO = otherSide ? 1.f : -1.f;
                float shX = legHit ? 0.82f : armHit ? 0.65f : 0.68f;
                float elX = legHit ? 0.85f : 1.55f;
                setArm(reachSide, shX * midWave + 0.12f * d.z, 0.68f * inR * midWave, -0.78f * inR * midWave, elX * midWave, 0.32f * midWave);
                if (armHit) {
                    setArm(otherSide, 0.18f * recoil, 0.24f * outO * recoil, 0.f, 0.48f * uw, 0.10f);
                } else {
                    setArm(otherSide, 0.32f * midWave, 0.56f * outO * (0.4f + 0.6f * recoil), 0.f, 0.55f * midWave, -0.12f);
                }
                break;
            }
            case ARMS_WOUND_BOTH: {
                for (int s = 0; s < 2; ++s) {
                    float inS = s ? -1.f : 1.f;
                    setArm(s, 0.72f * midWave + 0.08f * d.z, 0.62f * inS * midWave, -0.72f * inS * midWave, 1.58f * midWave, 0.35f * midWave);
                }
                break;
            }
            case ARMS_BALANCE_FLAIL: {
                for (int s = 0; s < 2; ++s) {
                    float out = s ? 1.f : -1.f;
                    float wave = sinf(uw * 2.f * PI_F + (s ? PI_F : 0.f) + a.tremorPhase);
                    setArm(s, 0.35f + 0.35f * wave + 0.12f * d.z, out * (0.68f + 0.28f * recoil), 0.f, 0.48f + 0.25f * recoil, -0.18f);
                }
                break;
            }
            case ARMS_REACH_GROUND: {
                for (int s = 0; s < 2; ++s) {
                    float out = s ? 1.f : -1.f;
                    setArm(s, 0.78f * midWave + 0.25f * collapse, out * (0.22f + 0.18f * uw), 0.f, 0.36f + 0.24f * uw, -0.58f * midWave);
                }
                break;
            }
            case ARMS_LIMP_DROP: {
                for (int s = 0; s < 2; ++s) {
                    float out = s ? 1.f : -1.f;
                    setArm(s, 0.14f * midWave + 0.10f * d.z, out * (0.14f + 0.12f * recoil), 0.f, 0.28f * uw, 0.08f);
                }
                break;
            }
            case ARMS_REACH_OUT: {
                int reachSide = (a.leanSide >= 0.f) ? 1 : 0;
                int otherSide = 1 - reachSide;
                float outR = reachSide ? 1.f : -1.f;
                float inO = otherSide ? -1.f : 1.f;
                setArm(reachSide, 1.05f * midWave + 0.12f * d.z, 0.28f * outR * midWave, 0.f, 0.32f + 0.18f * uw, -0.35f * midWave);
                setArm(otherSide, 0.56f * midWave, 0.58f * inO * midWave, -0.55f * inO * midWave, 1.32f * midWave, 0.25f * midWave);
                break;
            }
        }
    }

    // Keep crouched/kneeling enemies low instead of popping up into standing strides.
    if (a.stance == STANCE_KNEEL) {
        stepSpeed = 0.f;
    } else if (a.stance == STANCE_CROUCH) {
        stepSpeed *= 0.45f;
        for (int s = 0; s < 2; ++s) {
            int jHip = s ? J_HIP_R : J_HIP_L;
            int jKnee = s ? J_KNEE_R : J_KNEE_L;
            sx[jHip]  = fminf(sx[jHip],  -0.55f);
            sx[jKnee] = fmaxf(sx[jKnee],  1.15f);
        }
    }

    // 4. Finish-fall directional bias near the end of the choreography.
    float fin = smoothStep((uw - 0.72f) / 0.28f);
    if (fin > 0.f) {
        if (a.finishStyle == 0) pelvPitch += 0.26f * fin;
        else if (a.finishStyle == 1) pelvPitch -= 0.24f * fin;
        else if (a.finishStyle == 2) pelvRoll += 0.30f * side * fin;
        else if (a.finishStyle == 3) pelvRoll -= 0.30f * side * fin;
        else { pelvPitch += 0.16f * fin; pelvYaw += 0.25f * side * fin; }
    }

    // 5. Reconstruct world orientations & positions via FK from joint-local targets.
    // Apply yaw around world +Y (left-multiply) and pitch/roll in pelvis local frame (right-multiply).
    Quat q[NUM_BODIES]{};
    Vec3 x[NUM_BODIES]{};
    Quat qLocalTilt = quatFromRotVec({pelvPitch * blendIn, 0.f, pelvRoll * blendIn});
    Quat qWorldYaw  = quatFromAxisAngle({0.f, 1.f, 0.f}, pelvYaw * blendIn);
    q[B_PELVIS] = quatNormalize(quatMul(qWorldYaw, quatMul(a.q[B_PELVIS], qLocalTilt)));

    for (int jIdx = 0; jIdx < NUM_JOINTS; ++jIdx) {
        const Joint& j = r.joints[jIdx];
        bool isLegJoint = (jIdx == J_HIP_L || jIdx == J_KNEE_L || jIdx == J_ANKLE_L ||
                           jIdx == J_HIP_R || jIdx == J_KNEE_R || jIdx == J_ANKLE_R);
        Quat blendedRel = (a.stance == STANCE_KNEEL && isLegJoint)
                        ? a.initRelQ[jIdx]
                        : quatSlerp(a.initRelQ[jIdx], clampedJointTarget(j, sx[jIdx], sz[jIdx], tw[jIdx]), blendIn);
        Quat qJA = quatMul(q[j.parent], j.qParentRef);
        q[j.child] = quatNormalize(quatMul(quatMul(qJA, blendedRel), quatConj(j.qChildRef)));
    }

    x[B_PELVIS] = a.x[B_PELVIS];
    for (int jIdx = 0; jIdx < NUM_JOINTS; ++jIdx) {
        const Joint& j = r.joints[jIdx];
        x[j.child] = x[j.parent] + quatRotate(q[j.parent], j.rParent) - quatRotate(q[j.child], j.rChild);
    }

    // Horizontal root motion blended with inherited speed so moving targets stay responsive to obstacles.
    float initSpeed = len({a.v[0].x, 0.f, a.v[0].z});
    float moveRate = (a.stance == STANCE_KNEEL)
                   ? 0.f
                   : (a.stance == STANCE_RUN)
                     ? stepSpeed
                     : fmaxf(stepSpeed, initSpeed * (1.f - 0.55f * u));
    if (a.choreo == CHOREO_WALL_SLIDE && a.hasWall) {
        moveRate = (uw < 0.38f) ? (a.wallDist / fmaxf(a.duration * 0.38f, 0.12f)) : 0.f;
    }
    a.rootDisp += a.moveDirWorld * (moveRate * h);
    if (a.choreo == CHOREO_WALL_SLIDE && a.hasWall) {
        Vec3 curRoot = a.x[B_PELVIS] + a.rootDisp;
        float distFromWall = dot(curRoot - a.wallPoint, a.wallNormal);
        if (distFromWall < 0.24f) {
            a.rootDisp += a.wallNormal * (0.24f - distFromWall);
        }
    }

    // Anchor vertical position without ever teleporting kneeling/crouching soldiers upward.
    Vec3 shift{};
    if (a.stance == STANCE_KNEEL) {
        float kneelSink = 0.08f * collapse;
        float dy = fminf(0.f, (a.x[B_PELVIS].y - kneelSink) - x[B_PELVIS].y);
        shift = {a.rootDisp.x, dy, a.rootDisp.z};
    } else {
        float lowestSupportY = 1.e9f;
        static const int footProbes[4] = {17, 18, 22, 23};
        for (int k = 0; k < 4; ++k) {
            const ProbeState& fp = r.probes[footProbes[k]];
            float py = (x[fp.bodyId] + quatRotate(q[fp.bodyId], fp.localOffset)).y - fp.radius;
            if (py < lowestSupportY) lowestSupportY = py;
        }
        if ((a.choreo == CHOREO_KNEEL_COLLAPSE && uw > 0.28f) || a.stance == STANCE_CROUCH) {
            float kneeY = fminf(x[B_SHIN_L].y, x[B_SHIN_R].y) - 0.16f;
            lowestSupportY = fminf(lowestSupportY, kneeY);
        }
        lowestSupportY = fminf(lowestSupportY, x[B_PELVIS].y - 0.16f);
        float dy = (a.groundY - 0.038f) - lowestSupportY;
        if (a.stance == STANCE_CROUCH) {
            dy = fminf(dy, (a.x[B_PELVIS].y + 0.02f) - x[B_PELVIS].y);
        }
        shift = {a.rootDisp.x, dy, a.rootDisp.z};
    }
    for (int i = 0; i < NUM_BODIES; ++i) x[i] += shift;

    // 6. Obstacle & drop-off checks (allow planted feet, kneeling contacts, and aligned wall contact).
    if (!a.blocked && sweep) {
        for (auto& p : r.probes) {
            int i = p.bodyId;
            Vec3 end = x[i] + quatRotate(q[i], p.localOffset);
            Vec3 delta = end - p.safePos;
            if (lenSq(delta) < 1.e-8f) continue;
            auto hit = sweep(ctx, p.safePos, delta, p.radius, p.checkWater);
            if (!hit.hit) continue;
            bool planted = (i == B_FOOT_L || i == B_FOOT_R) && hit.normal.y > 0.50f &&
                           hit.safePos.y <= a.groundY + 0.18f;
            bool kneelFloor = (a.stance == STANCE_KNEEL && hit.normal.y > 0.45f &&
                               (i == B_THIGH_L || i == B_THIGH_R || i == B_SHIN_L || i == B_SHIN_R ||
                                i == B_FOOT_L || i == B_FOOT_R || i == B_PELVIS || i == B_ABDOMEN)) ||
                              ((a.choreo == CHOREO_KNEEL_COLLAPSE || a.stance == STANCE_CROUCH) &&
                               (i == B_THIGH_L || i == B_THIGH_R || i == B_SHIN_L || i == B_SHIN_R) &&
                               hit.normal.y > 0.50f);
            bool wallAligned = (a.choreo == CHOREO_WALL_SLIDE && a.hasWall) &&
                               dot(hit.normal, a.wallNormal) > 0.65f;
            if (!hit.water && (dot(delta, hit.normal) >= -0.00015f || planted || kneelFloor || wallAligned)) {
                continue;
            }
            int chain = chainOf(i);
            a.blocked |= 1u << chain;
            if (hit.water || chain == 0) {
                a.active = false;
                return false;
            }
            p.inContact = true;
            p.normal = hit.normal;
            p.safePos = hit.safePos;
        }

        Vec3 pelvProbeOrigin{x[B_PELVIS].x, a.groundY + 0.30f, x[B_PELVIS].z};
        auto floor = sweep(ctx, pelvProbeOrigin, {0.f, -0.58f, 0.f}, 0.05f, true);
        if (floor.hit && !floor.water && floor.normal.y > 0.45f) {
            a.supported = 1;
            float footY = floor.safePos.y - 0.01f;
            if (fabsf(footY - a.groundY) < 0.28f) {
                a.groundY = a.groundY + (footY - a.groundY) * clampf(10.f * h, 0.f, 0.35f);
            }
        } else {
            a.blocked |= 1u;
            a.active = false;
            return false;
        }
    }

    if (a.blocked) {
        for (int i = 0; i < NUM_BODIES; ++i) a.goal[i] = q[i];
        a.time = nextTime;
        a.active = (u < 1.f);
        a.guided = true;
        return false;
    }

    float carry = clampf(cfg.motionCarry * 0.01f, 0.2f, 1.0f);
    for (int i = 0; i < NUM_BODIES; ++i) {
        auto& b = r.bodies[i];
        b.prevX = b.x;
        b.prevQ = b.q;
        b.x = x[i];
        b.q = q[i];
        b.v = limitVec((b.x - b.prevX) * (carry / h) + a.v[i] * 0.25f, 6.5f);
        b.omega = limitVec(quatToRotVec(quatMul(b.q, quatConj(b.prevQ))) * (carry / h) + a.w[i] * 0.25f, 10.f);
    }
    for (auto& p : r.probes) {
        p.safePos = x[p.bodyId] + quatRotate(q[p.bodyId], p.localOffset);
    }
    a.time = nextTime;
    a.active = (u < 1.f);
    return true;
}
