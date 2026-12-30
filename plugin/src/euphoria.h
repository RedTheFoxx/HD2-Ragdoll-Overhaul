#pragma once
#include "rigid_skeleton.h"

namespace rb {

inline float smoothStep(float x) {
    x = clampf(x, 0.f, 1.f);
    return x * x * (3.f - 2.f * x);
}

inline float effortWave(float x) {
    return smoothStep(x / 0.28f) * smoothStep((1.f - x) / 0.72f);
}

inline Quat clampedJointTarget(const Joint& j, float swingX, float swingZ, float twistY) {
    float sx = clampf(swingX, j.swingXMin, j.swingXMax);
    float sz = clampf(swingZ, j.swingZMin, j.swingZMax);
    float tw = clampf(twistY, j.twistMin, j.twistMax);
    Quat qSwing = quatFromRotVec({sx, 0.f, sz});
    Quat qTwist = quatFromAxisAngle({0.f, 1.f, 0.f}, tw);
    return quatNormalize(quatMul(qSwing, qTwist));
}

inline void setMotor(Joint& j, Quat targetRelQ, float stiffness, float maxTorque) {
    if (stiffness <= 1.e-3f || maxTorque <= 1.e-3f) return;
    j.targetRelQ = quatNormalize(targetRelQ);
    j.motorStiffness = stiffness;
    j.motorMaxTorque = maxTorque;
    j.motorActive = true;
}

inline void setMotorEuler(Joint& j, float swingX, float swingZ, float twistY,
                          float stiffness, float maxTorque) {
    setMotor(j, clampedJointTarget(j, swingX, swingZ, twistY), stiffness, maxTorque);
}

#include "ground_motion.h"

inline bool probeNormalValid(const ProbeState& pr) {
    return pr.inContact && finiteVec(pr.normal) && lenSq(pr.normal) > 0.90f;
}

inline void updateSurfaceGrip(Rig& rig, const RbConfig& cfg, float h) {
    GripState& g = rig.grip;
    if (cfg.gripStrength <= 0 || g.spent || rig.inWater) {
        if (g.handBody > 0) g.handBody = 0;
        return;
    }

    float t = rig.age;
    const RigidBody& pelv = rig.bodies[B_PELVIS];
    const RigidBody& thor = rig.bodies[B_THORAX];
    float duration = cfg.gripMs * 0.001f;

    // Acquire surface grab on hand tip probe (probe 9 = Hand L, probe 13 = Hand R).
    if (g.handBody == 0 && t < 1.8f) {
        int first = (rig.pattern & 1u) ? 0 : 1;
        const int probeIds[2] = {9, 13};
        const int handBodies[2] = {B_HAND_L, B_HAND_R};
        for (int k = 0; k < 2; ++k) {
            int s = k ? (1 - first) : first;
            const ProbeState& pr = rig.probes[probeIds[s]];
            if (!probeNormalValid(pr)) continue;
            const RigidBody& hb = rig.bodies[handBodies[s]];
            bool isWall = (fabsf(pr.normal.y) < 0.55f) && (hb.x.y > pelv.x.y - 0.12f) && (lenSq(pelv.v) > 0.12f);
            bool isLedge = (pr.normal.y >= 0.55f) && (hb.x.y > pelv.x.y + 0.06f) &&
                           (fabsf(thor.x.y - pelv.x.y) > 0.14f || pelv.v.y < -0.15f);
            if (!isWall && !isLedge) continue;
            if (lenSq(hb.v) > 25.f || dot(hb.v, pr.normal) > 0.55f) continue;

            g.handBody = handBodies[s];
            g.localAnchor = pr.localOffset;
            g.anchor = hb.x + quatRotate(hb.q, g.localAnchor);
            g.normal = pr.normal;
            g.elapsed = 0.f;
            g.lost = 0.f;
            g.maxForce = 340.f * (cfg.gripStrength * 0.01f);
            break;
        }
    }

    if (g.handBody <= 0) return;

    int probeId = (g.handBody == B_HAND_L) ? 9 : 13;
    int shJoint = (g.handBody == B_HAND_L) ? J_SHLDR_L : J_SHLDR_R;
    const RigidBody& hb = rig.bodies[g.handBody];
    const ProbeState& pr = rig.probes[probeId];
    Vec3 handPt = hb.x + quatRotate(hb.q, g.localAnchor);
    Vec3 shPivot = thor.x + quatRotate(thor.q, rig.joints[shJoint].rParent);

    g.lost = probeNormalValid(pr) ? 0.f : (g.lost + h);
    Vec3 off = g.anchor - handPt;
    float reachSq = lenSq(g.anchor - shPivot);
    if (g.elapsed >= duration || g.lost > 0.14f || lenSq(off) > 0.09f ||
        reachSq > 0.72f * 0.72f || dot(hb.v, g.normal) > 2.0f) {
        g.handBody = 0;
        g.spent = true;
        bool coreSup = rig.bodies[B_PELVIS].grounded ||
                       ((rig.bodies[B_ABDOMEN].grounded || rig.bodies[B_THORAX].grounded) &&
                        fabsf(thor.x.y - pelv.x.y) < 0.20f);
        if (!coreSup) {
            rig.hangTimer = fmaxf(rig.hangTimer, 0.45f);
        }
        return;
    }

    // Slight viscoelastic slip under heavy body load.
    if (lenSq(off) > 0.0016f) {
        float slip = clampf(1.6f * h, 0.f, 0.25f);
        g.anchor = lerpVec(g.anchor, handPt, slip);
    }
    float fade = smoothStep((duration - g.elapsed) / 0.15f);
    g.maxForce = 340.f * (cfg.gripStrength * 0.01f) * fade;
    g.elapsed += h;
}

inline void updateEuphoria(Rig& rig, const RbConfig& cfg, float h, int hp, int maxHp) {
    for (int j = 0; j < NUM_JOINTS; ++j) {
        rig.joints[j].motorActive = false;
        rig.joints[j].motorStiffness = 0.f;
        rig.joints[j].motorMaxTorque = 0.f;
    }

    if (rig.asleep || rig.wokenFromSleep) {
        rig.grip.handBody = 0;
        return;
    }

    float t = rig.age;
    if (rig.archetype != ARCH_DROP && rig.hitZone != HIT_HEAD) {
        updateSurfaceGrip(rig, cfg, h);
    } else if (rig.grip.handBody > 0) {
        rig.grip.handBody = 0;
        rig.grip.spent = true;
    }

    // Subtle transient muscle tone resistance before complete relaxation (even with Euphoria low).
    float relaxS = clampf(cfg.relaxMs * 0.001f, 0.1f, 1.5f);
    if (cfg.jointResistance > 0 && t < relaxS &&
        rig.archetype != ARCH_DROP && rig.hitZone != HIT_HEAD) {
        float resTone = smoothStep(1.f - t / relaxS) * (cfg.jointResistance * 0.01f);
        float resStiff = 28.f * resTone;
        float resTorq = 14.f * resTone;
        for (int idx = 0; idx < NUM_JOINTS; ++idx) {
            Joint& j = rig.joints[idx];
            Quat qJA = quatMul(rig.bodies[j.parent].q, j.qParentRef);
            Quat qJB = quatMul(rig.bodies[j.child].q, j.qChildRef);
            Quat qRel = quatMul(quatConj(qJA), qJB);
            setMotor(j, qRel, resStiff, resTorq);
        }
    }

    if (cfg.euphoriaStrength <= 0 && cfg.reactionMode <= 0) return;

    float eup = clampf(cfg.euphoriaStrength * 0.01f, 0.f, 1.f);
    uint8_t arch = rig.archetype;
    uint8_t zone = rig.hitZone;

    // Head impacts immediately drop muscular tone (realistic dead-weight drop).
    if (arch == ARCH_DROP || zone == HIT_HEAD) return;

    // Whole-body Center of Mass & horizontal COM velocity for balance / capture-point reflexes.
    Vec3 xCom{}, vCom{};
    float totalM = 0.f;
    for (int i = 0; i < NUM_BODIES; ++i) {
        xCom += rig.bodies[i].x * rig.bodies[i].mass;
        vCom += rig.bodies[i].v * rig.bodies[i].mass;
        totalM += rig.bodies[i].mass;
    }
    if (totalM > 0.f) {
        xCom = xCom * (1.f / totalM);
        vCom = vCom * (1.f / totalM);
    }

    const RigidBody& pelv = rig.bodies[B_PELVIS];
    const RigidBody& thor = rig.bodies[B_THORAX];
    Vec3 thorUp = quatRotate(thor.q, {0.f, 1.f, 0.f});
    Vec3 pelvSide = quatRotate(pelv.q, {1.f, 0.f, 0.f});
    Vec3 pelvFwd = quatRotate(pelv.q, {0.f, 0.f, 1.f});

    // Blast reaction: involuntary tuck/brace for first 0.45s then relax.
    if (arch == ARCH_BLAST || zone == HIT_BLAST) {
        if (eup > 0.f && t < 0.45f) {
            float bt = smoothStep(1.f - t / 0.45f) * eup * 0.55f;
            setMotorEuler(rig.joints[J_SPINE_LOW], 0.28f, 0.f, 0.f, 75.f * bt, 38.f * bt);
            setMotorEuler(rig.joints[J_SPINE_MID], 0.28f, 0.f, 0.f, 75.f * bt, 38.f * bt);
            setMotorEuler(rig.joints[J_SHLDR_L],   0.75f,  0.42f, -0.35f, 55.f * bt, 28.f * bt);
            setMotorEuler(rig.joints[J_ELBOW_L],   1.35f,  0.f,    0.f,   55.f * bt, 24.f * bt);
            setMotorEuler(rig.joints[J_SHLDR_R],   0.75f, -0.42f,  0.35f, 55.f * bt, 28.f * bt);
            setMotorEuler(rig.joints[J_ELBOW_R],   1.35f,  0.f,    0.f,   55.f * bt, 24.f * bt);
        }
        return;
    }

    float toneDur = clampf(rig.choreographyDur > 0.1f ? rig.choreographyDur : 0.90f, 0.65f, 1.15f);
    float muscleTone = (eup > 0.f && !rig.inWater) ? smoothStep(1.f - t / toneDur) * eup : 0.f;
    if (rig.stepActive) rig.stepTimer += h;

    Vec3 horizVel{vCom.x, 0.f, vCom.z};
    Vec3 moveDir = (lenSq(horizVel) > 0.04f)
                 ? normalizeSafe(horizVel, pelvFwd)
                 : normalizeSafe({rig.hitDir.x, 0.f, rig.hitDir.z}, pelvFwd);
    float sag = clampf(dot(moveDir, pelvFwd), -1.f, 1.f);
    float spinSign = (zone == HIT_ARM_A) ? -1.f
                   : (zone == HIT_ARM_B) ?  1.f
                   : (rig.asymmetry >= 0.f ? 1.f : -1.f);

    // 1. Archetype-Driven Procedural Leg Choreography & Stumble Steps (0 .. footPlantMs + step window)
    float footDurS = cfg.footPlantMs * 0.001f;
    if (muscleTone > 0.15f && footDurS > 0.05f && t < footDurS + 0.30f) {
        float footL = rig.bodies[B_FOOT_L].x.y;
        float footR = rig.bodies[B_FOOT_R].x.y;
        bool uprightEnough = (thor.x.y > fminf(footL, footR) + 0.58f);
        if (uprightEnough) {
            float stanceFade = smoothStep(1.f - t / (footDurS + 0.25f)) * muscleTone;
            int injuredLeg = (zone == HIT_LEG_A) ? 0 : (zone == HIT_LEG_B) ? 1 : -1;
            bool gL = rig.bodies[B_FOOT_L].grounded;
            bool gR = rig.bodies[B_FOOT_R].grounded;
            int stanceSide = (injuredLeg >= 0) ? (1 - injuredLeg)
                           : (gL != gR) ? (gL ? 0 : 1)
                           : int(rig.pattern & 1u);
            int swingSide = 1 - stanceSide;

            Vec3 stanceFootPos = rig.bodies[stanceSide == 0 ? B_FOOT_L : B_FOOT_R].x;
            Vec3 comDiffXZ{xCom.x - stanceFootPos.x, 0.f, xCom.z - stanceFootPos.z};
            bool supportNearGround = gL || gR || (fminf(footL, footR) < pelv.x.y - 0.50f);

            if (injuredLeg < 0 && arch == ARCH_KNEE) {
                if (t < footDurS + 0.16f) {
                    for (int s = 0; s < 2; ++s) {
                        int jHip = (s == 0) ? J_HIP_L : J_HIP_R;
                        int jKnee = (s == 0) ? J_KNEE_L : J_KNEE_R;
                        int jAnk = (s == 0) ? J_ANKLE_L : J_ANKLE_R;
                        float abductSign = (s == 0) ? -1.f : 1.f;
                        setMotorEuler(rig.joints[jHip],  (s == 0 ? -0.18f : -0.08f), 0.10f * abductSign, 0.f,
                                      110.f * stanceFade, 72.f * stanceFade);
                        setMotorEuler(rig.joints[jKnee], (s == 0 ?  1.28f :  1.16f), 0.f, 0.f,
                                      95.f * stanceFade, 58.f * stanceFade);
                        setMotorEuler(rig.joints[jAnk],   0.32f, 0.f, 0.f,
                                       55.f * stanceFade, 32.f * stanceFade);
                    }
                }
            } else if (injuredLeg < 0 && arch == ARCH_FOLD) {
                for (int s = 0; s < 2; ++s) {
                    int jHip = (s == 0) ? J_HIP_L : J_HIP_R;
                    int jKnee = (s == 0) ? J_KNEE_L : J_KNEE_R;
                    int jAnk = (s == 0) ? J_ANKLE_L : J_ANKLE_R;
                    float abductSign = (s == 0) ? -1.f : 1.f;
                    setMotorEuler(rig.joints[jHip],  -0.58f, 0.10f * abductSign, 0.f,
                                  85.f * stanceFade, 56.f * stanceFade);
                    setMotorEuler(rig.joints[jKnee],  1.05f, 0.f, 0.f,
                                  85.f * stanceFade, 56.f * stanceFade);
                    setMotorEuler(rig.joints[jAnk],  -0.15f, 0.f, 0.f,
                                  45.f * stanceFade, 26.f * stanceFade);
                }
            } else {
                // Detect destabilization of COM relative to planted foot -> initiate stumble step!
                if (!rig.stepActive && cfg.stumbleStep > 0 && t > 0.025f && t < footDurS + 0.18f &&
                    lenSq(comDiffXZ) > 0.08f * 0.08f && supportNearGround) {
                    rig.stepActive = true;
                    rig.stepLeg = uint8_t(swingSide);
                    rig.stepCount = 1;
                    rig.stepTimer = 0.f;
                } else if (arch == ARCH_STAGGER && injuredLeg < 0 && rig.stepActive &&
                           rig.stepCount < 2 && rig.stepTimer >= 0.24f &&
                           t < footDurS + 0.30f && cfg.stumbleStep > 0) {
                    rig.stepLeg = uint8_t(1u - rig.stepLeg);
                    rig.stepTimer = 0.f;
                    ++rig.stepCount;
                }

                float stepGain = clampf(cfg.stumbleStep * 0.01f, 0.f, 1.f);
                for (int s = 0; s < 2; ++s) {
                    bool isInjured = (s == injuredLeg);
                    int jHip = (s == 0) ? J_HIP_L : J_HIP_R;
                    int jKnee = (s == 0) ? J_KNEE_L : J_KNEE_R;
                    int jAnk = (s == 0) ? J_ANKLE_L : J_ANKLE_R;
                    float abductSign = (s == 0) ? -1.f : 1.f;

                    if (isInjured) {
                        // Injured leg buckles decisively at hip & knee (hip flexion = -X, knee flexion = +X).
                        float bg = muscleTone * 0.85f;
                        setMotorEuler(rig.joints[jHip],  -0.68f, 0.14f * abductSign, 0.f, 80.f * bg, 55.f * bg);
                        setMotorEuler(rig.joints[jKnee],  1.32f, 0.f, 0.f, 85.f * bg, 60.f * bg);
                    } else if (rig.stepActive && s == int(rig.stepLeg) && stepGain > 0.f) {
                        float stepPow = (rig.stepCount >= 2) ? 0.72f : 1.0f;
                        float hipSwingX, kneeSw, ankSw;
                        if (sag < -0.15f) {
                            hipSwingX = 0.26f;
                            kneeSw = 0.42f;
                            ankSw = 0.18f;
                        } else {
                            hipSwingX = -(0.62f + 0.40f * fmaxf(sag, 0.15f));
                            kneeSw = 0.92f;
                            ankSw = -0.18f;
                        }
                        float hipLat = clampf(dot(comDiffXZ, pelvSide) * (s == 0 ? 1.f : -1.f), -0.32f, 0.35f);
                        float st = stanceFade * stepGain * stepPow;
                        setMotorEuler(rig.joints[jHip],  hipSwingX, hipLat, 0.f, 115.f * st, 90.f * st);
                        setMotorEuler(rig.joints[jKnee], kneeSw,    0.f,    0.f, 105.f * st, 75.f * st);
                        setMotorEuler(rig.joints[jAnk],  ankSw,     0.f,    0.f,  45.f * st, 28.f * st);
                    } else {
                        // Weight-bearing stance leg holds realistic support before crumbling.
                        float hipTw = (arch == ARCH_SPIN) ? (0.26f * spinSign) : 0.f;
                        setMotorEuler(rig.joints[jHip],  -0.16f, 0.10f * abductSign, hipTw, 130.f * stanceFade, 115.f * stanceFade);
                        setMotorEuler(rig.joints[jKnee],  0.26f, 0.f, 0.f, 145.f * stanceFade, 115.f * stanceFade);
                        setMotorEuler(rig.joints[jAnk],  -0.10f, 0.f, 0.f,  75.f * stanceFade,  45.f * stanceFade);
                    }
                }
            }
        }
    }

    // 2. Archetype-Driven Spine Hunch, Twist & Head Protection (0 .. 0.78s)
    if (muscleTone > 0.20f && t < 0.78f) {
        float st = smoothStep(1.f - t / 0.78f) * muscleTone;
        float sideLean = (zone == HIT_LEG_A ? 0.22f : zone == HIT_LEG_B ? -0.22f : 0.16f * rig.asymmetry);

        if (arch == ARCH_FOLD) {
            setMotorEuler(rig.joints[J_SPINE_LOW], 0.44f, sideLean * 0.6f, 0.f, 115.f * st, 85.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID], 0.40f, sideLean * 0.5f, 0.f, 115.f * st, 85.f * st);
            setMotorEuler(rig.joints[J_NECK], 0.26f, 0.f, 0.f, 45.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD], 0.34f, 0.f, 0.f, 38.f * st, 18.f * st);
        } else if (arch == ARCH_KNEE) {
            if (t < 0.44f) {
                setMotorEuler(rig.joints[J_SPINE_LOW],  0.06f, sideLean,        0.f, 95.f * st, 72.f * st);
                setMotorEuler(rig.joints[J_SPINE_MID], -0.08f, sideLean * 0.8f, 0.f, 95.f * st, 68.f * st);
                setMotorEuler(rig.joints[J_NECK],      -0.14f, 0.f, 0.f, 45.f * st, 22.f * st);
                setMotorEuler(rig.joints[J_HEAD],      -0.14f, 0.f, 0.f, 38.f * st, 18.f * st);
            } else {
                setMotorEuler(rig.joints[J_SPINE_LOW],  0.32f, sideLean * 1.2f, 0.f, 95.f * st, 72.f * st);
                setMotorEuler(rig.joints[J_SPINE_MID],  0.28f, sideLean,        0.f, 95.f * st, 68.f * st);
                setMotorEuler(rig.joints[J_NECK],       0.20f, 0.f, 0.f, 45.f * st, 22.f * st);
                setMotorEuler(rig.joints[J_HEAD],       0.20f, 0.f, 0.f, 38.f * st, 18.f * st);
            }
        } else if (arch == ARCH_SPIN) {
            setMotorEuler(rig.joints[J_SPINE_LOW], 0.16f,  0.18f * spinSign,  0.34f * spinSign, 95.f * st, 72.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID], 0.18f,  0.22f * spinSign,  0.38f * spinSign, 95.f * st, 68.f * st);
            setMotorEuler(rig.joints[J_NECK],      0.15f, -0.10f * spinSign, -0.22f * spinSign, 45.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],      0.15f,  0.f,              -0.28f * spinSign, 38.f * st, 18.f * st);
        } else if (sag < -0.15f) {
            setMotorEuler(rig.joints[J_SPINE_LOW], -0.12f, sideLean,        0.f, 95.f * st, 72.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID], -0.14f, sideLean * 0.8f, 0.f, 95.f * st, 68.f * st);
            setMotorEuler(rig.joints[J_NECK],       0.24f, -sideLean * 0.4f, 0.f, 45.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],       0.28f, 0.f, 0.f, 38.f * st, 18.f * st);
        } else {
            setMotorEuler(rig.joints[J_SPINE_LOW],  0.24f, sideLean,        0.f, 95.f * st, 72.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID],  0.26f, sideLean * 0.8f, 0.f, 95.f * st, 68.f * st);
            setMotorEuler(rig.joints[J_NECK],       0.22f, -sideLean * 0.4f, 0.f, 45.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],       0.22f, 0.f, 0.f, 38.f * st, 18.f * st);
        }
    }

    // 3. Catch-Fall Ground-Bracing Reflex, Arm Fling & Wound Clutching
    bool fallingFast = (thorUp.y < 0.84f || thor.v.y < -0.55f || dot(vCom, vCom) > 1.2f);
    if (muscleTone > 0.16f) {
        Vec3 braceDirXZ{thor.v.x, 0.f, thor.v.z};
        if (lenSq(braceDirXZ) < 0.09f) {
            Vec3 tilt{thor.x.x - pelv.x.x, 0.f, thor.x.z - pelv.x.z};
            braceDirXZ = (lenSq(tilt) > 0.01f) ? tilt : Vec3{pelvFwd.x, 0.f, pelvFwd.z};
        }
        braceDirXZ = normalizeSafe(braceDirXZ, {0.f, 0.f, 1.f});
        float braceScale = clampf(cfg.braceStrength * 0.01f, 0.f, 1.f);

        for (int s = 0; s < 2; ++s) {
            int jSh = (s == 0) ? J_SHLDR_L : J_SHLDR_R;
            int jEl = (s == 0) ? J_ELBOW_L : J_ELBOW_R;
            int jWr = (s == 0) ? J_WRIST_L : J_WRIST_R;
            int handB = (s == 0) ? B_HAND_L : B_HAND_R;

            if (rig.grip.handBody == handB) {
                // Holding a ledge/wall: flex shoulder/elbow slightly to support weight smoothly.
                float gripFade = smoothStep((cfg.gripMs * 0.001f - rig.grip.elapsed) / 0.18f);
                float gTorq = 38.f * clampf(cfg.gripStrength * 0.01f, 0.f, 1.f) * gripFade;
                setMotorEuler(rig.joints[jSh], 0.95f, (s == 0 ? -0.35f : 0.35f), 0.f, 75.f, gTorq);
                setMotorEuler(rig.joints[jEl], 0.80f, 0.f, 0.f, 65.f, gTorq * 0.85f);
                setMotorEuler(rig.joints[jWr], -0.40f, 0.f, 0.f, 35.f, 14.f);
                continue;
            }

            bool limpArm = (zone == HIT_ARM_A && s == 0) || (zone == HIT_ARM_B && s == 1);
            bool foldClutch = (arch == ARCH_FOLD) && !limpArm && (t < 0.65f) && (!fallingFast || thorUp.y > 0.65f);
            bool injuredClutch = !limpArm && (t < 0.72f) &&
                                 ((zone == HIT_ARM_A && s == 1) || (zone == HIT_ARM_B && s == 0) ||
                                  (zone == HIT_TORSO && s == (rig.asymmetry >= 0.f ? 0 : 1) && !fallingFast));
            bool spinFling = (arch == ARCH_SPIN) && !limpArm && (t < 0.38f) && !fallingFast &&
                             (s == (spinSign > 0.f ? 1 : 0));
            bool staggerSpread = (arch == ARCH_STAGGER) && !limpArm && !injuredClutch &&
                                 (t < 0.36f) && !fallingFast;

            if (foldClutch || injuredClutch) {
                float addSign = (s == 0) ? 1.f : -1.f;
                float intTwist = (s == 0) ? -0.65f : 0.65f;
                float ct = muscleTone;
                setMotorEuler(rig.joints[jSh], 0.62f, 0.55f * addSign, intTwist, 68.f * ct, 36.f * ct);
                setMotorEuler(rig.joints[jEl], 1.55f, 0.f, 0.f, 72.f * ct, 32.f * ct);
                setMotorEuler(rig.joints[jWr], 0.35f, 0.f, 0.f, 28.f * ct, 10.f * ct);
            } else if (spinFling) {
                setMotorEuler(rig.joints[jSh], 0.25f, (s == 0 ? -0.85f : 0.85f), 0.f,
                              65.f * muscleTone, 36.f * muscleTone);
                setMotorEuler(rig.joints[jEl], 0.30f, 0.f, 0.f,
                              55.f * muscleTone, 24.f * muscleTone);
            } else if (staggerSpread) {
                setMotorEuler(rig.joints[jSh], 0.52f, (s == 0 ? -0.55f : 0.55f), 0.f,
                              65.f * muscleTone, 34.f * muscleTone);
                setMotorEuler(rig.joints[jEl], 0.70f, 0.f, 0.f,
                              55.f * muscleTone, 24.f * muscleTone);
            } else if (!limpArm && braceScale > 0.f && fallingFast) {
                // World direction toward incoming ground/fall impact + slight lateral spread.
                Vec3 lateral = cross({0.f, 1.f, 0.f}, braceDirXZ) * (s == 0 ? -0.32f : 0.32f);
                Vec3 reachWorld = normalizeSafe(braceDirXZ * 0.72f + Vec3{0.f, -0.75f, 0.f} + lateral, {0.f, -1.f, 0.f});
                Quat qShRefWorld = quatMul(thor.q, rig.joints[jSh].qParentRef);
                Vec3 reachLocal = quatInvRotate(qShRefWorld, reachWorld);
                Quat qAim = quatFromTo({0.f, 1.f, 0.f}, reachLocal);
                Quat qSw, qTw;
                swingTwistDecompose(qAim, {0.f, 1.f, 0.f}, qSw, qTw);
                Vec3 sw = quatToRotVec(qSw);
                float tw = 2.f * atan2f(clampf(qTw.y, -1.f, 1.f), clampf(qTw.w, -1.f, 1.f));
                qAim = clampedJointTarget(rig.joints[jSh], sw.x, sw.z, tw);
                float br = muscleTone * braceScale;

                // Soften shock-absorbing elbow & wrist once palm hits the ground!
                if (rig.bodies[handB].grounded) rig.braceHeld[s] += h;
                float impactYield = (rig.braceHeld[s] > 0.f) ? smoothStep(1.f - rig.braceHeld[s] / 0.32f) : 1.f;
                float elbowTarget = (rig.braceHeld[s] > 0.04f) ? (0.45f + 0.65f * (1.f - impactYield)) : 0.42f;
                float torq = 44.f * br * (0.25f + 0.75f * impactYield);

                setMotor(rig.joints[jSh], qAim, 85.f * br, torq);
                setMotorEuler(rig.joints[jEl], elbowTarget, 0.f, 0.f, 75.f * br, torq * 0.85f);
                setMotorEuler(rig.joints[jWr], -0.82f, 0.f, 0.f, 40.f * br, 18.f * br * impactYield);
            }
        }
    }

    // 4. Residual Injured Motion / Post-Fall Agony Waves (ReactionMode 1 = living injured, 2 = dramatic)
    if (cfg.reactionMode > 0 && cfg.reactionMode < 3 && cfg.reactionStrength > 0 && !rig.stopped && !rig.inWater) {
        if (cfg.reactionMode == 1 && !(hp > 0 && hp < maxHp)) {
            if (rig.reacted) rig.stopped = true;
            return;
        }
        float start = 0.68f + 0.03f * float((rig.pattern >> 4) & 7u);
        float spanS = clampf(cfg.reactionMs * 0.001f, 0.35f, 3.8f);
        float elapsed = (t - start) / spanS;
        if (elapsed >= 1.f) {
            rig.stopped = true;
            return;
        }
        if (elapsed > 0.f) {
            float w2 = (rig.pattern & 4u) ? 0.65f : 0.80f;
            float env = effortWave(elapsed / 0.42f) +
                        w2 * effortWave((elapsed - 0.46f) / 0.32f) +
                        0.38f * effortWave((elapsed - 0.80f) / 0.20f);
            if (env > 1.e-4f) {
                float rs = clampf(cfg.reactionStrength * 0.01f, 0.f, 1.f) * clampf(env, 0.f, 1.25f);
                int armSide = (rig.pattern & 2u) ? 0 : 1;
                if (rig.grip.handBody == (armSide == 0 ? B_HAND_L : B_HAND_R)) armSide = 1 - armSide;
                if (rig.grip.handBody != (armSide == 0 ? B_HAND_L : B_HAND_R)) {
                    int jSh = (armSide == 0) ? J_SHLDR_L : J_SHLDR_R;
                    int jEl = (armSide == 0) ? J_ELBOW_L : J_ELBOW_R;
                    int jWr = (armSide == 0) ? J_WRIST_L : J_WRIST_R;
                    float addSign = (armSide == 0) ? 1.f : -1.f;
                    float tw = (armSide == 0) ? -0.95f : 0.95f;
                    unsigned gest = (rig.pattern >> 8) % 3u;
                    float shFwd = (gest == 1) ? 0.80f : 0.55f;
                    setMotorEuler(rig.joints[jSh], shFwd, 0.50f * addSign, tw * 0.65f, 58.f * rs, 32.f * rs);
                    setMotorEuler(rig.joints[jEl], 1.25f, 0.f, 0.f, 62.f * rs, 28.f * rs);
                    setMotorEuler(rig.joints[jWr], 0.30f, 0.f, 0.f, 25.f * rs, 10.f * rs);
                }

                int legSide = 1 - armSide;
                int jHp = (legSide == 0) ? J_HIP_L : J_HIP_R;
                int jKn = (legSide == 0) ? J_KNEE_L : J_KNEE_R;
                setMotorEuler(rig.joints[jHp], -0.42f, (legSide == 0 ? -0.14f : 0.14f), 0.f, 65.f * rs, 42.f * rs);
                setMotorEuler(rig.joints[jKn], 0.85f, 0.f, 0.f, 68.f * rs, 38.f * rs);
                setMotorEuler(rig.joints[J_SPINE_MID], 0.22f, 0.14f * (armSide == 0 ? 1.f : -1.f), 0.f, 45.f * rs, 28.f * rs);
                setMotorEuler(rig.joints[J_NECK], 0.18f, 0.f, (armSide == 0 ? 0.25f : -0.25f), 32.f * rs, 14.f * rs);
                rig.reacted = true;
            }
        }
    }
}

} // namespace rb
