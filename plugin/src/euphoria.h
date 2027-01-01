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
    if (g.handBody == 0 && t < 3.2f) {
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

    // Fade standing elastic posture spring & falling reflexes smoothly once landed on the ground.
    float groundFade = (rig.landed > 0.f) ? smoothStep(1.f - (t - rig.landed) / 0.22f) : 1.f;
    // Decaying elastic posture spring on core/legs (retains stance organically without freezing rifle arms).
    float relaxS = clampf(cfg.relaxMs * 0.001f, 0.1f, 1.5f);
    if (cfg.jointResistance > 0 && t < relaxS &&
        rig.archetype != ARCH_DROP && rig.hitZone != HIT_HEAD && rig.vitality > 0.15f) {
        float springFrac = smoothStep(1.f - t / relaxS);
        float slopeMul = (rig.slopeTimer > 0.f) ? 0.40f : 1.0f;
        float resTone = springFrac * groundFade * slopeMul * (cfg.jointResistance * 0.01f) * clampf(rig.vitality, 0.4f, 1.f);
        for (int idx = 0; idx < NUM_JOINTS; ++idx) {
            Joint& j = rig.joints[idx];
            Quat qJA = quatMul(rig.bodies[j.parent].q, j.qParentRef);
            Quat qJB = quatMul(rig.bodies[j.child].q, j.qChildRef);
            Quat qRel = quatMul(quatConj(qJA), qJB);
            bool spinePosture = (idx <= J_SPINE_MID) && !rig.landed && quatRotate(rig.bodies[B_THORAX].q, {0.f, 1.f, 0.f}).y > 0.45f;
            Quat target = spinePosture ? quatSlerp(qRel, rig.initRelQ[idx], 0.25f * springFrac) : qRel;
            float resStiff = (spinePosture ? 32.f : 28.f) * resTone;
            float resTorq  = (spinePosture ? 16.f : 14.f) * resTone;
            setMotor(j, target, resStiff, resTorq);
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

    // Blast reaction: involuntary mid-air tuck/brace for first 0.45s then relax.
    if (arch == ARCH_BLAST || zone == HIT_BLAST) {
        if (eup > 0.f && t < 0.45f) {
            float bt = smoothStep(1.f - t / 0.45f) * eup * 0.55f;
            setMotorEuler(rig.joints[J_SPINE_LOW], 0.28f, 0.f, 0.f, 75.f * bt, 38.f * bt);
            setMotorEuler(rig.joints[J_SPINE_MID], 0.28f, 0.f, 0.f, 75.f * bt, 38.f * bt);
            setMotorEuler(rig.joints[J_HEAD],      0.28f, 0.f, (rig.asymmetry >= 0.f ? 0.22f : -0.22f), 45.f * bt, 22.f * bt);
            setMotorEuler(rig.joints[J_SHLDR_L],   0.75f,  0.42f, -0.35f, 55.f * bt, 28.f * bt);
            setMotorEuler(rig.joints[J_ELBOW_L],   1.35f,  0.f,    0.f,   55.f * bt, 24.f * bt);
            setMotorEuler(rig.joints[J_SHLDR_R],   0.75f, -0.42f,  0.35f, 55.f * bt, 28.f * bt);
            setMotorEuler(rig.joints[J_ELBOW_R],   1.35f,  0.f,    0.f,   55.f * bt, 24.f * bt);
            setMotorEuler(rig.joints[J_HIP_L],    -0.52f, -0.10f,  0.f,   58.f * bt, 32.f * bt);
            setMotorEuler(rig.joints[J_KNEE_L],    0.92f,  0.f,    0.f,   58.f * bt, 30.f * bt);
            setMotorEuler(rig.joints[J_HIP_R],    -0.52f,  0.10f,  0.f,   58.f * bt, 32.f * bt);
            setMotorEuler(rig.joints[J_KNEE_R],    0.92f,  0.f,    0.f,   58.f * bt, 30.f * bt);
        }
        return;
    }

    float baseDur = rig.choreographyDur > 0.1f ? rig.choreographyDur : 0.90f;
    float tierMul = (rig.impactTier == 0) ? 1.12f : (rig.impactTier == 2 ? 0.85f : 1.0f);
    float toneDur = clampf(baseDur * tierMul, 0.60f, 1.25f);
    float slopeMul = (rig.slopeTimer > 0.f) ? 0.40f : 1.0f;
    float muscleTone = (eup > 0.f && !rig.inWater) ? smoothStep(1.f - t / toneDur) * eup * slopeMul : 0.f;
    if (rig.stepActive) rig.stepTimer += h;

    // Live wall-slump reflex: fold seated downward along a nearby full-height wall before tipping sideways.
    if (rig.nearWall && !rig.landed && t < 0.65f && muscleTone > 0.12f) {
        float ws = smoothStep(1.f - t / 0.65f) * muscleTone;
        setMotorEuler(rig.joints[J_HIP_L],     -0.68f, -0.12f, 0.f, 92.f * ws, 64.f * ws);
        setMotorEuler(rig.joints[J_KNEE_L],     1.24f,  0.f,   0.f, 92.f * ws, 62.f * ws);
        setMotorEuler(rig.joints[J_HIP_R],     -0.58f,  0.12f, 0.f, 90.f * ws, 62.f * ws);
        setMotorEuler(rig.joints[J_KNEE_R],     1.15f,  0.f,   0.f, 90.f * ws, 60.f * ws);
        setMotorEuler(rig.joints[J_SPINE_LOW],  0.26f,  0.10f * rig.asymmetry, 0.f, 82.f * ws, 56.f * ws);
        setMotorEuler(rig.joints[J_SPINE_MID],  0.24f,  0.10f * rig.asymmetry, 0.f, 80.f * ws, 54.f * ws);
        setMotorEuler(rig.joints[J_NECK],       0.24f,  0.f,   0.f, 40.f * ws, 20.f * ws);
        setMotorEuler(rig.joints[J_HEAD],       0.32f,  0.f,   0.f, 34.f * ws, 16.f * ws);
    }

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
                        setMotorEuler(rig.joints[jHip],  (s == 0 ? -0.22f : -0.10f), 0.12f * abductSign, 0.f,
                                      115.f * stanceFade, 76.f * stanceFade);
                        setMotorEuler(rig.joints[jKnee], (s == 0 ?  1.38f :  1.18f), 0.f, 0.f,
                                      100.f * stanceFade, 62.f * stanceFade);
                        setMotorEuler(rig.joints[jAnk],   0.34f, 0.f, 0.f,
                                       58.f * stanceFade, 34.f * stanceFade);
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
            } else if (injuredLeg < 0 && arch == ARCH_SIDE_SLUMP) {
                int buckleSide = (rig.asymmetry >= 0.f) ? 1 : 0;
                for (int s = 0; s < 2; ++s) {
                    int jHip = (s == 0) ? J_HIP_L : J_HIP_R;
                    int jKnee = (s == 0) ? J_KNEE_L : J_KNEE_R;
                    int jAnk = (s == 0) ? J_ANKLE_L : J_ANKLE_R;
                    float abductSign = (s == 0) ? -1.f : 1.f;
                    if (s == buckleSide) {
                        setMotorEuler(rig.joints[jHip],  -0.58f, 0.28f * abductSign, 0.f,
                                      96.f * stanceFade, 68.f * stanceFade);
                        setMotorEuler(rig.joints[jKnee],  1.42f, 0.f, 0.f,
                                      98.f * stanceFade, 66.f * stanceFade);
                        setMotorEuler(rig.joints[jAnk],   0.22f, 0.f, 0.f,
                                      48.f * stanceFade, 28.f * stanceFade);
                    } else {
                        setMotorEuler(rig.joints[jHip],  -0.10f, 0.08f * abductSign, 0.f,
                                      120.f * stanceFade, 88.f * stanceFade);
                        setMotorEuler(rig.joints[jKnee],  0.22f, 0.f, 0.f,
                                      125.f * stanceFade, 90.f * stanceFade);
                        setMotorEuler(rig.joints[jAnk],  -0.08f, 0.f, 0.f,
                                      58.f * stanceFade, 34.f * stanceFade);
                    }
                }
            } else if (injuredLeg < 0 && arch == ARCH_FACEPLANT) {
                for (int s = 0; s < 2; ++s) {
                    int jHip = (s == 0) ? J_HIP_L : J_HIP_R;
                    int jKnee = (s == 0) ? J_KNEE_L : J_KNEE_R;
                    int jAnk = (s == 0) ? J_ANKLE_L : J_ANKLE_R;
                    float abductSign = (s == 0) ? -1.f : 1.f;
                    setMotorEuler(rig.joints[jHip],  -0.35f, 0.10f * abductSign, 0.f,
                                  82.f * stanceFade, 54.f * stanceFade);
                    setMotorEuler(rig.joints[jKnee],  0.72f, 0.f, 0.f,
                                  82.f * stanceFade, 54.f * stanceFade);
                    setMotorEuler(rig.joints[jAnk],   0.24f, 0.f, 0.f,
                                  48.f * stanceFade, 28.f * stanceFade);
                }
            } else {
                // Detect destabilization of COM relative to planted foot -> initiate stumble step!
                bool runningNow = (lenSq(horizVel) > 1.2f);
                int maxSteps = runningNow ? 3 : 2;
                float stepWindow = runningNow ? (footDurS + 0.42f) : (footDurS + 0.30f);
                if (!rig.stepActive && cfg.stumbleStep > 0 && t > 0.025f && t < footDurS + 0.18f &&
                    lenSq(comDiffXZ) > 0.08f * 0.08f && supportNearGround) {
                    rig.stepActive = true;
                    rig.stepLeg = uint8_t(swingSide);
                    rig.stepCount = 1;
                    rig.stepTimer = 0.f;
                } else if (arch == ARCH_STAGGER && injuredLeg < 0 && rig.stepActive &&
                           rig.stepCount < maxSteps && rig.stepTimer >= 0.24f &&
                           t < stepWindow && cfg.stumbleStep > 0) {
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

    // 2. Archetype-Driven Spine Hunch, Twist & Head Protection (0 .. 0.78s for FOLD, 0.95s otherwise)
    float spineDur = (arch == ARCH_FOLD) ? 0.78f : 0.95f;
    if (muscleTone > 0.20f && t < spineDur) {
        float st = smoothStep(1.f - t / spineDur) * muscleTone;
        float sideLean = (zone == HIT_LEG_A ? 0.22f : zone == HIT_LEG_B ? -0.22f : 0.16f * rig.asymmetry);

        if (arch == ARCH_FOLD) {
            setMotorEuler(rig.joints[J_SPINE_LOW], 0.52f, sideLean * 0.7f, 0.f, 122.f * st, 92.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID], 0.48f, sideLean * 0.6f, 0.f, 122.f * st, 92.f * st);
            setMotorEuler(rig.joints[J_NECK], 0.30f, 0.f, 0.f, 48.f * st, 24.f * st);
            setMotorEuler(rig.joints[J_HEAD], 0.38f, 0.f, 0.f, 40.f * st, 20.f * st);
        } else if (arch == ARCH_SIDE_SLUMP) {
            float latSign = (rig.asymmetry >= 0.f) ? -1.f : 1.f;
            setMotorEuler(rig.joints[J_SPINE_LOW], 0.16f, 0.36f * latSign, 0.14f * latSign, 108.f * st, 82.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID], 0.18f, 0.36f * latSign, 0.18f * latSign, 108.f * st, 80.f * st);
            setMotorEuler(rig.joints[J_NECK],      0.12f, 0.26f * latSign, 0.22f * latSign, 46.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],      0.14f, 0.30f * latSign, 0.26f * latSign, 38.f * st, 18.f * st);
        } else if (arch == ARCH_FACEPLANT) {
            float headTurn = (rig.asymmetry >= 0.f) ? 0.42f : -0.42f;
            setMotorEuler(rig.joints[J_SPINE_LOW],  0.34f, sideLean * 0.5f, 0.f, 112.f * st, 84.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID],  0.30f, sideLean * 0.4f, 0.f, 108.f * st, 80.f * st);
            setMotorEuler(rig.joints[J_NECK],      -0.12f, 0.f, headTurn * 0.7f, 46.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],      -0.18f, 0.f, headTurn,        38.f * st, 18.f * st);
        } else if (arch == ARCH_KNOCKBACK) {
            float kbSign = (rig.asymmetry >= 0.f) ? 1.f : -1.f;
            setMotorEuler(rig.joints[J_SPINE_LOW], -0.22f, 0.16f * kbSign,  0.24f * kbSign, 102.f * st, 76.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID], -0.20f, 0.14f * kbSign,  0.28f * kbSign, 102.f * st, 74.f * st);
            setMotorEuler(rig.joints[J_NECK],       0.26f, 0.f,            -0.24f * kbSign, 45.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],       0.30f, 0.f,            -0.28f * kbSign, 38.f * st, 18.f * st);
        } else if (arch == ARCH_KNEE) {
            if (t < 0.42f) {
                setMotorEuler(rig.joints[J_SPINE_LOW],  0.08f, sideLean,        0.f, 98.f * st, 74.f * st);
                setMotorEuler(rig.joints[J_SPINE_MID], -0.06f, sideLean * 0.8f, 0.f, 98.f * st, 70.f * st);
                setMotorEuler(rig.joints[J_NECK],      -0.14f, 0.f, 0.f, 45.f * st, 22.f * st);
                setMotorEuler(rig.joints[J_HEAD],      -0.14f, 0.f, 0.f, 38.f * st, 18.f * st);
            } else {
                float pLo = 0.32f, pMd = 0.28f, zLo = sideLean * 1.2f, zMd = sideLean, twLo = 0.f;
                if (rig.fallStyle == 0)      { pLo = 0.42f; pMd = 0.38f; zLo = 0.06f; zMd = 0.06f; }
                else if (rig.fallStyle == 1) { pLo = 0.22f; pMd = 0.20f; zLo = 0.32f; zMd = 0.30f; }
                else if (rig.fallStyle == 2) { pLo = 0.22f; pMd = 0.20f; zLo = -0.32f; zMd = -0.30f; }
                else                         { pLo = 0.34f; pMd = 0.30f; zLo = 0.22f * spinSign; zMd = 0.20f * spinSign; twLo = 0.28f * spinSign; }
                setMotorEuler(rig.joints[J_SPINE_LOW],  pLo, zLo, twLo, 102.f * st, 78.f * st);
                setMotorEuler(rig.joints[J_SPINE_MID],  pMd, zMd, twLo, 102.f * st, 76.f * st);
                setMotorEuler(rig.joints[J_NECK],       0.20f, 0.f, 0.f, 45.f * st, 22.f * st);
                setMotorEuler(rig.joints[J_HEAD],       0.22f, 0.f, 0.f, 38.f * st, 18.f * st);
            }
        } else if (arch == ARCH_SPIN) {
            setMotorEuler(rig.joints[J_SPINE_LOW], 0.16f,  0.18f * spinSign,  0.34f * spinSign, 95.f * st, 72.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID], 0.18f,  0.22f * spinSign,  0.38f * spinSign, 95.f * st, 68.f * st);
            setMotorEuler(rig.joints[J_NECK],      0.15f, -0.10f * spinSign, -0.22f * spinSign, 45.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],      0.15f,  0.f,              -0.28f * spinSign, 38.f * st, 18.f * st);
        } else if (rig.reflexSpine == 0) {
            setMotorEuler(rig.joints[J_SPINE_LOW], -0.16f, sideLean,        0.f, 95.f * st, 72.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID], -0.18f, sideLean * 0.8f, 0.f, 95.f * st, 68.f * st);
            setMotorEuler(rig.joints[J_NECK],       0.24f, -sideLean * 0.4f, 0.f, 45.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],       0.28f, 0.f, 0.f, 38.f * st, 18.f * st);
        } else if (rig.reflexSpine == 1) {
            setMotorEuler(rig.joints[J_SPINE_LOW],  0.36f, sideLean * 0.6f, 0.f, 98.f * st, 76.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID],  0.34f, sideLean * 0.5f, 0.f, 98.f * st, 72.f * st);
            setMotorEuler(rig.joints[J_NECK],       0.26f, 0.f, 0.f, 45.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],       0.28f, 0.f, 0.f, 38.f * st, 18.f * st);
        } else if (rig.reflexSpine == 2) {
            setMotorEuler(rig.joints[J_SPINE_LOW],  0.14f, sideLean * 0.8f, 0.30f * spinSign, 95.f * st, 72.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID],  0.16f, sideLean * 0.8f, 0.34f * spinSign, 95.f * st, 68.f * st);
            setMotorEuler(rig.joints[J_NECK],       0.18f, 0.f, -0.22f * spinSign, 45.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],       0.20f, 0.f, -0.26f * spinSign, 38.f * st, 18.f * st);
        } else {
            float slump = (rig.asymmetry >= 0.f ? 0.28f : -0.28f);
            setMotorEuler(rig.joints[J_SPINE_LOW],  0.18f, slump,        0.f, 95.f * st, 72.f * st);
            setMotorEuler(rig.joints[J_SPINE_MID],  0.20f, slump * 0.9f, 0.f, 95.f * st, 68.f * st);
            setMotorEuler(rig.joints[J_NECK],       0.18f, slump * 0.5f, 0.f, 45.f * st, 22.f * st);
            setMotorEuler(rig.joints[J_HEAD],       0.22f, slump * 0.4f, 0.f, 38.f * st, 18.f * st);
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
            bool shoulderHit = !rig.landed && ((zone == HIT_ARM_A && s == 1) || (zone == HIT_ARM_B && s == 0));
            bool legClutch = !rig.landed && (zone == HIT_LEG_A || zone == HIT_LEG_B) && !limpArm &&
                             rig.reflexWound >= 1 && (t < 0.90f) &&
                             (s == (zone == HIT_LEG_A ? 0 : 1) || rig.reflexWound == 2);
            bool torsoClutch = !rig.landed && !fallingFast && (zone == HIT_TORSO) && !limpArm && (t < 0.95f) &&
                               (rig.armReflex == 1 || rig.armReflex == 2 || rig.reflexWound >= 1) &&
                               ((rig.armReflex == 2 || rig.reflexWound == 2) || s == (rig.asymmetry >= 0.f ? 0 : 1));
            bool injuredClutch = !limpArm && (t < 0.95f) && (shoulderHit || legClutch || torsoClutch);
            bool spinFling = (arch == ARCH_SPIN) && !limpArm && (t < 0.38f) && !fallingFast &&
                             (s == (spinSign > 0.f ? 1 : 0));
            bool staggerSpread = (arch == ARCH_STAGGER || arch == ARCH_KNOCKBACK) && !limpArm && !injuredClutch &&
                                 (t < 0.42f) && (rig.armReflex == 3);
            bool asymReachLimp = (arch == ARCH_STAGGER || arch == ARCH_KNEE || arch == ARCH_KNOCKBACK) &&
                                 !limpArm && !injuredClutch && (rig.armReflex == 4) && (t < 0.65f);
            bool sideSlumpUpper = (arch == ARCH_SIDE_SLUMP) && !limpArm && (t < 0.72f) &&
                                  (s != ((rig.asymmetry >= 0.f) ? 1 : 0));
            bool faceplantBrace = (arch == ARCH_FACEPLANT || rig.tripTimer > 0.f || (rig.wasRunning && t < 0.45f && !rig.landed)) &&
                                  !limpArm && braceScale > 0.f && (t < 0.85f);

            if (faceplantBrace) {
                Vec3 fwdReach = normalizeSafe(pelvFwd * 0.85f + Vec3{0.f, -0.78f, 0.f} + pelvSide * (s == 0 ? -0.28f : 0.28f), {0.f, -1.f, 0.f});
                Quat qShRefWorld = quatMul(thor.q, rig.joints[jSh].qParentRef);
                Vec3 reachLocal = quatInvRotate(qShRefWorld, fwdReach);
                Quat qAim = quatFromTo({0.f, 1.f, 0.f}, reachLocal);
                Quat qSw, qTw;
                swingTwistDecompose(qAim, {0.f, 1.f, 0.f}, qSw, qTw);
                Vec3 sw = quatToRotVec(qSw);
                float tw = 2.f * atan2f(clampf(qTw.y, -1.f, 1.f), clampf(qTw.w, -1.f, 1.f));
                qAim = clampedJointTarget(rig.joints[jSh], sw.x, sw.z, tw);
                float br = muscleTone * braceScale;
                if (rig.bodies[handB].grounded) rig.braceHeld[s] += h;
                float impactYield = (rig.braceHeld[s] > 0.f) ? smoothStep(1.f - rig.braceHeld[s] / 0.30f) : 1.f;
                float elbowTarget = (rig.braceHeld[s] > 0.04f) ? (0.40f + 0.75f * (1.f - impactYield)) : 0.32f;
                float torq = 46.f * br * (0.28f + 0.72f * impactYield);
                setMotor(rig.joints[jSh], qAim, 92.f * br, torq);
                setMotorEuler(rig.joints[jEl], elbowTarget, 0.f, 0.f, 78.f * br, torq * 0.85f);
                setMotorEuler(rig.joints[jWr], -0.82f, 0.f, 0.f, 40.f * br, 18.f * br * impactYield);
            } else if (sideSlumpUpper && rig.armReflex != 0) {
                float addSign = (s == 0) ? 1.f : -1.f;
                float intTwist = (s == 0) ? -0.60f : 0.60f;
                if (rig.armReflex == 3) {
                    setMotorEuler(rig.joints[jSh], 0.35f, -0.82f * addSign, 0.f, 66.f * muscleTone, 36.f * muscleTone);
                    setMotorEuler(rig.joints[jEl], 0.45f, 0.f, 0.f, 54.f * muscleTone, 24.f * muscleTone);
                } else {
                    setMotorEuler(rig.joints[jSh], 0.72f, 0.64f * addSign, 0.75f * intTwist, 70.f * muscleTone, 38.f * muscleTone);
                    setMotorEuler(rig.joints[jEl], 1.58f, 0.f, 0.f, 72.f * muscleTone, 34.f * muscleTone);
                    setMotorEuler(rig.joints[jWr], 0.30f, 0.f, 0.f, 26.f * muscleTone, 10.f * muscleTone);
                }
            } else if (foldClutch || injuredClutch) {
                float addSign = (s == 0) ? 1.f : -1.f;
                float intTwist = (s == 0) ? -0.65f : 0.65f;
                float ct = muscleTone;
                if (shoulderHit) {
                    setMotorEuler(rig.joints[jSh], 0.88f, 0.86f * addSign, 1.05f * intTwist, 74.f * ct, 40.f * ct);
                    setMotorEuler(rig.joints[jEl], 1.78f, 0.f, 0.f, 76.f * ct, 36.f * ct);
                    setMotorEuler(rig.joints[jWr], 0.35f, 0.f, 0.f, 28.f * ct, 10.f * ct);
                } else if (legClutch) {
                    setMotorEuler(rig.joints[jSh], 0.74f, 0.44f * addSign, 0.45f * intTwist, 68.f * ct, 36.f * ct);
                    setMotorEuler(rig.joints[jEl], 0.80f, 0.f, 0.f, 68.f * ct, 32.f * ct);
                    setMotorEuler(rig.joints[jWr], 0.25f, 0.f, 0.f, 26.f * ct, 10.f * ct);
                } else {
                    setMotorEuler(rig.joints[jSh], 0.62f, 0.55f * addSign, intTwist, 68.f * ct, 36.f * ct);
                    setMotorEuler(rig.joints[jEl], 1.55f, 0.f, 0.f, 72.f * ct, 32.f * ct);
                    setMotorEuler(rig.joints[jWr], 0.35f, 0.f, 0.f, 28.f * ct, 10.f * ct);
                }
            } else if (asymReachLimp) {
                int reachS = (rig.asymmetry >= 0.f) ? 1 : 0;
                if (s == reachS) {
                    setMotorEuler(rig.joints[jSh], 1.12f, (s == 0 ? -0.32f : 0.32f), 0.f, 72.f * muscleTone, 38.f * muscleTone);
                    setMotorEuler(rig.joints[jEl], 0.35f, 0.f, 0.f, 58.f * muscleTone, 24.f * muscleTone);
                    setMotorEuler(rig.joints[jWr], -0.45f, 0.f, 0.f, 26.f * muscleTone, 10.f * muscleTone);
                }
            } else if (spinFling) {
                setMotorEuler(rig.joints[jSh], 0.25f, (s == 0 ? -0.85f : 0.85f), 0.f,
                              65.f * muscleTone, 36.f * muscleTone);
                setMotorEuler(rig.joints[jEl], 0.30f, 0.f, 0.f,
                              55.f * muscleTone, 24.f * muscleTone);
            } else if (staggerSpread) {
                float asymFwd = (s == (rig.asymmetry >= 0.f ? 0 : 1)) ? 0.68f : 0.36f;
                setMotorEuler(rig.joints[jSh], asymFwd, (s == 0 ? -0.78f : 0.78f), 0.f,
                              68.f * muscleTone, 36.f * muscleTone);
                setMotorEuler(rig.joints[jEl], 0.62f, 0.f, 0.f,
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
