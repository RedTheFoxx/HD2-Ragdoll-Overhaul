#pragma once
#include "euphoria.h"

namespace rb {

struct WorldHit {
    bool hit;
    bool water;
    uint8_t material;
    Vec3 safePos;
    Vec3 normal;
};

using WorldSweepFn = WorldHit (*)(void* ctx, Vec3 start, Vec3 delta, float radius, bool checkWater);

#include "obstacles.h"
#include "procedural_fall.h"

inline float materialBounceFactor(uint8_t code) {
    if ((code >= 11 && code <= 20) || (code >= 66 && code <= 72) || (code >= 85 && code <= 95))
        return 0.50f;
    if ((code >= 21 && code <= 30) || (code >= 38 && code <= 65))
        return 0.25f;
    if ((code >= 31 && code <= 37) || (code >= 73 && code <= 84))
        return 0.75f;
    return 1.00f;
}

inline void applyPositionalImpulsePair(RigidBody& bA, Vec3 rA_world,
                                       RigidBody& bB, Vec3 rB_world, Vec3 dp) {
    if (bA.invMass > 0.f) {
        bA.x += dp * bA.invMass;
        Vec3 dThA = worldInvInertiaVec(bA.q, bA.invILocal, cross(rA_world, dp));
        bA.q = quatNormalize(quatMul(quatFromRotVec(dThA), bA.q));
    }
    if (bB.invMass > 0.f) {
        bB.x -= dp * bB.invMass;
        Vec3 dThB = worldInvInertiaVec(bB.q, bB.invILocal, cross(rB_world, -dp));
        bB.q = quatNormalize(quatMul(quatFromRotVec(dThB), bB.q));
    }
}

inline void applyAngularImpulsePair(RigidBody& bA, RigidBody& bB, Vec3 tau) {
    // Rotate bB toward +tau, bA toward -tau.
    if (bB.invMass > 0.f) {
        Vec3 dThB = worldInvInertiaVec(bB.q, bB.invILocal, tau);
        bB.q = quatNormalize(quatMul(quatFromRotVec(dThB), bB.q));
    }
    if (bA.invMass > 0.f) {
        Vec3 dThA = worldInvInertiaVec(bA.q, bA.invILocal, -tau);
        bA.q = quatNormalize(quatMul(quatFromRotVec(dThA), bA.q));
    }
}

inline void solvePosConstraint3D(RigidBody& bA, Vec3 rA_local,
                                   RigidBody& bB, Vec3 rB_local,
                                   float alphaTilde, Vec3& lambdaVec, float maxLambda) {
    Vec3 rA = quatRotate(bA.q, rA_local);
    Vec3 rB = quatRotate(bB.q, rB_local);
    Vec3 pA = bA.x + rA;
    Vec3 pB = bB.x + rB;
    Vec3 err = pB - pA;
    float c2 = lenSq(err);
    if (!(c2 > 1.e-12f)) return;
    float c = sqrtf(c2);
    Vec3 n = err * (1.f / c);

    Vec3 rnA = cross(rA, n);
    Vec3 rnB = cross(rB, n);
    float wA = bA.invMass + dot(rnA, worldInvInertiaVec(bA.q, bA.invILocal, rnA));
    float wB = bB.invMass + dot(rnB, worldInvInertiaVec(bB.q, bB.invILocal, rnB));
    float denom = wA + wB + alphaTilde;
    if (!(denom > 1.e-10f)) return;

    float dLam = (c - alphaTilde * dot(n, lambdaVec)) / denom;
    Vec3 newLam = lambdaVec + n * dLam;
    if (maxLambda > 0.f) newLam = limitVec(newLam, maxLambda);
    Vec3 dp = newLam - lambdaVec;
    lambdaVec = newLam;
    applyPositionalImpulsePair(bA, rA, bB, rB, dp);
}

inline void solveAnchorConstraint3D(RigidBody& bA, Vec3 rA_local, Vec3 worldTarget,
                                    float alphaTilde, Vec3& lambdaVec, float maxLambda) {
    Vec3 rA = quatRotate(bA.q, rA_local);
    Vec3 pA = bA.x + rA;
    Vec3 err = worldTarget - pA;
    float c2 = lenSq(err);
    if (!(c2 > 1.e-12f)) return;
    float c = sqrtf(c2);
    Vec3 n = err * (1.f / c);

    Vec3 rnA = cross(rA, n);
    float wA = bA.invMass + dot(rnA, worldInvInertiaVec(bA.q, bA.invILocal, rnA));
    float denom = wA + alphaTilde;
    if (!(denom > 1.e-10f)) return;

    float dLam = (c - alphaTilde * dot(n, lambdaVec)) / denom;
    Vec3 newLam = lambdaVec + n * dLam;
    if (maxLambda > 0.f) newLam = limitVec(newLam, maxLambda);
    Vec3 dp = newLam - lambdaVec;
    lambdaVec = newLam;

    bA.x += dp * bA.invMass;
    Vec3 dThA = worldInvInertiaVec(bA.q, bA.invILocal, cross(rA, dp));
    bA.q = quatNormalize(quatMul(quatFromRotVec(dThA), bA.q));
}

inline void solveAngularConstraint3D(RigidBody& bA, RigidBody& bB, Vec3 rotFixB,
                                     float alphaTilde, Vec3& lambdaVec, float maxLambda) {
    float c2 = lenSq(rotFixB);
    if (!(c2 > 1.e-10f)) return;
    float c = sqrtf(c2);
    Vec3 n = rotFixB * (1.f / c);

    float wA = generalizedInvInertia(bA.q, bA.invILocal, n);
    float wB = generalizedInvInertia(bB.q, bB.invILocal, n);
    float denom = wA + wB + alphaTilde;
    if (!(denom > 1.e-10f)) return;

    float dLam = (c - alphaTilde * dot(n, lambdaVec)) / denom;
    Vec3 newLam = lambdaVec + n * dLam;
    if (maxLambda > 0.f) newLam = limitVec(newLam, maxLambda);
    Vec3 tau = newLam - lambdaVec;
    lambdaVec = newLam;
    applyAngularImpulsePair(bA, bB, tau);
}

inline void solveJointLimits(Rig& rig, int jIdx, float h) {
    Joint& j = rig.joints[jIdx];
    RigidBody& bA = rig.bodies[j.parent];
    RigidBody& bB = rig.bodies[j.child];

    Quat qJA = quatMul(bA.q, j.qParentRef);
    Quat qJB = quatMul(bB.q, j.qChildRef);
    Quat qRel = quatMul(quatConj(qJA), qJB);
    if (qRel.w < 0.f) qRel = {-qRel.x, -qRel.y, -qRel.z, -qRel.w};

    Quat qSwing, qTwist;
    swingTwistDecompose(qRel, {0.f, 1.f, 0.f}, qSwing, qTwist);
    Vec3 sw = quatToRotVec(qSwing);
    float tw = 2.f * atan2f(clampf(qTwist.y, -1.f, 1.f), clampf(qTwist.w, -1.f, 1.f));

    float slack = j.initSlack;
    float cx = clampf(sw.x, j.swingXMin - slack, j.swingXMax + slack);
    float cz = clampf(sw.z, j.swingZMin - slack, j.swingZMax + slack);
    float ct = clampf(tw, j.twistMin - slack, j.twistMax + slack);
    if (fabsf(cx - sw.x) < 1.e-4f && fabsf(cz - sw.z) < 1.e-4f && fabsf(ct - tw) < 1.e-4f)
        return;

    Quat qSwingClamped = quatFromRotVec({cx, 0.f, cz});
    Quat qTwistClamped = quatFromAxisAngle({0.f, 1.f, 0.f}, ct);
    Quat qJB_target = quatMul(qJA, quatMul(qSwingClamped, qTwistClamped));
    Vec3 rotFixB = quatToRotVec(quatMul(qJB_target, quatConj(qJB)));
    float alphaTilde = 2.e-6f / (h * h);
    solveAngularConstraint3D(bA, bB, rotFixB, alphaTilde, j.lambdaLimit, 0.f);
}

inline void solveJointMotor(Rig& rig, int jIdx, float h) {
    Joint& j = rig.joints[jIdx];
    if (!j.motorActive || j.motorStiffness <= 1.e-3f || j.motorMaxTorque <= 1.e-3f) return;
    RigidBody& bA = rig.bodies[j.parent];
    RigidBody& bB = rig.bodies[j.child];

    Quat qJA = quatMul(bA.q, j.qParentRef);
    Quat qJB = quatMul(bB.q, j.qChildRef);
    Quat qJB_target = quatMul(qJA, j.targetRelQ);
    Vec3 rotFixB = quatToRotVec(quatMul(qJB_target, quatConj(qJB)));
    float alphaTilde = 1.f / (j.motorStiffness * h * h);
    float maxLambda = j.motorMaxTorque * h * h;
    solveAngularConstraint3D(bA, bB, rotFixB, alphaTilde, j.lambdaMotor, maxLambda);
}

inline void solveSelfCollisionPair(Rig& rig, int pairIdx, float h, int iter) {
    const SelfCollisionPair& cp = SELF_COLLISION_PAIRS[pairIdx];
    RigidBody& bA = rig.bodies[cp.a];
    RigidBody& bB = rig.bodies[cp.b];

    float boundSum = bA.boundR + bB.boundR;
    if (lenSq(bA.x - bB.x) >= boundSum * boundSum) return;

    Vec3 p0 = bodyEndpointWorld(bA, false, false);
    Vec3 p1 = bodyEndpointWorld(bA, true, false);
    Vec3 q0 = bodyEndpointWorld(bB, false, false);
    Vec3 q1 = bodyEndpointWorld(bB, true, false);

    Vec3 cA{}, cB{};
    closestPointsSegments(p0, p1, q0, q1, cA, cB);
    Vec3 diff = cA - cB;
    float d2 = lenSq(diff);
    float minDist = fmaxf(0.02f, (bA.selfRadius + bB.selfRadius) - rig.selfSlack[pairIdx]);
    if (d2 >= minDist * minDist) return;

    if (iter == 0) ++rig.selfContactCount;
    bA.selfTouched = true;
    bB.selfTouched = true;

    Vec3 n{};
    float pen = 0.f;
    if (d2 > 1.e-8f) {
        float d = sqrtf(d2);
        n = diff * (1.f / d);
        pen = minDist - d;
    } else {
        n = normalizeSafe(bA.x - bB.x, {0.f, 1.f, 0.f});
        pen = minDist;
    }
    if (pen > 0.06f) pen = 0.06f;

    Vec3 rA = cA - bA.x;
    Vec3 rB = cB - bB.x;
    Vec3 locA = quatInvRotate(bA.q, rA);
    Vec3 locB = quatInvRotate(bB.q, rB);
    Vec3 rnA = cross(rA, n);
    Vec3 rnB = cross(rB, n);
    float wA = bA.invMass + dot(rnA, worldInvInertiaVec(bA.q, bA.invILocal, rnA));
    float wB = bB.invMass + dot(rnB, worldInvInertiaVec(bB.q, bB.invILocal, rnB));
    float alphaTilde = 3.0e-5f / (h * h);
    float denom = wA + wB + alphaTilde;
    if (!(denom > 1.e-10f)) return;

    float dLamN = pen / denom;
    applyPositionalImpulsePair(bA, rA, bB, rB, n * dLamN);

    // Wool/uniform cloth-on-cloth static friction on first pass so stacked limbs rest naturally.
    if (iter == 0 && dLamN > 0.f) {
        Vec3 prevA = bA.prevX + quatRotate(bA.prevQ, locA);
        Vec3 prevB = bB.prevX + quatRotate(bB.prevQ, locB);
        Vec3 rAn = quatRotate(bA.q, locA);
        Vec3 rBn = quatRotate(bB.q, locB);
        Vec3 relSlide = ((bA.x + rAn) - prevA) - ((bB.x + rBn) - prevB);
        Vec3 tang = relSlide - n * dot(relSlide, n);
        float t2 = lenSq(tang);
        if (t2 > 1.e-10f) {
            float tLen = sqrtf(t2);
            Vec3 tDir = tang * (1.f / tLen);
            Vec3 rtA = cross(rAn, tDir);
            Vec3 rtB = cross(rBn, tDir);
            float wT = bA.invMass + dot(rtA, worldInvInertiaVec(bA.q, bA.invILocal, rtA)) +
                       bB.invMass + dot(rtB, worldInvInertiaVec(bB.q, bB.invILocal, rtB)) + alphaTilde;
            if (wT > 1.e-10f) {
                float dLamT = fminf(tLen / wT, 0.35f * dLamN);
                applyPositionalImpulsePair(bA, rAn, bB, rBn, -tDir * dLamT);
            }
        }
    }
}

inline void solveWorldContact(Rig& rig, int cIdx) {
    WorldContact& c = rig.contacts[cIdx];
    RigidBody& b = rig.bodies[c.bodyId];
    Vec3 r = quatRotate(b.q, c.localAnchor);
    Vec3 pCur = b.x + r;
    float signedD = dot(pCur - c.planePoint, c.normal);
    if (signedD >= 0.f) return;

    float pen = -signedD;
    if (pen > 0.14f) pen = 0.14f;

    Vec3 rn = cross(r, c.normal);
    float wN = b.invMass + dot(rn, worldInvInertiaVec(b.q, b.invILocal, rn));
    if (!(wN > 1.e-10f)) return;

    float dLamN = pen / wN;
    float newLamN = fmaxf(0.f, c.lambdaN + dLamN);
    dLamN = newLamN - c.lambdaN;
    c.lambdaN = newLamN;

    Vec3 dpN = c.normal * dLamN;
    b.x += dpN * b.invMass;
    Vec3 dThN = worldInvInertiaVec(b.q, b.invILocal, cross(r, dpN));
    b.q = quatNormalize(quatMul(quatFromRotVec(dThN), b.q));

    // Static Coulomb friction at positional level using anchor displacement since prev step.
    Vec3 rPrev = quatRotate(b.prevQ, c.localAnchor);
    Vec3 pPrev = b.prevX + rPrev;
    Vec3 rNew = quatRotate(b.q, c.localAnchor);
    Vec3 pNew = b.x + rNew;
    Vec3 slide = pNew - pPrev;
    Vec3 slideT = slide - c.normal * dot(slide, c.normal);
    float tLen2 = lenSq(slideT);
    if (tLen2 > 1.e-10f && c.lambdaN > 0.f) {
        float tLen = sqrtf(tLen2);
        Vec3 tDir = slideT * (1.f / tLen);
        Vec3 rt = cross(rNew, tDir);
        float wT = b.invMass + dot(rt, worldInvInertiaVec(b.q, b.invILocal, rt));
        if (wT > 1.e-10f) {
            float dLamT = -tLen / wT;
            Vec3 newLamT = c.lambdaT + tDir * dLamT;
            float maxFric = c.muS * c.lambdaN;
            if (lenSq(newLamT) > maxFric * maxFric) {
                newLamT = limitVec(newLamT, maxFric);
            }
            Vec3 dpT = newLamT - c.lambdaT;
            c.lambdaT = newLamT;
            b.x += dpT * b.invMass;
            Vec3 dThT = worldInvInertiaVec(b.q, b.invILocal, cross(rNew, dpT));
            b.q = quatNormalize(quatMul(quatFromRotVec(dThT), b.q));
        }
    }
    b.grounded = true;
}

inline void refreshWorldContacts(Rig& rig, const RbConfig& cfg,
                                 WorldSweepFn sweep, void* ctx) {
    rig.numContacts = 0;
    if (!sweep) return;

    float baseBounce = clampf(cfg.reboundPercent * 0.0020f, 0.f, 0.25f);
    for (int pIdx = 0; pIdx < NUM_PROBES; ++pIdx) {
        ProbeState& pr = rig.probes[pIdx];
        const RigidBody& b = rig.bodies[pr.bodyId];
        Vec3 curWorld = b.x + quatRotate(b.q, pr.localOffset);
        if (!finiteVec(curWorld)) continue;
        if (!finiteVec(pr.safePos)) pr.safePos = curWorld;

        Vec3 start = pr.safePos;
        Vec3 delta = curWorld - start;
        bool restingProbe = false;

        // If probe is nearly stationary while previously resting on a surface, re-probe slightly into normal
        // so static bodies never lose support planes between frames!
        bool canSlideTrack = (pr.inContact && finiteVec(pr.normal) &&
                              dot(delta, pr.normal) < 0.006f && lenSq(delta) < 0.04f * 0.04f);
        if (lenSq(delta) < 0.004f * 0.004f && pr.inContact && finiteVec(pr.normal)) {
            start = start + pr.normal * 0.004f;
            delta = -pr.normal * 0.016f;
            restingProbe = true;
        }

        WorldHit hit = sweep(ctx, start, delta, pr.radius, pr.checkWater);
        if (!hit.hit && !restingProbe && canSlideTrack) {
            // Probe slid nearly parallel to its support surface without hitting an obstacle:
            // confirm support directly beneath curWorld with zero tangential lag.
            Vec3 subStart = curWorld + pr.normal * 0.004f;
            Vec3 subDelta = -pr.normal * 0.016f;
            hit = sweep(ctx, subStart, subDelta, pr.radius, pr.checkWater);
            if (hit.hit) {
                start = subStart;
                delta = subDelta;
                restingProbe = true;
            }
        }
        bool hitWaterSurface = false;
        if (hit.hit && hit.water && pr.checkWater) {
            hitWaterSurface = true;
            rig.inWater = true;
            rig.waterSurfaceY = hit.safePos.y;
            // Water surface hit: re-query solid riverbed beneath with checkWater = false.
            hit = sweep(ctx, start, delta, pr.radius, false);
        } else if (pr.checkWater && rig.inWater && curWorld.y > rig.waterSurfaceY + 0.18f) {
            rig.inWater = false;
        }

        if (hit.hit && finiteVec(hit.safePos) && finiteVec(hit.normal) && lenSq(hit.normal) > 0.5f) {
            Vec3 n = normalizeSafe(hit.normal, {0.f, 1.f, 0.f});
            float depthVsSafe = dot(curWorld - hit.safePos, n);
            if (depthVsSafe < -0.24f) {
                // Deep mesh tunneling from external teleport/door: do not catapult, reset safePos cleanly.
                pr.inContact = false;
                pr.safePos = curWorld;
                continue;
            }
            pr.inContact = true;
            pr.normal = n;
            pr.safePos = hit.safePos;
            ++rig.worldContactCount;

            if (!restingProbe && !rig.thudPlayed && pr.bodyId <= B_HEAD) {
                Vec3 vPt = b.v + cross(b.omega, quatRotate(b.q, pr.localOffset));
                if (dot(vPt, n) < -2.7f) rig.pendingThud = true;
            }

            if (rig.numContacts < MAX_CONTACTS) {
                WorldContact& wc = rig.contacts[rig.numContacts++];
                wc.bodyId = pr.bodyId;
                wc.localAnchor = pr.localOffset;
                wc.planePoint = hit.safePos;
                wc.normal = n;
                wc.restitution = baseBounce * materialBounceFactor(hit.material);
                wc.muS = pr.muS;
                wc.muD = pr.muD;
                wc.lambdaN = 0.f;
                wc.lambdaT = {};
            }
        } else {
            pr.inContact = false;
            pr.safePos = curWorld;
        }
        (void)hitWaterSurface;
    }
}

inline void applyVelocityImpulse(RigidBody& b, Vec3 r, Vec3 imp) {
    b.v = limitVec(b.v + imp * b.invMass, 25.f);
    b.omega = limitVec(b.omega + worldInvInertiaVec(b.q, b.invILocal, cross(r, imp)), 28.f);
}

inline void putRigToSleep(Rig& rig) {
    rig.asleep = true;
    for (int i = 0; i < NUM_BODIES; ++i) {
        rig.bodies[i].v = {};
        rig.bodies[i].omega = {};
        rig.bodies[i].renderX = rig.bodies[i].x;
        rig.bodies[i].renderQ = rig.bodies[i].q;
    }
}

inline void stepRigidBodySubstep(Rig& rig, const RbConfig& cfg, float h, int hp, int maxHp,
                                   bool doCollision, WorldSweepFn sweep, void* ctx) {
    if (rig.asleep) return;

    Vec3 vPre[NUM_BODIES], wPre[NUM_BODIES];
    for (int i = 0; i < NUM_BODIES; ++i) {
        RigidBody& b = rig.bodies[i];
        b.prevX = b.x;
        b.prevQ = b.q;
        b.grounded = false;
        b.selfTouched = false;
        vPre[i] = b.v;
        wPre[i] = b.omega;
    }

    // 1. Decay initial animation-cone and self-collision slacks gracefully.
    for (int j = 0; j < NUM_JOINTS; ++j) {
        if (rig.joints[j].initSlack > 0.f) {
            rig.joints[j].initSlack = fmaxf(0.f, rig.joints[j].initSlack - 9.5f * h);
        }
        rig.joints[j].lambdaPos = {};
        rig.joints[j].lambdaLimit = {};
        rig.joints[j].lambdaMotor = {};
    }
    for (int p = 0; p < NUM_SELF_COLLISION_PAIRS; ++p) {
        if (rig.selfSlack[p] > 0.f) {
            rig.selfSlack[p] = fmaxf(0.f, rig.selfSlack[p] - 0.35f * h);
        }
    }
    rig.grip.lambda = {};

    // 2. Active Euphoria biomechanical reflexes & surface grabs
    updateEuphoria(rig, cfg, h, hp, maxHp);
    groundMotion(rig,cfg);

    // 3. Integrate external forces (gravity or water buoyancy) and predict poses
    float gravY = -9.81f * clampf(cfg.gravityPercent * 0.01f, 0.5f, 2.5f);
    if (rig.inWater) gravY = -2.25f;
    for (int i = 0; i < NUM_BODIES; ++i) {
        RigidBody& b = rig.bodies[i];
        b.v.y += gravY * h;
        b.v = limitVec(b.v, 25.f);
        b.omega = limitVec(b.omega, 28.f);

        b.x += b.v * h;
        b.q = quatNormalize(quatMul(quatFromRotVec(b.omega * h), b.q));
    }

    // 4. Refresh world swept-sphere contacts against HD2 level geometry
    if (doCollision) {
        refreshWorldContacts(rig, cfg, sweep, ctx);
    } else {
        for (int c = 0; c < rig.numContacts; ++c) {
            rig.contacts[c].lambdaN = 0.f;
            rig.contacts[c].lambdaT = {};
        }
    }

    if (rig.opening.guided) guideFreeJoints(rig);
    if (rig.opening.guided || rig.reacted || rig.opening.blocked) yieldToContacts(rig);

    // 5. XPBD Gauss-Seidel constraint solver (8 iterations at h=8.33ms + final joint closure)
    constexpr int SOLVER_ITERS = 8;
    for (int iter = 0; iter < SOLVER_ITERS; ++iter) {
        for (int c = 0; c < rig.numContacts; ++c) {
            solveWorldContact(rig, c);
        }

        if (cfg.selfCollision) {
            for (int p = 0; p < NUM_SELF_COLLISION_PAIRS; ++p) {
                solveSelfCollisionPair(rig, p, h, iter);
            }
        }

        for (int j = 0; j < NUM_JOINTS; ++j) {
            Joint& jnt = rig.joints[j];
            solvePosConstraint3D(rig.bodies[jnt.parent], jnt.rParent,
                                 rig.bodies[jnt.child], jnt.rChild,
                                 0.f, jnt.lambdaPos, 0.f);
            solveJointLimits(rig, j, h);
            solveJointMotor(rig, j, h);
        }

        if (rig.grip.handBody > 0 && rig.grip.maxForce > 0.f) {
            RigidBody& hb = rig.bodies[rig.grip.handBody];
            float alphaGrip = 1.f / (1200.f * h * h);
            float maxLamGrip = rig.grip.maxForce * h * h;
            solveAnchorConstraint3D(hb, rig.grip.localAnchor, rig.grip.anchor,
                                    alphaGrip, rig.grip.lambda, maxLamGrip);
        }
    }

    // Extra symmetric closure passes: lock angular limits first, then finish with 3 pure positional sweeps.
    for (int pass = 0; pass < 3; ++pass) {
        if (pass == 0) {
            for (int j = 0; j < NUM_JOINTS; ++j) solveJointLimits(rig, j, h);
        }
        for (int idx = 0; idx < NUM_JOINTS; ++idx) {
            int j = (pass == 1) ? (NUM_JOINTS - 1 - idx) : idx;
            Joint& jnt = rig.joints[j];
            solvePosConstraint3D(rig.bodies[jnt.parent], jnt.rParent,
                                 rig.bodies[jnt.child], jnt.rChild,
                                 0.f, jnt.lambdaPos, 0.f);
        }
    }

    // 6. Derive post-constraint velocities
    float invH = 1.f / h;
    for (int i = 0; i < NUM_BODIES; ++i) {
        RigidBody& b = rig.bodies[i];
        Vec3 newV = (b.x - b.prevX) * invH;
        Vec3 newW = quatToRotVec(quatMul(b.q, quatConj(b.prevQ))) * invH;
        b.v = finiteVec(newV) ? limitVec(newV, 25.f) : Vec3{};
        b.omega = finiteVec(newW) ? limitVec(newW, 28.f) : Vec3{};
    }

    // 7. Velocity-level contact restitution (impacts only!) & dynamic Coulomb friction
    for (int c = 0; c < rig.numContacts; ++c) {
        const WorldContact& wc = rig.contacts[c];
        if (!(wc.lambdaN > 0.f)) continue;
        RigidBody& b = rig.bodies[wc.bodyId];
        Vec3 r = quatRotate(b.q, wc.localAnchor);
        Vec3 vCur = b.v + cross(b.omega, r);
        Vec3 vBefore = vPre[wc.bodyId] + cross(wPre[wc.bodyId], r);
        float vnCur = dot(vCur, wc.normal);
        float vnBefore = dot(vBefore, wc.normal);

        Vec3 dvTotal{};
        // Only apply bounce when incoming impact exceeds 0.65 m/s so settled bodies stay zero-bounce!
        if (vnBefore < -0.65f && wc.restitution > 1.e-4f) {
            float targetVn = -wc.restitution * vnBefore;
            float dVn = targetVn - vnCur;
            if (dVn > 0.f) dvTotal += wc.normal * dVn;
        }

        // Dynamic tangential friction proportional to normal force (fn = lambdaN / h^2).
        Vec3 vTang = vCur - wc.normal * vnCur;
        float vtLen2 = lenSq(vTang);
        if (vtLen2 > 1.e-6f) {
            float vtLen = sqrtf(vtLen2);
            Vec3 tDir = vTang * (1.f / vtLen);
            Vec3 rt = cross(r, tDir);
            float wT = b.invMass + dot(rt, worldInvInertiaVec(b.q, b.invILocal, rt));
            if (wT > 1.e-10f) {
                float maxTangDv = (wc.muD * (wc.lambdaN * invH)) * wT;
                float stopDv = fminf(vtLen, maxTangDv);
                dvTotal -= tDir * stopDv;
            }
        }

        if (lenSq(dvTotal) > 1.e-10f) {
            Vec3 n = normalizeSafe(dvTotal, {0.f, 1.f, 0.f});
            float mag = len(dvTotal);
            Vec3 rn = cross(r, n);
            float wEff = b.invMass + dot(rn, worldInvInertiaVec(b.q, b.invILocal, rn));
            if (wEff > 1.e-10f) applyVelocityImpulse(b, r, n * (mag / wEff));
        }
    }

    // 7b. Grounded / stacked rolling resistance so resting capsules stop rolling cleanly
    float rollBase = 5.5f + 6.0f * clampf(cfg.groundFriction * 0.01f, 0.f, 1.f);
    for (int i = 0; i < NUM_BODIES; ++i) {
        RigidBody& b = rig.bodies[i];
        if (!b.grounded && !b.selfTouched) continue;
        float rDamp = b.grounded ? rollBase : (rollBase * 0.45f);
        if (lenSq(b.v) < 0.09f && lenSq(b.omega) < 2.25f) rDamp *= 2.2f;
        b.omega = b.omega * clampf(1.f - rDamp * h, 0.25f, 1.f);
    }

    // 8. Joint biological angular velocity damping (conserves rigid momentum across parent & child)
    for (int j = 0; j < NUM_JOINTS; ++j) {
        const Joint& jnt = rig.joints[j];
        RigidBody& bA = rig.bodies[jnt.parent];
        RigidBody& bB = rig.bodies[jnt.child];
        Vec3 relW = bB.omega - bA.omega;
        float wSq = lenSq(relW);
        if (!(wSq > 1.e-6f)) continue;
        float wMag = sqrtf(wSq);
        Vec3 n = relW * (1.f / wMag);
        float wEff = generalizedInvInertia(bA.q, bA.invILocal, n) +
                     generalizedInvInertia(bB.q, bB.invILocal, n);
        if (!(wEff > 1.e-10f)) continue;
        float frac = clampf(jnt.damping * h * 14.f, 0.f, 0.35f);
        Vec3 angImp = n * ((wMag * frac) / wEff);
        bB.omega = limitVec(bB.omega - worldInvInertiaVec(bB.q, bB.invILocal, angImp), 28.f);
        bA.omega = limitVec(bA.omega + worldInvInertiaVec(bA.q, bA.invILocal, angImp), 28.f);
    }

    // 8b. Post-solve fluid / cloth settling drag (bleeds XPBD position-derived energy after Step 6!)
    float linDrag = rig.inWater ? 3.6f : 0.16f;
    float angDrag = rig.inWater ? 4.6f : 0.45f;
    if (!rig.inWater && rig.age > 1.2f && rig.numContacts >= 2) {
        int grCnt = 0;
        bool quietEnough = true;
        for (int i = 0; i < NUM_BODIES; ++i) {
            if (rig.bodies[i].grounded) ++grCnt;
            if (lenSq(rig.bodies[i].v) > 0.90f * 0.90f) quietEnough = false;
        }
        if (grCnt >= 2 && quietEnough) {
            linDrag += 4.5f;
            angDrag += 6.5f;
        }
    }
    float linKeep = clampf(1.f - linDrag * h, 0.2f, 1.f);
    float angKeep = clampf(1.f - angDrag * h, 0.2f, 1.f);
    for (int i = 0; i < NUM_BODIES; ++i) {
        rig.bodies[i].v = rig.bodies[i].v * linKeep;
        rig.bodies[i].omega = rig.bodies[i].omega * angKeep;
    }

    // 9. Energy-based sleep detector after RestDelayMs
    rig.age += h;
    ++rig.substepCount;
    if (rig.age < 0.45f) {
        static const int helperBones[5] = {9, 12, 7, 14, 15};
        float blend = clampf(6.f * h, 0.f, 0.15f);
        for (int k = 0; k < 5; ++k) {
            int g = helperBones[k];
            if (rig.relaxHelperBind[g]) {
                rig.boneBindOffset[g] = quatSlerp(rig.boneBindOffset[g], quatIdentity(), blend);
            }
        }
    }

    float activeAge = rig.age - rig.lastWakeAge;
    float minDelayS = rig.wokenFromSleep
                    ? clampf(cfg.restDelayMs * 0.0005f, 0.6f, 1.5f)
                    : clampf(cfg.restDelayMs * 0.001f, 0.8f, 6.0f);
    bool reactionEligible = (cfg.reactionMode == 2) ||
                            (cfg.reactionMode == 1 && hp > 0 && hp < maxHp);
    bool motorStillWorking = (!rig.wokenFromSleep && reactionEligible && !rig.stopped &&
                              rig.age < 4.5f && rig.archetype != ARCH_DROP && rig.hitZone != HIT_HEAD);
    if (cfg.reactionMode==3 && cfg.reactionStrength && !rig.stopped && !rig.wokenFromSleep && rig.landed) motorStillWorking=true;
    if (activeAge >= minDelayS && !motorStillWorking && rig.grip.handBody == 0) {
        float maxLinSq = 0.f, maxCoreAngSq = 0.f, maxExtAngSq = 0.f;
        int groundedBodies = 0;
        for (int i = 0; i < NUM_BODIES; ++i) {
            const RigidBody& b = rig.bodies[i];
            float ls = lenSq(b.v);
            float as = lenSq(b.omega);
            if (ls > maxLinSq) maxLinSq = ls;
            if (i < 5) { if (as > maxCoreAngSq) maxCoreAngSq = as; }
            else       { if (as > maxExtAngSq) maxExtAngSq = as; }
            if (b.grounded) ++groundedBodies;
        }
        if (groundedBodies >= 2 && maxLinSq < 0.08f * 0.08f &&
            maxCoreAngSq < 0.24f * 0.24f && maxExtAngSq < 0.40f * 0.40f) {
            rig.sleepAccum += h;
            if (rig.sleepAccum >= 0.35f) putRigToSleep(rig);
        } else {
            rig.sleepAccum = fmaxf(0.f, rig.sleepAccum - 0.5f * h);
        }
    }
    if (activeAge >= 8.5f) {
        putRigToSleep(rig);
    }
}

inline void advanceRigFrame(Rig& rig, const RbConfig& cfg, float dtSec, int hp, int maxHp,
                            WorldSweepFn sweep, void* ctx, int activeCorpses = 1) {
    constexpr float H_SUB = 1.f / 120.f; // 8.333ms fixed internal step (120 Hz!)
    if (rig.asleep) {
        for (int i = 0; i < NUM_BODIES; ++i) {
            rig.bodies[i].renderX = rig.bodies[i].x;
            rig.bodies[i].renderQ = rig.bodies[i].q;
        }
        return;
    }

    float dt = clampf(dtSec, 0.001f, 0.05f);
    rig.accum += dt;
    int steps = 0;
    int colPeriod = (activeCorpses > 4) ? 3 : 2; // 60 Hz collisions normally, 40 Hz in large firefights

    while (rig.accum >= H_SUB && steps < 6 && !rig.asleep) {
        bool doCol = (rig.colCounter == 0) || ((rig.colCounter % unsigned(colPeriod)) == 0);
        if (!animateOpening(rig,cfg,H_SUB,sweep,ctx)) {
            stepRigidBodySubstep(rig, cfg, H_SUB, hp, maxHp, doCol || rig.opening.guided || rig.reacted, sweep, ctx);
            ++rig.colCounter;
        }
        rig.accum -= H_SUB;
        ++steps;
    }
    if (rig.accum > H_SUB) rig.accum = H_SUB;

    float alpha = rig.asleep ? 1.f : clampf(rig.accum / H_SUB, 0.f, 1.f);
    for (int i = 0; i < NUM_BODIES; ++i) {
        RigidBody& b = rig.bodies[i];
        b.renderX = lerpVec(b.prevX, b.x, alpha);
        b.renderQ = quatSlerp(b.prevQ, b.q, alpha);
    }
}

} // namespace rb
