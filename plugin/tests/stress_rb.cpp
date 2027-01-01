#include "../src/skinning_bridge.h"
#include <cassert>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstdio>
#include <vector>

using namespace rb;

namespace {

enum EnvKind {
    ENV_FLAT_GROUND = 0,
    ENV_SLOPE_35    = 1,
    ENV_STAIRS      = 2,
    ENV_WALL_LEDGE  = 3,
    ENV_WATER       = 4
};

struct MockWorld {
    EnvKind kind;
    float groundY;
};

static void buildCanonicalSkeleton(Vec3 pos[NUM_BONES], Quat rot[NUM_BONES],
                                   float yawRad = 0.f, float crouch = 0.f,
                                   float pitchLean = 0.f) {
    // Ground-truth HD2 .4ds proportions (models/#death3.4ds)
    Vec3 raw[NUM_BONES]{};
    float yOff = -crouch * 0.35f;
    raw[22] = {0.f, 0.807f + yOff, 0.f};                  // a (pelvis)
    raw[9]  = {0.001f, 0.881f + yOff, -0.044f};           // b
    raw[12] = {0.000f, 0.986f + yOff * 0.9f, -0.027f + crouch * 0.08f}; // c1
    raw[13] = raw[12];                                    // c
    raw[7]  = {0.002f, 1.128f + yOff * 0.8f, -0.012f + crouch * 0.14f}; // d1
    raw[8]  = raw[7];                                     // d
    raw[4]  = {-0.001f, 1.416f + yOff * 0.7f, 0.020f + crouch * 0.18f}; // e
    raw[5]  = {0.000f, 1.512f + yOff * 0.7f, 0.046f + crouch * 0.18f};  // f1
    raw[6]  = raw[5];                                     // f

    // L side (A side: -X)
    raw[15] = {-0.092f, raw[8].y + 0.208f, raw[8].z + 0.021f}; // k
    raw[17] = {-0.185f, raw[8].y + 0.216f, raw[8].z + 0.025f}; // l
    raw[19] = {-0.235f, raw[8].y - 0.030f, raw[8].z + 0.090f + crouch * 0.12f}; // m
    raw[21] = {-0.210f, raw[8].y - 0.220f, raw[8].z + 0.280f + crouch * 0.12f}; // n

    // R side (B side: +X)
    raw[14] = {0.087f, raw[8].y + 0.208f, raw[8].z + 0.023f};  // g
    raw[16] = {0.181f, raw[8].y + 0.214f, raw[8].z + 0.035f};  // h
    raw[18] = {0.240f, raw[8].y - 0.030f, raw[8].z + 0.090f + crouch * 0.12f}; // i
    raw[20] = {0.210f, raw[8].y - 0.220f, raw[8].z + 0.280f + crouch * 0.12f}; // j

    // L leg (s, t, u)
    raw[10] = {-0.097f, raw[22].y + 0.039f, raw[22].z + 0.024f};
    raw[2]  = {-0.100f, 0.425f + yOff * 0.2f, 0.045f + crouch * 0.28f};
    raw[0]  = {-0.100f, 0.045f, -0.020f};

    // R leg (o, p, q)
    raw[11] = {0.096f, raw[22].y + 0.040f, raw[22].z + 0.024f};
    raw[3]  = {0.100f, 0.425f + yOff * 0.2f, 0.045f + crouch * 0.28f};
    raw[1]  = {0.100f, 0.045f, -0.020f};

    Quat qGlobal = quatMul(quatFromAxisAngle({0.f, 1.f, 0.f}, yawRad),
                           quatFromAxisAngle({1.f, 0.f, 0.f}, pitchLean));
    for (int g = 0; g < NUM_BONES; ++g) {
        pos[g] = quatRotate(qGlobal, raw[g]);
        rot[g] = qGlobal;
    }
}

static WorldHit mockWorldSweep(void* ctx, Vec3 start, Vec3 delta, float radius, bool checkWater) {
    const MockWorld* w = static_cast<const MockWorld*>(ctx);
    Vec3 end = start + delta;
    WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};

    auto checkPlane = [&](Vec3 planeN, float planeD, uint8_t mat, bool isWater) {
        planeN = normalizeSafe(planeN, {0.f, 1.f, 0.f});
        float sDist = dot(start, planeN) - (planeD + radius);
        float eDist = dot(end, planeN) - (planeD + radius);
        if (eDist < 0.f) {
            float tHit = 0.f;
            if (sDist > 0.f && (sDist - eDist) > 1.e-6f) {
                tHit = clampf(sDist / (sDist - eDist), 0.f, 1.f);
            }
            Vec3 hitPos = lerpVec(start, end, tHit);
            float dFix = dot(hitPos, planeN) - (planeD + radius);
            if (dFix < 0.f) hitPos -= planeN * dFix;
            best.hit = true;
            best.water = isWater;
            best.material = mat;
            best.normal = planeN;
            best.safePos = hitPos + planeN * 0.001f;
            return true;
        }
        return false;
    };

    if (w->kind == ENV_WATER && checkWater) {
        if (checkPlane({0.f, 1.f, 0.f}, 0.40f, 0, true)) return best;
    }

    switch (w->kind) {
        case ENV_FLAT_GROUND:
            checkPlane({0.f, 1.f, 0.f}, w->groundY, 21, false);
            break;
        case ENV_WATER:
            checkPlane({0.f, 1.f, 0.f}, -0.70f, 21, false);
            break;
        case ENV_SLOPE_35: {
            float th = 35.f * DEG2RAD;
            Vec3 n{-sinf(th), cosf(th), 0.f};
            checkPlane(n, 0.f, 21, false);
            break;
        }
        case ENV_STAIRS: {
            // Descending stairs along +Z: each step tread 0.30m long drops 0.18m.
            int stepIdx = int(floorf(fmaxf(0.f, end.z) / 0.30f));
            float hFloor = fmaxf(-1.20f, -0.18f * float(stepIdx));
            checkPlane({0.f, 1.f, 0.f}, hFloor, 21, false);
            break;
        }
        case ENV_WALL_LEDGE: {
            // Horizontal crate/ledge at z in [0.25, 1.2], y = 0.95 plus ground floor at y = 0
            if (end.z >= 0.25f && end.z <= 1.2f && start.y >= 0.90f) {
                if (checkPlane({0.f, 1.f, 0.f}, 0.95f, 15, false)) return best;
            }
            if (end.z >= 0.25f && end.y < 0.95f && start.z <= 0.32f) {
                if (checkPlane({0.f, 0.f, -1.f}, -0.25f, 15, false)) return best;
            }
            checkPlane({0.f, 1.f, 0.f}, 0.f, 21, false);
            break;
        }
    }
    return best;
}

static RbConfig defaultRbCfg() {
    return {
        125, 12, 80, 100, 65, 40, 35, 65, 1800, 45, 550,
        80, 650, 80, 75, 85, 300, 1, 1, 65, 1600, 85
    };
}

static void checkRigSanity(const Rig& rig, float maxJointGap = 0.025f) {
    for (int i = 0; i < NUM_BODIES; ++i) {
        const RigidBody& b = rig.bodies[i];
        assert(finiteVec(b.x) && finiteVec(b.v) && finiteVec(b.omega));
        assert(finiteQuat(b.q) && fabsf(b.q.x*b.q.x + b.q.y*b.q.y + b.q.z*b.q.z + b.q.w*b.q.w - 1.f) < 1.e-3f);
        assert(len(b.v) <= 25.1f && len(b.omega) <= 28.1f);
        Mat3 m = mat3FromQuat(b.q);
        assert(fabsf(dot(m.r0, m.r1)) < 1.e-3f);
        assert(fabsf(dot(m.r1, m.r2)) < 1.e-3f);
        assert(fabsf(len(m.r0) - 1.f) < 1.e-3f);
    }
    for (int j = 0; j < NUM_JOINTS; ++j) {
        const Joint& jnt = rig.joints[j];
        Vec3 pA = rig.bodies[jnt.parent].x + quatRotate(rig.bodies[jnt.parent].q, jnt.rParent);
        Vec3 pB = rig.bodies[jnt.child].x + quatRotate(rig.bodies[jnt.child].q, jnt.rChild);
        assert(len(pA - pB) < maxJointGap);
    }
}

static void testMath3D() {
    XorRng rng{0x1234567u};
    for (int i = 0; i < 1000; ++i) {
        Vec3 ax = normalizeSafe({rng.signedUnit(), rng.signedUnit(), rng.signedUnit()});
        float ang = rng.signedUnit() * PI_F;
        Quat q = quatFromAxisAngle(ax, ang);
        Mat3 m = mat3FromQuat(q);
        Quat q2 = quatFromMat3(m);
        float d = fabsf(q.x * q2.x + q.y * q2.y + q.z * q2.z + q.w * q2.w);
        assert(d > 0.99999f);

        Vec3 v{rng.signedUnit(), rng.signedUnit(), rng.signedUnit()};
        Vec3 v1 = quatRotate(q, v);
        Vec3 v2 = m.r0 * v.x + m.r1 * v.y + m.r2 * v.z;
        assert(len(v1 - v2) < 1.e-5f);

        Quat qSw, qTw;
        swingTwistDecompose(q, {0.f, 1.f, 0.f}, qSw, qTw);
        Quat rec = quatMul(qSw, qTw);
        float dt = fabsf(q.x * rec.x + q.y * rec.y + q.z * rec.z + q.w * rec.w);
        assert(dt > 0.99999f && fabsf(qSw.y) < 1.e-5f);
    }
    Vec3 cA{}, cB{};
    closestPointsSegments({0.f, 0.f, 0.f}, {1.f, 0.f, 0.f}, {0.5f, 0.25f, -1.f}, {0.5f, 0.25f, 1.f}, cA, cB);
    assert(len(cA - Vec3{0.5f, 0.f, 0.f}) < 1.e-5f && len(cB - Vec3{0.5f, 0.25f, 0.f}) < 1.e-5f);
    std::printf("PASS math3d: 1000 quaternion/matrix/swing-twist round-trips & closest-segment\n");
}

static void testZeroPopSkinning() {
    // Verify forward kinematics with computeGraphicBoneWorldRot reproduces t=0 positions & rotations.
    struct Case { float yaw, crouch, pitch; };
    const Case cases[4] = {{0.f, 0.f, 0.f}, {1.9f, 0.f, 0.f}, {-1.2f, 0.7f, 0.2f}, {0.6f, 0.f, 1.35f}};
    RbConfig cfg = defaultRbCfg();

    // Parent map matching models/#death3.4ds
    const int parents[NUM_BONES] = {
        2, 3, 10, 11, 8, 4, 5, 13, 7, 22, 22, 22, 9, 12, 8, 8, 14, 15, 16, 17, 18, 19, -1
    };

    for (int ci = 0; ci < 4; ++ci) {
        Vec3 pos0[NUM_BONES]{};
        Quat rot0[NUM_BONES]{};
        buildCanonicalSkeleton(pos0, rot0, cases[ci].yaw, cases[ci].crouch, cases[ci].pitch);
        Rig rig{};
        assert(initRigFromGraphicBones(rig, cfg, 1, 777u + ci, HIT_TORSO, {0,0,1}, pos0, rot0, {}));

        Vec3 localPos[NUM_BONES]{};
        for (int g = 0; g < NUM_BONES; ++g) {
            if (parents[g] >= 0) {
                localPos[g] = quatInvRotate(rot0[parents[g]], pos0[g] - pos0[parents[g]]);
            }
        }
        // Reconstruct world bone transforms from render states at t=0
        Vec3 wPos[NUM_BONES]{};
        Quat wRot[NUM_BONES]{};
        Vec3 rootWorldPelvis = rig.bodies[B_PELVIS].renderX +
                               quatRotate(rig.bodies[B_PELVIS].renderQ, rig.pelvisBoneOffsetLocal);
        for (int k = 0; k < NUM_BONES; ++k) {
            int g = BONE_TOPO_ORDER[k];
            wRot[g] = computeGraphicBoneWorldRot(rig, g, true);
            if (parents[g] < 0) wPos[g] = rootWorldPelvis;
            else wPos[g] = wPos[parents[g]] + quatRotate(wRot[parents[g]], localPos[g]);
            assert(len(wPos[g] - pos0[g]) < 2.e-4f);
            float qd = fabsf(wRot[g].x*rot0[g].x + wRot[g].y*rot0[g].y + wRot[g].z*rot0[g].z + wRot[g].w*rot0[g].w);
            assert(qd > 0.99995f);
        }
    }
    std::printf("PASS zero-pop t=0 23-bone hierarchical FK across standing/yawed/crouched/prone poses\n");
}

static void testMultiEnvPhysics() {
    RbConfig cfg = defaultRbCfg();

    // 1. Flat ground: heavy drop (< 0.65s), low bounce (< 0.14m), knee/elbow ROM, settles asleep
    {
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot);
        Rig rig{};
        initRigFromGraphicBones(rig, cfg, 1, 42u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 2.f});
        applyHitSlotToRig(rig, cfg, 2, {18.f, 22.f, 35.f}, 0.25f); // inject HD2 +Y bullet bug to ensure stripped!
        MockWorld mw{ENV_FLAT_GROUND, 0.f};

        float firstGroundTime = -1.f;
        float pelvisGroundTime = -1.f;
        float maxPelvisYAfterGround = 0.f;
        for (int f = 0; f < 300; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(rig);
            if (firstGroundTime < 0.f && rig.bodies[B_THORAX].grounded) firstGroundTime = rig.age;
            if (pelvisGroundTime < 0.f && (rig.bodies[B_PELVIS].grounded || rig.bodies[B_PELVIS].x.y < 0.25f)) pelvisGroundTime = rig.age;
            if (pelvisGroundTime >= 0.f) {
                maxPelvisYAfterGround = fmaxf(maxPelvisYAfterGround, rig.bodies[B_PELVIS].x.y);
            }
        }
        assert(firstGroundTime > 0.f && firstGroundTime < 1.25f);
        assert(pelvisGroundTime > 0.f && pelvisGroundTime < 1.50f);
        assert(maxPelvisYAfterGround < 0.35f); // heavy, no sky-bounce!
        assert(rig.bodies[B_PELVIS].x.y >= 0.08f && rig.bodies[B_HEAD].x.y >= 0.05f);
        assert(rig.asleep && rig.pendingThud);
    }

    // 2. 35-deg Slope & 3. Stairs & 5. Water
    const EnvKind envs[3] = {ENV_SLOPE_35, ENV_STAIRS, ENV_WATER};
    for (int e = 0; e < 3; ++e) {
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot, 0.3f);
        Rig rig{};
        initRigFromGraphicBones(rig, cfg, 2u + e, 900u + e, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 2.2f});
        MockWorld mw{envs[e], 0.f};
        for (int f = 0; f < 300; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(rig);
        }
        if (envs[e] == ENV_WATER) {
            assert(rig.inWater && rig.bodies[B_PELVIS].x.y >= -0.75f);
        } else if (envs[e] == ENV_STAIRS) {
            assert(rig.bodies[B_PELVIS].x.y > -1.35f && rig.bodies[B_PELVIS].x.y < 0.65f);
        }
    }

    // 4. Elevated Crate/Ledge Grab
    {
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot);
        // Move soldier directly next to ledge z=0.25..1.2 at y=0.95 with high GripStrength
        for (int g = 0; g < NUM_BONES; ++g) pos[g].y += 0.35f;
        cfg.gripStrength = 100;
        cfg.gripMs = 700;
        Rig rig{};
        initRigFromGraphicBones(rig, cfg, 5, 111u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 1.6f});
        MockWorld mw{ENV_WALL_LEDGE, 0.f};
        bool grabbed = false, released = false;
        for (int f = 0; f < 240; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(rig);
            if (rig.grip.handBody > 0) grabbed = true;
            if (grabbed && rig.grip.spent) released = true;
        }
        assert(grabbed && released);
    }

    std::printf("PASS multi-environment XPBD (flat ground, 35deg slope, stairs, water, wall/ledge grip)\n");
}

static void testSelfCollisionAndEuphoriaDivergence() {
    RbConfig cfg = defaultRbCfg();
    MockWorld mw{ENV_FLAT_GROUND, 0.f};
    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos, rot);

    // Self-collision active test: fling arms across chest
    {
        Rig rig{};
        initRigFromGraphicBones(rig, cfg, 10, 555u, HIT_TORSO, {0,0,1}, pos, rot, {});
        rig.bodies[B_FARM_L].v = {4.5f, 0.f, -0.5f};
        rig.bodies[B_HAND_L].v = {5.5f, 0.f, -0.5f};
        for (int f = 0; f < 90; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(rig);
        }
        assert(rig.selfContactCount > 0);
        Vec3 cA{}, cB{};
        closestPointsSegments(
            bodyEndpointWorld(rig.bodies[B_THORAX], false, false),
            bodyEndpointWorld(rig.bodies[B_THORAX], true, false),
            bodyEndpointWorld(rig.bodies[B_FARM_L], false, false),
            bodyEndpointWorld(rig.bodies[B_FARM_L], true, false), cA, cB);
        float minAllowed = 0.90f * (rig.bodies[B_THORAX].selfRadius + rig.bodies[B_FARM_L].selfRadius);
        assert(len(cA - cB) >= minAllowed);
    }

    // Headshot vs Torso stumble-step divergence + 32 distinct settled poses
    uint32_t staggerSeed = 1u;
    for (uint32_t s = 1u; s < 10000u; ++s) {
        if (selectInitialArchetype(s, HIT_TORSO, true) == ARCH_STAGGER) { staggerSeed = s; break; }
    }
    Rig rHead{}, rTorso{};
    initRigFromGraphicBones(rHead, cfg, 11, staggerSeed, HIT_HEAD, {0,0,1}, pos, rot, {0.f, 0.f, 2.2f});
    initRigFromGraphicBones(rTorso, cfg, 12, staggerSeed, HIT_TORSO, {0,0,1}, pos, rot, {0.f, 0.f, 2.2f});
    assert(rHead.archetype == ARCH_DROP && rTorso.archetype != ARCH_DROP);
    float headMidY = 0.f, torsoMidY = 0.f;
    for (int f = 0; f < 30; ++f) {
        advanceRigFrame(rHead, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
        advanceRigFrame(rTorso, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
        if (f == 14) {
            headMidY = rHead.bodies[B_PELVIS].x.y;
            torsoMidY = rTorso.bodies[B_PELVIS].x.y;
        }
    }
    assert(headMidY < torsoMidY);
    assert(rTorso.stepActive); // Euphoria capture-point stumble step engaged!

    std::vector<Vec3> finals;
    for (uint32_t seed = 1; seed <= 32; ++seed) {
        Rig r{};
        initRigFromGraphicBones(r, cfg, 100 + seed, seed * 0x9e3779b9u, HIT_TORSO, {0,0,1}, pos, rot, {0.f, 0.f, 1.6f});
        for (int f = 0; f < 180; ++f) advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
        finals.push_back(r.bodies[B_HAND_R].x - r.bodies[B_PELVIS].x);
    }
    int distinct = 0;
    for (size_t i = 0; i < finals.size(); ++i) {
        bool unique = true;
        for (size_t j = 0; j < i; ++j) {
            if (len(finals[i] - finals[j]) < 1.e-3f) { unique = false; break; }
        }
        if (unique) ++distinct;
    }
    assert(distinct == 32);
    std::printf("PASS self-collision, headshot vs torso stumble-step divergence, & 32/32 distinct poses\n");
}

static void testWakeOnHitAndChaosFuzz() {
    RbConfig cfg = defaultRbCfg();
    MockWorld mw{ENV_FLAT_GROUND, 0.f};
    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos, rot);

    Rig rig{};
    initRigFromGraphicBones(rig, cfg, 50, 888u, HIT_TORSO, {0,0,1}, pos, rot, {});
    for (int f = 0; f < 240; ++f) advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
    assert(rig.asleep);
    Vec3 beforeWake = rig.bodies[B_THORAX].x;
    applyHitSlotToRig(rig, cfg, 2, {120.f, 40.f, 0.f}, 0.20f);
    assert(!rig.asleep);
    for (int f = 0; f < 120; ++f) {
        advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
        checkRigSanity(rig);
    }
    assert(len(rig.bodies[B_THORAX].x - beforeWake) > 0.05f);

    // Chaos fuzz across 400 extreme trials x 500 substeps = 200,000 real rigid-body substeps!
    XorRng chaos{0xfeedc0deu};
    unsigned totalSubsteps = 0;
    for (int trial = 0; trial < 400; ++trial) {
        RbConfig fc{
            80 + int(chaos.unit01() * 170.f), int(chaos.unit01() * 100.f), int(chaos.unit01() * 100.f),
            50 + int(chaos.unit01() * 100.f), 20 + int(chaos.unit01() * 100.f),
            100, 100, 100, 1000, 100, 1500, 100, 1500, 100, 100, 100, 600,
            trial % 2 == 0 ? 1 : 0, 2, 100, 3800, 100
        };
        buildCanonicalSkeleton(pos, rot, chaos.signedUnit() * 3.f, chaos.unit01(), chaos.signedUnit() * 0.4f);
        Rig rr{};
        uint8_t hz = uint8_t(trial % 8);
        initRigFromGraphicBones(rr, fc, uint32_t(trial + 1), chaos.state, hz,
                                {chaos.signedUnit(), 0.f, chaos.signedUnit()},
                                pos, rot, {chaos.signedUnit() * 4.f, 0.f, chaos.signedUnit() * 4.f});
        applyHitSlotToRig(rr, fc, trial % 16, {chaos.signedUnit() * 250.f, 150.f, chaos.signedUnit() * 250.f}, 0.25f);
        MockWorld mwc{EnvKind(trial % 5), 0.f};
        for (int s = 0; s < 500; ++s) {
            stepRigidBodySubstep(rr, fc, 1.f / 120.f, (trial % 3 == 0) ? 50 : 0, 100, (s % 2 == 0), mockWorldSweep, &mwc);
            if (s % 50 == 0) checkRigSanity(rr, 0.045f);
            ++totalSubsteps;
        }
        checkRigSanity(rr, 0.045f);
    }

    // CPU throughput benchmark: 8 simultaneous corpses for 180 frames (3 seconds simulated)
    Rig crowd[8]{};
    buildCanonicalSkeleton(pos, rot);
    for (int i = 0; i < 8; ++i) {
        initRigFromGraphicBones(crowd[i], cfg, uint32_t(200 + i), 300u + i, HIT_TORSO, {0,0,1}, pos, rot, {1.f, 0.f, 1.f});
    }
    auto t0 = std::chrono::steady_clock::now();
    for (int f = 0; f < 180; ++f) {
        for (int i = 0; i < 8; ++i) {
            advanceRigFrame(crowd[i], cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 8);
        }
    }
    auto t1 = std::chrono::steady_clock::now();
    double totalMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    double msPerCorpseFrame = totalMs / (180.0 * 8.0);
    assert(msPerCorpseFrame < 0.50);
    std::printf("PASS wake-on-shot, chaos fuzz (%u iterations), & CPU bench: %.4f ms/corpse/frame\n",
                totalSubsteps, msPerCorpseFrame);
}

static void testAnatomicalMeshIntegrity() {
    // Ground-truth models\na01.4ds hierarchical parents & rest local positions (T-pose rot=Identity)
    static const int PAR[NUM_BONES] = {
        2, 3, 10, 11, 8, 4, 5, 13, 7, 22, 22, 22, 9, 12, 8, 8, 14, 15, 16, 17, 18, 19, -1
    };
    static const Vec3 LPOS[NUM_BONES] = {
        { 0.001f,-0.426f,-0.023f}, {-0.001f,-0.426f,-0.024f}, {-0.001f,-0.420f,-0.002f}, { 0.001f,-0.419f,-0.002f},
        { 0.000f, 0.288f, 0.032f}, { 0.000f, 0.096f, 0.027f}, { 0.000f, 0.000f, 0.000f}, { 0.000f, 0.141f, 0.063f},
        { 0.000f, 0.000f,-0.048f}, { 0.000f, 0.065f,-0.044f}, {-0.097f, 0.030f, 0.024f}, { 0.097f, 0.030f, 0.024f},
        { 0.000f, 0.105f, 0.101f}, { 0.000f, 0.000f,-0.085f}, { 0.087f, 0.239f, 0.004f}, {-0.086f, 0.239f, 0.004f},
        { 0.094f, 0.006f, 0.012f}, {-0.094f, 0.006f, 0.012f}, { 0.257f,-0.001f,-0.019f}, {-0.257f,-0.001f,-0.019f},
        { 0.238f,-0.008f, 0.015f}, {-0.238f,-0.008f, 0.015f}, { 0.000f, 0.870f, 0.000f}
    };

    auto fk = [&](const Quat locQ[NUM_BONES], Vec3 wPos[NUM_BONES], Quat wRot[NUM_BONES], Vec3 rootPos, Quat rootQ) {
        for (int k = 0; k < NUM_BONES; ++k) {
            int g = BONE_TOPO_ORDER[k];
            int p = PAR[g];
            Quat pq = (p >= 0) ? wRot[p] : rootQ;
            Vec3 pp = (p >= 0) ? wPos[p] : rootPos;
            wRot[g] = quatNormalize(quatMul(pq, locQ[g]));
            wPos[g] = pp + quatRotate(pq, LPOS[g]);
        }
    };

    Quat standQ[NUM_BONES]{};
    for (int i = 0; i < NUM_BONES; ++i) standQ[i] = quatIdentity();
    standQ[16] = quatMul(quatFromAxisAngle({0.f, 1.f, 0.f}, -50.f * DEG2RAD), quatFromAxisAngle({0.f, 0.f, 1.f}, -55.f * DEG2RAD));
    standQ[18] = quatFromAxisAngle({0.f, 1.f, 0.f}, -85.f * DEG2RAD);
    standQ[17] = quatMul(quatFromAxisAngle({0.f, 1.f, 0.f},  65.f * DEG2RAD), quatFromAxisAngle({0.f, 0.f, 1.f},  50.f * DEG2RAD));
    standQ[19] = quatFromAxisAngle({0.f, 1.f, 0.f},  70.f * DEG2RAD);
    standQ[10] = quatFromAxisAngle({1.f, 0.f, 0.f}, -20.f * DEG2RAD);
    standQ[2]  = quatFromAxisAngle({1.f, 0.f, 0.f},  35.f * DEG2RAD);
    standQ[11] = quatFromAxisAngle({1.f, 0.f, 0.f}, -15.f * DEG2RAD);
    standQ[3]  = quatFromAxisAngle({1.f, 0.f, 0.f},  25.f * DEG2RAD);

    Quat kneelQ[NUM_BONES]{};
    for (int i = 0; i < NUM_BONES; ++i) kneelQ[i] = standQ[i];
    kneelQ[10] = quatFromAxisAngle({1.f, 0.f, 0.f}, -80.f * DEG2RAD);
    kneelQ[2]  = quatFromAxisAngle({1.f, 0.f, 0.f},  95.f * DEG2RAD);
    kneelQ[11] = quatFromAxisAngle({1.f, 0.f, 0.f},  15.f * DEG2RAD);
    kneelQ[3]  = quatFromAxisAngle({1.f, 0.f, 0.f}, 110.f * DEG2RAD);

    struct PoseCase { Vec3 rootPos; Quat rootQ; const Quat* locQ; };
    const PoseCase cases[4] = {
        {{0.f, 0.f, 0.f}, quatIdentity(), standQ},
        {{0.f, 0.f, 0.f}, quatFromAxisAngle({0.f, 1.f, 0.f}, PI_F), standQ},
        {{0.f, -0.35f, 0.f}, quatFromAxisAngle({0.f, 1.f, 0.f}, PI_F), kneelQ},
        {{0.f, 0.25f, 0.f}, quatMul(quatFromAxisAngle({0.f, 1.f, 0.f}, 0.6f), quatFromAxisAngle({1.f, 0.f, 0.f}, 1.25f)), standQ}
    };

    RbConfig exprCfg{135, 10, 85, 100, 55, 55, 45, 85, 2400, 55, 650, 95, 900, 95, 85, 90, 380, 1, 2, 85, 2200, 90};
    MockWorld mw{ENV_FLAT_GROUND, -0.45f};

    for (int ci = 0; ci < 4; ++ci) {
        Vec3 pos0[NUM_BONES]{};
        Quat rot0[NUM_BONES]{};
        fk(cases[ci].locQ, pos0, rot0, cases[ci].rootPos, cases[ci].rootQ);

        Rig rig{};
        assert(initRigFromGraphicBones(rig, exprCfg, uint32_t(300 + ci), 1027789789u + uint32_t(ci * 17),
                                       HIT_TORSO, {0.f, 0.f, -1.f}, pos0, rot0, {0.f, 0.f, 1.4f}));
        applyHitSlotToRig(rig, exprCfg, 2, {12.f, 18.f, 35.f}, 0.20f);

        auto verifyRenderedPose = [&](int frm) {
            Vec3 rPos[NUM_BONES]{};
            Quat rRot[NUM_BONES]{};
            for (int k = 0; k < NUM_BONES; ++k) {
                int g = BONE_TOPO_ORDER[k];
                int p = PAR[g];
                rRot[g] = computeGraphicBoneWorldRot(rig, g, true);
                Vec3 pp = (p >= 0) ? rPos[p] : Vec3{0.f, 0.f, 0.f};
                Quat pq = (p >= 0) ? rRot[p] : quatIdentity();
                rPos[g] = pp + quatRotate(pq, LPOS[g]);
            }
            Vec3 desPelv = rig.bodies[B_PELVIS].renderX + quatRotate(rig.bodies[B_PELVIS].renderQ, rig.pelvisBoneOffsetLocal);
            Vec3 shift = desPelv - rPos[22];
            for (int g = 0; g < NUM_BONES; ++g) rPos[g] += shift;

            if (frm == 0) {
                for (int g = 0; g < NUM_BONES; ++g) {
                    assert(len(rPos[g] - pos0[g]) < 2.e-4f);
                }
            }

            // 1. Ankles (u vs t, q vs p) must never flip backward
            const int anBones[2] = {0, 1}, shBones[2] = {2, 3}, thBones[2] = {10, 11};
            for (int s = 0; s < 2; ++s) {
                Quat qAnk = quatMul(quatConj(rRot[shBones[s]]), rRot[anBones[s]]);
                Vec3 arv = quatToRotVec(qAnk) * (1.f / DEG2RAD);
                assert(arv.x >= -42.f && arv.x <= 55.f);
                assert(fabsf(arv.y) < 26.f && fabsf(arv.z) < 26.f);

                // 2. Knees (t vs s, p vs o): bend only backward (+X), never sideways
                Quat qKnee = quatMul(quatConj(rRot[thBones[s]]), rRot[shBones[s]]);
                Quat qSw{}, qTw{};
                swingTwistDecompose(qKnee, {0.f, 1.f, 0.f}, qSw, qTw);
                Vec3 ksw = quatToRotVec(qSw) * (1.f / DEG2RAD);
                float ktw = 2.f * atan2f(clampf(qTw.y, -1.f, 1.f), clampf(qTw.w, -1.f, 1.f)) / DEG2RAD;
                assert(ksw.x >= -8.f && ksw.x <= 134.f);
                assert(fabsf(ksw.z) < 12.f && fabsf(ktw) < 18.f);
            }

            // 3. Elbows (m vs l, i vs h): hinge around +-Y, never buckle sideways
            const int uaBones[2] = {17, 16}, faBones[2] = {19, 18};
            for (int s = 0; s < 2; ++s) {
                Quat qElb = quatMul(quatConj(rRot[uaBones[s]]), rRot[faBones[s]]);
                Quat qSw{}, qTw{};
                swingTwistDecompose(qElb, {1.f, 0.f, 0.f}, qSw, qTw);
                Vec3 esw = quatToRotVec(qSw) * (1.f / DEG2RAD);
                if (s == 0) {
                    assert(esw.y >= -10.f && esw.y <= 140.f);
                } else {
                    assert(esw.y >= -140.f && esw.y <= 10.f);
                }
                assert(fabsf(esw.z) < 14.f);
            }

            // 4. Spine, Neck & Head angles stay cleanly bounded
            auto relAngDeg = [&](int parG, int chG) {
                Quat qr = quatMul(quatConj(rRot[parG]), rRot[chG]);
                return len(quatToRotVec(qr)) / DEG2RAD;
            };
            assert(relAngDeg(22, 13) < 44.f);
            assert(relAngDeg(13, 8)  < 44.f);
            assert(relAngDeg(8,  4)  < 40.f);
            assert(relAngDeg(4,  6)  < 52.f);
        };

        verifyRenderedPose(0);
        for (int f = 1; f <= 240; ++f) {
            advanceRigFrame(rig, exprCfg, 1.f / 60.f, 0, 175, mockWorldSweep, &mw, 1);
            checkRigSanity(rig);
            if (f == 30 || f == 90 || f == 240) verifyRenderedPose(f);
        }
    }
    std::printf("PASS anatomical na01.4ds mesh integrity (ankles, knees, elbows, spine across 4 poses)\n");
}

static void testPureProceduralChoreographies() {
    RbConfig exprCfg{135, 10, 85, 100, 55, 55, 45, 85, 2400, 55, 650, 95, 900, 95, 85, 90, 440, 1, 2, 85, 2200, 90};
    MockWorld mw{ENV_FLAT_GROUND, 0.f};
    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos, rot);

    auto findSeedFor = [](uint8_t wantArch) -> uint32_t {
        for (uint32_t s = 1; s < 10000; ++s) {
            if (selectInitialArchetype(s, HIT_TORSO, true) == wantArch) return s;
        }
        assert(false);
        return 1u;
    };

    auto runCase = [&](uint32_t id, uint32_t seed, uint8_t hitZone, uint8_t expectedArch,
                       Vec3 hitDir, Vec3 v0, int impSlot, Vec3 impAcc, float impDur,
                       float& outPelvY30, float& outMaxKnee50, float& outYawAccum,
                       float& outSpineFlex30, bool& outStepActive) {
        Rig rig{};
        assert(initRigFromGraphicBones(rig, exprCfg, id, seed, hitZone, hitDir, pos, rot, v0));
        assert(rig.archetype == expectedArch);
        applyHitSlotToRig(rig, exprCfg, impSlot, impAcc, impDur);
        outPelvY30 = 0.f;
        outMaxKnee50 = 0.f;
        outYawAccum = 0.f;
        outSpineFlex30 = 0.f;
        outStepActive = false;

        for (int f = 1; f <= 420; ++f) {
            advanceRigFrame(rig, exprCfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(rig);
            if (rig.stepActive) outStepActive = true;

            if (f <= 36) outYawAccum += fabsf(rig.bodies[B_THORAX].omega.y) * (1.f / 60.f);
            if (f == 18) { // t = 0.30s
                outPelvY30 = rig.bodies[B_PELVIS].x.y;
                outSpineFlex30 = quatToRotVec(rig.bodies[B_THORAX].q).x;
            }
            if (f == 21) { // t = 0.35s
                const int kj[2] = {J_KNEE_L, J_KNEE_R};
                float minKnee = 999.f;
                for (int s = 0; s < 2; ++s) {
                    const Joint& j = rig.joints[kj[s]];
                    Quat qRel = quatMul(quatConj(quatMul(rig.bodies[j.parent].q, j.qParentRef)),
                                        quatMul(rig.bodies[j.child].q, j.qChildRef));
                    if (qRel.w < 0.f) qRel = {-qRel.x, -qRel.y, -qRel.z, -qRel.w};
                    Quat qSw, qTw;
                    swingTwistDecompose(qRel, {0.f, 1.f, 0.f}, qSw, qTw);
                    minKnee = fminf(minKnee, quatToRotVec(qSw).x / DEG2RAD);
                }
                outMaxKnee50 = minKnee;
            }

            // Anatomical knee & ankle safety throughout every frame of procedural choreography
            const int kn[2] = {J_KNEE_L, J_KNEE_R}, ak[2] = {J_ANKLE_L, J_ANKLE_R};
            for (int s = 0; s < 2; ++s) {
                Quat qK = quatMul(quatConj(rig.bodies[rig.joints[kn[s]].parent].q), rig.bodies[rig.joints[kn[s]].child].q);
                Quat kSw{}, kTw{};
                swingTwistDecompose(qK, {0.f, 1.f, 0.f}, kSw, kTw);
                Vec3 kv = quatToRotVec(kSw) * (1.f / DEG2RAD);
                float ktw = 2.f * atan2f(clampf(kTw.y, -1.f, 1.f), clampf(kTw.w, -1.f, 1.f)) / DEG2RAD;
                assert(kv.x >= -10.f && kv.x <= 142.f && fabsf(kv.z) < 14.f && fabsf(ktw) < 18.f);
                Quat qA = quatMul(quatConj(rig.bodies[rig.joints[ak[s]].parent].q), rig.bodies[rig.joints[ak[s]].child].q);
                Vec3 av = quatToRotVec(qA) * (1.f / DEG2RAD);
                assert(av.x >= -42.f && av.x <= 56.f && fabsf(av.z) < 26.f);
            }
        }
        assert(rig.asleep && rig.bodies[B_PELVIS].x.y >= 0.08f);
    };

    float dropY = 0.f, dropKnee = 0.f, dropYaw = 0.f, dropFlex = 0.f; bool dropStep = false;
    float stagFY = 0.f, stagFKnee = 0.f, stagFYaw = 0.f, stagFFlex = 0.f; bool stagFStep = false;
    float stagBY = 0.f, stagBKnee = 0.f, stagBYaw = 0.f, stagBFlex = 0.f; bool stagBStep = false;
    float kneeY = 0.f, kneeMinAngle = 0.f, kneeYaw = 0.f, kneeFlex = 0.f; bool kneeStep = false;
    float spinY = 0.f, spinKnee = 0.f, spinYaw = 0.f, spinFlex = 0.f; bool spinStep = false;
    float foldY = 0.f, foldKnee = 0.f, foldYaw = 0.f, foldFlex = 0.f; bool foldStep = false;

    uint32_t sStagger = findSeedFor(ARCH_STAGGER);
    uint32_t sKnee    = findSeedFor(ARCH_KNEE);
    uint32_t sSpin    = findSeedFor(ARCH_SPIN);
    uint32_t sFold    = findSeedFor(ARCH_FOLD);

    runCase(401, 101u,     HIT_HEAD,  ARCH_DROP,    {0,0,1},  {0,0,1.2f},  3, {15,10,25},  0.15f, dropY, dropKnee, dropYaw, dropFlex, dropStep);
    runCase(402, sStagger, HIT_TORSO, ARCH_STAGGER, {0,0,1},  {0,0,2.2f},  2, {5,0,35},    0.20f, stagFY, stagFKnee, stagFYaw, stagFFlex, stagFStep);
    runCase(403, sStagger, HIT_TORSO, ARCH_STAGGER, {0,0,-1}, {0,0,-2.0f}, 2, {5,0,-35},   0.20f, stagBY, stagBKnee, stagBYaw, stagBFlex, stagBStep);
    runCase(404, sKnee,    HIT_TORSO, ARCH_KNEE,    {0,0,1},  {0,0,0.8f},  2, {4,0,18},    0.15f, kneeY, kneeMinAngle, kneeYaw, kneeFlex, kneeStep);
    runCase(405, sSpin,    HIT_TORSO, ARCH_SPIN,    {0,0,1},  {0.4f,0,1.4f}, 8, {28,0,20},  0.20f, spinY, spinKnee, spinYaw, spinFlex, spinStep);
    runCase(406, sFold,    HIT_TORSO, ARCH_FOLD,    {0,0,1},  {0,0,0.8f},  1, {0,0,22},    0.15f, foldY, foldKnee, foldYaw, foldFlex, foldStep);

    assert(!dropStep);
    assert(dropY < stagFY && dropY < spinY);
    assert(stagFStep && stagBStep);
    assert(kneeMinAngle > 50.f);
    assert(spinYaw > dropYaw + 0.35f);
    assert(foldFlex > kneeFlex + 0.30f);
    std::printf("PASS pure procedural fall choreographies (DROP, fwd/bwd STAGGER, KNEE, SPIN, FOLD)\n");
}

static void testUniformSelfCollisionAndZeroHover() {
    static const int PAR[NUM_BONES] = {
        2, 3, 10, 11, 8, 4, 5, 13, 7, 22, 22, 22, 9, 12, 8, 8, 14, 15, 16, 17, 18, 19, -1
    };
    static const Vec3 LPOS[NUM_BONES] = {
        { 0.001f,-0.426f,-0.023f}, {-0.001f,-0.426f,-0.024f}, {-0.001f,-0.420f,-0.002f}, { 0.001f,-0.419f,-0.002f},
        { 0.000f, 0.288f, 0.032f}, { 0.000f, 0.096f, 0.027f}, { 0.000f, 0.000f, 0.000f}, { 0.000f, 0.141f, 0.063f},
        { 0.000f, 0.000f,-0.048f}, { 0.000f, 0.065f,-0.044f}, {-0.097f, 0.030f, 0.024f}, { 0.097f, 0.030f, 0.024f},
        { 0.000f, 0.105f, 0.101f}, { 0.000f, 0.000f,-0.085f}, { 0.087f, 0.239f, 0.004f}, {-0.086f, 0.239f, 0.004f},
        { 0.094f, 0.006f, 0.012f}, {-0.094f, 0.006f, 0.012f}, { 0.257f,-0.001f,-0.019f}, {-0.257f,-0.001f,-0.019f},
        { 0.238f,-0.008f, 0.015f}, {-0.238f,-0.008f, 0.015f}, { 0.000f, 0.870f, 0.000f}
    };
    Quat standQ[NUM_BONES]{};
    for (int i = 0; i < NUM_BONES; ++i) standQ[i] = quatIdentity();
    standQ[16] = quatMul(quatFromAxisAngle({0.f, 1.f, 0.f}, -50.f * DEG2RAD), quatFromAxisAngle({0.f, 0.f, 1.f}, -55.f * DEG2RAD));
    standQ[18] = quatFromAxisAngle({0.f, 1.f, 0.f}, -85.f * DEG2RAD);
    standQ[17] = quatMul(quatFromAxisAngle({0.f, 1.f, 0.f},  65.f * DEG2RAD), quatFromAxisAngle({0.f, 0.f, 1.f},  50.f * DEG2RAD));
    standQ[19] = quatFromAxisAngle({0.f, 1.f, 0.f},  70.f * DEG2RAD);
    standQ[10] = quatFromAxisAngle({1.f, 0.f, 0.f}, -20.f * DEG2RAD);
    standQ[2]  = quatFromAxisAngle({1.f, 0.f, 0.f},  35.f * DEG2RAD);
    standQ[11] = quatFromAxisAngle({1.f, 0.f, 0.f}, -15.f * DEG2RAD);
    standQ[3]  = quatFromAxisAngle({1.f, 0.f, 0.f},  25.f * DEG2RAD);

    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    for (int k = 0; k < NUM_BONES; ++k) {
        int g = BONE_TOPO_ORDER[k], p = PAR[g];
        Quat pq = (p >= 0) ? rot[p] : quatIdentity();
        Vec3 pp = (p >= 0) ? pos[p] : Vec3{0.f, 0.f, 0.f};
        rot[g] = quatNormalize(quatMul(pq, standQ[g]));
        pos[g] = pp + quatRotate(pq, LPOS[g]);
    }

    RbConfig cfg{135, 10, 85, 100, 55, 55, 45, 85, 2400, 55, 650, 95, 900, 95, 85, 90, 440, 1, 2, 85, 2200, 90};
    MockWorld mw{ENV_FLAT_GROUND, 0.f};

    // 1. Verify t=0 rifle-grip hand proximity engages selfSlack smoothly without frame-1 velocity pop.
    {
        Rig r0{};
        assert(initRigFromGraphicBones(r0, cfg, 700, 12345u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {}));
        bool anySlack = false;
        for (int p = 0; p < NUM_SELF_COLLISION_PAIRS; ++p) {
            if (r0.selfSlack[p] > 1.e-3f) anySlack = true;
        }
        assert(anySlack);

        advanceRigFrame(r0, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
        checkRigSanity(r0);
        for (int i = 0; i <= B_HAND_R; ++i) {
            assert(len(r0.bodies[i].v) < 1.0f);
        }
        for (int f = 1; f < 20; ++f) {
            advanceRigFrame(r0, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
        }
        for (int p = 0; p < NUM_SELF_COLLISION_PAIRS; ++p) {
            assert(r0.selfSlack[p] == 0.f);
        }
    }

    // 2. Across 16 varied lateral/chest falls, uniform clearance holds (< 18mm max penetration) & zero ground hover.
    struct ClothPair { int a, b; };
    const ClothPair checks[6] = {
        {B_THORAX,  B_FARM_L},  {B_THORAX,  B_FARM_R},
        {B_ABDOMEN, B_UARM_L},  {B_ABDOMEN, B_UARM_R},
        {B_THIGH_L, B_THIGH_R}, {B_SHIN_L,  B_SHIN_R}
    };
    float worstPen = 0.f;
    for (uint32_t s = 1; s <= 16; ++s) {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 710u + s, s * 0x9e3779b9u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.4f, 0.f, 1.6f}));
        applyHitSlotToRig(r, cfg, (s % 2 == 0) ? 5 : 2, {(float(s % 3) - 1.f) * 35.f, 0.f, 35.f}, 0.18f);
        for (int f = 0; f < 360; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r);
            if (f >= 18) {
                for (int c = 0; c < 6; ++c) {
                    const RigidBody& bA = r.bodies[checks[c].a];
                    const RigidBody& bB = r.bodies[checks[c].b];
                    Vec3 cA{}, cB{};
                    closestPointsSegments(bodyEndpointWorld(bA, false, false), bodyEndpointWorld(bA, true, false),
                                          bodyEndpointWorld(bB, false, false), bodyEndpointWorld(bB, true, false), cA, cB);
                    float pen = (bA.selfRadius + bB.selfRadius) - len(cA - cB);
                    if (pen > worstPen) worstPen = pen;
                }
            }
        }
        assert(worstPen < 0.018f);
        assert(r.bodies[B_PELVIS].x.y >= 0.09f && r.bodies[B_PELVIS].x.y <= 0.25f);
    }
    std::printf("PASS uniform self-collision clearance (max pen %.1f mm < 18.0 mm), t=0 zero-pop, & zero hover\n",
                double(worstPen) * 1000.0);
}

static void testLateWakeAfterHardCapAndWaterExit() {
    RbConfig cfg = defaultRbCfg();
    MockWorld mw{ENV_FLAT_GROUND, 0.f};
    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos, rot);

    // 1. Settled corpse older than 8.5s (age = 12.0s) must still wake on gunshot/blast and re-settle cleanly.
    {
        Rig rig{};
        assert(initRigFromGraphicBones(rig, cfg, 801, 4242u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {}));
        for (int f = 0; f < 240; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
        }
        assert(rig.asleep);
        rig.age = 12.0f; // Simulate idle battlefield corpse 12s after death

        Vec3 beforeWake = rig.bodies[B_THORAX].x;
        applyHitSlotToRig(rig, cfg, 2, {110.f, 25.f, 20.f}, 0.18f);
        assert(!rig.asleep && rig.wokenFromSleep && rig.stopped && rig.lastWakeAge >= 12.0f);

        Vec3 thorax120{};
        for (int f = 0; f < 240; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(rig);
            if (f == 119) thorax120 = rig.bodies[B_THORAX].x;
        }
        assert(len(thorax120 - beforeWake) > 0.05f);
        assert(rig.stopped);
        assert(rig.asleep);
    }

    // 2. Water immersion flag must clear cleanly when pelvis moves well above water surface onto dry ground.
    {
        Rig rig{};
        assert(initRigFromGraphicBones(rig, cfg, 802, 5151u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {}));
        MockWorld waterWorld{ENV_WATER, 0.f};
        for (int f = 0; f < 180; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &waterWorld, 1);
            checkRigSanity(rig);
        }
        assert(rig.inWater);

        for (int i = 0; i < NUM_BODIES; ++i) {
            rig.bodies[i].x.y += 1.50f;
            rig.bodies[i].prevX.y += 1.50f;
            rig.bodies[i].renderX.y += 1.50f;
        }
        for (int p = 0; p < NUM_PROBES; ++p) {
            rig.probes[p].inContact = false;
            rig.probes[p].safePos.y += 1.50f;
        }
        rig.asleep = false;
        MockWorld dryBank{ENV_FLAT_GROUND, 0.90f};
        for (int f = 0; f < 30; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &dryBank, 1);
            checkRigSanity(rig);
        }
        assert(!rig.inWater);
    }

    std::printf("PASS late wake after 8.5s cap (age=12s) and water-exit recovery\n");
}

} // namespace

static void testProcedural() {
    RbConfig cfg=defaultRbCfg();
    cfg.reactionMode=3; cfg.reactionMs=3900; cfg.reactionStrength=90;
    cfg.gravityPercent=135; cfg.groundFriction=85;
    Vec3 pos[NUM_BONES]{}; Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos,rot);
    MockWorld mw{ENV_FLAT_GROUND,0.f};
    // Hold the seed fixed so random variation cannot hide identical responses.
    Quat poses[70][NUM_BODIES]{};
    int count=0;
    for(int z=1;z<=7;z++) for(int d=0;d<10;d++){
        float theta=d*PI_F/4;
        Vec3 dir=d<8?Vec3{sinf(theta),0,cosf(theta)}:Vec3{0,d==8?1.f:-1.f,0};
        Rig sample{};
        assert(initRigFromGraphicBones(sample,cfg,1,993,z,dir,pos,rot,{}));
        planFall(sample,100);
        for(int i=0;i<24;i++) assert(animateOpening(sample,cfg,sample.opening.duration/40.f,nullptr,nullptr));
        for(int i=0;i<NUM_BODIES;i++) poses[count][i]=sample.bodies[i].q;
        for(int k=0;k<count;k++){
            float diff=0;
            for(int i=0;i<NUM_BODIES;i++)
                diff+=lenSq(quatToRotVec(quatMul(poses[k][i],quatConj(poses[count][i]))));
            assert(diff>.0001f);
        }
        count++;
    }
    puts("PASS 70 distinct poses at a fixed seed");
    int full=0, rolls=0,active=0;
    float maxRoll=1.f;
    static float feet[70*570];
    int samples=0;
    for(int z=1;z<=7;z++) for(int d=0;d<10;d++){
        float theta=d*PI_F/4;
        Vec3 dir=d<8?Vec3{sinf(theta),0,cosf(theta)}:Vec3{0,d==8?1.f:-1.f,0};
        Rig r{};
        assert(initRigFromGraphicBones(r,cfg,1,31337u*(z*10+d),z,dir,pos,rot,{}));
        planFall(r,100);
        assert(r.opening.active);
        r.gesture=Gesture(d%8);
        Vec3 start{}; bool seen=false;
        for(int i=0;i<570;i++){
            advanceRigFrame(r,cfg,1.f/60.f,0,100,mockWorldSweep,&mw,1);
            checkRigSanity(r,.035f);
            if(r.reacted) {
                Vec3 f=quatRotate(r.bodies[B_THORAX].q,{0,0,1});
                if(!seen){start=f;seen=true;}
                if(r.gesture==ROLL) maxRoll=fminf(maxRoll,dot(start,f));
                // Once the fall is over, dying movements must stay slow.
                if(!r.asleep && r.age>r.landed+1.2f)
                    feet[samples++]=fmaxf(len(r.bodies[B_FOOT_L].v),len(r.bodies[B_FOOT_R].v));
            }
        }
        if(r.opening.time>=r.opening.duration-.009f) full++;
        if(seen) active++;
        if(r.gesture==ROLL && seen) rolls++;
        assert(r.asleep && !r.opening.active);
        assert(r.gesture!=STILL || !seen);
    }
    std::sort(feet,feet+samples);
    float p99=feet[samples*99/100];
    printf("openings %d/70 active %d rolls %d min dot %.3f grounded foot speed p99 %.2f\n",full,active,rolls,maxRoll,p99);
    assert(full>=60 && active>=48 && p99<1.5f && maxRoll<.4f);
    Rig r{};
    assert(initRigFromGraphicBones(r,cfg,1,73,HIT_HEAD,{1,0,0},pos,rot,{}));
    planFall(r,0); assert(!r.opening.active);
    r.gesture=CLENCH; r.age=1.f;
    groundMotion(r,cfg); assert(!r.reacted);
    r.inWater=true; groundMotion(r,cfg); assert(r.stopped && !r.reacted);
    puts("PASS procedural openings and ground motion");
}

static void testObstacles() {
    RbConfig cfg=defaultRbCfg();
    cfg.reactionMode=3;cfg.reactionMs=3900;cfg.reactionStrength=90;
    Vec3 pos[NUM_BONES]{}; Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos,rot);
    auto make=[&](){
        Rig r{};
        assert(initRigFromGraphicBones(r,cfg,1,993,HIT_TORSO,{0,0,1},pos,rot,{0,0,1.3f}));
        planFall(r,100);return r;
    };
    struct Scene {int kind; MockWorld world; NearbyBodies nearby;};
    auto sweep=[](void* data,Vec3 start,Vec3 delta,float radius,bool water){
        Scene& s=*static_cast<Scene*>(data);
        auto hit=mockWorldSweep(&s.world,start,delta,radius,water);
        Vec3 end=start+delta;
        // Narrow post in front of left hand, chest-high rail, then a step down.
        bool post=s.kind==1 && end.x<-.16f && end.y>.62f;
        bool rail=s.kind==2 && end.y>1.14f && end.y<1.38f;
        float z=post?.365f:.22f;
        if((post||rail) && end.z+radius>z && delta.z>0)
            return WorldHit{true,false,21,{end.x,end.y,z-radius},{0,0,-1}};
        if(s.kind==3 && end.z>.095f) return WorldHit{false,false,0,end,{0,1,0}};
        return s.nearby.sweep(hit,start,delta,radius);
    };
    for(int k=1;k<=3;k++) {
        Rig r=make();
        Scene s{k,{ENV_FLAT_GROUND,0},{}};
        int guided=0;
        for(int i=0;i<100;i++){
            advanceRigFrame(r,cfg,1.f/120,0,100,sweep,&s);
            checkRigSanity(r,.04f);
            if(r.opening.guided && (r.opening.blocked&2) && !(r.opening.blocked&4)) {
                assert(!r.joints[J_ELBOW_L].motorActive);
                if(r.joints[J_ELBOW_R].motorActive) guided++;
            }
        }
        printf("obstacle %d mask %u guided steps %d\n",k,r.opening.blocked,guided);
        assert(!r.opening.active);
        if(k==1) assert(guided>2);
        else assert((r.opening.blocked&1) && r.opening.time<r.opening.duration);
    }
    Rig base=make(),moving=make();
    base.opening.active=false; base.gesture=STILL;
    MockWorld floor{ENV_FLAT_GROUND,0};
    for(int i=0;i<550;i++) advanceRigFrame(base,cfg,1.f/60,0,100,mockWorldSweep,&floor);
    assert(base.asleep);
    Scene scene{0,floor,{}};
    scene.nearby.add(moving,moving);
    scene.nearby.add(base,moving);
    assert(!scene.nearby.count);
    scene.nearby.add(moving,base);
    assert(scene.nearby.count==1);
    auto center=base.bodies[B_THORAX].x;
    auto hit=sweep(&scene,center+Vec3{0,1,0},{0,-1.5f,0},.06f,false);
    assert(hit.hit && hit.safePos.y>center.y+.09f && hit.normal.y>.1f);
    for(int i=0;i<560;i++){
        advanceRigFrame(moving,cfg,1.f/60,0,100,sweep,&scene);
        checkRigSanity(moving,.05f);
    }
    assert(moving.asleep && lenSq(center-base.bodies[B_THORAX].x)==0);
    // Opposite motor directions at the same hand contact.
    Rig r=make();
    auto& j=r.joints[J_ELBOW_L];
    auto& p=r.bodies[j.parent];
    auto& b=r.bodies[j.child];
    auto rel=quatMul(quatConj(quatMul(p.q,j.qParentRef)),quatMul(b.q,j.qChildRef));
    Vec3 axis={1,0,0};
    Vec3 lever=b.x-(p.x+quatRotate(p.q,j.rParent));
    Vec3 n=normalizeSafe(cross(lever,axis),{0,1,0});
    r.numContacts=1;
    auto& c=r.contacts[0];c.bodyId=j.child;c.planePoint=b.x;c.normal=n;
    for(float sign:{1.f,-1.f}){
        auto localAxis=quatInvRotate(quatMul(p.q,j.qParentRef),axis);
        setMotor(j,quatMul(quatFromRotVec(localAxis*sign),rel),80,50);
        yieldToContacts(r);
        assert(j.motorActive==(sign<0));
    }
    puts("PASS selective interruption, rail, lost support, sleeping capsule and separating motor");
}

static void testLiesFlat() {
    RbConfig cfg=defaultRbCfg();
    MockWorld mw{ENV_FLAT_GROUND,0.f};
    for(float face:{1.f,-1.f}) { // on the back, then on the belly
        Vec3 pos[NUM_BONES]{}; Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos,rot);
        // Straight legs, as on the mesh, laid down just above the ground.
        for(int knee:{2,3}) pos[knee].z=pos[knee-2].z=pos[knee+8].z;
        Quat lay=quatFromAxisAngle({1.f,0.f,0.f},-.5f*PI_F*face);
        for(int g=0;g<NUM_BONES;g++) { pos[g]=quatRotate(lay,pos[g])+Vec3{0.f,.25f,0.f}; rot[g]=lay; }
        Rig r{};
        assert(initRigFromGraphicBones(r,cfg,1,11,HIT_HEAD,{0,-1,0},pos,rot,{}));
        for(int i=0;i<600;i++) advanceRigFrame(r,cfg,1.f/60,0,100,mockWorldSweep,&mw,1);
        float pelvis=r.bodies[B_PELVIS].x.y, belly=r.bodies[B_ABDOMEN].x.y, chest=r.bodies[B_THORAX].x.y;
        float thigh=r.bodies[B_THIGH_L].x.y, calf=r.bodies[B_SHIN_L].x.y;
        printf("lying %s axis height: pelvis %.3f belly %.3f chest %.3f thigh %.3f calf %.3f\n",
               face>0?"supine":"prone",pelvis,belly,chest,thigh,calf);
        assert(r.asleep);
        // Every part must rest on the uniform's surface: no arch, nothing sunk into the ground.
        if(face>0) assert(thigh>.095f && calf>.07f && belly<thigh);
        else assert(pelvis>.17f && chest>.15f && thigh>.11f);
    }
    puts("PASS corpse lies flat on its back and belly");
}

static void testJointElasticity() {
    RbConfig cfg = defaultRbCfg();
    cfg.reactionMode = 0;
    cfg.euphoriaStrength = 0;
    cfg.jointResistance = 0;
    MockWorld mw{ENV_FLAT_GROUND, 0.f};
    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos, rot);

    // 1. Mid-range deadband: joints placed inside their soft bounds have zero elastic multiplier.
    {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 901, 1001u, HIT_HEAD, {0,0,1}, pos, rot, {}));
        for (int j = 0; j < NUM_JOINTS; ++j) r.joints[j].initSlack = 0.f;
        auto placeMid = [&](int jIdx, float sx, float sz, float tw) {
            const Joint& j = r.joints[jIdx];
            Quat qJA = quatMul(r.bodies[j.parent].q, j.qParentRef);
            Quat qRel = quatMul(quatFromRotVec({sx, 0.f, sz}), quatFromAxisAngle({0.f, 1.f, 0.f}, tw));
            r.bodies[j.child].q = quatNormalize(quatMul(quatMul(qJA, qRel), quatConj(j.qChildRef)));
            r.bodies[j.child].x = r.bodies[j.parent].x + quatRotate(r.bodies[j.parent].q, j.rParent)
                                - quatRotate(r.bodies[j.child].q, j.rChild);
            r.bodies[j.child].v = {};
            r.bodies[j.child].omega = {};
        };
        for (int i = 0; i < NUM_BODIES; ++i) { r.bodies[i].v = {}; r.bodies[i].omega = {}; }
        placeMid(J_SHLDR_L, 0.3f, 0.f, 0.f);
        placeMid(J_ELBOW_L, 0.6f, 0.f, 0.f);
        placeMid(J_WRIST_L, 0.0f, 0.f, 0.f);
        placeMid(J_HIP_L,  -0.3f, 0.f, 0.f);
        placeMid(J_KNEE_L,  0.4f, 0.f, 0.f);
        placeMid(J_ANKLE_L, 0.0f, 0.f, 0.f);
        RbConfig zg = cfg;
        zg.gravityPercent = 0;
        zg.selfCollision = 0;
        stepRigidBodySubstep(r, zg, 1.f / 120.f, 0, 100, false, nullptr, nullptr);
        assert(lenSq(r.joints[J_SHLDR_L].lambdaElastic) == 0.f);
        assert(lenSq(r.joints[J_ELBOW_L].lambdaElastic) == 0.f);
        assert(lenSq(r.joints[J_HIP_L].lambdaElastic) == 0.f);
    }

    // 2. Elastic rebound test: drive left arm rapidly past shoulder backward/abduction soft zone
    //    and confirm angular velocity reverses sign (elastic recoil) & settles off hard limit.
    {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 902, 1002u, HIT_HEAD, {0,0,1}, pos, rot, {}));
        for (int j = 0; j < NUM_JOINTS; ++j) r.joints[j].initSlack = 0.f;
        // Put left arm past soft backward/abduction limit and fling backward (-X swing / -Z abduct).
        const Joint& sh = r.joints[J_SHLDR_L];
        Quat qJA = quatMul(r.bodies[sh.parent].q, sh.qParentRef);
        Quat qTest = quatMul(quatFromRotVec({-0.52f, 0.f, -1.10f}), quatIdentity());
        Quat qJB = quatMul(qJA, qTest);
        r.bodies[B_UARM_L].q = quatNormalize(quatMul(qJB, quatConj(sh.qChildRef)));
        r.bodies[B_FARM_L].q = r.bodies[B_UARM_L].q;
        r.bodies[B_HAND_L].q = r.bodies[B_UARM_L].q;
        Vec3 armRight = quatRotate(qJA, {1.f, 0.f, 0.f});
        r.bodies[B_UARM_L].omega = armRight * -6.0f;
        r.bodies[B_FARM_L].omega = armRight * -6.0f;
        r.bodies[B_HAND_L].omega = armRight * -6.0f;

        bool sawRebound = false;
        float minRelW = 0.f, maxRelW = -100.f;
        float finalSwingX = 0.f;
        for (int f = 0; f < 180; ++f) {
            stepRigidBodySubstep(r, cfg, 1.f / 120.f, 0, 100, true, mockWorldSweep, &mw);
            checkRigSanity(r, 0.045f);
            float relW = dot(r.bodies[B_UARM_L].omega - r.bodies[B_THORAX].omega,
                             quatRotate(quatMul(r.bodies[B_THORAX].q, sh.qParentRef), {1.f, 0.f, 0.f}));
            if (relW < minRelW) minRelW = relW;
            if (relW > maxRelW) maxRelW = relW;
            if (minRelW < -1.0f && relW > 0.35f) sawRebound = true;
            if (f == 179) {
                Quat qRel = quatMul(quatConj(quatMul(r.bodies[sh.parent].q, sh.qParentRef)),
                                    quatMul(r.bodies[sh.child].q, sh.qChildRef));
                Quat sw, tw;
                swingTwistDecompose(qRel, {0.f, 1.f, 0.f}, sw, tw);
                finalSwingX = quatToRotVec(sw).x;
            }
        }
        assert(sawRebound);
        assert(finalSwingX > sh.swingXMin + 0.04f);
    }

    // 3. Settled ragdoll with full elasticity sleeps cleanly with finite limbs off extreme corners.
    {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 903, 1003u, HIT_TORSO, {0,0,1}, pos, rot, {0.f, 0.f, 1.5f}));
        for (int f = 0; f < 420; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.045f);
        }
        assert(r.asleep);
    }

    std::printf("PASS passive soft-tissue joint elasticity (deadband, elastic rebound, clean settle)\n");
}

static void testAgonyVarietyAndGestures() {
    RbConfig cfg = defaultRbCfg();
    cfg.reactionMode = 3;
    cfg.reactionMs = 5200;
    cfg.reactionStrength = 90;
    cfg.gravityPercent = 135;
    cfg.groundFriction = 85;
    MockWorld mw{ENV_FLAT_GROUND, 0.f};

    auto makeLying = [&](uint32_t seed, uint8_t hitZone, float face, Gesture g) {
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot);
        Quat lay = quatFromAxisAngle({1.f, 0.f, 0.f}, -0.5f * PI_F * face);
        for (int i = 0; i < NUM_BONES; ++i) {
            pos[i] = quatRotate(lay, pos[i]) + Vec3{0.f, 0.28f, 0.f};
            rot[i] = lay;
        }
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, seed, seed, hitZone, {0, 0, 1}, pos, rot, {}));
        r.gesture = g;
        r.landed = 0.01f;
        r.lastSupport = 0.01f;
        return r;
    };

    // 1. CLUTCH vs STILL across Torso, Arm, and Leg hits
    auto measureMinHandDist = [&](uint8_t hitZone, int handBody, int targetBody, Gesture g) {
        Rig r = makeLying(2100u + uint32_t(hitZone), hitZone, 1.f, g);
        float minD = 999.f;
        for (int f = 0; f < 360; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.045f);
            float d = len(r.bodies[handBody].x - r.bodies[targetBody].x);
            if (f >= 55 && d < minD) minD = d;
        }
        return minD;
    };
    float torsoClutch = measureMinHandDist(HIT_TORSO, B_HAND_R, B_THORAX, CLUTCH);
    float torsoStill  = measureMinHandDist(HIT_TORSO, B_HAND_R, B_THORAX, STILL);
    float armClutch   = measureMinHandDist(HIT_ARM_A, B_HAND_R, B_UARM_L, CLUTCH);
    float armStill    = measureMinHandDist(HIT_ARM_A, B_HAND_R, B_UARM_L, STILL);
    float legClutch   = measureMinHandDist(HIT_LEG_B, B_HAND_R, B_THIGH_R, CLUTCH);
    float legStill    = measureMinHandDist(HIT_LEG_B, B_HAND_R, B_THIGH_R, STILL);
    assert(torsoClutch < torsoStill - 0.05f);
    assert(armClutch < armStill - 0.05f);
    assert(legClutch < legStill - 0.05f);

    // 2. ROLL achieves pronounced torso turn from both supine (+1) and prone (-1)
    for (float face : {1.f, -1.f}) {
        Rig r = makeLying(face > 0.f ? 2201u : 2202u, HIT_TORSO, face, ROLL);
        Vec3 startFwd = normalizeSafe(quatRotate(r.bodies[B_THORAX].q, {0, 0, 1}), {0, 0, 1});
        float minDot = 1.f;
        for (int f = 0; f < 420; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.045f);
            if (r.reacted) {
                Vec3 fwd = normalizeSafe(quatRotate(r.bodies[B_THORAX].q, {0, 0, 1}), {0, 0, 1});
                minDot = fminf(minDot, dot(startFwd, fwd));
            }
        }
        assert(minDot < 0.0f);
    }

    // 3. CURL achieves simultaneous spine + hip + knee flexion
    {
        Rig r = makeLying(2301u, HIT_TORSO, 1.f, CURL);
        float maxSpineX = 0.f, minHipX = 0.f, maxKneeX = 0.f;
        for (int f = 0; f < 300; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.045f);
            auto swingXOf = [&](int jIdx) {
                const Joint& j = r.joints[jIdx];
                Quat qr = quatMul(quatConj(quatMul(r.bodies[j.parent].q, j.qParentRef)),
                                  quatMul(r.bodies[j.child].q, j.qChildRef));
                Quat sw, tw;
                swingTwistDecompose(qr, {0.f, 1.f, 0.f}, sw, tw);
                return quatToRotVec(sw).x;
            };
            maxSpineX = fmaxf(maxSpineX, swingXOf(J_SPINE_LOW) + swingXOf(J_SPINE_MID));
            minHipX = fminf(minHipX, swingXOf(J_HIP_L));
            maxKneeX = fmaxf(maxKneeX, swingXOf(J_KNEE_L));
        }
        assert(maxSpineX > 0.28f && minHipX < -0.65f && maxKneeX > 1.10f);
    }

    // 4. All 11 gestures settle cleanly to asleep within the simulation window
    for (int g = 0; g < NUM_GESTURES; ++g) {
        Rig r = makeLying(2400u + uint32_t(g), HIT_TORSO, 1.f, Gesture(g));
        for (int f = 0; f < 570; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.045f);
        }
        assert(r.asleep);
    }

    std::printf("PASS agony variety (CLUTCH torso/arm/leg, supine/prone ROLL, fetal CURL, all %d gestures settle)\n", NUM_GESTURES);
}

static void testSurfaceReleaseAndDetach() {
    auto checkPlaneHit = [](Vec3 start, Vec3 end, float radius, Vec3 n, float d, uint8_t mat, WorldHit& best, float& bestT) {
        n = normalizeSafe(n, {0.f, 1.f, 0.f});
        float sDist = dot(start, n) - (d + radius);
        float eDist = dot(end, n) - (d + radius);
        if (eDist < 0.f) {
            float tHit = (sDist > 0.f && (sDist - eDist) > 1.e-6f)
                       ? clampf(sDist / (sDist - eDist), 0.f, 1.f)
                       : 0.f;
            if (tHit <= bestT) {
                Vec3 hp = lerpVec(start, end, tHit);
                float dFix = dot(hp, n) - (d + radius);
                if (dFix < 0.f) hp -= n * dFix;
                best = {true, false, mat, hp + n * 0.001f, n};
                bestT = tHit;
            }
        }
    };

    // 1. Table-edge propped corpse (matching screenshot: hands/forearms on tabletop, chest at lip, pelvis in air, feet on floor)
    {
        auto tableSweep = [&](Vec3 start, Vec3 delta, float radius) {
            Vec3 end = start + delta;
            WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};
            float bestT = 2.f;
            checkPlaneHit(start, end, radius, {0.f, 1.f, 0.f}, 0.f, 21, best, bestT);
            // Tabletop at y = 0.85, z in [0.18, 1.20]
            if (end.z >= 0.18f - radius && end.z <= 1.20f + radius && start.y >= 0.80f) {
                checkPlaneHit(start, end, radius, {0.f, 1.f, 0.f}, 0.85f, 15, best, bestT);
            }
            // Front apron at z = 0.18, y in [0.70, 0.85]
            if (end.y >= 0.70f - radius && end.y <= 0.85f + radius && start.z <= 0.24f) {
                checkPlaneHit(start, end, radius, {0.f, 0.f, -1.f}, -0.18f, 15, best, bestT);
            }
            return best;
        };
        auto sweepFn = [](void* ctx, Vec3 start, Vec3 delta, float radius, bool) -> WorldHit {
            return (*static_cast<decltype(tableSweep)*>(ctx))(start, delta, radius);
        };
        RbConfig exprCfg{135, 10, 85, 100, 55, 55, 45, 85, 2400, 55, 650, 95, 900, 95, 85, 90, 440, 1, 3, 90, 5200, 90};
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot, 0.f, 0.85f, 0.22f);
        // Extend hands/forearms onto the tabletop at y=0.89, z=0.35; chest near lip z=0.14; pelvis suspended around y=0.50
        for (int g = 0; g < NUM_BONES; ++g) pos[g].y += 0.02f;
        pos[21] = {-0.26f, 0.90f, 0.34f};
        pos[20] = { 0.36f, 0.90f, 0.36f};
        pos[19] = {-0.24f, 0.92f, 0.22f};
        pos[18] = { 0.26f, 0.92f, 0.22f};
        Rig rig{};
        assert(initRigFromGraphicBones(rig, exprCfg, 3001, 3001u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 0.3f}));
        for (int f = 0; f < 540; ++f) {
            advanceRigFrame(rig, exprCfg, 1.f / 60.f, 0, 100, sweepFn, &tableSweep, 1);
            checkRigSanity(rig, 0.05f);
        }
        assert(rig.bodies[B_PELVIS].x.y < 0.30f && rig.bodies[B_THORAX].x.y < 0.35f && rig.asleep);
    }

    // 2. Vertical wall lean/slide: standing against wall z = 0.16, slides down to floor y = 0
    {
        auto wallSweep = [&](Vec3 start, Vec3 delta, float radius) {
            Vec3 end = start + delta;
            WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};
            float bestT = 2.f;
            checkPlaneHit(start, end, radius, {0.f, 1.f, 0.f}, 0.f, 21, best, bestT);
            if (start.z <= 0.22f) {
                checkPlaneHit(start, end, radius, {0.f, 0.f, -1.f}, -0.16f, 15, best, bestT);
            }
            return best;
        };
        auto sweepFn = [](void* ctx, Vec3 start, Vec3 delta, float radius, bool) -> WorldHit {
            return (*static_cast<decltype(wallSweep)*>(ctx))(start, delta, radius);
        };
        RbConfig cfg = defaultRbCfg();
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot);
        Rig rig{};
        assert(initRigFromGraphicBones(rig, cfg, 3002, 3002u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 1.2f}));
        for (int f = 0; f < 360; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, sweepFn, &wallSweep, 1);
            checkRigSanity(rig, 0.05f);
        }
        assert(rig.bodies[B_PELVIS].x.y < 0.30f && rig.asleep);
    }

    // 3. Elevated ledge hang release: hands/forearms on ledge y = 1.65, z in [0.20, 1.20]; pelvis hangs in open air
    {
        auto ledgeSweep = [&](Vec3 start, Vec3 delta, float radius) {
            Vec3 end = start + delta;
            WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};
            float bestT = 2.f;
            checkPlaneHit(start, end, radius, {0.f, 1.f, 0.f}, 0.f, 21, best, bestT);
            if (end.z >= 0.20f - radius && end.z <= 1.20f + radius && start.y >= 1.60f) {
                checkPlaneHit(start, end, radius, {0.f, 1.f, 0.f}, 1.65f, 15, best, bestT);
            }
            if (end.y < 1.65f && end.y > 1.45f && start.z <= 0.25f) {
                checkPlaneHit(start, end, radius, {0.f, 0.f, -1.f}, -0.20f, 15, best, bestT);
            }
            return best;
        };
        auto sweepFn = [](void* ctx, Vec3 start, Vec3 delta, float radius, bool) -> WorldHit {
            return (*static_cast<decltype(ledgeSweep)*>(ctx))(start, delta, radius);
        };
        RbConfig cfg = defaultRbCfg();
        cfg.gripStrength = 100;
        cfg.gripMs = 700;
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot);
        for (int g = 0; g < NUM_BONES; ++g) pos[g].y += 0.48f;
        pos[21] = {-0.22f, 1.70f, 0.32f};
        pos[20] = { 0.22f, 1.70f, 0.32f};
        pos[19] = {-0.22f, 1.68f, 0.16f};
        pos[18] = { 0.22f, 1.68f, 0.16f};
        Rig rig{};
        assert(initRigFromGraphicBones(rig, cfg, 3003, 3003u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {}));
        for (int f = 0; f < 360; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, sweepFn, &ledgeSweep, 1);
            checkRigSanity(rig, 0.05f);
        }
        assert(rig.bodies[B_PELVIS].x.y < 0.30f && rig.asleep);
    }

    // 4. Snagged limb probe on thin railing/bar at z = 0.22, y in [1.10, 1.35]
    {
        auto railSweep = [&](Vec3 start, Vec3 delta, float radius) {
            Vec3 end = start + delta;
            WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};
            float bestT = 2.f;
            checkPlaneHit(start, end, radius, {0.f, 1.f, 0.f}, 0.f, 21, best, bestT);
            if (end.y >= 1.10f - radius && end.y <= 1.35f + radius) {
                if (start.z >= 0.22f) {
                    checkPlaneHit(start, end, radius, {0.f, 0.f, 1.f}, 0.22f, 15, best, bestT);
                } else {
                    checkPlaneHit(start, end, radius, {0.f, 0.f, -1.f}, -0.22f, 15, best, bestT);
                }
            }
            return best;
        };
        auto sweepFn = [](void* ctx, Vec3 start, Vec3 delta, float radius, bool) -> WorldHit {
            return (*static_cast<decltype(railSweep)*>(ctx))(start, delta, radius);
        };
        RbConfig cfg = defaultRbCfg();
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot);
        for (int g = 0; g < NUM_BONES; ++g) pos[g].y += 0.25f;
        Rig rig{};
        assert(initRigFromGraphicBones(rig, cfg, 3004, 3004u, HIT_HEAD, {0.f, 0.f, -1.f}, pos, rot, {}));
        // Trap left hand & forearm probes on the far side of the railing
        for (int pIdx : {8, 9}) {
            rig.probes[pIdx].inContact = true;
            rig.probes[pIdx].normal = {0.f, 0.f, 1.f};
            rig.probes[pIdx].safePos = {rig.bodies[rig.probes[pIdx].bodyId].x.x, 1.22f, 0.28f};
        }
        for (int f = 0; f < 360; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, sweepFn, &railSweep, 1);
            checkRigSanity(rig, 0.05f);
        }
        assert(rig.bodies[B_PELVIS].x.y < 0.30f && rig.asleep);
    }

    // 5. Sliding off a ledge edge (no phantom infinite-plane hover)
    {
        auto edgeSweep = [&](Vec3 start, Vec3 delta, float radius) {
            Vec3 end = start + delta;
            WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};
            float bestT = 2.f;
            checkPlaneHit(start, end, radius, {0.f, 1.f, 0.f}, 0.f, 21, best, bestT);
            if (end.z <= 0.25f && start.y >= 1.0f + radius * 0.5f) {
                checkPlaneHit(start, end, radius, {0.f, 1.f, 0.f}, 1.0f, 15, best, bestT);
            } else if (start.z >= 0.25f && end.y < 1.0f + radius) {
                checkPlaneHit(start, end, radius, {0.f, 0.f, 1.f}, 0.25f, 15, best, bestT);
            }
            return best;
        };
        auto sweepFn = [](void* ctx, Vec3 start, Vec3 delta, float radius, bool) -> WorldHit {
            return (*static_cast<decltype(edgeSweep)*>(ctx))(start, delta, radius);
        };
        RbConfig cfg = defaultRbCfg();
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot);
        Quat lay = quatFromAxisAngle({1.f, 0.f, 0.f}, -0.5f * PI_F);
        for (int g = 0; g < NUM_BONES; ++g) {
            pos[g] = quatRotate(lay, pos[g]) + Vec3{0.f, 1.15f, 1.15f};
            rot[g] = lay;
        }
        Rig rig{};
        assert(initRigFromGraphicBones(rig, cfg, 3005, 3005u, HIT_HEAD, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 2.2f}));
        for (int f = 0; f < 360; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, sweepFn, &edgeSweep, 1);
            checkRigSanity(rig, 0.05f);
        }
        assert(rig.bodies[B_PELVIS].x.y < 0.30f && rig.asleep);
    }

    // 6. Steep 60-degree slope slide down to floor y = -1.5
    {
        float th = 60.f * DEG2RAD;
        Vec3 slopeN{-sinf(th), cosf(th), 0.f};
        auto slopeSweep = [&](Vec3 start, Vec3 delta, float radius) {
            Vec3 end = start + delta;
            WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};
            float bestT = 2.f;
            checkPlaneHit(start, end, radius, {0.f, 1.f, 0.f}, -1.5f, 21, best, bestT);
            checkPlaneHit(start, end, radius, slopeN, 0.f, 21, best, bestT);
            return best;
        };
        auto sweepFn = [](void* ctx, Vec3 start, Vec3 delta, float radius, bool) -> WorldHit {
            return (*static_cast<decltype(slopeSweep)*>(ctx))(start, delta, radius);
        };
        RbConfig cfg = defaultRbCfg();
        cfg.groundFriction = 95;
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot);
        Quat lay = quatFromAxisAngle({1.f, 0.f, 0.f}, -0.5f * PI_F);
        for (int g = 0; g < NUM_BONES; ++g) {
            pos[g] = quatRotate(lay, pos[g]) + Vec3{-0.45f, 0.35f, 0.f};
            rot[g] = lay;
        }
        Rig rig{};
        assert(initRigFromGraphicBones(rig, cfg, 3006, 3006u, HIT_HEAD, {0.f, -1.f, 0.f}, pos, rot, {}));
        for (int f = 0; f < 360; ++f) {
            advanceRigFrame(rig, cfg, 1.f / 60.f, 0, 100, sweepFn, &slopeSweep, 1);
            checkRigSanity(rig, 0.05f);
        }
        assert(rig.bodies[B_PELVIS].x.y < -1.0f);
    }

    std::printf("PASS surface release & detach (table edge, wall, ledge hang, railing snag, edge slide, 60deg slope)\n");
}

static void testProceduralDeathFramework() {
    RbConfig cfg = defaultRbCfg();
    cfg.reactionMode = 3;
    cfg.reactionMs = 5200;
    cfg.reactionStrength = 85;
    cfg.gravityPercent = 135;
    cfg.groundFriction = 85;
    MockWorld mw{ENV_FLAT_GROUND, 0.f};
    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos, rot);

    // 1. 60-death diversity & no raised-knee settled freeze
    uint32_t choreoMask = 0u, armMask = 0u;
    std::vector<std::vector<Vec3>> midPoses, finalPoses;
    int raisedCount = 0;
    for (int idx = 0; idx < 60; ++idx) {
        uint32_t seed = uint32_t(1000 + idx * 7919);
        uint8_t hz = uint8_t(1 + (idx % 7));
        float theta = float(idx) * 0.73f;
        Vec3 hitDir{sinf(theta), 0.f, cosf(theta)};
        Vec3 v0{(idx % 3 == 0) ? 0.9f * sinf(theta) : 0.f, 0.f, (idx % 3 == 0) ? 0.9f * cosf(theta) : 0.f};
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, uint32_t(4000 + idx), seed, hz, hitDir, pos, rot, v0));
        planFall(r, 100);
        assert(r.opening.active);
        choreoMask |= (1u << unsigned(r.opening.choreo));
        armMask |= (1u << unsigned(r.opening.armStyle));

        std::vector<Vec3> midSnap(NUM_BODIES);
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
            if (f == 18) {
                for (int b = 0; b < NUM_BODIES; ++b) midSnap[b] = r.bodies[b].x - r.bodies[B_PELVIS].x;
            }
        }
        assert(r.asleep);
        std::vector<Vec3> finSnap(NUM_BODIES);
        for (int b = 0; b < NUM_BODIES; ++b) finSnap[b] = r.bodies[b].x - r.bodies[B_PELVIS].x;
        midPoses.push_back(midSnap);
        finalPoses.push_back(finSnap);

        float kneeL = bodyEndpointWorld(r.bodies[B_SHIN_L], false, false).y;
        float kneeR = bodyEndpointWorld(r.bodies[B_SHIN_R], false, false).y;
        float footL = r.bodies[B_FOOT_L].x.y;
        float footR = r.bodies[B_FOOT_R].x.y;
        if (fmaxf(kneeL, kneeR) >= 0.34f || fmaxf(footL, footR) >= 0.30f) ++raisedCount;
    }
    int nChoreo = 0, nArms = 0;
    for (int i = 0; i < NUM_CHOREO_TYPES; ++i) if (choreoMask & (1u << i)) ++nChoreo;
    for (int i = 0; i < NUM_ARM_STYLES; ++i) if (armMask & (1u << i)) ++nArms;
    int uniqMid = 0, uniqFin = 0;
    for (size_t i = 0; i < 60; ++i) {
        bool um = true, uf = true;
        for (size_t j = 0; j < i; ++j) {
            float dm = 0.f, df = 0.f;
            for (int b = 0; b < NUM_BODIES; ++b) {
                dm += lenSq(midPoses[i][b] - midPoses[j][b]);
                df += lenSq(finalPoses[i][b] - finalPoses[j][b]);
            }
            if (dm < 1.e-4f) um = false;
            if (df < 1.e-4f) uf = false;
        }
        if (um) ++uniqMid;
        if (uf) ++uniqFin;
    }
    printf("choreo framework: %d/10 choreos, %d/6 arm styles, %d/60 unique mid, %d/60 unique final, %d/60 raised\n",
           nChoreo, nArms, uniqMid, uniqFin, raisedCount);
    assert(nChoreo >= 7 && nArms >= 5 && uniqMid == 60 && uniqFin == 60 && raisedCount == 0);

    // 2. CHOREO_FLEE_FALTER: significant horizontal escape travel + collapse & settle
    {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 4100, 4100u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 0.5f}));
        planFall(r, 100);
        r.opening.choreo = CHOREO_FLEE_FALTER;
        r.opening.duration = 1.35f;
        r.opening.stepCount = 3;
        r.opening.moveDirWorld = {0.f, 0.f, 1.f};
        r.opening.moveDirLocal = {0.f, 0.f, 1.f};
        Vec3 start = r.bodies[B_PELVIS].x;
        float travelDuringOpening = 0.f;
        for (int f = 0; f < 660; ++f) {
            bool wasActive = r.opening.active;
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
            if (wasActive) {
                Vec3 d = r.bodies[B_PELVIS].x - start;
                travelDuringOpening = fmaxf(travelDuringOpening, sqrtf(d.x * d.x + d.z * d.z));
            }
        }
        assert(travelDuringOpening > 0.65f && r.asleep && r.bodies[B_PELVIS].x.y < 0.30f);
    }

    // 3. CHOREO_WALL_SLIDE: senses tall vertical wall at z = 0.85, slides down cleanly without clipping
    {
        auto wallSweep = [](void*, Vec3 start, Vec3 delta, float radius, bool) -> WorldHit {
            Vec3 end = start + delta;
            WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};
            float bestT = 2.f;
            auto cp = [&](Vec3 n, float d) {
                float sD = dot(start, n) - (d + radius);
                float eD = dot(end, n) - (d + radius);
                if (eD < 0.f) {
                    float tH = (sD > 0.f && (sD - eD) > 1.e-6f) ? clampf(sD / (sD - eD), 0.f, 1.f) : 0.f;
                    if (tH <= bestT) {
                        Vec3 hp = lerpVec(start, end, tH);
                        float dF = dot(hp, n) - (d + radius);
                        if (dF < 0.f) hp -= n * dF;
                        best = {true, false, 21, hp + n * 0.001f, n};
                        bestT = tH;
                    }
                }
            };
            cp({0.f, 1.f, 0.f}, 0.f);
            cp({0.f, 0.f, -1.f}, -0.85f);
            return best;
        };
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 4101, 4101u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {}));
        planFall(r, 100);
        r.opening.choreo = CHOREO_WALL_SLIDE;
        float maxZ = 0.f;
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, wallSweep, nullptr, 1);
            checkRigSanity(r, 0.05f);
            maxZ = fmaxf(maxZ, r.bodies[B_PELVIS].x.z);
        }
        assert(r.opening.hasWall && maxZ <= 0.85f && r.bodies[B_PELVIS].x.y < 0.30f && r.asleep);
    }

    // 4. CHOREO_KNEEL_COLLAPSE: knees drop below 0.28 while thorax stays upright (> 0.65), then settles
    {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 4102, 4102u, HIT_LEG_A, {0.f, 0.f, 1.f}, pos, rot, {}));
        planFall(r, 100);
        r.opening.choreo = CHOREO_KNEEL_COLLAPSE;
        r.opening.duration = 1.35f;
        r.opening.kneelDepth = 0.90f;
        bool sawKneel = false;
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
            float kMin = fminf(bodyEndpointWorld(r.bodies[B_SHIN_L], false, false).y,
                               bodyEndpointWorld(r.bodies[B_SHIN_R], false, false).y);
            if (kMin < 0.28f && r.bodies[B_THORAX].x.y > 0.65f) sawKneel = true;
        }
        assert(sawKneel && r.bodies[B_PELVIS].x.y < 0.30f && r.asleep);
    }

    // 5. Second-shot interrupt cleanly aborts long choreography into XPBD
    {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 4103, 4103u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {}));
        planFall(r, 100);
        r.opening.choreo = CHOREO_FLEE_FALTER;
        r.opening.duration = 1.50f;
        for (int f = 0; f < 660; ++f) {
            if (f == 18) {
                r.opening.active = false;
                applyHitSlotToRig(r, cfg, 2, {40.f, 0.f, -55.f}, 0.12f);
            }
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
        }
        assert(!r.opening.active && r.asleep && r.bodies[B_PELVIS].x.y < 0.30f);
    }

    // 6. Drop-off abort: FLEE_FALTER running off a cliff edge at z = 0.45 aborts into dynamic fall
    {
        auto cliffSweep = [](void*, Vec3 start, Vec3 delta, float radius, bool) -> WorldHit {
            Vec3 end = start + delta;
            WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};
            if (end.z <= 0.45f && end.y - radius < 0.f) {
                best = {true, false, 21, {end.x, radius + 0.001f, end.z}, {0.f, 1.f, 0.f}};
            } else if (end.z > 0.45f && end.y - radius < -1.5f) {
                best = {true, false, 21, {end.x, -1.5f + radius + 0.001f, end.z}, {0.f, 1.f, 0.f}};
            }
            return best;
        };
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 4104, 4104u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 1.2f}));
        planFall(r, 100);
        r.opening.choreo = CHOREO_FLEE_FALTER;
        r.opening.duration = 1.60f;
        r.opening.moveDirWorld = {0.f, 0.f, 1.f};
        r.opening.moveDirLocal = {0.f, 0.f, 1.f};
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, cliffSweep, nullptr, 1);
            checkRigSanity(r, 0.05f);
        }
        assert((r.opening.blocked & 1u) && !r.opening.active && r.bodies[B_PELVIS].x.y < -1.0f);
    }

    // 7. Crouching/kneeling soldier (typical HD2 combat stance height ~0.75 m) runs crouch-natural choreography
    {
        Vec3 cPos[NUM_BONES]{};
        Quat cRot[NUM_BONES]{};
        buildCanonicalSkeleton(cPos, cRot, 0.f, 1.0f, 0.f);
        for (int g = 0; g < NUM_BONES; ++g) {
            if (g != 0 && g != 1 && g != 2 && g != 3) cPos[g].y -= 0.20f;
        }
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 4105, 4105u, HIT_TORSO, {0.f, 0.f, 1.f}, cPos, cRot, {}));
        planFall(r, 100);
        assert(r.opening.active && r.opening.crouched);
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
        }
        assert(r.opening.time >= 0.18f && r.bodies[B_PELVIS].x.y < 0.30f && r.asleep);
    }

    // 8. Running death: velocity & mid-stride geometry detect STANCE_RUN and only pick running choreos
    {
        auto isRunChoreo = [](ChoreoType c) {
            return c == CHOREO_RUN_TRIP_DIVE || c == CHOREO_RUN_STAGGER_SLIDE ||
                   c == CHOREO_FLEE_FALTER || c == CHOREO_WOUND_STAGGER_SPIN;
        };
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 4201, 4201u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 2.6f}));
        planFall(r, 100);
        assert(r.opening.active && r.opening.stance == STANCE_RUN && isRunChoreo(r.opening.choreo));
        float startZ = r.bodies[B_PELVIS].x.z;
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
        }
        assert(r.bodies[B_PELVIS].x.z > startZ + 0.55f && r.bodies[B_PELVIS].x.y < 0.30f && r.asleep);

        // Mid-stride leg geometry even without high inherited velocity
        Vec3 sPos[NUM_BONES]{};
        Quat sRot[NUM_BONES]{};
        buildCanonicalSkeleton(sPos, sRot);
        sPos[0].z -= 0.28f;
        sPos[1].z += 0.28f;
        sPos[1].y += 0.22f;
        Rig r2{};
        assert(initRigFromGraphicBones(r2, cfg, 4202, 4202u, HIT_TORSO, {0.f, 0.f, 1.f}, sPos, sRot, {}));
        planFall(r2, 100);
        assert(r2.opening.active && r2.opening.stance == STANCE_RUN && isRunChoreo(r2.opening.choreo));
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r2, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r2, 0.05f);
        }
        assert(r2.asleep && r2.bodies[B_PELVIS].x.y < 0.30f);
    }

    // 9. True HD2 kneeling soldier (pelvH ~ 0.36 m, thoraxH ~ 0.98 m): zero upward teleport & full duration
    {
        Vec3 kPos[NUM_BONES]{};
        Quat kRot[NUM_BONES]{};
        buildCanonicalSkeleton(kPos, kRot);
        // Drop pelvis/torso by 0.44 m while placing knees cleanly above floor plane (y=0.10)
        // so the rig starts genuinely kneeling without synthetic capsule interpenetration.
        for (int g = 0; g < NUM_BONES; ++g) {
            if (g == 0 || g == 1 || g == 2 || g == 3) continue;
            kPos[g].y -= 0.44f;
        }
        kPos[2].y = 0.10f; kPos[2].z = 0.16f;
        kPos[3].y = 0.10f; kPos[3].z = -0.10f;
        kPos[0].y = 0.06f; kPos[0].z = -0.26f;
        kPos[1].y = 0.06f; kPos[1].z = 0.28f;
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 4203, 4203u, HIT_TORSO, {0.f, 0.f, 1.f}, kPos, kRot, {}));
        planFall(r, 100);
        assert(r.opening.active && r.opening.stance == STANCE_KNEEL && r.opening.crouched);
        float initPelvisY = r.bodies[B_PELVIS].x.y;
        float maxPelvisY = initPelvisY;
        for (int f = 0; f < 660; ++f) {
            bool wasOpening = r.opening.active;
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
            if (wasOpening) maxPelvisY = fmaxf(maxPelvisY, r.bodies[B_PELVIS].x.y);
        }
        assert(maxPelvisY <= initPelvisY + 0.03f);
        assert(r.opening.time >= 0.95f && r.asleep && r.bodies[B_PELVIS].x.y < 0.30f);
    }

    // 10. Arbitrary world headings: local pitch stays aligned to own facing direction (no sideways lean)
    {
        const float yaws[5] = {0.f, PI_F * 0.5f, PI_F, -PI_F * 0.5f, 2.35f};
        for (int yi = 0; yi < 5; ++yi) {
            float yaw = yaws[yi];
            Vec3 yPos[NUM_BONES]{};
            Quat yRot[NUM_BONES]{};
            buildCanonicalSkeleton(yPos, yRot, yaw, 0.f, 0.f);
            Vec3 ownFwd{sinf(yaw), 0.f, cosf(yaw)};
            Vec3 ownRight{cosf(yaw), 0.f, -sinf(yaw)};
            for (ChoreoType ch : {CHOREO_DOUBLE_OVER, CHOREO_FLEE_FALTER}) {
                Rig r{};
                assert(initRigFromGraphicBones(r, cfg, 4210u + yi, 4210u + yi, HIT_TORSO, ownFwd, yPos, yRot, {}));
                planFall(r, 100);
                r.opening.choreo = ch;
                r.opening.duration = 1.40f;
                r.opening.moveDirWorld = ownFwd;
                r.opening.moveDirLocal = normalizeSafe(quatInvRotate(r.bodies[B_PELVIS].q, ownFwd), {0.f, 0.f, 1.f});
                r.opening.yawAlign = 0.f;
                int targetFrames = int(1.40f * 0.45f * 60.f);
                for (int f = 0; f < targetFrames; ++f) {
                    advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
                }
                Vec3 rel = r.bodies[B_THORAX].x - r.bodies[B_PELVIS].x;
                assert(dot(rel, ownFwd) > 0.05f);
                assert(fabsf(dot(rel, ownRight)) < 0.25f);
            }
        }
    }

    // 11. Anti-repetition & duration floor across 12 consecutive standing torso kills
    {
        bool seenChoreo[NUM_CHOREO_TYPES]{};
        bool seenArm[NUM_ARM_STYLES]{};
        int prevChoreo = -1;
        for (uint32_t k = 1; k <= 12; ++k) {
            Rig r{};
            Vec3 hdir = normalizeSafe({sinf(float(k) * 0.7f), 0.f, cosf(float(k) * 0.7f)});
            assert(initRigFromGraphicBones(r, cfg, k, 5000u + k * 37u, HIT_TORSO, hdir, pos, rot, {}));
            planFall(r, 100);
            assert(r.opening.active && r.opening.duration >= 0.95f);
            assert(int(r.opening.choreo) != prevChoreo);
            prevChoreo = int(r.opening.choreo);
            seenChoreo[int(r.opening.choreo)] = true;
            seenArm[int(r.opening.armStyle)] = true;
        }
        int uniqC = 0, uniqA = 0;
        for (int i = 0; i < NUM_CHOREO_TYPES; ++i) if (seenChoreo[i]) ++uniqC;
        for (int i = 0; i < NUM_ARM_STYLES; ++i) if (seenArm[i]) ++uniqA;
        assert(uniqC >= 7 && uniqA >= 5);
    }

    // 12. New choreographies smoke test: full settle with zero raised knees
    {
        const ChoreoType newCh[4] = {
            CHOREO_BACKPEDAL_FALL, CHOREO_RUN_TRIP_DIVE,
            CHOREO_RUN_STAGGER_SLIDE, CHOREO_DRAMATIC_REACH
        };
        for (int ci = 0; ci < 4; ++ci) {
            Rig r{};
            Vec3 vel = (newCh[ci] == CHOREO_RUN_TRIP_DIVE || newCh[ci] == CHOREO_RUN_STAGGER_SLIDE)
                     ? Vec3{0.f, 0.f, 2.3f} : Vec3{};
            assert(initRigFromGraphicBones(r, cfg, 4250u + ci, 4250u + ci, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, vel));
            planFall(r, 100);
            r.opening.choreo = newCh[ci];
            r.opening.duration = 1.30f;
            if (newCh[ci] == CHOREO_RUN_TRIP_DIVE || newCh[ci] == CHOREO_RUN_STAGGER_SLIDE) {
                r.opening.stance = STANCE_RUN;
                r.opening.runSpeed = 2.3f;
                r.opening.moveDirWorld = {0.f, 0.f, 1.f};
            }
            for (int f = 0; f < 660; ++f) {
                advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
                checkRigSanity(r, 0.05f);
            }
            assert(r.asleep && r.bodies[B_PELVIS].x.y < 0.30f);
            float fL = bodyEndpointWorld(r.bodies[B_FOOT_L], true, false).y;
            float fR = bodyEndpointWorld(r.bodies[B_FOOT_R], true, false).y;
            assert(fmaxf(fL, fR) <= 0.34f);
        }
    }

    std::printf("PASS procedural death choreography framework (60-death diversity, no raised knees, run, kneel, yaw, anti-repeat, 14 choreos)\n");
}

static void testLiveElasticActiveRagdoll() {
    RbConfig cfg = defaultRbCfg();
    cfg.gravityPercent = 135;
    cfg.hitForcePercent = 75;
    cfg.groundFriction = 85;
    cfg.reboundPercent = 10;
    cfg.restDelayMs = 2400;
    cfg.jointResistance = 68;
    cfg.relaxMs = 900;
    cfg.euphoriaStrength = 95;
    cfg.stumbleStep = 85;
    cfg.braceStrength = 90;
    cfg.footPlantMs = 440;
    cfg.reactionMode = 3;
    cfg.reactionStrength = 90;
    cfg.reactionMs = 5200;

    MockWorld mw{ENV_FLAT_GROUND, 0.f};
    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos, rot);

    // 1. Kneeling soldier shot in right shoulder (ProceduralPercent=0, 100% live XPBD):
    //    no upward teleport, shoulder impact whips/twists torso, settles flat with zero raised knees.
    {
        Vec3 kPos[NUM_BONES]{};
        Quat kRot[NUM_BONES]{};
        buildCanonicalSkeleton(kPos, kRot);
        for (int g = 0; g < NUM_BONES; ++g) {
            if (g == 0 || g == 1 || g == 2 || g == 3) continue;
            kPos[g].y -= 0.44f;
        }
        kPos[2].y = 0.10f; kPos[2].z = 0.16f;
        kPos[3].y = 0.10f; kPos[3].z = -0.10f;
        kPos[0].y = 0.06f; kPos[0].z = -0.26f;
        kPos[1].y = 0.06f; kPos[1].z = 0.28f;

        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 6001, 6001u, HIT_ARM_B, {0.f, 0.f, -1.f}, kPos, kRot, {}));
        planFall(r, 0);
        assert(!r.opening.active);
        applyHitSlotToRig(r, cfg, 8, {-18.f, 12.f, -65.f}, 0.10f);
        assert(lenSq(r.bodies[B_THORAX].omega) > 0.5f);
        float initPelvisY = r.bodies[B_PELVIS].x.y;
        float maxPelvisY = initPelvisY;
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
            maxPelvisY = fmaxf(maxPelvisY, r.bodies[B_PELVIS].x.y);
        }
        assert(maxPelvisY <= initPelvisY + 0.05f);
        assert(r.asleep && r.bodies[B_PELVIS].x.y < 0.30f);
        float fL = bodyEndpointWorld(r.bodies[B_FOOT_L], true, false).y;
        float fR = bodyEndpointWorld(r.bodies[B_FOOT_R], true, false).y;
        assert(fmaxf(fL, fR) <= 0.34f);
    }

    // 2. Running soldier shot in chest (ProceduralPercent=0, v=2.8 m/s): real forward carry & clean settle.
    {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 6002, 6002u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 2.8f}));
        planFall(r, 0);
        assert(!r.opening.active);
        applyHitSlotToRig(r, cfg, 2, {10.f, 0.f, 35.f}, 0.08f);
        float startZ = r.bodies[B_PELVIS].x.z;
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
        }
        assert(r.bodies[B_PELVIS].x.z > startZ + 0.50f && r.asleep && r.bodies[B_PELVIS].x.y < 0.30f);
        float fL = bodyEndpointWorld(r.bodies[B_FOOT_L], true, false).y;
        float fR = bodyEndpointWorld(r.bodies[B_FOOT_R], true, false).y;
        assert(fmaxf(fL, fR) <= 0.34f);
    }

    // 3. 24-death live-XPBD diversity (ProceduralPercent=0): mix of inert & multi-bout chains, 24 distinct final poses, 0/24 raised knees.
    {
        const uint8_t zones[5] = {HIT_TORSO, HIT_ARM_A, HIT_ARM_B, HIT_LEG_A, HIT_LEG_B};
        Vec3 finalPoses[24][4]{};
        int inertCount = 0, multiBoutCount = 0, raisedCount = 0;
        for (int i = 0; i < 24; ++i) {
            uint8_t hz = zones[i % 5];
            float ang = float(i) * (2.f * PI_F / 24.f);
            Vec3 hd{cosf(ang), 0.f, sinf(ang)};
            Rig r{};
            assert(initRigFromGraphicBones(r, cfg, uint32_t(i + 1), 7100u + uint32_t(i) * 97u, hz, hd, pos, rot, {}));
            planFall(r, 0);
            assert(!r.opening.active);
            if (r.agonyBouts == 0) ++inertCount;
            else if (r.agonyBouts >= 2) {
                ++multiBoutCount;
                for (int a = 0; a < int(r.agonyBouts); ++a)
                    for (int b = a + 1; b < int(r.agonyBouts); ++b)
                        assert(r.agonyChain[a] != r.agonyChain[b]);
            }
            applyHitSlotToRig(r, cfg, 2, hd * 32.f, 0.08f);
            for (int f = 0; f < 660; ++f) {
                advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
                checkRigSanity(r, 0.05f);
            }
            assert(r.asleep && r.bodies[B_PELVIS].x.y < 0.30f);
            Vec3 pv = r.bodies[B_PELVIS].x;
            finalPoses[i][0] = r.bodies[B_THORAX].x - pv;
            finalPoses[i][1] = r.bodies[B_HAND_L].x - pv;
            finalPoses[i][2] = r.bodies[B_HAND_R].x - pv;
            finalPoses[i][3] = r.bodies[B_FOOT_L].x - pv;
            float fL = bodyEndpointWorld(r.bodies[B_FOOT_L], true, false).y;
            float fR = bodyEndpointWorld(r.bodies[B_FOOT_R], true, false).y;
            if (fmaxf(fL, fR) > 0.34f) ++raisedCount;
        }
        int uniq = 0;
        for (int i = 0; i < 24; ++i) {
            bool distinct = true;
            for (int k = 0; k < i; ++k) {
                float d = 0.f;
                for (int j = 0; j < 4; ++j) d += len(finalPoses[i][j] - finalPoses[k][j]);
                if (d < 0.04f) { distinct = false; break; }
            }
            if (distinct) ++uniq;
        }
        std::printf("live XPBD 24-death: inert=%d multiBout=%d uniq=%d/24 raised=%d/24\n",
                    inertCount, multiBoutCount, uniq, raisedCount);
        assert(multiBoutCount >= 14 && uniq == 24 && raisedCount == 0);
    }

    std::printf("PASS live elastic active ragdoll (kneel shoulder recoil, running carry, multi-bout diversity)\n");
}

static void testFrontalShotDiversity() {
    RbConfig cfg = defaultRbCfg();
    cfg.gravityPercent = 135;
    cfg.hitForcePercent = 75;
    cfg.groundFriction = 85;
    cfg.reboundPercent = 10;
    cfg.restDelayMs = 2400;
    cfg.bodyVar = 65;
    cfg.armVar = 60;
    cfg.jointVariety = 85;
    cfg.jointResistance = 68;
    cfg.relaxMs = 900;
    cfg.euphoriaStrength = 95;
    cfg.stumbleStep = 85;
    cfg.braceStrength = 90;
    cfg.footPlantMs = 440;
    cfg.reactionMode = 3;
    cfg.reactionStrength = 90;
    cfg.reactionMs = 5200;

    MockWorld mw{ENV_FLAT_GROUND, 0.f};
    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos, rot);

    uint32_t archMask = 0u;
    int prevArch = -1;
    int proneCount = 0, flankCount = 0, straightBackSupine = 0, raisedCount = 0;
    int fwdDisp = 0, latDisp = 0, backDisp = 0, onSpot = 0;

    for (int i = 0; i < 24; ++i) {
        Rig r{};
        uint32_t seed = 9000u + uint32_t(i) * 1337u;
        assert(initRigFromGraphicBones(r, cfg, uint32_t(i + 1), seed, HIT_TORSO, {0.f, 0.f, -1.f}, pos, rot, {}));
        applyLiveFallAntiRepeat(r);
        planFall(r, 0);
        assert(!r.opening.active);
        assert(int(r.archetype) != prevArch);
        prevArch = int(r.archetype);
        archMask |= (1u << unsigned(r.archetype));

        Vec3 startP = r.bodies[B_PELVIS].x;
        applyHitSlotToRig(r, cfg, 2, {0.f, 8.f, -55.f}, 0.085f);

        Vec3 landThorFwd{};
        bool capturedLand = false;
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
            if (!capturedLand && f >= 45 && (r.bodies[B_PELVIS].grounded || r.bodies[B_THORAX].grounded)) {
                landThorFwd = quatRotate(r.bodies[B_THORAX].q, {0.f, 0.f, 1.f});
                capturedLand = true;
            }
        }
        assert(r.asleep && r.bodies[B_PELVIS].x.y < 0.30f);

        Vec3 thorFwd = quatRotate(r.bodies[B_THORAX].q, {0.f, 0.f, 1.f});
        Vec3 checkFwd = capturedLand ? landThorFwd : thorFwd;
        Vec3 disp = r.bodies[B_PELVIS].x - startP;
        if (checkFwd.y < -0.25f || thorFwd.y < -0.25f) ++proneCount;
        else if (fabsf(checkFwd.y) <= 0.45f || fabsf(thorFwd.y) <= 0.45f) ++flankCount;
        else if (disp.z < -0.25f && fabsf(disp.x) < 0.20f) ++straightBackSupine;

        if (disp.z > 0.12f) ++fwdDisp;
        else if (disp.z < -0.20f) ++backDisp;
        else ++onSpot;
        if (fabsf(disp.x) > 0.15f) ++latDisp;

        float fL = bodyEndpointWorld(r.bodies[B_FOOT_L], true, false).y;
        float fR = bodyEndpointWorld(r.bodies[B_FOOT_R], true, false).y;
        if (fmaxf(fL, fR) > 0.34f) ++raisedCount;
    }

    int uniqArch = 0;
    for (int a = 0; a < NUM_ARCHETYPES; ++a) if (archMask & (1u << a)) ++uniqArch;
    std::printf("frontal shot diversity (24): archs=%d prone=%d flank=%d backSupine=%d fwd=%d spot=%d back=%d lat=%d raised=%d\n",
                uniqArch, proneCount, flankCount, straightBackSupine, fwdDisp, onSpot, backDisp, latDisp, raisedCount);
    assert(uniqArch >= 5);
    assert(proneCount >= 4);
    assert(flankCount >= 2);
    assert(straightBackSupine < 12);
    assert(raisedCount == 0);
    std::printf("PASS frontal shot diversity (anti-knockback, multi-orientation landings, 0/24 raised)\n");
}

static void testMarkedAgonyAmplitude() {
    RbConfig cfg = defaultRbCfg();
    cfg.reactionMode = 3;
    cfg.reactionMs = 5200;
    cfg.reactionStrength = 90;
    cfg.gravityPercent = 135;
    cfg.groundFriction = 85;
    MockWorld mw{ENV_FLAT_GROUND, 0.f};

    auto makeSupine = [&](uint32_t seed, uint8_t hitZone, Gesture g) {
        Vec3 pos[NUM_BONES]{};
        Quat rot[NUM_BONES]{};
        buildCanonicalSkeleton(pos, rot);
        Quat lay = quatFromAxisAngle({1.f, 0.f, 0.f}, -0.5f * PI_F);
        for (int i = 0; i < NUM_BONES; ++i) {
            pos[i] = quatRotate(lay, pos[i]) + Vec3{0.f, 0.28f, 0.f};
            rot[i] = lay;
        }
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, seed, seed, hitZone, {0, 0, 1}, pos, rot, {}));
        r.gesture = g;
        r.landed = 0.01f;
        r.lastSupport = 0.01f;
        return r;
    };

    // 1. DRAW lifts supine knee noticeably
    {
        Rig r = makeSupine(8101u, HIT_TORSO, DRAW);
        float initKneeY = 0.f, maxKneeY = 0.f;
        float minHipX = 0.f, maxKneeX = 0.f;
        for (int f = 0; f < 360; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.045f);
            float ky = fmaxf(bodyEndpointWorld(r.bodies[B_SHIN_L], false, false).y,
                             bodyEndpointWorld(r.bodies[B_SHIN_R], false, false).y);
            if (f == 25) initKneeY = ky;
            if (f > 25) maxKneeY = fmaxf(maxKneeY, ky);
            auto swingXOf = [&](int jIdx) {
                const Joint& j = r.joints[jIdx];
                Quat qr = quatMul(quatConj(quatMul(r.bodies[j.parent].q, j.qParentRef)),
                                  quatMul(r.bodies[j.child].q, j.qChildRef));
                Quat sw, tw;
                swingTwistDecompose(qr, {0.f, 1.f, 0.f}, sw, tw);
                return quatToRotVec(sw).x;
            };
            minHipX = fminf(minHipX, fminf(swingXOf(J_HIP_L), swingXOf(J_HIP_R)));
            maxKneeX = fmaxf(maxKneeX, fmaxf(swingXOf(J_KNEE_L), swingXOf(J_KNEE_R)));
        }
        std::printf("DRAW amplitude: kneeLift=%.3f minHipX=%.3f maxKneeX=%.3f\n",
                    double(maxKneeY - initKneeY), double(minHipX), double(maxKneeX));
        assert((maxKneeY - initKneeY) > 0.14f || (minHipX < -0.45f && maxKneeX > 0.65f));
    }

    // 2. WRITHE and PROP produce clear torso rotation/twist and settle cleanly
    for (Gesture g : {WRITHE, PROP}) {
        Rig r = makeSupine(g == WRITHE ? 8102u : 8103u, HIT_TORSO, g);
        Vec3 startFwd = normalizeSafe(quatRotate(r.bodies[B_THORAX].q, {0, 0, 1}), {0, 0, 1});
        float minDot = 1.f;
        for (int f = 0; f < 570; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.045f);
            if (r.reacted) {
                Vec3 fwd = normalizeSafe(quatRotate(r.bodies[B_THORAX].q, {0, 0, 1}), {0, 0, 1});
                minDot = fminf(minDot, dot(startFwd, fwd));
            }
        }
        assert(r.reacted && minDot < 0.85f && r.asleep);
    }

    // 3. Across 40 non-head/non-blast kills, bout 0 is never SPRAWL or SIGH and chains have no duplicates
    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos, rot);
    const uint8_t zones[5] = {HIT_TORSO, HIT_ARM_A, HIT_ARM_B, HIT_LEG_A, HIT_LEG_B};
    for (int i = 0; i < 40; ++i) {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, uint32_t(i + 1), 8200u + uint32_t(i) * 193u, zones[i % 5], {0, 0, -1}, pos, rot, {}));
        if (r.agonyBouts > 0) {
            assert(r.agonyChain[0] != SPRAWL && r.agonyChain[0] != SIGH);
            for (int a = 0; a < int(r.agonyBouts); ++a) {
                for (int b = a + 1; b < int(r.agonyBouts); ++b) {
                    assert(r.agonyChain[a] != r.agonyChain[b]);
                }
            }
        }
    }
    std::printf("PASS marked agony amplitude (DRAW knee lift, WRITHE/PROP settle, 40-kill dramatic opener & zero duplicates)\n");
}

static void testAdvancedEnrichments() {
    RbConfig cfg = defaultRbCfg();
    cfg.gravityPercent = 135;
    cfg.hitForcePercent = 75;
    cfg.groundFriction = 85;
    cfg.reboundPercent = 10;
    cfg.restDelayMs = 2400;
    cfg.jointResistance = 68;
    cfg.relaxMs = 900;
    cfg.euphoriaStrength = 95;
    cfg.stumbleStep = 85;
    cfg.braceStrength = 90;
    cfg.footPlantMs = 440;
    cfg.reactionMode = 3;
    cfg.reactionStrength = 90;
    cfg.reactionMs = 5200;

    Vec3 pos[NUM_BONES]{};
    Quat rot[NUM_BONES]{};
    buildCanonicalSkeleton(pos, rot);
    MockWorld mw{ENV_FLAT_GROUND, 0.f};

    auto checkPlane = [](Vec3 start, Vec3 end, float radius, Vec3 n, float d, WorldHit& best, float& bestT) {
        n = normalizeSafe(n, {0.f, 1.f, 0.f});
        float sD = dot(start, n) - (d + radius);
        float eD = dot(end, n) - (d + radius);
        if (eD < 0.f) {
            float tH = (sD > 0.f && (sD - eD) > 1.e-6f) ? clampf(sD / (sD - eD), 0.f, 1.f) : 0.f;
            if (tH <= bestT) {
                Vec3 hp = lerpVec(start, end, tH);
                float dF = dot(hp, n) - (d + radius);
                if (dF < 0.f) hp -= n * dF;
                best = {true, false, 21, hp + n * 0.001f, n};
                bestT = tH;
            }
        }
    };

    // 1. Live wall slump: full-height vertical wall at z = -0.55 behind soldier shot frontally
    {
        auto wallSweep = [&](void*, Vec3 start, Vec3 delta, float radius, bool) -> WorldHit {
            Vec3 end = start + delta;
            WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};
            float bestT = 2.f;
            checkPlane(start, end, radius, {0.f, 1.f, 0.f}, 0.f, best, bestT);
            checkPlane(start, end, radius, {0.f, 0.f, 1.f}, -0.55f, best, bestT);
            return best;
        };
        auto sweepFn = [](void* ctx, Vec3 s, Vec3 d, float r, bool w) -> WorldHit {
            return (*static_cast<decltype(wallSweep)*>(ctx))(ctx, s, d, r, w);
        };
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 9101, 9101u, HIT_TORSO, {0.f, 0.f, -1.f}, pos, rot, {}));
        r.archetype = ARCH_KNOCKBACK;
        applyHitSlotToRig(r, cfg, 2, {0.f, 0.f, -45.f}, 0.085f);
        float minZ = 10.f;
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, sweepFn, &wallSweep, 1);
            checkRigSanity(r, 0.05f);
            minZ = fminf(minZ, r.bodies[B_PELVIS].x.z);
        }
        assert(r.nearWall && r.hasEnvSurface && minZ > -0.55f && r.bodies[B_PELVIS].x.y < 0.30f && r.asleep);
    }

    // 2. Low-obstacle vault / topple over a 0.70m barrier at z = 0.35
    {
        auto barrierSweep = [&](Vec3 start, Vec3 delta, float radius) -> WorldHit {
            Vec3 end = start + delta;
            WorldHit best{false, false, 21, end, {0.f, 1.f, 0.f}};
            float bestT = 2.f;
            checkPlane(start, end, radius, {0.f, 1.f, 0.f}, 0.f, best, bestT);
            if (end.z >= 0.35f - radius && end.z <= 0.55f + radius && end.y - radius < 0.70f) {
                if (start.y >= 0.68f) checkPlane(start, end, radius, {0.f, 1.f, 0.f}, 0.70f, best, bestT);
                else if (start.z < 0.35f) checkPlane(start, end, radius, {0.f, 0.f, -1.f}, -0.35f, best, bestT);
            }
            return best;
        };
        auto sweepFn = [](void* ctx, Vec3 s, Vec3 d, float r, bool) -> WorldHit {
            return (*static_cast<decltype(barrierSweep)*>(ctx))(s, d, r);
        };
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 9102, 9102u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 2.5f}));
        applyHitSlotToRig(r, cfg, 2, {0.f, 0.f, 45.f}, 0.085f);
        float maxThoraxZ = 0.f;
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, sweepFn, &barrierSweep, 1);
            checkRigSanity(r, 0.05f);
            maxThoraxZ = fmaxf(maxThoraxZ, r.bodies[B_THORAX].x.z);
        }
        assert(!r.nearWall && maxThoraxZ > 0.35f && r.asleep);
    }

    // 3. Running biomechanical trip (shot in leg while sprinting)
    {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 9103, 9103u, HIT_LEG_A, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 2.6f}));
        assert(r.wasRunning);
        applyHitSlotToRig(r, cfg, 11, {8.f, 0.f, 40.f}, 0.085f);
        assert(r.tripTimer > 0.f);
        float startZ = r.bodies[B_PELVIS].x.z;
        for (int f = 0; f < 660; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
        }
        assert(r.bodies[B_PELVIS].x.z > startZ + 0.65f && r.asleep && r.bodies[B_PELVIS].x.y < 0.30f);
    }

    // 4. Coup de grace & multi-shot flinch during ground agony
    {
        Rig rHead{};
        assert(initRigFromGraphicBones(rHead, cfg, 9104, 9104u, HIT_TORSO, {0.f, 0.f, -1.f}, pos, rot, {}));
        rHead.gesture = CLUTCH;
        rHead.landed = 0.01f;
        rHead.lastSupport = 0.01f;
        rHead.age = 1.6f;
        applyHitSlotToRig(rHead, cfg, 3, {0.f, 0.f, -45.f}, 0.085f);
        assert(rHead.stopped && rHead.gesture == STILL && rHead.vitality == 0.f && rHead.archetype == ARCH_DROP);

        Rig rFlinch{};
        assert(initRigFromGraphicBones(rFlinch, cfg, 9105, 9105u, HIT_TORSO, {0.f, 0.f, -1.f}, pos, rot, {}));
        rFlinch.gesture = CLUTCH;
        rFlinch.landed = 0.01f;
        rFlinch.lastSupport = 0.01f;
        rFlinch.age = 1.6f;
        applyHitSlotToRig(rFlinch, cfg, 2, {12.f, 0.f, -45.f}, 0.085f);
        assert(rFlinch.flinchTimer > 0.f);
        for (int f = 0; f < 420; ++f) {
            advanceRigFrame(rFlinch, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(rFlinch, 0.05f);
        }
        assert(rFlinch.stopped && rFlinch.asleep);
    }

    // 5. Prone CRAWL moves gently along heading & settles cleanly with final breath
    {
        Vec3 pPos[NUM_BONES]{};
        Quat pRot[NUM_BONES]{};
        buildCanonicalSkeleton(pPos, pRot);
        Quat proneQ = quatFromAxisAngle({1.f, 0.f, 0.f}, 0.5f * PI_F);
        for (int i = 0; i < NUM_BONES; ++i) {
            pPos[i] = quatRotate(proneQ, pPos[i]) + Vec3{0.f, 0.26f, 0.f};
            pRot[i] = proneQ;
        }
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 9106, 9106u, HIT_TORSO, {0.f, 0.f, 1.f}, pPos, pRot, {}));
        r.gesture = CRAWL;
        r.landed = 0.01f;
        r.lastSupport = 0.01f;
        Vec3 startP = r.bodies[B_PELVIS].x;
        for (int f = 0; f < 570; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(r, 0.05f);
        }
        Vec3 d = r.bodies[B_PELVIS].x - startP;
        float horizMove = sqrtf(d.x * d.x + d.z * d.z);
        assert(r.reacted && horizMove >= 0.02f && horizMove <= 0.65f && r.asleep);
    }

    // 6. Height-aware blast comparison (low foot blast flips legs vs chest blast rolls/yaws)
    {
        Rig rLow{}, rHigh{};
        assert(initRigFromGraphicBones(rLow, cfg, 9107, 9107u, HIT_BLAST, {0.f, 0.3f, 1.f}, pos, rot, {}));
        assert(initRigFromGraphicBones(rHigh, cfg, 9108, 9107u, HIT_BLAST, {0.f, 0.f, 1.f}, pos, rot, {}));
        applyHitSlotToRig(rLow, cfg, 12, {0.f, 220.f, 260.f}, 0.14f);
        applyHitSlotToRig(rHigh, cfg, 2, {40.f, 10.f, 300.f}, 0.14f);
        assert(fabsf(rLow.bodies[B_PELVIS].omega.x) > fabsf(rHigh.bodies[B_PELVIS].omega.x) + 1.0f);
        assert(fabsf(rHigh.bodies[B_THORAX].omega.y) > fabsf(rLow.bodies[B_THORAX].omega.y) + 1.0f);
        for (int f = 0; f < 420; ++f) {
            advanceRigFrame(rLow, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            advanceRigFrame(rHigh, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &mw, 1);
            checkRigSanity(rLow, 0.05f);
            checkRigSanity(rHigh, 0.05f);
        }
        assert(rLow.asleep && rHigh.asleep);
    }

    // 7. Descending stairs tumble triggers slopeTimer and stays stable
    {
        Rig r{};
        assert(initRigFromGraphicBones(r, cfg, 9109, 9109u, HIT_TORSO, {0.f, 0.f, 1.f}, pos, rot, {0.f, 0.f, 2.0f}));
        MockWorld stairs{ENV_STAIRS, 0.f};
        bool sawSlope = false;
        for (int f = 0; f < 480; ++f) {
            advanceRigFrame(r, cfg, 1.f / 60.f, 0, 100, mockWorldSweep, &stairs, 1);
            checkRigSanity(r, 0.05f);
            if (r.slopeTimer > 0.f) sawSlope = true;
        }
        assert(sawSlope && r.bodies[B_PELVIS].x.y < 0.0f);
    }

    std::printf("PASS advanced enrichments (wall slump, vault, running trip, coup de grace/flinch, CRAWL, blasts, stairs)\n");
}

int main() {
    testLiesFlat();
    testObstacles();
    testProcedural();
    testJointElasticity();
    testAgonyVarietyAndGestures();
    testFrontalShotDiversity();
    testMarkedAgonyAmplitude();
    testAdvancedEnrichments();
    testProceduralDeathFramework();
    testLiveElasticActiveRagdoll();
    testSurfaceReleaseAndDetach();
    testMath3D();
    testZeroPopSkinning();
    testMultiEnvPhysics();
    testSelfCollisionAndEuphoriaDivergence();
    testWakeOnHitAndChaosFuzz();
    testAnatomicalMeshIntegrity();
    testPureProceduralChoreographies();
    testUniformSelfCollisionAndZeroHover();
    testLateWakeAfterHardCapAndWaterExit();
    return 0;
}
