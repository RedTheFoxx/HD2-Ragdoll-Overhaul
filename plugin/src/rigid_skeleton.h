#pragma once
#include "math3d.h"

namespace rb {

constexpr int NUM_BODIES = 17;
constexpr int NUM_JOINTS = 16;
constexpr int NUM_BONES  = 23;
constexpr int NUM_PROBES = 30;
constexpr int MAX_CONTACTS = 32;

// Game's 23 graphical skeleton frames (0x816d18 order):
//  0:u(FootL)  1:q(FootR)  2:t(ShinL)  3:p(ShinR)  4:e(ChestTop) 5:f1(Neck) 6:f(Head)
//  7:d1(UpLumbar) 8:d(Thorax) 9:b(PelvisLumbar) 10:s(ThighL) 11:o(ThighR)
//  12:c1(Lumbar1) 13:c(Lumbar2) 14:g(ClavR) 15:k(ClavL) 16:h(UArmR) 17:l(UArmL)
//  18:i(FArmR) 19:m(FArmL) 20:j(HandR) 21:n(HandL) 22:a(Pelvis)
constexpr int BONE_TOPO_ORDER[NUM_BONES] = {
    22, 9, 12, 13, 7, 8, 4, 5, 6,
    15, 17, 19, 21,
    14, 16, 18, 20,
    10, 2, 0,
    11, 3, 1
};

enum BodyId : uint8_t {
    B_PELVIS  = 0,
    B_ABDOMEN = 1,
    B_THORAX  = 2,
    B_NECK    = 3,
    B_HEAD    = 4,
    B_UARM_L  = 5,
    B_FARM_L  = 6,
    B_HAND_L  = 7,
    B_UARM_R  = 8,
    B_FARM_R  = 9,
    B_HAND_R  = 10,
    B_THIGH_L = 11,
    B_SHIN_L  = 12,
    B_FOOT_L  = 13,
    B_THIGH_R = 14,
    B_SHIN_R  = 15,
    B_FOOT_R  = 16
};

enum JointId : uint8_t {
    J_SPINE_LOW = 0,   // PELVIS -> ABDOMEN
    J_SPINE_MID = 1,   // ABDOMEN -> THORAX
    J_NECK      = 2,   // THORAX -> NECK
    J_HEAD      = 3,   // NECK -> HEAD
    J_SHLDR_L   = 4,   // THORAX -> UARM_L
    J_ELBOW_L   = 5,   // UARM_L -> FARM_L
    J_WRIST_L   = 6,   // FARM_L -> HAND_L
    J_SHLDR_R   = 7,   // THORAX -> UARM_R
    J_ELBOW_R   = 8,   // UARM_R -> FARM_R
    J_WRIST_R   = 9,   // FARM_R -> HAND_R
    J_HIP_L     = 10,  // PELVIS -> THIGH_L
    J_KNEE_L    = 11,  // THIGH_L -> SHIN_L
    J_ANKLE_L   = 12,  // SHIN_L -> FOOT_L
    J_HIP_R     = 13,  // PELVIS -> THIGH_R
    J_KNEE_R    = 14,  // THIGH_R -> SHIN_R
    J_ANKLE_R   = 15   // SHIN_R -> FOOT_R
};

enum HitZone : uint8_t {
    HIT_UNKNOWN = 0,
    HIT_HEAD    = 1,
    HIT_TORSO   = 2,
    HIT_ARM_A   = 3,   // L side (points 5,6)
    HIT_ARM_B   = 4,   // R side (points 8,9)
    HIT_LEG_A   = 5,   // L side (points 11,12)
    HIT_LEG_B   = 6,   // R side (points 14,15)
    HIT_BLAST   = 7
};

enum Archetype : uint8_t {
    ARCH_DROP       = 0,  // Instant slack collapse (e.g. head hit)
    ARCH_STAGGER    = 1,  // Stagger / protective step attempt before giving way
    ARCH_KNEE       = 2,  // Asymmetric knee fold & torso forward pitch
    ARCH_SPIN       = 3,  // Upper-body twist with trailing arm swing
    ARCH_FOLD       = 4,  // Midsection fold / slump
    ARCH_BLAST      = 5,  // High-energy aerodynamic limb spread + brief curl
    ARCH_SIDE_SLUMP = 6,  // Lateral buckle onto left/right flank
    ARCH_FACEPLANT  = 7,  // Forward pitch / lunge onto hands & chest
    ARCH_KNOCKBACK  = 8   // Classic heavy backward knockback with asymmetric shoulder twist
};
constexpr int NUM_ARCHETYPES = 9;

struct RbConfig {
    int gravityPercent;    // 80..250 (100 = -9.81 m/s^2)
    int reboundPercent;    // 0..100
    int groundFriction;    // 0..100
    int inertiaPercent;    // 50..150
    int hitForcePercent;   // 20..120
    int bodyVar;           // 0..100
    int armVar;            // 0..100
    int jointVariety;      // 0..100
    int restDelayMs;       // 1000..4500
    int jointResistance;   // 0..100
    int relaxMs;           // 100..1500
    int gripStrength;      // 0..100
    int gripMs;            // 100..1500
    int euphoriaStrength;  // 0..100
    int stumbleStep;       // 0..100
    int braceStrength;     // 0..100
    int footPlantMs;       // 0..600
    int selfCollision;     // 0..1
    int reactionMode;      // 0..3
    int reactionStrength;  // 0..100
    int reactionMs;        // 350..5500
    int motionCarry;       // 0..100
};

struct RigidBody {
    Vec3 x, prevX, renderX, v, omega;
    Quat q, prevQ, renderQ;
    float mass, invMass, radius, selfRadius, boundR;
    Vec3 invILocal;
    Vec3 proxLocal, distLocal;
    bool grounded;
    bool selfTouched;
};

struct Joint {
    uint8_t parent, child;
    Vec3 rParent, rChild;
    Quat qParentRef, qChildRef;
    float swingXMin, swingXMax;
    float swingZMin, swingZMax;
    float twistMin, twistMax;
    float softXMin, softXMax;
    float softZMin, softZMax;
    float softTwistMin, softTwistMax;
    float elasticStiffness;
    float elasticMaxTorque;
    bool  shoulderCouple;
    float damping;
    float initSlack;

    // Set every substep by biomechanical controller:
    Quat targetRelQ;
    float motorStiffness;
    float motorMaxTorque;
    bool motorActive;

    // XPBD per-substep Lagrange multipliers:
    Vec3 lambdaPos;
    Vec3 lambdaLimit;
    Vec3 lambdaElastic;
    Vec3 lambdaMotor;
};

struct ProbeState {
    uint8_t bodyId;
    bool checkWater;
    bool inContact;
    float radius;
    float muS, muD;
    float snagTimer;
    float detachTimer;
    Vec3 localOffset;
    Vec3 safePos;
    Vec3 normal;
};

struct WorldContact {
    uint8_t bodyId;
    Vec3 localAnchor;
    Vec3 planePoint;
    Vec3 normal;
    float restitution;
    float muS, muD;
    float lambdaN;
    Vec3 lambdaT;
};

struct GripState {
    int handBody;     // 0 = unused, B_HAND_L (7) or B_HAND_R (10)
    Vec3 localAnchor;
    Vec3 anchor;
    Vec3 normal;
    float elapsed, lost, maxForce;
    bool spent;
    Vec3 lambda;
};

struct SelfCollisionPair {
    uint8_t a, b;
};

// Non-adjacent capsule pairs covering uniform jacket/coat/trouser clearance without shoulder/hip pinching.
constexpr SelfCollisionPair SELF_COLLISION_PAIRS[] = {
    // Head vs forearms/hands/legs
    {B_HEAD, B_FARM_L}, {B_HEAD, B_HAND_L},
    {B_HEAD, B_FARM_R}, {B_HEAD, B_HAND_R},
    {B_HEAD, B_THIGH_L}, {B_HEAD, B_SHIN_L}, {B_HEAD, B_FOOT_L},
    {B_HEAD, B_THIGH_R}, {B_HEAD, B_SHIN_R}, {B_HEAD, B_FOOT_R},
    // Neck/collar vs forearms/hands/shins/feet
    {B_NECK, B_FARM_L}, {B_NECK, B_HAND_L},
    {B_NECK, B_FARM_R}, {B_NECK, B_HAND_R},
    {B_NECK, B_SHIN_L}, {B_NECK, B_FOOT_L},
    {B_NECK, B_SHIN_R}, {B_NECK, B_FOOT_R},
    // Pelvis vs arms/hands/shins/feet
    {B_PELVIS, B_UARM_L}, {B_PELVIS, B_FARM_L}, {B_PELVIS, B_HAND_L},
    {B_PELVIS, B_UARM_R}, {B_PELVIS, B_FARM_R}, {B_PELVIS, B_HAND_R},
    {B_PELVIS, B_SHIN_L}, {B_PELVIS, B_FOOT_L},
    {B_PELVIS, B_SHIN_R}, {B_PELVIS, B_FOOT_R},
    // Abdomen vs arms/hands/shins/feet (exclude adjacent B_THIGH sockets which overlap pelvis anatomy)
    {B_ABDOMEN, B_UARM_L}, {B_ABDOMEN, B_FARM_L}, {B_ABDOMEN, B_HAND_L},
    {B_ABDOMEN, B_UARM_R}, {B_ABDOMEN, B_FARM_R}, {B_ABDOMEN, B_HAND_R},
    {B_ABDOMEN, B_SHIN_L}, {B_ABDOMEN, B_FOOT_L},
    {B_ABDOMEN, B_SHIN_R}, {B_ABDOMEN, B_FOOT_R},
    // Thorax vs forearms/hands/legs
    {B_THORAX, B_FARM_L}, {B_THORAX, B_HAND_L},
    {B_THORAX, B_FARM_R}, {B_THORAX, B_HAND_R},
    {B_THORAX, B_THIGH_L}, {B_THORAX, B_SHIN_L}, {B_THORAX, B_FOOT_L},
    {B_THORAX, B_THIGH_R}, {B_THORAX, B_SHIN_R}, {B_THORAX, B_FOOT_R},
    // Same-arm hand vs upper arm
    {B_UARM_L, B_HAND_L}, {B_UARM_R, B_HAND_R},
    // Left arm vs Right arm
    {B_UARM_L, B_UARM_R}, {B_UARM_L, B_FARM_R}, {B_UARM_L, B_HAND_R},
    {B_FARM_L, B_UARM_R}, {B_FARM_L, B_FARM_R}, {B_FARM_L, B_HAND_R},
    {B_HAND_L, B_UARM_R}, {B_HAND_L, B_FARM_R}, {B_HAND_L, B_HAND_R},
    // Left arm vs Legs (including boots)
    {B_UARM_L, B_THIGH_L}, {B_UARM_L, B_SHIN_L}, {B_UARM_L, B_FOOT_L},
    {B_UARM_L, B_THIGH_R}, {B_UARM_L, B_SHIN_R}, {B_UARM_L, B_FOOT_R},
    {B_FARM_L, B_THIGH_L}, {B_FARM_L, B_SHIN_L}, {B_FARM_L, B_FOOT_L},
    {B_FARM_L, B_THIGH_R}, {B_FARM_L, B_SHIN_R}, {B_FARM_L, B_FOOT_R},
    {B_HAND_L, B_THIGH_L}, {B_HAND_L, B_SHIN_L}, {B_HAND_L, B_FOOT_L},
    {B_HAND_L, B_THIGH_R}, {B_HAND_L, B_SHIN_R}, {B_HAND_L, B_FOOT_R},
    // Right arm vs Legs (including boots)
    {B_UARM_R, B_THIGH_L}, {B_UARM_R, B_SHIN_L}, {B_UARM_R, B_FOOT_L},
    {B_UARM_R, B_THIGH_R}, {B_UARM_R, B_SHIN_R}, {B_UARM_R, B_FOOT_R},
    {B_FARM_R, B_THIGH_L}, {B_FARM_R, B_SHIN_L}, {B_FARM_R, B_FOOT_L},
    {B_FARM_R, B_THIGH_R}, {B_FARM_R, B_SHIN_R}, {B_FARM_R, B_FOOT_R},
    {B_HAND_R, B_THIGH_L}, {B_HAND_R, B_SHIN_L}, {B_HAND_R, B_FOOT_L},
    {B_HAND_R, B_THIGH_R}, {B_HAND_R, B_SHIN_R}, {B_HAND_R, B_FOOT_R},
    // Left leg vs Right leg
    {B_THIGH_L, B_THIGH_R}, {B_THIGH_L, B_SHIN_R}, {B_THIGH_L, B_FOOT_R},
    {B_SHIN_L, B_THIGH_R},  {B_SHIN_L, B_SHIN_R},  {B_SHIN_L, B_FOOT_R},
    {B_FOOT_L, B_THIGH_R},  {B_FOOT_L, B_SHIN_R},  {B_FOOT_L, B_FOOT_R}
};

constexpr int NUM_SELF_COLLISION_PAIRS = int(sizeof(SELF_COLLISION_PAIRS) / sizeof(SELF_COLLISION_PAIRS[0]));
static_assert(NUM_SELF_COLLISION_PAIRS == 104);

enum Gesture : uint8_t {
    STILL = 0, ROLL = 1, DRAW = 2, CLENCH = 3,
    FLEX = 4, EXTEND = 5, CURL = 6, CLUTCH = 7,
    SPRAWL = 8, SIGH = 9, REACH = 10,
    WRITHE = 11, PROP = 12, CRAWL = 13
};
constexpr int NUM_GESTURES = 14;

enum ChoreoType : uint8_t {
    CHOREO_INSTANT_DROP       = 0,
    CHOREO_STUMBLE_STEPS      = 1,
    CHOREO_KNEEL_COLLAPSE     = 2,
    CHOREO_FLEE_FALTER        = 3,
    CHOREO_WALL_SLIDE         = 4,
    CHOREO_WOUND_STAGGER_SPIN = 5,
    CHOREO_DOUBLE_OVER        = 6,
    CHOREO_BRACE_AND_TOPPLE   = 7,
    CHOREO_LIMP_COLLAPSE      = 8,
    CHOREO_BLAST_FLING        = 9,
    CHOREO_BACKPEDAL_FALL     = 10,
    CHOREO_RUN_TRIP_DIVE      = 11,
    CHOREO_RUN_STAGGER_SLIDE  = 12,
    CHOREO_DRAMATIC_REACH     = 13
};
constexpr int NUM_CHOREO_TYPES = 14;

enum ArmStyle : uint8_t {
    ARMS_WOUND_ONE     = 0,
    ARMS_WOUND_BOTH    = 1,
    ARMS_BALANCE_FLAIL = 2,
    ARMS_REACH_GROUND  = 3,
    ARMS_LIMP_DROP     = 4,
    ARMS_REACH_OUT     = 5
};
constexpr int NUM_ARM_STYLES = 6;

enum Stance : uint8_t {
    STANCE_STAND  = 0,
    STANCE_CROUCH = 1,
    STANCE_KNEEL  = 2,
    STANCE_RUN    = 3
};

struct Opening {
    unsigned blocked, supported;
    bool guided;
    Quat goal[NUM_BODIES];
    bool active;
    unsigned variant;
    float time, duration;
    Vec3 dir,x[NUM_BODIES],v[NUM_BODIES],w[NUM_BODIES];
    Quat q[NUM_BODIES];

    ChoreoType choreo;
    ArmStyle armStyle;
    uint8_t headStyle;
    uint8_t stepCount;
    uint8_t finishStyle;
    bool envProbed;
    bool hasWall;
    bool crouched;
    Stance stance;
    float runSpeed;
    float yawAlign;
    Vec3 wallPoint;
    Vec3 wallNormal;
    Vec3 moveDirWorld;
    Vec3 moveDirLocal;
    Vec3 rootDisp;
    float wallDist;
    float turnTotal;
    float leanSide;
    float tempoSkew;
    float tremorPhase;
    float tremorFreq;
    float strideLen;
    float kneelDepth;
    float groundY;
    Quat initRelQ[NUM_JOINTS];
};
struct Rig {
    Opening opening;
    Gesture gesture;
    float landed, lastSupport;
    uint8_t bout;                 // 1..4 = contraction in progress, 0 = none yet
    bool agonyActive;             // true while groundMotion is actively contracting this substep
    Vec3 rollStartFwd;            // thorax forward vector captured at start of bout 0
    Quat rest[NUM_JOINTS];        // pose the current contraction releases back to

    Quat initRelQ[NUM_JOINTS];    // combat stance at t=0 for decaying elastic posture spring
    uint8_t plannedGesture;       // gesture planned at init/planFall (to detect explicit test overrides)
    uint8_t agonyChain[4];        // up to 4 distinct chained situational ground micro-gestures
    uint8_t agonyBouts;           // 0 = inert after landing, 1..4 = cumulative dying bouts
    uint8_t reflexWound;          // 0 = brace/flail, 1 = 1-hand wound clutch, 2 = 2-hand clutch
    uint8_t reflexSpine;          // 0 = recoil/arch back, 1 = hunch/fold, 2 = twist to wound, 3 = side slump
    uint8_t fallStyle;            // 0..3: finish/topple direction bias (0=fwd, 1=left, 2=right, 3=diag)
    uint8_t armReflex;            // 0..4: upper-body fall response silhouette
    float vitality;               // 0.0 = instant dead/limp, 0.45..1.0 = active elastic resistance
    float breathPhase;            // phase for subtle continuous living breathing/tremor micro-layer

    float initPelvisY;            // initial pelvis Y
    float initFootY;              // initial ground/foot reference Y for stair drop detection
    float slopeTimer;             // active tumble relaxation window on steep slopes / stairs
    float tripTimer;              // brief stance-foot brake window for running trip & tumble
    uint8_t tripFoot;             // 0 = L, 1 = R
    bool wasRunning;              // true if soldier started moving briskly or mid-stride
    uint8_t impactTier;           // 0 = light/SMG, 1 = standard rifle, 2 = heavy/shotgun/MG
    float flinchTimer;            // short recoil spasm when shot again during agony
    bool wallProbed;
    bool nearWall;                // full-height wall detected within ~1.10m at fall start
    Vec3 wallPoint;
    Vec3 wallNormal;
    float wallDist;
    bool hasEnvSurface;           // nearby wall/crate surface for environmental agony reach
    Vec3 envSurfacePos;
    Vec3 envSurfaceNormal;
    float headRestTurn;           // seeded asymmetric head loll for final breath / rest
    float wristRestCurl[2];       // seeded asymmetric wrist rest angles
    float ankleRestTilt[2];       // seeded asymmetric ankle relaxation

    RigidBody bodies[NUM_BODIES];
    Joint joints[NUM_JOINTS];
    ProbeState probes[NUM_PROBES];
    WorldContact contacts[MAX_CONTACTS];
    int numContacts;
    Quat boneBindOffset[NUM_BONES];
    bool relaxHelperBind[NUM_BONES];
    Vec3 pelvisBoneOffsetLocal;

    uint32_t id;
    uint32_t seed;
    uint32_t pattern;
    uint8_t hitZone;
    uint8_t archetype;
    float asymmetry;
    Vec3 hitDir;

    float age;
    float lastWakeAge;
    float accum;
    uint32_t substepCount;
    uint32_t colCounter;
    float sleepAccum;
    float hangTimer;
    float timeSinceCol;
    float waterSurfaceY;
    bool inWater;
    bool asleep;
    bool wokenFromSleep;
    bool pendingThud;
    bool thudPlayed;

    GripState grip;
    float braceHeld[2];
    bool stepActive;
    uint8_t stepLeg;   // 0 = L, 1 = R
    uint8_t stepCount;
    float stepTimer;
    float choreographyDur;
    bool reacted;
    bool stopped;
    float selfSlack[NUM_SELF_COLLISION_PAIRS];

    uint32_t selfContactCount;
    uint32_t worldContactCount;
};

inline uint8_t classifyHitMask(uint32_t mask) {
    if (mask & 0x4000u) return HIT_BLAST;
    if (mask & 1u) return HIT_HEAD;
    if (mask & 16u) return HIT_LEG_A;
    if (mask & 32u) return HIT_LEG_B;
    if (mask & 2u) return HIT_ARM_A;
    if (mask & 4u) return HIT_ARM_B;
    if (mask & 8u) return HIT_TORSO;
    return HIT_UNKNOWN;
}

inline int nativePointToBody(int ptIdx) {
    switch (ptIdx) {
        case 0: return B_PELVIS;
        case 1: return B_ABDOMEN;
        case 2: return B_THORAX;
        case 3: return B_HEAD;
        case 4:
        case 5: return B_UARM_L;
        case 6: return B_FARM_L;
        case 7:
        case 8: return B_UARM_R;
        case 9: return B_FARM_R;
        case 10:
        case 11: return B_THIGH_L;
        case 12: return B_SHIN_L;
        case 13:
        case 14: return B_THIGH_R;
        case 15: return B_SHIN_R;
        default: return B_THORAX;
    }
}

inline Quat computeGraphicBoneDriveRot(const Rig& rig, int boneIdx, bool useRender) {
    auto bodyQ = [&](int id) {
        return useRender ? rig.bodies[id].renderQ : rig.bodies[id].q;
    };
    switch (boneIdx) {
        case 22: return bodyQ(B_PELVIS);   // a
        case 9:  return quatSlerp(bodyQ(B_PELVIS), bodyQ(B_ABDOMEN), 0.35f);  // b
        case 12: return quatSlerp(bodyQ(B_PELVIS), bodyQ(B_ABDOMEN), 0.70f);  // c1
        case 13: return bodyQ(B_ABDOMEN);                                     // c
        case 7:  return quatSlerp(bodyQ(B_ABDOMEN), bodyQ(B_THORAX), 0.65f);  // d1
        case 8:
        case 14:
        case 15: return bodyQ(B_THORAX);   // d, g, k (places shoulder pivots at exact physics coords!)
        case 4:  return bodyQ(B_NECK);     // e (rotates neck->head around e)
        case 5:
        case 6:  return bodyQ(B_HEAD);     // f1, f
        case 17: return bodyQ(B_UARM_L);   // l
        case 19: return bodyQ(B_FARM_L);   // m
        case 21: return bodyQ(B_HAND_L);   // n
        case 16: return bodyQ(B_UARM_R);   // h
        case 18: return bodyQ(B_FARM_R);   // i
        case 20: return bodyQ(B_HAND_R);   // j
        case 10: return bodyQ(B_THIGH_L);  // s
        case 2:  return bodyQ(B_SHIN_L);   // t
        case 0:  return bodyQ(B_FOOT_L);   // u
        case 11: return bodyQ(B_THIGH_R);  // o
        case 3:  return bodyQ(B_SHIN_R);   // p
        case 1:  return bodyQ(B_FOOT_R);   // q
        default: return bodyQ(B_PELVIS);
    }
}

inline Quat computeGraphicBoneWorldRot(const Rig& rig, int boneIdx, bool useRender) {
    return quatNormalize(quatMul(computeGraphicBoneDriveRot(rig, boneIdx, useRender),
                                 rig.boneBindOffset[boneIdx]));
}

inline Vec3 bodyEndpointWorld(const RigidBody& b, bool distal, bool useRender) {
    Vec3 x = useRender ? b.renderX : b.x;
    Quat q = useRender ? b.renderQ : b.q;
    return x + quatRotate(q, distal ? b.distLocal : b.proxLocal);
}

inline uint8_t selectInitialArchetype(uint32_t seed, uint8_t hitZone, bool standing) {
    if (hitZone == HIT_HEAD) return ARCH_DROP;
    if (hitZone == HIT_BLAST) return ARCH_BLAST;
    uint32_t h = (seed ^ 0x517cc1b7u) * 0x9e3779b9u;
    h ^= h >> 16;
    h *= 0x85ebca6bu;
    h ^= h >> 13;
    XorRng r{h | 1u};
    float u = r.unit01();
    if (!standing) {
        if (u < 0.24f) return ARCH_FOLD;
        if (u < 0.46f) return ARCH_SIDE_SLUMP;
        if (u < 0.66f) return ARCH_SPIN;
        if (u < 0.80f) return ARCH_FACEPLANT;
        if (u < 0.90f) return ARCH_KNEE;
        return ARCH_KNOCKBACK;
    }
    if (hitZone == HIT_LEG_A || hitZone == HIT_LEG_B) {
        if (u < 0.30f) return ARCH_KNEE;
        if (u < 0.54f) return ARCH_SIDE_SLUMP;
        if (u < 0.72f) return ARCH_FACEPLANT;
        if (u < 0.86f) return ARCH_STAGGER;
        return ARCH_SPIN;
    }
    if (hitZone == HIT_ARM_A || hitZone == HIT_ARM_B) {
        if (u < 0.32f) return ARCH_SPIN;
        if (u < 0.54f) return ARCH_SIDE_SLUMP;
        if (u < 0.70f) return ARCH_STAGGER;
        if (u < 0.85f) return ARCH_FOLD;
        return ARCH_KNOCKBACK;
    }
    if (u < 0.16f) return ARCH_STAGGER;
    if (u < 0.32f) return ARCH_KNEE;
    if (u < 0.47f) return ARCH_SPIN;
    if (u < 0.62f) return ARCH_FOLD;
    if (u < 0.77f) return ARCH_SIDE_SLUMP;
    if (u < 0.90f) return ARCH_FACEPLANT;
    return ARCH_KNOCKBACK;
}

inline void makeCapsuleBody(RigidBody& b, Vec3 proxWorld, Vec3 distWorld, Quat qWorld,
                            float mass, float radius, float selfRadius, float minSpan) {
    Vec3 span = distWorld - proxWorld;
    float length = len(span);
    if (length < minSpan) length = minSpan;
    float half = 0.5f * length;
    Vec3 axis = normalizeSafe(span, quatRotate(qWorld, {0.f, 1.f, 0.f}));
    Vec3 center = proxWorld + axis * half;
    Vec3 proxWorldFixed = center - axis * half;
    Vec3 distWorldFixed = center + axis * half;

    b.x = center;
    b.prevX = center;
    b.renderX = center;
    b.v = {};
    b.omega = {};
    b.q = quatNormalize(qWorld);
    b.prevQ = b.q;
    b.renderQ = b.q;
    b.mass = mass;
    b.invMass = mass > 0.f ? (1.f / mass) : 0.f;
    b.radius = radius;
    b.selfRadius = selfRadius;
    b.boundR = half + selfRadius;
    b.proxLocal = quatInvRotate(b.q, proxWorldFixed - center);
    b.distLocal = quatInvRotate(b.q, distWorldFixed - center);

    float iTrans = mass * (length * length / 12.f + radius * radius * 0.25f);
    float iAxial = mass * (radius * radius * 0.5f);
    float minITrans = mass * 0.0040f;
    float minIAxial = mass * 0.0035f;
    if (iTrans < minITrans) iTrans = minITrans;
    if (iAxial < minIAxial) iAxial = minIAxial;
    Vec3 spanLoc = b.distLocal - b.proxLocal;
    if (fabsf(spanLoc.x) >= fabsf(spanLoc.y) && fabsf(spanLoc.x) >= fabsf(spanLoc.z)) {
        b.invILocal = {1.f / iAxial, 1.f / iTrans, 1.f / iTrans};
    } else if (fabsf(spanLoc.z) >= fabsf(spanLoc.y)) {
        b.invILocal = {1.f / iTrans, 1.f / iTrans, 1.f / iAxial};
    } else {
        b.invILocal = {1.f / iTrans, 1.f / iAxial, 1.f / iTrans};
    }
    b.grounded = false;
    b.selfTouched = false;
}

inline void initJoint(Rig& rig, int idx, uint8_t parent, uint8_t child, Vec3 pivotWorld,
                      Quat qParentRef, Quat qChildRef,
                      float xMinDeg, float xMaxDeg, float zMinDeg, float zMaxDeg,
                      float twMinDeg, float twMaxDeg, bool isHinge, float damping,
                      uint32_t seed, int varietyPct) {
    Joint& j = rig.joints[idx];
    const RigidBody& p = rig.bodies[parent];
    const RigidBody& c = rig.bodies[child];
    j.parent = parent;
    j.child = child;
    j.rParent = quatInvRotate(p.q, pivotWorld - p.x);
    j.rChild = quatInvRotate(c.q, pivotWorld - c.x);
    j.qParentRef = quatNormalize(qParentRef);
    j.qChildRef = quatNormalize(qChildRef);
    j.damping = damping;

    float v = clampf(varietyPct * 0.01f, 0.f, 1.f);
    XorRng r{(seed ^ uint32_t((idx + 17) * 0x9e3779b9u)) | 1u};
    auto jv = [&](float deg, float spread) {
        return deg * (1.f + r.signedUnit() * spread * v) * DEG2RAD;
    };
    j.swingXMin = jv(xMinDeg, isHinge ? 0.05f : 0.14f);
    j.swingXMax = jv(xMaxDeg, isHinge ? 0.05f : 0.14f);
    j.swingZMin = jv(zMinDeg, isHinge ? 0.05f : 0.14f);
    j.swingZMax = jv(zMaxDeg, isHinge ? 0.05f : 0.14f);
    j.twistMin  = jv(twMinDeg, 0.12f);
    j.twistMax  = jv(twMaxDeg, 0.12f);
    if (j.swingXMin > j.swingXMax) { float m = 0.5f * (j.swingXMin + j.swingXMax); j.swingXMin = j.swingXMax = m; }
    if (j.swingZMin > j.swingZMax) { float m = 0.5f * (j.swingZMin + j.swingZMax); j.swingZMin = j.swingZMax = m; }
    if (j.twistMin > j.twistMax)   { float m = 0.5f * (j.twistMin + j.twistMax);   j.twistMin = j.twistMax = m; }
    j.softXMin = j.swingXMin;
    j.softXMax = j.swingXMax;
    j.softZMin = j.swingZMin;
    j.softZMax = j.swingZMax;
    j.softTwistMin = j.twistMin;
    j.softTwistMax = j.twistMax;
    j.elasticStiffness = 0.f;
    j.elasticMaxTorque = 0.f;
    j.shoulderCouple = false;

    // Measure any extreme initial animation pose overshoot so initial frames gently relax.
    Quat qJA = quatMul(p.q, j.qParentRef);
    Quat qJB = quatMul(c.q, j.qChildRef);
    Quat qRel = quatMul(quatConj(qJA), qJB);
    Quat qSwing, qTwist;
    swingTwistDecompose(qRel, {0.f, 1.f, 0.f}, qSwing, qTwist);
    Vec3 sw = quatToRotVec(qSwing);
    float tw = 2.f * atan2f(clampf(qTwist.y, -1.f, 1.f), clampf(qTwist.w, -1.f, 1.f));
    float ov = 0.f;
    if (sw.x < j.swingXMin) ov = fmaxf(ov, j.swingXMin - sw.x);
    if (sw.x > j.swingXMax) ov = fmaxf(ov, sw.x - j.swingXMax);
    if (sw.z < j.swingZMin) ov = fmaxf(ov, j.swingZMin - sw.z);
    if (sw.z > j.swingZMax) ov = fmaxf(ov, sw.z - j.swingZMax);
    if (tw < j.twistMin)    ov = fmaxf(ov, j.twistMin - tw);
    if (tw > j.twistMax)    ov = fmaxf(ov, tw - j.twistMax);
    j.initSlack = clampf(ov + 0.02f, 0.f, 0.75f);

    j.targetRelQ = quatIdentity();
    j.motorStiffness = 0.f;
    j.motorMaxTorque = 0.f;
    j.motorActive = false;
    j.lambdaPos = {};
    j.lambdaLimit = {};
    j.lambdaElastic = {};
    j.lambdaMotor = {};
}

inline void setJointElasticity(Joint& j, float fracXLo, float fracXHi,
                               float fracZLo, float fracZHi, float fracTw,
                               float stiff, float maxTorq, bool couple = false) {
    float midX = 0.5f * (j.swingXMin + j.swingXMax);
    float spanX = j.swingXMax - j.swingXMin;
    j.softXMin = fminf(j.swingXMin + fracXLo * spanX, midX);
    j.softXMax = fmaxf(j.swingXMax - fracXHi * spanX, midX);

    float midZ = 0.5f * (j.swingZMin + j.swingZMax);
    float spanZ = j.swingZMax - j.swingZMin;
    j.softZMin = fminf(j.swingZMin + fracZLo * spanZ, midZ);
    j.softZMax = fmaxf(j.swingZMax - fracZHi * spanZ, midZ);

    float midT = 0.5f * (j.twistMin + j.twistMax);
    float spanT = j.twistMax - j.twistMin;
    j.softTwistMin = fminf(j.twistMin + fracTw * spanT, midT);
    j.softTwistMax = fmaxf(j.twistMax - fracTw * spanT, midT);

    j.elasticStiffness = stiff;
    j.elasticMaxTorque = maxTorq;
    j.shoulderCouple = couple;
}

inline void addProbe(Rig& rig, int idx, uint8_t bodyId, Vec3 worldPos, float radius,
                     const RbConfig& cfg, bool checkWater = false) {
    ProbeState& pr = rig.probes[idx];
    const RigidBody& b = rig.bodies[bodyId];
    pr.bodyId = bodyId;
    pr.checkWater = checkWater;
    pr.inContact = false;
    pr.radius = radius;
    float fric = clampf(cfg.groundFriction * 0.01f, 0.f, 1.f);
    pr.muS = 0.55f + 0.45f * fric;
    pr.muD = 0.45f + 0.40f * fric;
    pr.snagTimer = 0.f;
    pr.detachTimer = 0.f;
    pr.localOffset = quatInvRotate(b.q, worldPos - b.x);
    pr.safePos = worldPos;
    pr.normal = {0.f, 1.f, 0.f};
}

struct LiveReflexHistory {
    uint8_t lastFirstGestures[2] = {255, 255};
    uint8_t gestureHistCount = 0;
    uint8_t lastArchetypes[2] = {255, 255};
    uint8_t archHistCount = 0;
    uint8_t lastFallStyles[2] = {255, 255};
    uint8_t styleHistCount = 0;
};

inline LiveReflexHistory& liveReflexHistory() {
    static LiveReflexHistory h{};
    return h;
}

inline void applyArchetypeInitVel(Rig& rig, bool hasHybridAngVel) {
    if (hasHybridAngVel) return;
    float sideSign = (rig.hitZone == HIT_ARM_A || rig.hitZone == HIT_LEG_A) ? -1.f
                   : (rig.hitZone == HIT_ARM_B || rig.hitZone == HIT_LEG_B) ?  1.f
                   : (rig.asymmetry >= 0.f ? 1.f : -1.f);
    if (rig.archetype == ARCH_SPIN) {
        rig.bodies[B_THORAX].omega.y  = clampf(rig.bodies[B_THORAX].omega.y  + sideSign * 2.6f, -12.f, 12.f);
        rig.bodies[B_ABDOMEN].omega.y = clampf(rig.bodies[B_ABDOMEN].omega.y + sideSign * 1.8f, -12.f, 12.f);
        rig.bodies[B_PELVIS].omega.y  = clampf(rig.bodies[B_PELVIS].omega.y  + sideSign * 0.9f, -12.f, 12.f);
    } else if (rig.archetype == ARCH_SIDE_SLUMP) {
        Vec3 pelvFwd = normalizeSafe(quatRotate(rig.bodies[B_PELVIS].q, {0.f, 0.f, 1.f}), {0.f, 0.f, 1.f});
        Vec3 rollAxis = normalizeSafe({pelvFwd.x, 0.f, pelvFwd.z}, {0.f, 0.f, 1.f});
        float rollRate = -sideSign * 1.25f;
        rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + rollAxis * rollRate, 12.f);
        rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + rollAxis * (rollRate * 0.75f), 12.f);
    } else if (rig.archetype == ARCH_FACEPLANT) {
        Vec3 pelvRight = normalizeSafe(quatRotate(rig.bodies[B_PELVIS].q, {1.f, 0.f, 0.f}), {1.f, 0.f, 0.f});
        Vec3 pitchAxis = normalizeSafe({pelvRight.x, 0.f, pelvRight.z}, {1.f, 0.f, 0.f});
        rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + pitchAxis * 1.15f, 12.f);
        rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + pitchAxis * 0.85f, 12.f);
    }
}

inline void applyLiveFallAntiRepeat(Rig& rig) {
    LiveReflexHistory& lrh = liveReflexHistory();
    if (rig.id <= 1) {
        lrh.archHistCount = 0;
        lrh.lastArchetypes[0] = lrh.lastArchetypes[1] = 255;
        lrh.styleHistCount = 0;
        lrh.lastFallStyles[0] = lrh.lastFallStyles[1] = 255;
    }

    uint8_t origArch = rig.archetype;
    bool fixedArch = (origArch == ARCH_DROP || origArch == ARCH_BLAST ||
                      rig.hitZone == HIT_HEAD || rig.hitZone == HIT_BLAST);

    if (!fixedArch) {
        auto inRecentArch = [&](uint8_t a) {
            for (int i = 0; i < int(lrh.archHistCount); ++i) {
                if (lrh.lastArchetypes[i] == a) return true;
            }
            return false;
        };
        if (inRecentArch(rig.archetype)) {
            static const uint8_t legPool[]   = {ARCH_KNEE, ARCH_SIDE_SLUMP, ARCH_FACEPLANT, ARCH_STAGGER, ARCH_SPIN};
            static const uint8_t armPool[]   = {ARCH_SPIN, ARCH_SIDE_SLUMP, ARCH_STAGGER, ARCH_FOLD, ARCH_KNOCKBACK};
            static const uint8_t torsoPool[] = {ARCH_STAGGER, ARCH_KNEE, ARCH_SPIN, ARCH_FOLD, ARCH_SIDE_SLUMP, ARCH_FACEPLANT, ARCH_KNOCKBACK};
            const uint8_t* pool = torsoPool;
            int poolN = int(sizeof(torsoPool) / sizeof(torsoPool[0]));
            if (rig.hitZone == HIT_LEG_A || rig.hitZone == HIT_LEG_B) {
                pool = legPool;
                poolN = int(sizeof(legPool) / sizeof(legPool[0]));
            } else if (rig.hitZone == HIT_ARM_A || rig.hitZone == HIT_ARM_B) {
                pool = armPool;
                poolN = int(sizeof(armPool) / sizeof(armPool[0]));
            }
            uint8_t cands[NUM_ARCHETYPES]{};
            int nc = 0;
            for (int i = 0; i < poolN; ++i) {
                if (!inRecentArch(pool[i])) cands[nc++] = pool[i];
            }
            uint32_t h = (rig.pattern ^ 0x6c8e9cf5u ^ (rig.seed * 0x27d4eb2du));
            h ^= h >> 16; h *= 0x7feb352du; h ^= h >> 15;
            if (nc > 0) {
                rig.archetype = cands[h % unsigned(nc)];
            } else {
                rig.archetype = pool[h % unsigned(poolN)];
            }
        }
        lrh.lastArchetypes[1] = lrh.lastArchetypes[0];
        lrh.lastArchetypes[0] = rig.archetype;
        if (lrh.archHistCount < 2) ++lrh.archHistCount;
    }

    if (lrh.styleHistCount > 0 && rig.fallStyle == lrh.lastFallStyles[0]) {
        uint32_t h = (rig.pattern ^ 0x3c6ef372u ^ (rig.id * 0x9e3779b9u));
        uint8_t nextStyle = uint8_t((rig.fallStyle + 1u + (h % 3u)) % 4u);
        rig.fallStyle = nextStyle;
    }
    lrh.lastFallStyles[1] = lrh.lastFallStyles[0];
    lrh.lastFallStyles[0] = rig.fallStyle;
    if (lrh.styleHistCount < 2) ++lrh.styleHistCount;

    if (rig.archetype != origArch) {
        applyArchetypeInitVel(rig, false);
    }
}

inline bool initRigFromGraphicBones(Rig& rig, const RbConfig& cfg, uint32_t fallId, uint32_t seed,
                                    uint8_t hitZone, Vec3 hitDir,
                                    const Vec3 bonePos[NUM_BONES], const Quat boneRot[NUM_BONES],
                                    Vec3 inheritedVel,
                                    const Vec3* hybridLinVel = nullptr,
                                    const Vec3* hybridAngVel = nullptr) {
    rig = {};
    rig.id = fallId;
    rig.seed = seed ? seed : 1u;
    XorRng rng{rig.seed};
    rng.signedUnit();
    rig.pattern = rng.state;
    rig.hitZone = hitZone;
    rig.hitDir = finiteVec(hitDir) ? normalizeSafe(hitDir, {0.f, 0.f, 1.f}) : Vec3{0.f, 0.f, 1.f};
    rig.asymmetry = rng.signedUnit();

    // 1. Standing check & archetype
    bool standing = (bonePos[4].y - bonePos[0].y > 0.85f) ||
                    (bonePos[22].y - 0.5f * (bonePos[0].y + bonePos[1].y) > 0.48f);
    rig.archetype = selectInitialArchetype(rig.seed, hitZone, standing);
    rig.choreographyDur = 0.75f + 0.35f * rng.unit01();

    // 2. Torso & Head bodies using exact canonical na01.4ds boneRot orientations (+X=Right, +Y=Up, +Z=Fwd)
    Quat qPelvis = quatNormalize(boneRot[22]);
    Vec3 pelvUp = quatRotate(qPelvis, {0.f, 1.f, 0.f});
    Vec3 hipMid = (bonePos[10] + bonePos[11]) * 0.5f;
    Vec3 pelvisProx = hipMid - pelvUp * 0.06f;
    makeCapsuleBody(rig.bodies[B_PELVIS], pelvisProx, bonePos[9], qPelvis, 13.5f, 0.120f, 0.138f, 0.10f);
    rig.pelvisBoneOffsetLocal = quatInvRotate(rig.bodies[B_PELVIS].q, bonePos[22] - rig.bodies[B_PELVIS].x);

    Quat qAbdomen = quatNormalize(boneRot[13]);
    makeCapsuleBody(rig.bodies[B_ABDOMEN], bonePos[9], bonePos[8], qAbdomen, 11.5f, 0.115f, 0.138f, 0.14f);

    Quat qThorax = quatNormalize(boneRot[8]);
    makeCapsuleBody(rig.bodies[B_THORAX], bonePos[8], bonePos[4], qThorax, 18.0f, 0.125f, 0.146f, 0.18f);

    Quat qNeck = quatNormalize(boneRot[4]);
    makeCapsuleBody(rig.bodies[B_NECK], bonePos[4], bonePos[5], qNeck, 2.0f, 0.052f, 0.072f, 0.07f);

    Quat qHead = quatNormalize(boneRot[6]);
    Vec3 headUp = quatRotate(qHead, {0.f, 1.f, 0.f});
    makeCapsuleBody(rig.bodies[B_HEAD], bonePos[6], bonePos[6] + headUp * 0.14f, qHead, 4.8f, 0.095f, 0.104f, 0.12f);

    // 3. Arms using exact boneRot[shBone/elBone/wrBone] so elbow hinge +-Y matches skinned mesh!
    const int shBone[2] = {17, 16}, elBone[2] = {19, 18}, wrBone[2] = {21, 20};
    const uint8_t uBody[2] = {B_UARM_L, B_UARM_R}, fBody[2] = {B_FARM_L, B_FARM_R}, hBody[2] = {B_HAND_L, B_HAND_R};
    for (int s = 0; s < 2; ++s) {
        Vec3 shPos = bonePos[shBone[s]], elPos = bonePos[elBone[s]], wrPos = bonePos[wrBone[s]];
        Quat qUA = quatNormalize(boneRot[shBone[s]]);
        makeCapsuleBody(rig.bodies[uBody[s]], shPos, elPos, qUA, 2.4f, 0.046f, 0.062f, 0.18f);

        Quat qFA = quatNormalize(boneRot[elBone[s]]);
        makeCapsuleBody(rig.bodies[fBody[s]], elPos, wrPos, qFA, 1.6f, 0.038f, 0.052f, 0.18f);

        Quat qHD = quatNormalize(boneRot[wrBone[s]]);
        Vec3 handAxis = (s == 0) ? Vec3{-1.f, 0.f, 0.f} : Vec3{1.f, 0.f, 0.f};
        Vec3 hdDir = quatRotate(qHD, handAxis);
        makeCapsuleBody(rig.bodies[hBody[s]], wrPos, wrPos + hdDir * 0.15f, qHD, 0.7f, 0.032f, 0.042f, 0.12f);
    }

    // 4. Legs using exact boneRot[hipBone/knBone/anBone] so knee +-X & ankle +Z match skinned mesh!
    const int hipBone[2] = {10, 11}, knBone[2] = {2, 3}, anBone[2] = {0, 1};
    const uint8_t thBody[2] = {B_THIGH_L, B_THIGH_R}, shBody[2] = {B_SHIN_L, B_SHIN_R}, ftBody[2] = {B_FOOT_L, B_FOOT_R};
    for (int s = 0; s < 2; ++s) {
        Vec3 hpPos = bonePos[hipBone[s]], knPos = bonePos[knBone[s]], anPos = bonePos[anBone[s]];
        Quat qTH = quatNormalize(boneRot[hipBone[s]]);
        makeCapsuleBody(rig.bodies[thBody[s]], hpPos, knPos, qTH, 8.2f, 0.068f, 0.088f, 0.25f);

        Quat qSH = quatNormalize(boneRot[knBone[s]]);
        makeCapsuleBody(rig.bodies[shBody[s]], knPos, anPos, qSH, 4.2f, 0.050f, 0.070f, 0.25f);

        Quat qFT = quatNormalize(boneRot[anBone[s]]);
        Vec3 ftDir = normalizeSafe(quatRotate(qFT, {0.f, -0.059f, 0.115f}),
                                   quatRotate(qFT, {0.f, 0.f, 1.f}));
        makeCapsuleBody(rig.bodies[ftBody[s]], anPos, anPos + ftDir * 0.135f, qFT, 1.3f, 0.038f, 0.050f, 0.11f);
    }

    // 5. Anatomical Joints in canonical bone coordinates
    Quat qArmL      = quatFromAxisAngle({0.f, 0.f, 1.f},  0.50f * PI_F);
    Quat qArmR      = quatFromAxisAngle({0.f, 0.f, 1.f}, -0.50f * PI_F);
    Quat qShldrLPar = quatFromAxisAngle({0.f, 0.f, 1.f},  0.75f * PI_F);
    Quat qShldrRPar = quatFromAxisAngle({0.f, 0.f, 1.f}, -0.75f * PI_F);
    int jv = cfg.jointVariety;

    // Spine & Head (+X = forward flex, +Z = lean left, +Y = turn right)
    initJoint(rig, J_SPINE_LOW, B_PELVIS,  B_ABDOMEN, bonePos[9],  quatIdentity(), quatIdentity(), -15,  28, -16, 16, -20, 20, false, 0.68f, rig.seed, jv);
    initJoint(rig, J_SPINE_MID, B_ABDOMEN, B_THORAX,  bonePos[8],  quatIdentity(), quatIdentity(), -14,  26, -16, 16, -22, 22, false, 0.68f, rig.seed, jv);
    initJoint(rig, J_NECK,      B_THORAX,  B_NECK,    bonePos[4],  quatIdentity(), quatIdentity(), -18,  24, -15, 15, -20, 20, false, 0.60f, rig.seed, jv);
    initJoint(rig, J_HEAD,      B_NECK,    B_HEAD,    bonePos[5],  quatIdentity(), quatIdentity(), -24,  30, -18, 18, -36, 36, false, 0.58f, rig.seed, jv);

    // Arms (+X = forward reach / elbow flex; L: -Z abduct out/up, +Z adduct down/in; R: +Z abduct out/up, -Z adduct down/in)
    initJoint(rig, J_SHLDR_L, B_THORAX, B_UARM_L, bonePos[17], qShldrLPar, qArmL, -38, 115, -80,  52, -65, 65, false, 0.48f, rig.seed, jv);
    initJoint(rig, J_ELBOW_L, B_UARM_L, B_FARM_L, bonePos[19], qArmL,      qArmL,  -3, 132,  -4,   4, -55, 55, true,  0.42f, rig.seed, jv);
    initJoint(rig, J_WRIST_L, B_FARM_L, B_HAND_L, bonePos[21], qArmL,      qArmL, -52,  58, -24,  24, -18, 18, false, 0.52f, rig.seed, jv);

    initJoint(rig, J_SHLDR_R, B_THORAX, B_UARM_R, bonePos[16], qShldrRPar, qArmR, -38, 115, -52,  80, -65, 65, false, 0.48f, rig.seed, jv);
    initJoint(rig, J_ELBOW_R, B_UARM_R, B_FARM_R, bonePos[18], qArmR,      qArmR,  -3, 132,  -4,   4, -55, 55, true,  0.42f, rig.seed, jv);
    initJoint(rig, J_WRIST_R, B_FARM_R, B_HAND_R, bonePos[20], qArmR,      qArmR, -52,  58, -24,  24, -18, 18, false, 0.52f, rig.seed, jv);

    // Legs (all canonical Identity refs! Hip: -X = flex forward, L -Z / R +Z = abduct out; Knee: +X = bend backward; Ankle: +X = plantarflex)
    initJoint(rig, J_HIP_L,   B_PELVIS,  B_THIGH_L, bonePos[10], quatIdentity(), quatIdentity(), -98,  22, -42, 28, -30, 30, false, 0.48f, rig.seed, jv);
    initJoint(rig, J_KNEE_L,  B_THIGH_L, B_SHIN_L,  bonePos[2],  quatIdentity(), quatIdentity(),  -2, 124,  -3,  3,  -8,  8, true,  0.45f, rig.seed, jv);
    initJoint(rig, J_ANKLE_L, B_SHIN_L,  B_FOOT_L,  bonePos[0],  quatIdentity(), quatIdentity(), -26,  42, -16, 16, -14, 14, false, 0.58f, rig.seed, jv);

    initJoint(rig, J_HIP_R,   B_PELVIS,  B_THIGH_R, bonePos[11], quatIdentity(), quatIdentity(), -98,  22, -28, 42, -30, 30, false, 0.48f, rig.seed, jv);
    initJoint(rig, J_KNEE_R,  B_THIGH_R, B_SHIN_R,  bonePos[3],  quatIdentity(), quatIdentity(),  -2, 124,  -3,  3,  -8,  8, true,  0.45f, rig.seed, jv);
    initJoint(rig, J_ANKLE_R, B_SHIN_R,  B_FOOT_R,  bonePos[1],  quatIdentity(), quatIdentity(), -26,  42, -16, 16, -14, 14, false, 0.58f, rig.seed, jv);

    // Passive soft-tissue elasticity (tendons, ligaments, skin) in outer end-range of each joint.
    setJointElasticity(rig.joints[J_SPINE_LOW], 0.10f, 0.14f, 0.15f, 0.15f, 0.15f, 18.f, 12.f);
    setJointElasticity(rig.joints[J_SPINE_MID], 0.10f, 0.14f, 0.15f, 0.15f, 0.15f, 18.f, 12.f);
    setJointElasticity(rig.joints[J_NECK],      0.16f, 0.16f, 0.16f, 0.16f, 0.18f,  6.f,  3.5f);
    setJointElasticity(rig.joints[J_HEAD],      0.16f, 0.16f, 0.16f, 0.16f, 0.18f,  4.5f, 2.8f);

    setJointElasticity(rig.joints[J_SHLDR_L],   0.22f, 0.16f, 0.18f, 0.12f, 0.24f, 20.f, 14.f, true);
    setJointElasticity(rig.joints[J_SHLDR_R],   0.22f, 0.16f, 0.12f, 0.18f, 0.24f, 20.f, 14.f, true);
    setJointElasticity(rig.joints[J_ELBOW_L],   0.022f, 0.16f, 0.00f, 0.00f, 0.24f, 12.f,  8.f);
    setJointElasticity(rig.joints[J_ELBOW_R],   0.022f, 0.16f, 0.00f, 0.00f, 0.24f, 12.f,  8.f);
    setJointElasticity(rig.joints[J_WRIST_L],   0.18f, 0.18f, 0.18f, 0.18f, 0.18f,  3.0f, 2.0f);
    setJointElasticity(rig.joints[J_WRIST_R],   0.18f, 0.18f, 0.18f, 0.18f, 0.18f,  3.0f, 2.0f);

    setJointElasticity(rig.joints[J_HIP_L],     0.16f, 0.04f, 0.18f, 0.10f, 0.20f, 18.f, 12.f);
    setJointElasticity(rig.joints[J_HIP_R],     0.16f, 0.04f, 0.10f, 0.18f, 0.20f, 18.f, 12.f);
    setJointElasticity(rig.joints[J_KNEE_L],    0.00f, 0.16f, 0.00f, 0.00f, 0.18f, 14.f,  9.f);
    setJointElasticity(rig.joints[J_KNEE_R],    0.00f, 0.16f, 0.00f, 0.00f, 0.18f, 14.f,  9.f);
    setJointElasticity(rig.joints[J_ANKLE_L],   0.16f, 0.16f, 0.18f, 0.18f, 0.18f,  5.f,  3.2f);
    setJointElasticity(rig.joints[J_ANKLE_R],   0.16f, 0.16f, 0.18f, 0.18f, 0.18f,  5.f,  3.2f);

    // 5b. Capture combat stance for decaying elastic posture spring & seed live-XPBD reflex profile.
    for (int jIdx = 0; jIdx < NUM_JOINTS; ++jIdx) {
        const Joint& j = rig.joints[jIdx];
        Quat qJA = quatMul(rig.bodies[j.parent].q, j.qParentRef);
        Quat qJB = quatMul(rig.bodies[j.child].q, j.qChildRef);
        Quat qr = quatMul(quatConj(qJA), qJB);
        if (qr.w < 0.f) qr = {-qr.x, -qr.y, -qr.z, -qr.w};
        rig.initRelQ[jIdx] = quatNormalize(qr);
    }
    {
        LiveReflexHistory& lrh = liveReflexHistory();
        if (fallId <= 1) {
            lrh.gestureHistCount = 0;
            lrh.lastFirstGestures[0] = lrh.lastFirstGestures[1] = 255;
        }
        uint32_t rh = (rig.pattern ^ 0x91e10da5u ^ (rig.seed * 0x85ebca6bu) ^ uint32_t(hitZone * 0x27d4eb2du));
        rh ^= rh >> 16; rh *= 0x7feb352du; rh ^= rh >> 15;
        XorRng rrng{rh | 1u};
        rig.breathPhase = rrng.unit01() * 2.f * PI_F;

        auto pickDistinct = [&](const Gesture* pool, int n, uint8_t* used, int usedN,
                                const uint8_t* avoidList, int avoidN) -> uint8_t {
            uint8_t cands[NUM_GESTURES]{};
            int nc = 0;
            for (int i = 0; i < n; ++i) {
                uint8_t g = uint8_t(pool[i]);
                bool avoided = false;
                for (int a = 0; a < avoidN; ++a) if (avoidList[a] == g) { avoided = true; break; }
                if (avoided) continue;
                bool dup = false;
                for (int u = 0; u < usedN; ++u) if (used[u] == g) { dup = true; break; }
                if (!dup) cands[nc++] = g;
            }
            if (nc == 0) {
                for (int i = 0; i < n; ++i) {
                    uint8_t g = uint8_t(pool[i]);
                    bool dup = false;
                    for (int u = 0; u < usedN; ++u) if (used[u] == g) { dup = true; break; }
                    if (!dup) cands[nc++] = g;
                }
            }
            return (nc > 0) ? cands[unsigned(rrng.unit01() * float(nc)) % unsigned(nc)]
                            : uint8_t(pool[unsigned(rrng.unit01() * float(n)) % unsigned(n)]);
        };

        static const Gesture dramaticPool[] = {CLUTCH, ROLL, CURL, DRAW, CLENCH, FLEX, EXTEND, REACH, WRITHE, PROP, CRAWL};
        static const Gesture armOpenPool[]  = {CLUTCH, WRITHE, ROLL, CLENCH, PROP, FLEX, REACH};
        static const Gesture legOpenPool[]  = {CLUTCH, DRAW, CURL, ROLL, WRITHE, EXTEND, PROP};
        static const Gesture relaxPool[]    = {SPRAWL, SIGH, EXTEND};

        if (rig.archetype == ARCH_DROP || hitZone == HIT_HEAD) {
            rig.vitality = 0.f;
            rig.reflexWound = 0;
            rig.reflexSpine = 0;
            if (rrng.unit01() < 0.55f) {
                rig.agonyBouts = 0;
            } else {
                rig.agonyBouts = uint8_t(1 + (rrng.unit01() < 0.35f ? 1 : 0));
                for (int b = 0; b < int(rig.agonyBouts); ++b)
                    rig.agonyChain[b] = pickDistinct(relaxPool, 3, rig.agonyChain, b, nullptr, 0);
            }
        } else if (hitZone == HIT_BLAST) {
            rig.vitality = 0.35f + 0.30f * rrng.unit01();
            rig.reflexWound = uint8_t(rrng.unit01() < 0.5f ? 0 : 2);
            rig.reflexSpine = uint8_t(unsigned(rrng.unit01() * 4.f) % 4u);
            static const Gesture blastPool[] = {ROLL, CURL, CLUTCH, WRITHE, EXTEND, SPRAWL, SIGH};
            rig.agonyBouts = uint8_t(unsigned(rrng.unit01() * 3.f)); // 0..2
            for (int b = 0; b < int(rig.agonyBouts); ++b) {
                const Gesture* p = (b == 0) ? blastPool : relaxPool;
                int pn = (b == 0) ? 5 : 3;
                rig.agonyChain[b] = pickDistinct(p, pn, rig.agonyChain, b, nullptr, 0);
            }
        } else if (rrng.unit01() < 0.09f) {
            rig.vitality = 0.20f;
            rig.reflexWound = 0;
            rig.reflexSpine = 3;
            rig.agonyBouts = 0;
        } else {
            rig.vitality = 0.55f + 0.45f * rrng.unit01();
            rig.reflexWound = uint8_t(unsigned(rrng.unit01() * 3.f) % 3u);
            rig.reflexSpine = uint8_t(unsigned(rrng.unit01() * 4.f) % 4u);
            float bu = rrng.unit01();
            rig.agonyBouts = uint8_t(bu < 0.22f ? 2 : (bu < 0.60f ? 3 : 4)); // biased toward 3..4 bouts
            for (int b = 0; b < int(rig.agonyBouts); ++b) {
                if (b == 0) {
                    bool useZonePool = (rrng.unit01() < 0.55f);
                    const Gesture* openP = dramaticPool;
                    int openN = 11;
                    if (useZonePool && (hitZone == HIT_ARM_A || hitZone == HIT_ARM_B)) {
                        openP = armOpenPool;
                        openN = 7;
                    } else if (useZonePool && (hitZone == HIT_LEG_A || hitZone == HIT_LEG_B)) {
                        openP = legOpenPool;
                        openN = 7;
                    }
                    rig.agonyChain[b] = pickDistinct(openP, openN, rig.agonyChain, 0,
                                                     lrh.lastFirstGestures, int(lrh.gestureHistCount));
                } else if (b == int(rig.agonyBouts) - 1 && rig.agonyBouts >= 3 && rrng.unit01() < 0.55f) {
                    // Pick from relaxPool without duplicating; if all relax gestures are already used, fall back to dramaticPool.
                    uint8_t cand = 255;
                    uint8_t rc[3]{};
                    int nr = 0;
                    for (int i = 0; i < 3; ++i) {
                        uint8_t g = uint8_t(relaxPool[i]);
                        bool dup = false;
                        for (int u = 0; u < b; ++u) if (rig.agonyChain[u] == g) { dup = true; break; }
                        if (!dup) rc[nr++] = g;
                    }
                    if (nr > 0) {
                        cand = rc[unsigned(rrng.unit01() * float(nr)) % unsigned(nr)];
                    } else {
                        cand = pickDistinct(dramaticPool, 11, rig.agonyChain, b, nullptr, 0);
                    }
                    rig.agonyChain[b] = cand;
                } else {
                    rig.agonyChain[b] = pickDistinct(dramaticPool, 11, rig.agonyChain, b, nullptr, 0);
                }
            }
            lrh.lastFirstGestures[1] = lrh.lastFirstGestures[0];
            lrh.lastFirstGestures[0] = rig.agonyChain[0];
            if (lrh.gestureHistCount < 2) ++lrh.gestureHistCount;
        }
        rig.gesture = (rig.agonyBouts == 0) ? STILL : Gesture(rig.agonyChain[0]);
        rig.plannedGesture = uint8_t(rig.gesture);
        rig.fallStyle = uint8_t(unsigned(rrng.unit01() * 4.f) % 4u);
        rig.armReflex = uint8_t(unsigned(rrng.unit01() * 5.f) % 5u);
        rig.headRestTurn = (rrng.unit01() < 0.5f ? -1.f : 1.f) * (0.35f + 0.33f * rrng.unit01());
        rig.wristRestCurl[0] = rrng.signedUnit() * (0.25f + 0.35f * rrng.unit01());
        rig.wristRestCurl[1] = rrng.signedUnit() * (0.25f + 0.35f * rrng.unit01());
        rig.ankleRestTilt[0] = rrng.signedUnit() * (0.15f + 0.20f * rrng.unit01());
        rig.ankleRestTilt[1] = rrng.signedUnit() * (0.15f + 0.20f * rrng.unit01());
    }

    // 6. Bind offsets so t=0 reproduces boneRot[0..22] identically, relaxing helper clavicle/lumbar offsets gradually.
    for (int g = 0; g < NUM_BONES; ++g) {
        Quat dq = computeGraphicBoneDriveRot(rig, g, false);
        rig.boneBindOffset[g] = quatNormalize(quatMul(quatConj(dq), quatNormalize(boneRot[g])));
    }
    static const int helperIds[5] = {9, 12, 7, 14, 15};
    for (int k = 0; k < 5; ++k) {
        int g = helperIds[k];
        if (fabsf(rig.boneBindOffset[g].w) > 0.90f) {
            rig.relaxHelperBind[g] = true;
        }
    }

    // 7. 30 Swept-sphere world collision probes
    // The uniform is not centred on the bones: it reaches much further in front (+Z) than
    // behind. Sphere depths are measured on the mesh so that a body lies flat on either face.
    auto ahead = [&](int body, Vec3 p, float z) { return p + quatRotate(rig.bodies[body].q, {0.f, 0.f, z}); };
    addProbe(rig, 0,  B_PELVIS,  rig.bodies[B_PELVIS].x, 0.120f, cfg, true);
    addProbe(rig, 1,  B_ABDOMEN, ahead(B_ABDOMEN, rig.bodies[B_ABDOMEN].x, 0.025f), 0.090f, cfg);
    addProbe(rig, 2,  B_THORAX,  rig.bodies[B_THORAX].x, 0.125f, cfg);
    addProbe(rig, 3,  B_THORAX,  bonePos[17], 0.068f, cfg);
    addProbe(rig, 4,  B_THORAX,  bonePos[16], 0.068f, cfg);
    addProbe(rig, 5,  B_HEAD,    rig.bodies[B_HEAD].x + headUp * 0.03f, 0.095f, cfg);
    addProbe(rig, 6,  B_UARM_L,  rig.bodies[B_UARM_L].x, 0.046f, cfg);
    addProbe(rig, 7,  B_FARM_L,  bodyEndpointWorld(rig.bodies[B_FARM_L], false, false), 0.043f, cfg);
    addProbe(rig, 8,  B_FARM_L,  bodyEndpointWorld(rig.bodies[B_FARM_L], true, false),  0.038f, cfg);
    addProbe(rig, 9,  B_HAND_L,  bodyEndpointWorld(rig.bodies[B_HAND_L], true, false),  0.032f, cfg);
    addProbe(rig, 10, B_UARM_R,  rig.bodies[B_UARM_R].x, 0.046f, cfg);
    addProbe(rig, 11, B_FARM_R,  bodyEndpointWorld(rig.bodies[B_FARM_R], false, false), 0.043f, cfg);
    addProbe(rig, 12, B_FARM_R,  bodyEndpointWorld(rig.bodies[B_FARM_R], true, false),  0.038f, cfg);
    addProbe(rig, 13, B_HAND_R,  bodyEndpointWorld(rig.bodies[B_HAND_R], true, false),  0.032f, cfg);
    addProbe(rig, 14, B_THIGH_L, ahead(B_THIGH_L, rig.bodies[B_THIGH_L].x, -0.021f), 0.089f, cfg);
    addProbe(rig, 15, B_SHIN_L,  ahead(B_SHIN_L, bodyEndpointWorld(rig.bodies[B_SHIN_L], false, false), 0.006f), 0.078f, cfg);
    addProbe(rig, 16, B_SHIN_L,  ahead(B_SHIN_L, rig.bodies[B_SHIN_L].x, -0.009f), 0.075f, cfg);
    addProbe(rig, 17, B_FOOT_L,  bodyEndpointWorld(rig.bodies[B_FOOT_L], false, false), 0.042f, cfg);
    addProbe(rig, 18, B_FOOT_L,  bodyEndpointWorld(rig.bodies[B_FOOT_L], true, false),  0.038f, cfg);
    addProbe(rig, 19, B_THIGH_R, ahead(B_THIGH_R, rig.bodies[B_THIGH_R].x, -0.021f), 0.089f, cfg);
    addProbe(rig, 20, B_SHIN_R,  ahead(B_SHIN_R, bodyEndpointWorld(rig.bodies[B_SHIN_R], false, false), 0.006f), 0.078f, cfg);
    addProbe(rig, 21, B_SHIN_R,  ahead(B_SHIN_R, rig.bodies[B_SHIN_R].x, -0.009f), 0.075f, cfg);
    addProbe(rig, 22, B_FOOT_R,  bodyEndpointWorld(rig.bodies[B_FOOT_R], false, false), 0.042f, cfg);
    addProbe(rig, 23, B_FOOT_R,  bodyEndpointWorld(rig.bodies[B_FOOT_R], true, false),  0.038f, cfg);
    // Belly side, small enough to stay inside the uniform from the flanks and the back.
    addProbe(rig, 24, B_PELVIS,  ahead(B_PELVIS,  rig.bodies[B_PELVIS].x,  0.105f), 0.090f, cfg);
    addProbe(rig, 25, B_THORAX,  ahead(B_THORAX,  rig.bodies[B_THORAX].x,  0.085f), 0.090f, cfg);
    addProbe(rig, 26, B_THIGH_L, ahead(B_THIGH_L, rig.bodies[B_THIGH_L].x, 0.065f), 0.070f, cfg);
    addProbe(rig, 27, B_THIGH_R, ahead(B_THIGH_R, rig.bodies[B_THIGH_R].x, 0.065f), 0.070f, cfg);
    for (int side = 0; side < 2; ++side) { // upper chest, between the sternum and each shoulder
        Vec3 chest = lerpVec(rig.bodies[B_THORAX].x, bonePos[side ? 16 : 17], 0.6f);
        addProbe(rig, 28 + side, B_THORAX, ahead(B_THORAX, chest, 0.080f), 0.070f, cfg);
    }

    // Measure initial animation pose self-collision overlaps (e.g. hands gripping a weapon) for smooth release.
    for (int p = 0; p < NUM_SELF_COLLISION_PAIRS; ++p) {
        const RigidBody& bA = rig.bodies[SELF_COLLISION_PAIRS[p].a];
        const RigidBody& bB = rig.bodies[SELF_COLLISION_PAIRS[p].b];
        float bSum = bA.boundR + bB.boundR;
        if (lenSq(bA.x - bB.x) >= bSum * bSum) continue;
        Vec3 cA{}, cB{};
        closestPointsSegments(bodyEndpointWorld(bA, false, false), bodyEndpointWorld(bA, true, false),
                              bodyEndpointWorld(bB, false, false), bodyEndpointWorld(bB, true, false), cA, cB);
        float d = len(cA - cB);
        float minD = bA.selfRadius + bB.selfRadius;
        if (d < minD) rig.selfSlack[p] = fminf(minD - d, 0.08f);
    }

    // 8. Initial velocities (inherited movement or hybrid clip handoff + subtle organic variation)
    Vec3 carryLin = inheritedVel * clampf(cfg.inertiaPercent * 0.01f, 0.4f, 1.5f);
    carryLin = limitVec(carryLin, 5.5f);
    rig.initPelvisY = rig.bodies[B_PELVIS].x.y;
    rig.initFootY = fminf(bonePos[0].y, bonePos[1].y);
    rig.impactTier = 1;
    float footSpreadXZ = len({bonePos[0].x - bonePos[1].x, 0.f, bonePos[0].z - bonePos[1].z});
    rig.wasRunning = (len({carryLin.x, 0.f, carryLin.z}) > 1.25f) || (footSpreadXZ > 0.46f);
    float spinMult = (rig.archetype == ARCH_DROP) ? 0.35f : 1.f;
    float bodySpin = cfg.bodyVar * ((rig.archetype == ARCH_DROP) ? 0.018f : 0.022f) * spinMult;
    float armSpin = cfg.armVar * ((rig.archetype == ARCH_DROP) ? 0.024f : 0.032f) * spinMult;
    Vec3 torsoSpin{rng.signedUnit() * bodySpin * 0.6f, rng.signedUnit() * bodySpin * 1.1f, rng.signedUnit() * bodySpin * 0.6f};
    float hybridScale = clampf(cfg.motionCarry * 0.01f, 0.f, 1.f);

    for (int i = 0; i < NUM_BODIES; ++i) {
        RigidBody& b = rig.bodies[i];
        if (hybridLinVel && finiteVec(hybridLinVel[i])) {
            b.v = limitVec(hybridLinVel[i] * hybridScale, 7.5f);
        } else {
            b.v = carryLin;
        }
        if (hybridAngVel && finiteVec(hybridAngVel[i])) {
            b.omega = limitVec(hybridAngVel[i] * hybridScale, 8.f);
        } else if (i == B_THORAX || i == B_ABDOMEN || i == B_HEAD) {
            b.omega = torsoSpin;
        } else if (i >= B_UARM_L && i <= B_HAND_R) {
            b.omega = {rng.signedUnit() * armSpin, rng.signedUnit() * armSpin, rng.signedUnit() * armSpin};
        } else if (i >= B_THIGH_L && i <= B_FOOT_R) {
            b.omega = {rng.signedUnit() * bodySpin * 0.5f, rng.signedUnit() * bodySpin * 0.5f, rng.signedUnit() * bodySpin * 0.3f};
        }
    }
    applyArchetypeInitVel(rig, hybridAngVel != nullptr);
    return true;
}

inline void applyHitSlotToRig(Rig& rig, const RbConfig& cfg, int nativePtIndex,
                              Vec3 accel, float durationSec) {
    if (!finiteVec(accel) || !(durationSec >= 0.f && durationSec <= 2.f)) return;
    int bid = nativePointToBody(nativePtIndex);
    RigidBody& b = rig.bodies[bid];

    bool isBlast = (rig.hitZone == HIT_BLAST) || (lenSq(accel) > 180.f * 180.f);
    float effDur = isBlast ? fminf(durationSec, 0.14f) : fminf(durationSec, 0.085f);
    if (effDur < 0.02f) effDur = 0.02f;

    float scale = clampf(cfg.hitForcePercent * 0.01f, 0.2f, 1.2f);
    Vec3 cleanAcc = accel;
    if (isBlast) {
        cleanAcc.x *= (0.4f + 0.5f * scale);
        cleanAcc.z *= (0.4f + 0.5f * scale);
        if (cleanAcc.y > 0.f) cleanAcc.y *= 0.35f;
    } else {
        Vec3 h = limitVec({cleanAcc.x * scale, 0.f, cleanAcc.z * scale}, 55.f);
        cleanAcc.x = h.x;
        cleanAcc.z = h.z;
        cleanAcc.y = (cleanAcc.y > 0.f) ? cleanAcc.y * 0.04f : cleanAcc.y * 0.65f;
    }

    // Apply physical impulse J = dv * m across target body + realistic skeletal coupling.
    Vec3 dv = limitVec(cleanAcc * effDur, isBlast ? 7.5f : 5.2f);
    bool armHitBody = !isBlast && (bid >= B_UARM_L && bid <= B_HAND_R);
    bool legHitBody = !isBlast && (bid == B_THIGH_L || bid == B_THIGH_R || bid == B_SHIN_L || bid == B_SHIN_R);
    bool headHitBody = !isBlast && (bid == B_HEAD || bid == B_NECK);
    bool initialFatal = !isBlast && !rig.wokenFromSleep && rig.age < 0.12f;

    // Reactive multi-shot & Coup de Grace when hit again during fall/agony.
    if (!isBlast && !rig.wokenFromSleep && rig.age >= 0.12f && !rig.asleep) {
        if (headHitBody) {
            rig.vitality = 0.f;
            rig.stopped = true;
            rig.agonyActive = false;
            rig.gesture = STILL;
            rig.archetype = ARCH_DROP;
            rig.grip.handBody = 0;
            rig.flinchTimer = 0.f;
        } else if (rig.landed > 0.f && !rig.stopped) {
            rig.flinchTimer = 0.28f;
            rig.agonyBouts = (rig.bout > 0) ? rig.bout : uint8_t(1);
        }
    }

    float hitBodyScale = 1.0f;
    float coreNeighborScale = 0.40f;
    float pitchScale = 1.0f;
    float tierWhipScale = 1.0f;
    Vec3 effDv = dv;

    if (initialFatal) {
        float rawHorizMag = len({accel.x, 0.f, accel.z});
        if (rawHorizMag < 30.f) {
            rig.impactTier = 0;
            hitBodyScale = 0.78f;
            coreNeighborScale = 0.30f;
            tierWhipScale = 0.85f;
        } else if (rawHorizMag > 70.f) {
            rig.impactTier = 2;
            tierWhipScale = 1.20f;
        } else {
            rig.impactTier = 1;
        }

        Vec3 pelvFwd = normalizeSafe(quatRotate(rig.bodies[B_PELVIS].q, {0.f, 0.f, 1.f}), {0.f, 0.f, 1.f});
        Vec3 pelvFwdXZ = normalizeSafe({pelvFwd.x, 0.f, pelvFwd.z}, {0.f, 0.f, 1.f});
        Vec3 pelvRight = normalizeSafe(quatRotate(rig.bodies[B_PELVIS].q, {1.f, 0.f, 0.f}), {1.f, 0.f, 0.f});
        Vec3 pelvRightXZ = normalizeSafe({pelvRight.x, 0.f, pelvRight.z}, {1.f, 0.f, 0.f});
        float sideSign = (rig.hitZone == HIT_ARM_A || rig.hitZone == HIT_LEG_A) ? -1.f
                       : (rig.hitZone == HIT_ARM_B || rig.hitZone == HIT_LEG_B) ?  1.f
                       : (rig.asymmetry >= 0.f ? 1.f : -1.f);
        float absAsym = fabsf(rig.asymmetry);

        switch (rig.archetype) {
            case ARCH_DROP:
                hitBodyScale = headHitBody ? 0.85f : 0.28f;
                coreNeighborScale = 0.14f;
                pitchScale = 0.25f;
                {
                    float tipDir = (rig.fallStyle == 0) ? 1.f : (rig.fallStyle == 1 ? -1.f : 0.6f);
                    Vec3 tipAxis = (rig.fallStyle == 1 || rig.fallStyle == 2) ? pelvFwdXZ : pelvRightXZ;
                    float tipW = (0.9f + 0.5f * absAsym) * tipDir;
                    rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + tipAxis * tipW, 14.f);
                    rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + tipAxis * (tipW * 0.7f), 14.f);
                }
                break;
            case ARCH_FOLD:
                hitBodyScale = 0.14f;
                coreNeighborScale = 0.06f;
                pitchScale = 0.10f;
                rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + pelvRightXZ * 2.0f + Vec3{0.f, rig.asymmetry * 0.8f, 0.f}, 14.f);
                rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + pelvRightXZ * 1.4f + Vec3{0.f, rig.asymmetry * 0.5f, 0.f}, 14.f);
                break;
            case ARCH_KNEE:
                hitBodyScale = 0.16f;
                coreNeighborScale = 0.08f;
                pitchScale = 0.12f;
                rig.bodies[B_PELVIS].v.y  -= 0.55f;
                rig.bodies[B_ABDOMEN].v.y -= 0.55f;
                if (rig.fallStyle == 0) {
                    rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + pelvRightXZ * 1.5f, 14.f);
                    rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + pelvRightXZ * 1.1f, 14.f);
                } else if (rig.fallStyle == 1) {
                    rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + pelvFwdXZ * 1.8f, 14.f);
                    rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + pelvFwdXZ * 1.2f, 14.f);
                } else if (rig.fallStyle == 2) {
                    rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  - pelvFwdXZ * 1.8f, 14.f);
                    rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega - pelvFwdXZ * 1.2f, 14.f);
                } else {
                    Vec3 diag = normalizeSafe(pelvRightXZ + pelvFwdXZ * sideSign, pelvRightXZ);
                    rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + diag * 1.6f, 14.f);
                    rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + diag * 1.2f, 14.f);
                }
                break;
            case ARCH_FACEPLANT: {
                hitBodyScale = 0.08f;
                coreNeighborScale = 0.04f;
                pitchScale = 0.06f;
                Vec3 lunge = pelvFwdXZ * (1.05f + 0.35f * absAsym) + pelvRightXZ * (0.40f * rig.asymmetry);
                rig.bodies[B_THORAX].v  = limitVec(rig.bodies[B_THORAX].v  + lunge, 12.f);
                rig.bodies[B_ABDOMEN].v = limitVec(rig.bodies[B_ABDOMEN].v + lunge, 12.f);
                rig.bodies[B_PELVIS].v  = limitVec(rig.bodies[B_PELVIS].v  + lunge * 0.85f, 12.f);
                rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + pelvRightXZ * 3.4f, 14.f);
                rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + pelvRightXZ * 3.0f, 14.f);
                rig.bodies[B_PELVIS].omega  = limitVec(rig.bodies[B_PELVIS].omega  + pelvRightXZ * 1.8f, 14.f);
                break;
            }
            case ARCH_SIDE_SLUMP: {
                hitBodyScale = 0.14f;
                coreNeighborScale = 0.06f;
                pitchScale = 0.12f;
                Vec3 latV = pelvRightXZ * (sideSign * (1.35f + 0.45f * absAsym));
                rig.bodies[B_THORAX].v  = limitVec(rig.bodies[B_THORAX].v  + latV, 12.f);
                rig.bodies[B_ABDOMEN].v = limitVec(rig.bodies[B_ABDOMEN].v + latV, 12.f);
                rig.bodies[B_PELVIS].v  = limitVec(rig.bodies[B_PELVIS].v  + latV * 0.55f, 12.f);
                rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  - pelvFwdXZ * (sideSign * 4.2f) + Vec3{0.f, sideSign * 1.4f, 0.f}, 14.f);
                rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega - pelvFwdXZ * (sideSign * 3.8f) + Vec3{0.f, sideSign * 0.9f, 0.f}, 14.f);
                rig.bodies[B_PELVIS].omega  = limitVec(rig.bodies[B_PELVIS].omega  - pelvFwdXZ * (sideSign * 2.4f), 14.f);
                break;
            }
            case ARCH_SPIN: {
                hitBodyScale = 0.24f;
                coreNeighborScale = 0.10f;
                pitchScale = 0.20f;
                float spinW = sideSign * (5.0f + 1.8f * absAsym);
                rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + Vec3{0.f, spinW, 0.f} - pelvFwdXZ * (sideSign * 1.4f), 14.f);
                rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + Vec3{0.f, 3.4f * sideSign, 0.f}, 14.f);
                rig.bodies[B_PELVIS].omega  = limitVec(rig.bodies[B_PELVIS].omega  + Vec3{0.f, 1.8f * sideSign, 0.f}, 14.f);
                break;
            }
            case ARCH_STAGGER: {
                hitBodyScale = 0.58f;
                coreNeighborScale = 0.25f;
                pitchScale = 0.45f;
                Vec3 dvXZ = {dv.x, 0.f, dv.z};
                if (lenSq(dvXZ) > 1.e-4f) {
                    Vec3 dvXZDir = normalizeSafe(dvXZ, pelvFwdXZ * -1.f);
                    if (dot(dvXZDir, pelvFwdXZ) < -0.35f) {
                        float deflDeg = (35.f + 40.f * absAsym) * sideSign;
                        Vec3 rotH = quatRotate(quatFromAxisAngle({0.f, 1.f, 0.f}, deflDeg * DEG2RAD), dvXZ);
                        effDv.x = rotH.x;
                        effDv.z = rotH.z;
                    }
                }
                rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + Vec3{0.f, rig.asymmetry * 1.6f, 0.f}, 14.f);
                rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + Vec3{0.f, rig.asymmetry * 1.0f, 0.f}, 14.f);
                break;
            }
            case ARCH_KNOCKBACK:
                hitBodyScale = 0.90f;
                coreNeighborScale = 0.38f;
                pitchScale = 0.95f;
                rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + Vec3{0.f, rig.asymmetry * 2.2f, 0.f} + pelvFwdXZ * (rig.asymmetry * 1.4f), 14.f);
                rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + Vec3{0.f, rig.asymmetry * 1.4f, 0.f}, 14.f);
                break;
            default:
                break;
        }

        // Running biomechanical trip: catch the stance foot while upper body pitches into a dive/tumble.
        if (rig.wasRunning && rig.archetype != ARCH_DROP) {
            Vec3 pelvVXZ{rig.bodies[B_PELVIS].v.x, 0.f, rig.bodies[B_PELVIS].v.z};
            if (dot(pelvVXZ, pelvFwdXZ) > 1.15f &&
                (rig.hitZone == HIT_LEG_A || rig.hitZone == HIT_LEG_B ||
                 rig.archetype == ARCH_FACEPLANT || rig.archetype == ARCH_FOLD || rig.archetype == ARCH_SPIN)) {
                rig.tripTimer = 0.11f;
                rig.tripFoot = (rig.hitZone == HIT_LEG_A) ? 0u
                             : (rig.hitZone == HIT_LEG_B) ? 1u
                             : uint8_t(rig.pattern & 1u);
                Vec3 runDirXZ = normalizeSafe(pelvVXZ, pelvFwdXZ);
                Vec3 pitchAxis = normalizeSafe(cross({0.f, 1.f, 0.f}, runDirXZ), pelvRightXZ);
                rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + pitchAxis * 2.2f, 14.f);
                rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + pitchAxis * 1.6f, 14.f);
            }
        }
    }

    b.v = limitVec(b.v + effDv * hitBodyScale, 12.f);
    if (!isBlast && (bid == B_THORAX || bid == B_ABDOMEN || bid == B_PELVIS)) {
        const int coreNeighbors[3] = {B_PELVIS, B_ABDOMEN, B_THORAX};
        for (int k = 0; k < 3; ++k) {
            int nb = coreNeighbors[k];
            if (nb != bid) rig.bodies[nb].v = limitVec(rig.bodies[nb].v + effDv * coreNeighborScale, 12.f);
        }
    } else if (armHitBody) {
        rig.bodies[B_THORAX].v = limitVec(rig.bodies[B_THORAX].v + effDv * 0.42f, 12.f);
        rig.bodies[B_ABDOMEN].v = limitVec(rig.bodies[B_ABDOMEN].v + effDv * 0.22f, 12.f);
    } else if (legHitBody) {
        rig.bodies[B_PELVIS].v = limitVec(rig.bodies[B_PELVIS].v + effDv * 0.28f, 12.f);
    }

    if (lenSq(rig.hitDir) < 1.e-4f && lenSq(cleanAcc) > 1.e-4f) {
        rig.hitDir = normalizeSafe(cleanAcc, {0.f, 0.f, 1.f});
    }

    // Apply realistic off-center rotational torque for shoulder/torso/head hits so hit side whips back.
    Vec3 impDir = normalizeSafe(effDv, {0.f, 0.f, 1.f});
    Vec3 lever = b.x - rig.bodies[B_PELVIS].x;
    Vec3 spinAxis = cross(lever, impDir);
    if (lenSq(spinAxis) > 1.e-5f) {
        Vec3 normAxis = normalizeSafe(spinAxis, {0.f, 1.f, 0.f});
        float torqueScale = (armHitBody ? 1.85f : (1.4f * pitchScale)) * tierWhipScale;
        float torqueCap = (armHitBody ? 7.5f : (6.f * pitchScale)) * tierWhipScale;
        Vec3 addW = limitVec(normAxis * (len(effDv) * torqueScale), fmaxf(torqueCap, 0.1f));
        rig.bodies[B_THORAX].omega = limitVec(rig.bodies[B_THORAX].omega + addW, 14.f);
        rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + addW * (armHitBody ? (4.2f / 7.5f) : 0.6f), 14.f);
        if (headHitBody) {
            Vec3 headW = limitVec(normAxis * (len(effDv) * 1.6f), 7.5f);
            rig.bodies[B_HEAD].omega = limitVec(rig.bodies[B_HEAD].omega + headW * 1.15f, 14.f);
            rig.bodies[B_NECK].omega = limitVec(rig.bodies[B_NECK].omega + headW * 0.65f, 14.f);
        }
    }
    if (isBlast) {
        bool lowBlast = (bid >= B_THIGH_L) || (accel.y > 0.35f * fmaxf(len(accel), 1.f));
        Vec3 blastDirXZ = normalizeSafe({dv.x, 0.f, dv.z}, {0.f, 0.f, 1.f});
        Vec3 flipAxis = normalizeSafe(cross({0.f, 1.f, 0.f}, blastDirXZ), {1.f, 0.f, 0.f});
        for (int i = 0; i < NUM_BODIES; ++i) {
            if (i == bid) continue;
            float bScale = (lowBlast && i >= B_THIGH_L) ? 0.95f : 0.72f;
            rig.bodies[i].v = limitVec(rig.bodies[i].v + dv * bScale, 12.f);
        }
        if (lowBlast) {
            rig.bodies[B_PELVIS].omega  = limitVec(rig.bodies[B_PELVIS].omega  - flipAxis * 4.2f, 14.f);
            rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega - flipAxis * 4.2f, 14.f);
            rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  - flipAxis * 3.8f, 14.f);
        } else {
            float rollSign = (rig.asymmetry >= 0.f) ? 1.f : -1.f;
            rig.bodies[B_THORAX].omega  = limitVec(rig.bodies[B_THORAX].omega  + blastDirXZ * (3.6f * rollSign) + Vec3{0.f, 4.4f * rollSign, 0.f}, 14.f);
            rig.bodies[B_ABDOMEN].omega = limitVec(rig.bodies[B_ABDOMEN].omega + blastDirXZ * (3.2f * rollSign) + Vec3{0.f, 3.6f * rollSign, 0.f}, 14.f);
        }
    }
    if (rig.asleep) {
        rig.lastWakeAge = rig.age;
        rig.wokenFromSleep = true;
        rig.stopped = true;
        rig.accum = 0.f;
        rig.hangTimer = 0.f;
        rig.timeSinceCol = 0.f;
        rig.grip.handBody = 0;
        for (int p = 0; p < NUM_PROBES; ++p) {
            rig.probes[p].snagTimer = 0.f;
            rig.probes[p].detachTimer = 0.f;
        }
    } else if (rig.wokenFromSleep && (rig.age - rig.lastWakeAge) > 1.0f) {
        rig.lastWakeAge = rig.age;
    }
    rig.asleep = false;
    rig.sleepAccum = 0.f;
}

} // namespace rb
