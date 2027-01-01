#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <wincrypt.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "dynamics.h"
#include "skinning_bridge.h"

using namespace motion;

static_assert(sizeof(void*) == 4 && sizeof(motion::Vec) == 12);
static_assert(sizeof(rb::Vec3) == 12 && sizeof(rb::Vec4) == 16);

static HMODULE module;
static wchar_t ini[MAX_PATH], journal[MAX_PATH];
static Config cfg{0, 40, 35, 12, 1800, 25, 0, 1, 100, 125, 65, 80};
static Options opt{0, 32, 85, 45, 550, 80, 650, 1, 65, 1600, 65, 80, 300};
static rb::RbConfig rbCfg{125, 12, 80, 100, 65, 40, 35, 65, 1800, 45, 550,
                          80, 650, 80, 75, 85, 300, 1, 1, 65, 1600, 85};
static volatile LONG started, busy, eligibleClips, skipLogs;
static uint32_t sequence;
static int openingPercent=0;
static constexpr uintptr_t activateAddress = 0x7c6560, integrateAddress = 0x7c7e50;

static void logLine(const char* fmt, ...) {
    char buf[640];
    va_list ap;
    va_start(ap, fmt);
    int len = vsnprintf(buf, sizeof buf - 2, fmt, ap);
    va_end(ap);
    if (len <= 0 || len >= int(sizeof buf) - 2) return;
    buf[len++] = '\r';
    buf[len++] = '\n';
    HANDLE f = CreateFileW(journal, FILE_APPEND_DATA, FILE_SHARE_READ, nullptr, OPEN_ALWAYS,
                           FILE_ATTRIBUTE_NORMAL, nullptr);
    if (f != INVALID_HANDLE_VALUE) {
        DWORD done;
        WriteFile(f, buf, len, &done, nullptr);
        CloseHandle(f);
    }
}

static bool matchesClient(const wchar_t* file) {
    static const BYTE expected[] = {
        0x1e,0xeb,0xde,0x47,0x10,0xf8,0x00,0xf7,0x12,0xa0,0x5b,0x1e,0xce,0xe2,0xba,0x86,
        0x2c,0x14,0x4f,0x47,0x8d,0xf8,0x9b,0x58,0xe5,0x4c,0x91,0x2e,0x85,0x7e,0xe7,0x8c};
    HANDLE f = CreateFileW(file, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_DELETE, nullptr,
                           OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (f == INVALID_HANDLE_VALUE) return false;
    HCRYPTPROV provider = 0;
    HCRYPTHASH hash = 0;
    BYTE data[8192], sum[32];
    DWORD size = sizeof sum, n = 0;
    bool ok = CryptAcquireContextW(&provider, nullptr, nullptr, PROV_RSA_AES, CRYPT_VERIFYCONTEXT)
           && CryptCreateHash(provider, CALG_SHA_256, 0, 0, &hash);
    while (ok) {
        ok = ReadFile(f, data, sizeof data, &n, nullptr) != 0;
        if (!ok || !n) break;
        ok = CryptHashData(hash, data, n, 0) != 0;
    }
    ok = ok && CryptGetHashParam(hash, HP_HASHVAL, sum, &size, 0)
            && size == sizeof expected && !memcmp(sum, expected, sizeof expected);
    if (hash) CryptDestroyHash(hash);
    if (provider) CryptReleaseContext(provider, 0);
    CloseHandle(f);
    return ok;
}

template<class T> static T readAt(const void* ptr, unsigned offset) {
    T value;
    memcpy(&value, static_cast<const BYTE*>(ptr) + offset, sizeof value);
    return value;
}

template<class T> static void storeAt(void* ptr, unsigned offset, const T& value) {
    memcpy(static_cast<BYTE*>(ptr) + offset, &value, sizeof value);
}

struct SegBaseline {
    void* seg;
    SegLimits base;
};
struct Fall {
    void *owner, *root;
    uint32_t id;
    float age;
    Profile profile;
    unsigned adjusted;
    Dynamics state;
    SegBaseline segs[11];
};
struct HybridPlan {
    void *owner, *clip;
    int handoffPct;
};
struct PendingHit {
    void* owner;
    uint32_t mask;
    Vec dir;
};
struct PendingHybridRb {
    void* owner;
    rb::Vec3 linVel[rb::NUM_BODIES];
    rb::Vec3 angVel[rb::NUM_BODIES];
    bool active;
};
struct RbSlot {
    void* owner;
    void* rootSeg;
    void* rootPt;
    void* frames[rb::NUM_BONES];
    uint32_t logFlags;
    rb::Rig rig;
};

static Fall falls[128];
static RbSlot rbSlots[64];
static HybridPlan hybrids[32];
static PendingHit pendingHits[32];
static PendingHybridRb pendingHybridRb[16];
static unsigned cursor, rbCursor, hybridCursor, pendingCursor, hybridRbCursor;

static Fall* findFall(void* c) {
    for (auto& f : falls) if (f.owner == c) return &f;
    return nullptr;
}

static RbSlot* findRbSlot(void* c) {
    for (auto& s : rbSlots) if (s.owner == c) return &s;
    return nullptr;
}

static void eraseRbSlot(void* c) {
    for (auto& s : rbSlots) {
        if (s.owner == c) {
            s.owner = nullptr;
            s.rootSeg = nullptr;
            s.rootPt = nullptr;
        }
    }
}

static RbSlot* allocRbSlot(void* c) {
    RbSlot* s = findRbSlot(c);
    if (!s) {
        for (auto& it : rbSlots) {
            if (!it.owner) { s = &it; break; }
        }
    }
    if (!s) {
        for (unsigned k = 0; k < 64u; ++k) {
            unsigned idx = (rbCursor + k) % 64u;
            RbSlot& it = rbSlots[idx];
            if (it.rig.asleep || (it.rig.age - it.rig.lastWakeAge) >= 6.f) {
                s = &it;
                rbCursor = (idx + 1u) % 64u;
                break;
            }
        }
    }
    if (!s) s = &rbSlots[rbCursor++ % 64u];
    return s;
}

static int countActiveRbSlots() {
    int count = 0;
    for (const auto& s : rbSlots) {
        if (s.owner && !s.rig.asleep) ++count;
    }
    return count;
}

static void recordPendingHit(void* c, uint32_t mask, Vec dir) {
    PendingHit* slot = nullptr;
    for (auto& p : pendingHits) {
        if (p.owner == c || !p.owner) { slot = &p; if (p.owner == c) break; }
    }
    if (!slot) slot = &pendingHits[pendingCursor++ % 32u];
    *slot = {c, mask, dir};
}

static PendingHit consumePendingHit(void* c) {
    for (auto& p : pendingHits) {
        if (p.owner == c) {
            PendingHit copy = p;
            p = {};
            return copy;
        }
    }
    return {};
}

static void storePendingHybridRb(void* c, const rb::Vec3* lin, const rb::Vec3* ang) {
    PendingHybridRb* slot = nullptr;
    for (auto& p : pendingHybridRb) {
        if (p.owner == c || !p.owner) { slot = &p; if (p.owner == c) break; }
    }
    if (!slot) slot = &pendingHybridRb[hybridRbCursor++ % 16u];
    slot->owner = c;
    slot->active = true;
    for (int i = 0; i < rb::NUM_BODIES; ++i) {
        slot->linVel[i] = lin[i];
        slot->angVel[i] = ang[i];
    }
}

static bool consumePendingHybridRb(void* c, rb::Vec3* outLin, rb::Vec3* outAng) {
    for (auto& p : pendingHybridRb) {
        if (p.owner == c && p.active) {
            for (int i = 0; i < rb::NUM_BODIES; ++i) {
                outLin[i] = p.linVel[i];
                outAng[i] = p.angVel[i];
            }
            p.owner = nullptr;
            p.active = false;
            return true;
        }
    }
    return false;
}

static void clearHybrid(void* c) {
    for (auto& h : hybrids) {
        if (h.owner == c) { h.owner = nullptr; h.clip = nullptr; h.handoffPct = 0; }
    }
}

static int findHybrid(void* c, void* clip) {
    for (const auto& h : hybrids) {
        if (h.owner == c && h.clip == clip) return h.handoffPct;
    }
    return 0;
}

static void armHybrid(void* c, void* clip, int handoffPct) {
    HybridPlan* slot = nullptr;
    for (auto& h : hybrids) {
        if (h.owner == c || !h.owner) { slot = &h; if (h.owner == c) break; }
    }
    if (!slot) slot = &hybrids[hybridCursor++ % 32u];
    *slot = {c, clip, handoffPct};
}

struct Health { int current, maximum; };
static Health health(const void* c) {
    auto actor = readAt<void*>(c, 0);
    if (!actor) return {-1, 0};
    return {readAt<int>(actor, 0xec), readAt<int>(actor, 0x11c)};
}

static bool completeRig(void* c) {
    if (!c) return false;
    for (unsigned i = 0; i < 11; ++i)
        if (!readAt<void*>(c, 0x6848u + 4u * i)) return false;
    for (unsigned i = 0; i < 16; ++i)
        if (!readAt<void*>(c, 0x6874u + 4u * i)) return false;
    for (unsigned i = 0; i < 23; ++i)
        if (!readAt<void*>(c, 0x14u + 0x440u * i)) return false;
    return readAt<void*>(c, 0x68b4u) == readAt<void*>(c, 0x6848u) &&
           readAt<void*>(c, 0x68b8u) == readAt<void*>(c, 0x6874u);
}

static bool validRbContext(void* c, const RbSlot* s) {
    if (!c || !s || s->owner != c) return false;
    if (readAt<void*>(c, 0x68b4u) != s->rootSeg ||
        readAt<void*>(c, 0x68b8u) != s->rootPt ||
        readAt<void*>(c, 0x6744u) || readAt<void*>(c, 0x6844u) ||
        !readAt<void*>(c, 8)) return false;
    for (int g = 0; g < rb::NUM_BONES; ++g) {
        if (readAt<void*>(c, 0x14u + 0x440u * unsigned(g)) != s->frames[g]) return false;
    }
    return true;
}

static void consumeHitImpulsesForRb(void* c, RbSlot* s) {
    if (!c || !s) return;
    BYTE* buf = readAt<BYTE*>(c, 0x68e0u);
    if (!buf) return;
    void* slots[16]{};
    for (int i = 0; i < 16; ++i) slots[i] = readAt<void*>(c, 0x6874u + 4u * unsigned(i));

    for (int k = 0; k < 8; ++k) {
        BYTE* entry = buf + k * 0x30;
        void* pt = readAt<void*>(entry, 0x00u);
        if (!pt) continue;
        Vec oldA = readAt<Vec>(entry, 0x10u);
        float rem = readAt<float>(entry, 0x20u);
        int ptIdx = 1;
        for (int i = 0; i < 16; ++i) {
            if (slots[i] == pt) { ptIdx = i; break; }
        }
        bool wasUnknown = (s->rig.hitZone == rb::HIT_UNKNOWN);
        bool isBlast = (dot(oldA, oldA) > 180.f * 180.f) || (s->rig.hitZone == rb::HIT_BLAST);
        if (wasUnknown) {
            if (isBlast) s->rig.hitZone = rb::HIT_BLAST;
            else if (ptIdx == 3) s->rig.hitZone = rb::HIT_HEAD;
            else if (ptIdx == 5 || ptIdx == 6) s->rig.hitZone = rb::HIT_ARM_A;
            else if (ptIdx == 8 || ptIdx == 9) s->rig.hitZone = rb::HIT_ARM_B;
            else if (ptIdx == 11 || ptIdx == 12) s->rig.hitZone = rb::HIT_LEG_A;
            else if (ptIdx == 14 || ptIdx == 15) s->rig.hitZone = rb::HIT_LEG_B;
            else s->rig.hitZone = rb::HIT_TORSO;
            if (rb::lenSq({oldA.x,oldA.y,oldA.z})>1.e-5f)
                s->rig.hitDir=rb::normalizeSafe({oldA.x,oldA.y,oldA.z},s->rig.hitDir);
            if (s->rig.hitZone == rb::HIT_HEAD) s->rig.archetype = rb::ARCH_DROP;
            else if (s->rig.hitZone == rb::HIT_BLAST) s->rig.archetype = rb::ARCH_BLAST;
        }
        isBlast = isBlast || (s->rig.hitZone == rb::HIT_BLAST);
        // HD2 writes the initial fatal bullet impulse into C+0x68E0 at 0x7B341D, right after
        // 0x7B2F58 (activated -> initOrWakeRbRig -> planFall). Keep the opening alive on Frame 1
        // and only interrupt on genuinely subsequent shots or blasts.
        bool initialFatalShot = s->rig.opening.active && !isBlast &&
                                s->rig.opening.time <= 0.03f && s->rig.age == 0.f;
        if (initialFatalShot) {
            rb::Vec3 prevV[rb::NUM_BODIES]{};
            rb::Vec3 prevW[rb::NUM_BODIES]{};
            for (int i = 0; i < rb::NUM_BODIES; ++i) {
                prevV[i] = s->rig.bodies[i].v;
                prevW[i] = s->rig.bodies[i].omega;
            }
            rb::applyHitSlotToRig(s->rig, rbCfg, ptIdx, {oldA.x, oldA.y, oldA.z}, rem);
            if (wasUnknown && s->rig.hitZone == rb::HIT_HEAD) {
                rb::planFall(s->rig, openingPercent);
            } else {
                for (int i = 0; i < rb::NUM_BODIES; ++i) {
                    s->rig.opening.v[i] = rb::limitVec(
                        s->rig.opening.v[i] + (s->rig.bodies[i].v - prevV[i]) * 0.35f, 6.5f);
                    s->rig.opening.w[i] = rb::limitVec(
                        s->rig.opening.w[i] + (s->rig.bodies[i].omega - prevW[i]) * 0.35f, 10.f);
                }
            }
        } else {
            if (cfg.trace && s->rig.opening.active)
                logLine("fall=%u opening_interrupt ran_ms=%u blast=%u",
                        s->rig.id, unsigned(s->rig.opening.time * 1000.f + 0.5f),
                        unsigned(isBlast));
            s->rig.opening.active = false;
            rb::applyHitSlotToRig(s->rig, rbCfg, ptIdx, {oldA.x, oldA.y, oldA.z}, rem);
        }
        // Clear slot+0x00 so HD2's 0x7CDA70 can immediately reuse it on future hits/blasts.
        storeAt<void*>(entry, 0x00u, nullptr);
    }

    BYTE* buf2 = readAt<BYTE*>(c, 0x68e4u);
    if (buf2) {
        for (int k = 0; k < 2; ++k) storeAt<void*>(buf2 + k * 0x30, 0x00u, nullptr);
    }
}

static rb::Vec3 extractInheritedVel(void* c, bool hasContext) {
    if (!c || hasContext) return {};
    float x = readAt<float>(c, 0x63d0u);
    float z = readAt<float>(c, 0x63d8u);
    if (!(fabsf(x) < 1000.f && fabsf(z) < 1000.f)) return {};
    float n2 = x * x + z * z;
    if (n2 > 25.f) {
        float scale = 5.f / sqrtf(n2);
        x *= scale;
        z *= scale;
    }
    if (n2 < 1.e-6f) return {};
    return {x * 0.55f, 0.f, z * 0.55f};
}

static void logRbPose(const rb::Rig& rig, uint32_t id, unsigned ms) {
    rb::Vec3 p0 = rb::bodyEndpointWorld(rig.bodies[rb::B_PELVIS], false, true);
    if (!rb::finiteVec(p0)) return;
    struct Lm { int id; rb::Vec3 w; };
    const Lm lms[10] = {
        {2,  rb::bodyEndpointWorld(rig.bodies[rb::B_THORAX], true, true)},
        {3,  rb::bodyEndpointWorld(rig.bodies[rb::B_HEAD], false, true)},
        {5,  rb::bodyEndpointWorld(rig.bodies[rb::B_UARM_L], true, true)},
        {6,  rb::bodyEndpointWorld(rig.bodies[rb::B_FARM_L], true, true)},
        {8,  rb::bodyEndpointWorld(rig.bodies[rb::B_UARM_R], true, true)},
        {9,  rb::bodyEndpointWorld(rig.bodies[rb::B_FARM_R], true, true)},
        {11, rb::bodyEndpointWorld(rig.bodies[rb::B_THIGH_L], true, true)},
        {12, rb::bodyEndpointWorld(rig.bodies[rb::B_SHIN_L], true, true)},
        {14, rb::bodyEndpointWorld(rig.bodies[rb::B_THIGH_R], true, true)},
        {15, rb::bodyEndpointWorld(rig.bodies[rb::B_SHIN_R], true, true)}
    };
    char line[480]{};
    unsigned used = 0;
    for (int k = 0; k < 10; ++k) {
        rb::Vec3 d = lms[k].w - p0;
        int n = snprintf(line + used, sizeof line - used, " p%d=%.3f,%.3f,%.3f",
                         lms[k].id, double(d.x), double(d.y), double(d.z));
        if (n <= 0 || unsigned(n) >= sizeof line - used) break;
        used += unsigned(n);
    }
    logLine("pose=%u t_ms=%u%s", id, ms, line);
}

static bool initOrWakeRbRig(void* c, void* root, bool hasContext, bool isWake) {
    if (!c || readAt<void*>(c, 0x6844u) || readAt<BYTE>(c, 0x6912u) || !completeRig(c)) {
        eraseRbSlot(c);
        return false;
    }

    if (isWake) {
        RbSlot* existing = findRbSlot(c);
        if (validRbContext(c, existing)) {
            PendingHit ph = consumePendingHit(c);
            uint8_t hz = rb::classifyHitMask(ph.mask);
            if (hz != rb::HIT_UNKNOWN) existing->rig.hitZone = hz;
            if (dot(ph.dir, ph.dir) > 1.e-4f) {
                existing->rig.hitDir = {ph.dir.x, ph.dir.y, ph.dir.z};
            }
            existing->rig.lastWakeAge = existing->rig.age;
            existing->rig.wokenFromSleep = true;
            existing->rig.asleep = false;
            existing->rig.sleepAccum = 0.f;
            existing->rig.accum = 0.f;
            existing->rig.hangTimer = 0.f;
            existing->rig.timeSinceCol = 0.f;
            existing->rig.grip.handBody = 0;
            for (int p = 0; p < rb::NUM_PROBES; ++p) {
                existing->rig.probes[p].snagTimer = 0.f;
                existing->rig.probes[p].detachTimer = 0.f;
            }
            existing->rig.stopped = true;
            existing->logFlags &= ~64u;
            consumeHitImpulsesForRb(c, existing);
            storeAt<float>(c, 0x68d0u, 1.f);
            if (cfg.trace)
                logLine("fall=%u solver=xpbd17 wake=1 zone=%u", existing->rig.id,
                        unsigned(existing->rig.hitZone));
            return true;
        }
    }

    void* frames[rb::NUM_BONES]{};
    rb::Vec3 bPos[rb::NUM_BONES]{};
    rb::Quat bRot[rb::NUM_BONES]{};
    if (!rb::readGraphicSkeleton(c, frames, bPos, bRot)) {
        eraseRbSlot(c);
        return false;
    }

    PendingHit ph = consumePendingHit(c);
    uint8_t hitZone = rb::classifyHitMask(ph.mask);
    rb::Vec3 hitDir{ph.dir.x, ph.dir.y, ph.dir.z};
    uint32_t id = ++sequence;
    uint32_t seed = uint32_t(cfg.seed) + id * 0x9e3779b9u;
    rb::Vec3 inhVel = extractInheritedVel(c, hasContext);

    rb::Vec3 hLin[rb::NUM_BODIES]{}, hAng[rb::NUM_BODIES]{};
    bool hasHybrid = consumePendingHybridRb(c, hLin, hAng);

    RbSlot* s = allocRbSlot(c);
    s->owner = c;
    s->rootSeg = readAt<void*>(c, 0x68b4u);
    s->rootPt = root ? root : readAt<void*>(c, 0x68b8u);
    for (int g = 0; g < rb::NUM_BONES; ++g) s->frames[g] = frames[g];
    s->logFlags = 0;

    if (!rb::initRigFromGraphicBones(s->rig, rbCfg, id, seed, hitZone, hitDir,
                                     bPos, bRot, inhVel,
                                     hasHybrid ? hLin : nullptr,
                                     hasHybrid ? hAng : nullptr)) {
        eraseRbSlot(c);
        return false;
    }

    if (!isWake) rb::applyLiveFallAntiRepeat(s->rig);
    consumeHitImpulsesForRb(c, s);
    if (!isWake) rb::planFall(s->rig,openingPercent);
    if (cfg.trace) logLine("fall=%u intro_ms=%u variant=%u choreo=%u stance=%u arms=%u ground=%u bouts=%u chain=%u,%u,%u,%u dir=%.2f,%.2f,%.2f",id,
        unsigned(s->rig.opening.duration*1000),s->rig.opening.variant,
        unsigned(s->rig.opening.choreo),unsigned(s->rig.opening.stance),
        unsigned(s->rig.opening.armStyle),unsigned(s->rig.gesture),
        unsigned(s->rig.agonyBouts),unsigned(s->rig.agonyChain[0]),unsigned(s->rig.agonyChain[1]),
        unsigned(s->rig.agonyChain[2]),unsigned(s->rig.agonyChain[3]),
        s->rig.opening.dir.x,s->rig.opening.dir.y,s->rig.opening.dir.z);
    rb::syncNativeLandmarks(c, s->rig);
    storeAt<float>(c, 0x68d0u, 1.f);
    clearHybrid(c);

    if (cfg.trace) {
        logLine("fall=%u solver=xpbd17 mode=%u seed=%u zone=%u arch=%u style=%u grav=%d",
                id, unsigned(readAt<uint16_t>(c, 0x6748u)), seed,
                unsigned(s->rig.hitZone), unsigned(s->rig.archetype),
                unsigned(s->rig.fallStyle), rbCfg.gravityPercent);
        s->logFlags |= 1u;
        if (cfg.trace >= 2) logRbPose(s->rig, id, 0);
    }
    return true;
}

// =========================================================================
// Legacy Mode=1 (Observation) and Mode=2 (Verlet v3) implementation
// =========================================================================
static void applyJointVariation(void* c, Fall* f, uint32_t seed) {
    if (cfg.mode != 2) return;
    for (int s = 0; s < 11; ++s) {
        void* seg = readAt<void*>(c, 0x6848u + 4u * unsigned(s));
        if (!seg) { f->segs[s].seg = nullptr; continue; }
        if (f->segs[s].seg != seg) {
            if (!opt.jointVariety) continue;
            SegLimits b{};
            b.weight = readAt<float>(seg, 0x198u);
            for (int a = 0; a < 3; ++a) {
                b.minB[a] = readAt<float>(seg, 0x1b0u + 4u * unsigned(a));
                b.sqrtB[a] = readAt<float>(seg, 0x1c0u + 4u * unsigned(a));
                b.maxD[a] = readAt<float>(seg, 0x1d0u + 4u * unsigned(a));
                b.sqrtD[a] = readAt<float>(seg, 0x1e0u + 4u * unsigned(a));
            }
            f->segs[s] = {seg, b};
        }
        SegLimits out{};
        varySegment(s, seed, opt.jointVariety, f->profile.archetype, f->segs[s].base, out);
        storeAt(seg, 0x198u, out.weight);
        for (int a = 0; a < 3; ++a) {
            if (!isNaNLimit(f->segs[s].base.minB[a])) {
                storeAt(seg, 0x1b0u + 4u * unsigned(a), out.minB[a]);
                storeAt(seg, 0x1c0u + 4u * unsigned(a), out.sqrtB[a]);
            }
            if (!isNaNLimit(f->segs[s].base.maxD[a])) {
                storeAt(seg, 0x1d0u + 4u * unsigned(a), out.maxD[a]);
                storeAt(seg, 0x1e0u + 4u * unsigned(a), out.sqrtD[a]);
            }
        }
    }
}

static void beginFallLegacy(void* c, void* root) {
    Fall* f = findFall(c);
    if (!f) {
        for (auto& slot : falls) if (!slot.owner) { f = &slot; break; }
        if (!f) for (auto& slot : falls) if (slot.age >= 6.f) { f = &slot; break; }
        if (!f) f = &falls[cursor++ % 128u];
    }
    SegBaseline saved[11]{};
    if (f->owner == c) {
        for (int s = 0; s < 11; ++s) saved[s] = f->segs[s];
    }
    PendingHit ph = consumePendingHit(c);
    uint32_t id = ++sequence;
    uint32_t seed = uint32_t(cfg.seed) + id * 0x9e3779b9u;
    *f = {c, root, id, 0.f, generate(seed, cfg), 0, {}, {}};
    for (int s = 0; s < 11; ++s) f->segs[s] = saved[s];
    Random r{seed ? seed : 1u};
    r.signedUnit();
    f->state.pattern = r.state;
    f->state.hitZone = classifyHit(ph.mask);
    f->state.hitDir = ph.dir;
    if (f->state.hitZone == HIT_HEAD) {
        f->profile.archetype = ARCH_BUCKLE;
        f->profile.body = f->profile.body * 0.45f;
        f->profile.shoulder[0] = f->profile.shoulder[0] * 0.45f;
        f->profile.shoulder[1] = f->profile.shoulder[1] * 0.45f;
    }
    applyJointVariation(c, f, seed);
    clearHybrid(c);
    if (cfg.trace)
        logLine("fall=%u mode=%u seed=%u zone=%u arch=%u joints=%d grav=%d", id,
                unsigned(readAt<uint16_t>(c, 0x6748u)), seed, unsigned(f->state.hitZone),
                unsigned(f->profile.archetype), cfg.mode == 2 ? opt.jointVariety : 0, cfg.gravity);
}

static void logPoseLegacy(const Sample* points, uint32_t id, unsigned ms) {
    if (!valid(points[0].pos)) return;
    char line[480]{};
    unsigned used = 0;
    const int landmarks[] = {2, 3, 5, 6, 8, 9, 11, 12, 14, 15};
    for (int i : landmarks) {
        if (!points[i].present || !valid(points[i].pos)) continue;
        Vec d = points[i].pos - points[0].pos;
        int n = snprintf(line + used, sizeof line - used, " p%d=%.3f,%.3f,%.3f", i,
                         double(d.x), double(d.y), double(d.z));
        if (n <= 0 || unsigned(n) >= sizeof line - used) break;
        used += unsigned(n);
    }
    logLine("pose=%u t_ms=%u%s", id, ms, line);
}

static void sanitizeHitImpulsesLegacy(void* c, Fall* f, void* const* slots) {
    if (cfg.mode != 2 || (cfg.hitForce == 100 && opt.euphoria <= 0)) return;
    BYTE* buf = readAt<BYTE*>(c, 0x68e0u);
    if (!buf) return;
    for (int s = 0; s < 8; ++s) {
        BYTE* slot = buf + s * 0x30;
        void* pt = readAt<void*>(slot, 0x00u);
        float marker = readAt<float>(slot, 0x24u);
        if (!pt || !(marker > 0.f)) continue;
        Vec oldA = readAt<Vec>(slot, 0x10u);
        float rem = readAt<float>(slot, 0x20u);
        if (!valid(oldA) || !(rem >= 0.f && rem <= 2.f)) continue;

        bool isBlast = (f->state.hitZone == HIT_BLAST) || (dot(oldA, oldA) > 180.f * 180.f);
        if (f->state.hitZone == HIT_UNKNOWN) {
            if (isBlast) f->state.hitZone = HIT_BLAST;
            else if (pt == slots[3]) f->state.hitZone = HIT_HEAD;
            else if (pt == slots[5] || pt == slots[6]) f->state.hitZone = HIT_ARM_A;
            else if (pt == slots[8] || pt == slots[9]) f->state.hitZone = HIT_ARM_B;
            else if (pt == slots[11] || pt == slots[12]) f->state.hitZone = HIT_LEG_A;
            else if (pt == slots[14] || pt == slots[15]) f->state.hitZone = HIT_LEG_B;
            else if (pt == slots[0] || pt == slots[1] || pt == slots[2]) f->state.hitZone = HIT_TORSO;
        }
        if (dot(f->state.hitDir, f->state.hitDir) < 1.e-4f) {
            float mq = dot(oldA, oldA);
            if (mq > 1.e-4f) f->state.hitDir = oldA * (1.f / sqrtf(mq));
        }

        float scale = clampf(cfg.hitForce * 0.01f, 0.2f, 1.2f);
        Vec newA{};
        float newRem = rem;
        if (isBlast) {
            newA = {oldA.x * (0.4f + 0.5f * scale), oldA.y > 0.f ? oldA.y * 0.40f : oldA.y,
                    oldA.z * (0.4f + 0.5f * scale)};
            if (newRem > 0.14f) newRem = 0.14f;
        } else {
            Vec horiz = limit({oldA.x * scale, 0.f, oldA.z * scale}, 38.f);
            float ny = oldA.y > 0.f ? oldA.y * 0.04f : oldA.y * 0.70f;
            newA = {horiz.x, ny, horiz.z};
            if (newRem > 0.085f) newRem = 0.085f;
        }
        Vec curL = readAt<Vec>(pt, 0x80u);
        if (valid(curL) && dot(curL, curL) > 1.e-4f) storeAt(pt, 0x80u, curL - oldA + newA);
        storeAt(slot, 0x10u, newA);
        storeAt(slot, 0x20u, newRem);
        storeAt(slot, 0x24u, -1.f);
    }
}

static void stepLegacy(void* c, void* root, float h) {
    Fall* f = findFall(c);
    if (!f || !root || f->root != root || f->age >= 6.f) return;
    if (readAt<void*>(c, 0x68b8u) != root || readAt<void*>(c, 0x6874u) != root ||
        readAt<void*>(c, 0x6744u) || readAt<void*>(c, 0x6844u) || readAt<BYTE>(c, 0x6912u) ||
        !(h >= 0.01f && h <= 0.04f)) {
        if (cfg.trace) logLine("fall=%u skipped (context, rig or timing)", f->id);
        f->age = 6.f;
        return;
    }
    Sample points[16]{};
    void* slots[16];
    unsigned mask = 0, contacts = 0;
    for (int i = 0; i < 16; ++i) {
        void* p = slots[i] = readAt<void*>(c, 0x6874u + unsigned(i) * 4u);
        if (!p) continue;
        Sample& s = points[i];
        s.present = true;
        s.pos = readAt<Vec>(p, 0x30u);
        s.prev = readAt<Vec>(p, 0x40u);
        s.contact = (readAt<BYTE>(p, 0x158u) & 3u) != 0;
        if (s.contact) {
            s.normal = readAt<Vec>(p, 0x120u);
            contacts |= 1u << i;
        }
    }
    if (cfg.trace && f->age == 0.f) {
        Health hp = health(c);
        logLine("fall=%u health=%d/%d subdivisions=%u", f->id, hp.current, hp.maximum,
                unsigned(readAt<uint32_t>(c, 0x6900u)));
    }
    if (cfg.mode == 2) {
        if (f->age == 0.f && cfg.restMs != 1000 && readAt<float>(c, 0x68ecu) == 1.f) {
            storeAt(c, 0x68ecu, cfg.restMs * 0.001f);
            if (cfg.restMs > 1500 && readAt<float>(c, 0x68f0u) == 4.f)
                storeAt(c, 0x68f0u, cfg.restMs * 0.001f + 3.f);
        }
        if (f->age == 0.f && cfg.gravity != 100 && readAt<float>(c, 0x68c4u) < -1.f)
            storeAt(c, 0x68c4u, -9.f * (cfg.gravity * 0.01f));
        sanitizeHitImpulsesLegacy(c, f, slots);
        float curGy = readAt<float>(c, 0x68c4u);
        if (f->age < 5.5f && cfg.gravity > 100 && curGy < -1.f) {
            float extraCore = -9.f * ((cfg.gravity - 100) * 0.0045f);
            static const int coreIds[3] = {0, 1, 2};
            static const float coreW[3] = {1.10f, 0.90f, 0.75f};
            for (int k = 0; k < 3; ++k) {
                int id = coreIds[k];
                if (slots[id] && !points[id].contact) {
                    Vec la = readAt<Vec>(slots[id], 0x80u);
                    if (valid(la)) {
                        la.y += extraCore * coreW[k];
                        storeAt(slots[id], 0x80u, la);
                    }
                }
            }
        }
        unsigned supportCount = readAt<BYTE>(c, 0x6910u);
        float globalG = readAt<float>(c, 0x68d0u);
        Vec dv[16]{};
        Health hp = health(c);
        int prior = f->state.grip.hand;
        bool reacted = f->state.reacted;
        dynamics(opt, f->state, points, h, f->age, hp.current, hp.maximum,
                 supportCount, globalG, curGy, dv);
        if (cfg.trace && (prior != f->state.grip.hand || reacted != f->state.reacted))
            logLine("fall=%u t_ms=%u grip=%d reacted=%u health=%d/%d", f->id,
                    unsigned(f->age * 1000), f->state.grip.hand, unsigned(f->state.reacted),
                    hp.current, hp.maximum);
        for (int i = 0; i < 16; ++i) {
            Vec result = points[i].prev;
            bool edited = modify(cfg, f->profile, points, i, h, f->age, result);
            if (dot(dv[i], dv[i]) > 1.e-12f) {
                result = result - dv[i] * h;
                edited = true;
            }
            if (edited && slots[i] && valid(result)) {
                storeAt(slots[i], 0x40u, result);
                mask |= 1u << i;
                if (points[i].contact) ++f->adjusted;
            }
        }
    }
    float next = f->age + h;
    if (cfg.trace && (f->age == 0.f || (f->age < 0.5f && next >= 0.5f) ||
                      (f->age < 1.f && next >= 1.f) || (f->age < 2.f && next >= 2.f) ||
                      (f->age < 3.5f && next >= 3.5f) || next >= 6.f)) {
        logLine("fall=%u t_ms=%u h_us=%u contacts=%04x edited=%04x contact_edits=%u rest_ms=%.0f",
                f->id, unsigned(f->age * 1000 + 0.5f), unsigned(h * 1000000 + 0.5f),
                contacts, mask, f->adjusted, double(readAt<float>(c, 0x68ecu)) * 1000);
        if (cfg.trace >= 2) logPoseLegacy(points, f->id, unsigned(f->age * 1000 + 0.5f));
    }
    f->age = next;
}

// =========================================================================
// Detour Hooks (9 verified Direct CALL sites)
// =========================================================================
using Activate = void (__thiscall *)(void*, void*, void*, uint32_t);
using Integrate = void (__thiscall *)(void*, void*, float);
using Animate = void (__thiscall *)(void*);
using Select = void (__thiscall *)(void*, uint32_t, const void*, void*, uint32_t, void*);
using SimulateBlock = void (__thiscall *)(void*, int);
using InterpPoseFn = void (__thiscall *)(void*, void*, float);
using ApplyToModelFn = void (__thiscall *)(void*, void*, float);
using Duration = int (__stdcall *)(void*);

// Only the read path calls this site. Leave the stream and writer untouched.
using ReadPoints = void (__thiscall *)(void*, void*, void*);
static void __fastcall loadedPoints(void* c, void*, void* stream, void* root) {
    reinterpret_cast<ReadPoints>(0x7c4f40)(c,stream,root);
    if (cfg.mode!=3 || !c || InterlockedCompareExchange(&busy,1,0)) return;
    // A reloaded controller may reuse every address of a previous rig.
    eraseRbSlot(c);
    clearHybrid(c);
    for (auto& f:falls) if (f.owner==c) f.owner=nullptr;
    for (auto& h:pendingHits) if (h.owner==c) h.owner=nullptr;
    for (auto& h:pendingHybridRb) if (h.owner==c) {h.owner=nullptr; h.active=false;}
    bool fixed=root && readAt<void*>(c,0x68b8)==root && rb::rebuildNativePose(c,true);
    InterlockedExchange(&busy,0);
    if (fixed && cfg.trace) logLine("load: XPBD pose converted to native segments");
}

static void __fastcall activated(void* c, void*, void* root, void* pos, uint32_t reset) {
    reinterpret_cast<Activate>(activateAddress)(c, root, pos, reset);
    if (!InterlockedCompareExchange(&busy, 1, 0)) {
        if (cfg.mode == 3) {
            if (!initOrWakeRbRig(c, root, false, false)) beginFallLegacy(c, root);
        } else {
            beginFallLegacy(c, root);
        }
        InterlockedExchange(&busy, 0);
    }
}

static void __fastcall wokeCorpse(void* c, void*, void* root, void* pos, uint32_t reset) {
    reinterpret_cast<Activate>(activateAddress)(c, root, pos, reset);
    if (!InterlockedCompareExchange(&busy, 1, 0)) {
        if (cfg.mode == 3) {
            if (!initOrWakeRbRig(c, root, true, true)) beginFallLegacy(c, root);
        } else {
            beginFallLegacy(c, root);
        }
        InterlockedExchange(&busy, 0);
    }
}

static void __fastcall integrating(void* c, void*, void* root, float h) {
    if (!InterlockedCompareExchange(&busy, 1, 0)) {
        if (cfg.mode != 3 || !findRbSlot(c)) {
            stepLegacy(c, root, h);
        }
        InterlockedExchange(&busy, 0);
    }
    reinterpret_cast<Integrate>(integrateAddress)(c, root, h);
}

static void __fastcall simulating100ms(void* c, void*, int ms) {
    if (cfg.mode == 3 && !InterlockedCompareExchange(&busy, 1, 0)) {
        RbSlot* s = findRbSlot(c);
        bool handled = validRbContext(c, s);
        if (handled) {
            void* p0 = readAt<void*>(c, 0x6874u);
            if (p0) {
                rb::Vec3 pelPos = s->rig.bodies[rb::B_PELVIS].renderX +
                                  rb::quatRotate(s->rig.bodies[rb::B_PELVIS].renderQ,
                                                 s->rig.pelvisBoneOffsetLocal);
                if (rb::finiteVec(pelPos)) {
                    rb::Vec4 p4{pelPos.x, pelPos.y, pelPos.z, 1.f};
                    storeAt(p0, 0x30u, p4);
                }
            }
        }
        InterlockedExchange(&busy, 0);
        if (handled) return;
    }
    reinterpret_cast<SimulateBlock>(0x7c7c40)(c, ms);
}

// Remove sleeping collision shapes when the game's controller releases
// its root tree, including on scene changes and controller reinitialization.
static void __fastcall releasingTree(void* c,void*,void* root) {
    if (cfg.mode==3 && !InterlockedCompareExchange(&busy,1,0)) {
        auto slot=findRbSlot(c);
        if(slot && slot->rootSeg==root) eraseRbSlot(c);
        InterlockedExchange(&busy,0);
    }
    using Release=void (__thiscall *)(void*,void*);
    reinterpret_cast<Release>(0x7c5600)(c,root);
}

struct SweepContext {
    void* owner;
    rb::NearbyBodies nearby;
};
static rb::WorldHit combinedSweep(void* ctx,rb::Vec3 start,rb::Vec3 delta,float radius,bool water) {
    auto& scene=*static_cast<SweepContext*>(ctx);
    auto hit=rb::nativeWorldSweep(scene.owner,start,delta,radius,water);
    return scene.nearby.sweep(hit,start,delta,radius);
}

static void __fastcall interpolating(void* c, void*, void* rootSeg, float alpha) {
    if (cfg.mode == 3 && !InterlockedCompareExchange(&busy, 1, 0)) {
        RbSlot* s = findRbSlot(c);
        bool handled = validRbContext(c, s);
        if (handled) {
            consumeHitImpulsesForRb(c, s);
            int dtMs = readAt<int>(c, 0x62b4u);
            float dtSec = (dtMs >= 1 && dtMs <= 120) ? (float(dtMs) * 0.001f) : 0.016667f;
            Health hp = health(c);
            int nActive = countActiveRbSlots();

            float prevAge = s->rig.age;
            SweepContext scene{c,{}};
            if(!s->rig.asleep) for(const auto& other:rbSlots)
                if(other.owner) scene.nearby.add(s->rig,other.rig);
            unsigned prior=s->rig.opening.blocked;
            bool wasOpening=s->rig.opening.active;
            rb::advanceRigFrame(s->rig, rbCfg, dtSec, hp.current, hp.maximum,
                                combinedSweep, &scene, nActive);
            if(cfg.trace && prior!=s->rig.opening.blocked)
                logLine("fall=%u blocked=%u guided=%u",s->rig.id,s->rig.opening.blocked,
                        unsigned(s->rig.opening.guided));
            if(cfg.trace && wasOpening && !s->rig.opening.active)
                logLine("fall=%u opening_end ran_ms=%u blocked=%u wall=%u",
                        s->rig.id, unsigned(s->rig.opening.time * 1000.f + 0.5f),
                        s->rig.opening.blocked, unsigned(s->rig.opening.hasWall));

            if (s->rig.pendingThud && !s->rig.thudPlayed) {
                s->rig.pendingThud = false;
                s->rig.thudPlayed = true;
                void* rootPt = readAt<void*>(c, 0x68b8u);
                if (rootPt && readAt<int32_t>(c, 0x6914u) == -1) {
                    reinterpret_cast<rb::ImpactSoundFn>(0x7ce260)(c, rootPt, 0);
                    reinterpret_cast<rb::ImpactSoundFn>(0x7ce260)(c, rootPt, 1);
                }
            }

            rb::syncNativeLandmarks(c, s->rig);
            if (s->rig.asleep) storeAt<float>(c, 0x68d0u, 0.f);

            if (cfg.trace) {
                float curAge = s->rig.age;
                struct Snap { float sec; uint32_t bit; };
                static const Snap snaps[5] = {
                    {0.25f, 2u}, {0.50f, 4u}, {1.00f, 8u}, {2.00f, 16u}, {3.50f, 32u}
                };
                for (int k = 0; k < 5; ++k) {
                    if (!(s->logFlags & snaps[k].bit) && prevAge < snaps[k].sec && curAge >= snaps[k].sec) {
                        s->logFlags |= snaps[k].bit;
                        logLine("fall=%u solver=xpbd17 t_ms=%u contacts=%u self=%u grip=%d step=%u water=%u asleep=%u",
                                s->rig.id, unsigned(curAge * 1000.f + 0.5f),
                                s->rig.worldContactCount, s->rig.selfContactCount,
                                s->rig.grip.handBody, unsigned(s->rig.stepActive),
                                unsigned(s->rig.inWater), unsigned(s->rig.asleep));
                        if (cfg.trace >= 2) logRbPose(s->rig, s->rig.id, unsigned(curAge * 1000.f + 0.5f));
                    }
                }
                if (s->rig.asleep && !(s->logFlags & 64u)) {
                    s->logFlags |= 64u;
                    logLine("fall=%u solver=xpbd17 settled t_ms=%u contacts=%u self=%u water=%u",
                            s->rig.id, unsigned(curAge * 1000.f + 0.5f),
                            s->rig.worldContactCount, s->rig.selfContactCount,
                            unsigned(s->rig.inWater));
                    if (cfg.trace >= 2) logRbPose(s->rig, s->rig.id, unsigned(curAge * 1000.f + 0.5f));
                }
            }
        } else if (s) {
            eraseRbSlot(c);
        }
        InterlockedExchange(&busy, 0);
        if (handled) return;
    }
    reinterpret_cast<InterpPoseFn>(0x7ce0f0)(c, rootSeg, alpha);
}

static void __fastcall applying(void* c, void*, void* rootSeg, float scale) {
    if (cfg.mode == 3 && !InterlockedCompareExchange(&busy, 1, 0)) {
        RbSlot* s = findRbSlot(c);
        bool handled = validRbContext(c, s);
        bool spawnBlood = false;
        if (handled) {
            handled = rb::writeGraphicSkeleton(c, s->rig, s->frames);
            spawnBlood = handled && s->rig.asleep && !readAt<uint8_t>(c, 0x6740u) &&
                         health(c).current <= 0 &&
                         readAt<void*>(c, 4) && readAt<void*>(c, 0x6848u) &&
                         readAt<void*>(c, 0x684cu) && readAt<void*>(c, 0x6874u) &&
                         readAt<void*>(c, 0x6878u) && readAt<void*>(c, 0x687cu);
        }
        InterlockedExchange(&busy, 0);
        if (spawnBlood) reinterpret_cast<rb::SpawnBloodPoolFn>(0x7b3c20)(c);
        if (handled) return;
    }
    reinterpret_cast<ApplyToModelFn>(0x7c5d10)(c, rootSeg, scale);
}

struct Pose {
    Vec pos[16];
    unsigned mask;
};
static Pose samplePoseLegacy(void* c) {
    static const BYTE node[16] = {22, 7, 4, 6, 17, 19, 21, 16, 18, 20, 10, 2, 0, 11, 3, 1};
    Pose pose{};
    for (unsigned i = 0; i < 16; ++i) {
        auto frame = readAt<void*>(c, 0x14u + 0x440u * node[i]);
        if (!frame) continue;
        rb::refreshFrameIfDirty(frame);
        pose.pos[i] = readAt<Vec>(frame, 0x70u);
        if (valid(pose.pos[i])) pose.mask |= 1u << i;
    }
    return pose;
}

static bool eligible(void* c, void* clip) {
    if (!clip || readAt<void*>(c, 0x6744u) != clip || readAt<void*>(c, 0x6844u) ||
        readAt<uint16_t>(c, 0x6748u) > 3 || !(readAt<unsigned>(c, 0x6304u) & 0x200u) ||
        !(readAt<BYTE>(reinterpret_cast<void*>(0x982100), 0) & 2u) ||
        !readAt<void*>(c, 0x68b4u) || !readAt<void*>(c, 0x68b8u) ||
        !readAt<void*>(c, 0x68dcu) || !readAt<void*>(c, 0x2654u)) return false;
    Health hp = health(c);
    return hp.current <= 0 && hp.maximum > 0;
}

static void __fastcall selecting(void* c, void*, uint32_t mask, const void* hitVec,
                                 void* clip, uint32_t mode, void* context) {
    auto original = reinterpret_cast<Select>(0x7b0d70);
    if ((cfg.mode == 2 || cfg.mode == 3) && c) {
        Vec dir{};
        if (hitVec) {
            memcpy(&dir, hitVec, sizeof dir);
            if (valid(dir)) {
                float q = dot(dir, dir);
                dir = (q > 1.e-8f) ? dir * (1.f / sqrtf(q)) : Vec{};
            } else {
                dir = {};
            }
        }
        if (!InterlockedCompareExchange(&busy, 1, 0)) {
            recordPendingHit(c, mask, dir);
            InterlockedExchange(&busy, 0);
        }
    }
    if (cfg.mode == 3 && opt.hybrid == 0 && c && !context && mode != 2 &&
        !readAt<void*>(c, 0x6844u) && !readAt<BYTE>(c, 0x6912u) &&
        (readAt<BYTE>(reinterpret_cast<void*>(0x982100), 0) & 2u) &&
        completeRig(c)) {
        if (!InterlockedCompareExchange(&busy, 1, 0)) {
            clearHybrid(c);
            InterlockedExchange(&busy, 0);
        }
        if (cfg.trace >= 2 && (clip || mode != 4)) {
            logLine("force_ragdoll mode=%u clip=%p", mode, clip);
        }
        original(c, mask, hitVec, nullptr, 4, nullptr);
        return;
    }
    if ((cfg.mode == 2 || cfg.mode == 3) && opt.hybrid > 0 && !mode && clip && !context && c &&
        !readAt<void*>(c, 0x6844u) && !readAt<BYTE>(c, 0x6912u) &&
        (readAt<BYTE>(reinterpret_cast<void*>(0x982100), 0) & 2u) &&
        !(readAt<unsigned>(c, 0x6304u) & 0x68u) &&
        readAt<void*>(c, 0x62fcu) && readAt<void*>(c, 0x68dcu) && readAt<void*>(c, 8) &&
        completeRig(c)) {
        auto table = readAt<void*>(clip, 0);
        auto duration = table ? readAt<Duration>(table, 8) : nullptr;
        if (duration) {
            int length = duration(clip);
            if (length >= 400 && length <= 30000) {
                uint32_t n = uint32_t(InterlockedIncrement(&eligibleClips));
                Random r{uint32_t(cfg.seed) ^ uint32_t(n * 0x85ebca6bu)};
                r.signedUnit();
                if (int(r.state % 100u) < opt.hybrid) {
                    int handoffPct = opt.handoff + int(r.signedUnit() * 12.f);
                    if (handoffPct < 22) handoffPct = 22;
                    if (handoffPct > 70) handoffPct = 70;
                    if (!InterlockedCompareExchange(&busy, 1, 0)) {
                        armHybrid(c, clip, handoffPct);
                        InterlockedExchange(&busy, 0);
                    }
                    if (cfg.trace)
                        logLine("hybrid_arm clip=%p len=%d handoff=%d", clip, length, handoffPct);
                    original(c, mask, hitVec, clip, 3, nullptr);
                    return;
                }
            }
        }
    }
    if (cfg.trace >= 2 && skipLogs < 32 && InterlockedIncrement(&skipLogs) <= 32) {
        Health hp = c ? health(c) : Health{-1, 0};
        logLine("hybrid_skip clip=%p mode=%u ctx=%p hp=%d/%d", clip, mode, context,
                hp.current, hp.maximum);
    }
    if (!InterlockedCompareExchange(&busy, 1, 0)) {
        clearHybrid(c);
        InterlockedExchange(&busy, 0);
    }
    original(c, mask, hitVec, clip, mode, context);
}

static void __fastcall animated(void* c, void*) {
    auto update = reinterpret_cast<Animate>(0x7b40e0);
    void* clip = readAt<void*>(c, 0x6744u);
    if (cfg.mode == 3 && opt.hybrid == 0 && clip && eligible(c, clip) &&
        readAt<uint16_t>(c, 0x6748u) != 2 && completeRig(c)) {
        alignas(16) const float zero[4] = {};
        reinterpret_cast<Select>(0x7b0d70)(c, 0x1000u, zero, nullptr, 4u, nullptr);
        if (cfg.trace >= 2) logLine("force_ragdoll_anim clip=%p", clip);
        return;
    }
    if ((cfg.mode != 2 && cfg.mode != 3) || !opt.hybrid || !eligible(c, clip)) {
        update(c);
        return;
    }
    int dt = readAt<int>(c, 0x62b4u);
    int prior = readAt<int>(c, 0x674cu);
    auto table = readAt<void*>(clip, 0);
    if (!table || dt < 1 || dt > 120 || prior < 0) { update(c); return; }
    auto duration = readAt<Duration>(table, 8);
    if (!duration) { update(c); return; }
    int length = duration(clip);
    if (length < 400 || length > 30000) { update(c); return; }

    int armedPct = 0;
    if (!InterlockedCompareExchange(&busy, 1, 0)) {
        armedPct = findHybrid(c, clip);
        InterlockedExchange(&busy, 0);
    }
    bool wasArmed = armedPct > 0;
    int threshold = wasArmed ? (length * armedPct / 100) : (length * opt.handoff / 100);
    int minThresh = wasArmed ? 200 : 250;
    if (threshold < minThresh) threshold = minThresh;

    if (prior >= threshold || prior + 3 * dt + 2 < threshold || !completeRig(c)) {
        update(c);
        return;
    }

    Pose prevLegacy{};
    void* prevFrames[rb::NUM_BONES]{};
    rb::Vec3 prevPos[rb::NUM_BONES]{};
    rb::Quat prevRot[rb::NUM_BONES]{};
    bool sampledRb = false;
    if (opt.carry) {
        if (cfg.mode == 3) sampledRb = rb::readGraphicSkeleton(c, prevFrames, prevPos, prevRot);
        else prevLegacy = samplePoseLegacy(c);
    }

    update(c);
    if (!eligible(c, clip) || readAt<int>(c, 0x674cu) < threshold || !completeRig(c)) return;
    if (!wasArmed) {
        uint32_t n = uint32_t(InterlockedIncrement(&eligibleClips));
        Random r{uint32_t(cfg.seed) ^ uint32_t(n * 0x85ebca6bu)};
        r.signedUnit();
        if (int(r.state % 100u) >= opt.hybrid) return;
    }

    Transfer transfer{};
    rb::Vec3 rbLinVel[rb::NUM_BODIES]{}, rbAngVel[rb::NUM_BODIES]{};
    bool hasRbVel = false;

    if (opt.carry) {
        float invDtSec = 1000.f / float(dt);
        if (cfg.mode == 3 && sampledRb) {
            void* curFrames[rb::NUM_BONES]{};
            rb::Vec3 curPos[rb::NUM_BONES]{};
            rb::Quat curRot[rb::NUM_BONES]{};
            if (rb::readGraphicSkeleton(c, curFrames, curPos, curRot)) {
                static const int bodyBone[rb::NUM_BODIES] = {
                    22, 13, 8, 4, 6, 17, 19, 21, 16, 18, 20, 10, 2, 0, 11, 3, 1
                };
                for (int b = 0; b < rb::NUM_BODIES; ++b) {
                    int g = bodyBone[b];
                    rb::Vec3 v = (curPos[g] - prevPos[g]) * invDtSec;
                    if (rb::lenSq(v) > 144.f) v = {};
                    rbLinVel[b] = rb::limitVec(v, 8.f);
                    rb::Vec3 w = rb::quatToRotVec(rb::quatMul(curRot[g], rb::quatConj(prevRot[g]))) * invDtSec;
                    if (rb::lenSq(w) > 144.f) w = {};
                    rbAngVel[b] = rb::limitVec(w, 8.f);
                }
                hasRbVel = true;
            }
        } else {
            Pose current = samplePoseLegacy(c);
            for (int i = 0; i < 16; ++i) {
                if (!(prevLegacy.mask & current.mask & (1u << i))) continue;
                Vec v = (current.pos[i] - prevLegacy.pos[i]) * invDtSec;
                if (dot(v, v) > 144.f) continue;
                transfer.velocity[i] = v;
                transfer.mask |= 1u << i;
            }
        }
    }

    if (hasRbVel && !InterlockedCompareExchange(&busy, 1, 0)) {
        storePendingHybridRb(c, rbLinVel, rbAngVel);
        InterlockedExchange(&busy, 0);
    }

    alignas(16) const float zero[4] = {};
    reinterpret_cast<Select>(0x7b0d70)(c, 0x1000u, zero, nullptr, 4u, nullptr);
    if (!InterlockedCompareExchange(&busy, 1, 0)) {
        clearHybrid(c);
        if (cfg.mode == 3) {
            auto s = findRbSlot(c);
            if (s && s->rig.age == 0.f) {
                if (cfg.trace)
                    logLine("fall=%u solver=xpbd17 hybrid=1 armed=%u threshold=%d length=%d",
                            s->rig.id, unsigned(wasArmed), threshold, length);
            }
        } else {
            auto f = findFall(c);
            if (f && !readAt<void*>(c, 0x6744u) && f->root == readAt<void*>(c, 0x68b8u) && f->age == 0.f) {
                f->state.transfer = transfer;
                if (cfg.trace)
                    logLine("fall=%u hybrid=1 armed=%u threshold=%d length=%d carry=%04x",
                            f->id, unsigned(wasArmed), threshold, length, transfer.mask);
            }
        }
        InterlockedExchange(&busy, 0);
    }
}

struct CallSite {
    uintptr_t address, original, replacement;
    DWORD protection;
};
static CallSite sites[] = {
    {0x79c079, 0x7c5600, reinterpret_cast<uintptr_t>(releasingTree), 0},
    {0x79c507, 0x7c5600, reinterpret_cast<uintptr_t>(releasingTree), 0},
    {0x7c1219, 0x7c5600, reinterpret_cast<uintptr_t>(releasingTree), 0},
    {0x7a18d9, 0x7c4f40, reinterpret_cast<uintptr_t>(loadedPoints), 0},
    {0x7b2f58, activateAddress, reinterpret_cast<uintptr_t>(activated), 0},
    {0x7b36c4, activateAddress, reinterpret_cast<uintptr_t>(wokeCorpse), 0},
    {0x7b89dc, activateAddress, reinterpret_cast<uintptr_t>(wokeCorpse), 0},
    {0x7c7d93, integrateAddress, reinterpret_cast<uintptr_t>(integrating), 0},
    {0x7a7c33, 0x7c7c40, reinterpret_cast<uintptr_t>(simulating100ms), 0},
    {0x7a7ce9, 0x7ce0f0, reinterpret_cast<uintptr_t>(interpolating), 0},
    {0x7a7d2d, 0x7c5d10, reinterpret_cast<uintptr_t>(applying), 0},
    {0x7a7ac7, 0x7b40e0, reinterpret_cast<uintptr_t>(animated), 0},
    {0x74ec68, 0x7b0d70, reinterpret_cast<uintptr_t>(selecting), 0}
};

static bool install() {
    for (const auto& site : sites) {
        MEMORY_BASIC_INFORMATION info{};
        auto p = reinterpret_cast<BYTE*>(site.address);
        if (!VirtualQuery(p, &info, sizeof info) || info.State != MEM_COMMIT ||
            (info.Protect & (PAGE_GUARD | PAGE_NOACCESS)) || p[0] != 0xe8 ||
            readAt<uint32_t>(p, 1) != site.original - site.address - 5) {
            logLine("inactive: unexpected call at %08x", unsigned(site.address));
            return false;
        }
    }
    int open = 0;
    for (auto& site : sites) {
        if (!VirtualProtect(reinterpret_cast<void*>(site.address), 5, PAGE_EXECUTE_READWRITE,
                            &site.protection)) break;
        ++open;
    }
    bool ok = open == int(sizeof sites / sizeof sites[0]);
    if (ok) {
        for (const auto& site : sites)
            storeAt(reinterpret_cast<void*>(site.address), 1, site.replacement - site.address - 5);
        if (!FlushInstructionCache(GetCurrentProcess(), nullptr, 0)) {
            for (const auto& site : sites)
                storeAt(reinterpret_cast<void*>(site.address), 1, site.original - site.address - 5);
            FlushInstructionCache(GetCurrentProcess(), nullptr, 0);
            ok = false;
        }
    }
    while (open) {
        auto& site = sites[--open];
        DWORD old;
        if (!VirtualProtect(reinterpret_cast<void*>(site.address), 5, site.protection, &old))
            logLine("warning: page protection restore failed at %08x", unsigned(site.address));
    }
    return ok;
}

static int setting(const wchar_t* key, int def, int low, int high) {
    int value = int(GetPrivateProfileIntW(L"Ragdoll", key, def, ini));
    return value >= low && value <= high ? value : def;
}

extern "C" __declspec(dllexport) void __cdecl InitializeASI() {
    if (InterlockedExchange(&started, 1)) return;
    wchar_t file[MAX_PATH];
    DWORD n = GetModuleFileNameW(nullptr, file, MAX_PATH);
    if (!n || n >= MAX_PATH) return;
    auto name = wcsrchr(file, L'\\');
    if (!name || lstrcmpiW(name + 1, L"HD2_SabreSquadron.exe")) return;
    n = GetModuleFileNameW(module, ini, MAX_PATH);
    if (n < 5 || n >= MAX_PATH || ini[n - 4] != L'.') return;
    wcscpy(ini + n - 3, L"ini");
    wcscpy(journal, ini);
    wcscpy(journal + n - 3, L"log");
    HANDLE f = CreateFileW(journal, GENERIC_WRITE, FILE_SHARE_READ, nullptr, CREATE_ALWAYS,
                           FILE_ATTRIBUTE_NORMAL, nullptr);
    if (f != INVALID_HANDLE_VALUE) CloseHandle(f);

    cfg.mode = setting(L"Mode", 0, 0, 3);
    logLine("HD2 Ragdoll Overhaul 4.6.0 | mode=%d", cfg.mode);
    if (!cfg.mode) { logLine("disabled"); return; }
    if (uintptr_t(GetModuleHandleW(nullptr)) != 0x400000 || !matchesClient(file)) {
        logLine("inactive: unsupported executable");
        return;
    }

    cfg.body = setting(L"BodyVariation", 40, 0, 100);
    cfg.arms = setting(L"ArmVariation", 35, 0, 100);
    cfg.rebound = setting(L"ReboundPercent", 12, 0, 100);
    cfg.restMs = setting(L"RestDelayMs", 1800, 1000, 4500);
    cfg.handDrag = setting(L"HandDrag", 25, 0, 100);
    cfg.seed = setting(L"Seed", 0, 0, 2147483647);
    if (!cfg.seed) cfg.seed = int(GetTickCount() & 0x7fffffff) | 1;
    cfg.trace = setting(L"Trace", 1, 0, 2);
    cfg.inertia = setting(L"InertiaPercent", 100, 50, 150);
    cfg.gravity = setting(L"GravityPercent", 125, 80, 250);
    cfg.hitForce = setting(L"HitForcePercent", 65, 20, 120);
    cfg.groundFriction = setting(L"GroundFriction", 80, 0, 100);

    // Mode 3 never requests a prerecorded death clip.
    opt.hybrid = cfg.mode==3 ? 0 : setting(L"HybridPercent", 0, 0, 100);
    openingPercent = setting(L"ProceduralPercent",0,0,100);
    opt.handoff = setting(L"HandoffPercent", 32, 20, 85);
    opt.carry = setting(L"MotionCarry", 85, 0, 100);
    opt.resistance = setting(L"JointResistance", 45, 0, 100);
    opt.relaxMs = setting(L"RelaxMs", 550, 100, 1500);
    opt.grip = setting(L"GripStrength", 80, 0, 100);
    opt.holdMs = setting(L"GripMs", 650, 100, 1500);
    opt.reactions = setting(L"ReactionMode", 1, 0, cfg.mode==3 ? 3 : 2);
    opt.strength = setting(L"ReactionStrength", 65, 0, 100);
    opt.reactionMs = setting(L"ReactionMs", 1600, 350, cfg.mode==3 ? 5500 : 3800);
    opt.jointVariety = setting(L"JointVariety", 65, 0, 100);
    opt.euphoria = setting(L"EuphoriaStrength", 80, 0, 100);
    opt.footPlantMs = setting(L"FootPlantMs", 300, 0, 600);

    rbCfg = {
        cfg.gravity, cfg.rebound, cfg.groundFriction, cfg.inertia, cfg.hitForce,
        cfg.body, cfg.arms, opt.jointVariety, cfg.restMs, opt.resistance, opt.relaxMs,
        opt.grip, opt.holdMs, opt.euphoria,
        setting(L"StumbleStep", 75, 0, 100),
        setting(L"BraceStrength", 85, 0, 100),
        opt.footPlantMs,
        setting(L"SelfCollision", 1, 0, 1),
        opt.reactions, opt.strength, opt.reactionMs, opt.carry
    };

    logLine("proc=%d hybrid=%d handoff=%d carry=%d resistance=%d relax_ms=%d grip=%d hold_ms=%d reaction=%d strength=%d duration_ms=%d joints=%d euphoria=%d foot_ms=%d stumble=%d brace=%d selfcol=%d",
            openingPercent, opt.hybrid, opt.handoff, opt.carry, opt.resistance, opt.relaxMs, opt.grip, opt.holdMs,
            opt.reactions, opt.strength, opt.reactionMs, opt.jointVariety, opt.euphoria,
            opt.footPlantMs, rbCfg.stumbleStep, rbCfg.braceStrength, rbCfg.selfCollision);
    logLine("SHA256 OK | body=%d arms=%d rebound=%d delay_ms=%d hand_drag=%d seed=%d trace=%d inertia=%d grav=%d hit=%d fric=%d",
            cfg.body, cfg.arms, cfg.rebound, cfg.restMs, cfg.handDrag, cfg.seed, cfg.trace,
            cfg.inertia, cfg.gravity, cfg.hitForce, cfg.groundFriction);
    logLine("%s", install() ? "ready: 13 calls" : "inactive: installation cancelled");
}

BOOL WINAPI DllMain(HINSTANCE h, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) module = h;
    return TRUE;
}
