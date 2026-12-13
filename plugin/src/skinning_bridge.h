#pragma once
#include <string.h>
#include "xpbd_solver.h"

namespace rb {

template<class T> inline T readMem(const void* ptr, unsigned offset) {
    T val;
    memcpy(&val, static_cast<const uint8_t*>(ptr) + offset, sizeof val);
    return val;
}

template<class T> inline void writeMem(void* ptr, unsigned offset, const T& val) {
    memcpy(static_cast<uint8_t*>(ptr) + offset, &val, sizeof val);
}

struct NativeSweepHit {
    uint32_t flags;
    void* frame;
};

#ifdef _WIN32
using RefreshFrameFn = void (__thiscall *)(void* frame);
using FrameSetPosStd = void (__stdcall *)(void* frame, const Vec4* pos);
using FrameUpdateStd = void (__stdcall *)(void* frame);
using SceneSweepFn   = NativeSweepHit* (__thiscall *)(
    void* collider, const Vec4* start, const Vec4* delta, float radius,
    Vec4* outSafePos, Vec4* outNormal, uint32_t incFlags, uint32_t excFlags);
using ImpactSoundFn  = void (__thiscall *)(void* c, void* rootPt, uint8_t kind);
using SpawnBloodPoolFn = void (__thiscall *)(void* c);

inline void refreshFrameIfDirty(void* frame) {
    if (!frame) return;
    if (!(readMem<uint8_t>(frame, 0xe0) & 0x20u)) {
        reinterpret_cast<RefreshFrameFn>(0x7e5296)(frame);
    }
}

inline Mat3 readMat3At(const void* base, unsigned offset) {
    return {
        readMem<Vec3>(base, offset),
        readMem<Vec3>(base, offset + 0x10u),
        readMem<Vec3>(base, offset + 0x20u)
    };
}

inline void writeMat3RowsKeepTrans(void* base, unsigned offset, Mat3 m) {
    writeMem(base, offset + 0x00u, Vec4{m.r0.x, m.r0.y, m.r0.z, 0.f});
    writeMem(base, offset + 0x10u, Vec4{m.r1.x, m.r1.y, m.r1.z, 0.f});
    writeMem(base, offset + 0x20u, Vec4{m.r2.x, m.r2.y, m.r2.z, 0.f});
    float one = 1.f;
    writeMem(base, offset + 0x3cu, one);
}

inline void callFrameSetPos(void* frame, const Vec4& pos) {
    if (!frame) return;
    void* vt = readMem<void*>(frame, 0);
    if (!vt) return;
    auto fn = readMem<FrameSetPosStd>(vt, 0x08u);
    if (fn) fn(frame, &pos);
}

inline void callFrameUpdate(void* frame) {
    if (!frame) return;
    void* vt = readMem<void*>(frame, 0);
    if (!vt) return;
    auto fn = readMem<FrameUpdateStd>(vt, 0x24u);
    if (fn) fn(frame);
}

inline bool readGraphicSkeleton(void* c, void* outFrames[NUM_BONES],
                                Vec3 outPos[NUM_BONES], Quat outRot[NUM_BONES]) {
    if (!c) return false;
    for (int g = 0; g < NUM_BONES; ++g) {
        void* frame = readMem<void*>(c, 0x14u + 0x440u * unsigned(g));
        if (!frame) return false;
        refreshFrameIfDirty(frame);
        Vec3 pos = readMem<Vec3>(frame, 0x70u);
        Mat3 wm = readMat3At(frame, 0x40u);
        Quat rq = quatFromMat3(wm);
        if (!finiteVec(pos) || !finiteVec(wm.r0) || !finiteVec(wm.r1) || !finiteVec(wm.r2) ||
            !finiteQuat(rq)) {
            return false;
        }
        outFrames[g] = frame;
        outPos[g] = pos;
        outRot[g] = rq;
    }
    return true;
}

inline bool writeGraphicSkeleton(void* c, const Rig& rig, void* const frames[NUM_BONES]) {
    if (!c) return false;
    void* charRoot = readMem<void*>(c, 8);
    if (!charRoot) return false;

    for (int k = 0; k < NUM_BONES; ++k) {
        int g = BONE_TOPO_ORDER[k];
        void* frame = readMem<void*>(c, 0x14u + 0x440u * unsigned(g));
        if (!frame || frame != frames[g]) return false;

        void* parentEntry = readMem<void*>(c, 0x2c8u + 0x440u * unsigned(g));
        void* parentFrame = parentEntry ? readMem<void*>(parentEntry, 4) : charRoot;
        if (!parentFrame) return false;
        refreshFrameIfDirty(parentFrame);

        Mat3 parentWorld = orthonormalizeMat3(readMat3At(parentFrame, 0x40u));
        Quat qWorld = computeGraphicBoneWorldRot(rig, g, true);
        Mat3 boneWorld = mat3FromQuat(qWorld);
        Mat3 localM = orthonormalizeMat3(mat3Mul(boneWorld, mat3Transpose(parentWorld)));

        // Write 3x3 local rotation into frame+0x80 while preserving frame+0xB0 localPos!
        writeMat3RowsKeepTrans(frame, 0x80u, localM);
        writeMem(frame, 0xd0u, Vec4{1.f, 1.f, 1.f, 0.f});
        uint32_t flags = (readMem<uint32_t>(frame, 0xe0u) & 0xffffffd7u) | 0x40000014u;
        writeMem(frame, 0xe0u, flags);
        callFrameUpdate(frame);
    }

    // Align character root so graphic pelvis a[22] lands cleanly at simulated pelvis bone pos.
    void* pelvisFrame = readMem<void*>(c, 0x14u + 0x440u * 22u);
    if (!pelvisFrame) return false;
    refreshFrameIfDirty(pelvisFrame);

    Vec3 curPelvisA = readMem<Vec3>(pelvisFrame, 0x70u);
    Vec3 desiredPelvisA = rig.bodies[B_PELVIS].renderX +
                          quatRotate(rig.bodies[B_PELVIS].renderQ, rig.pelvisBoneOffsetLocal);
    if (!finiteVec(curPelvisA) || !finiteVec(desiredPelvisA)) return false;

    Vec3 delta = desiredPelvisA - curPelvisA;
    refreshFrameIfDirty(charRoot);
    Vec4 curRoot = readMem<Vec4>(charRoot, 0x70u);
    if (!finiteVec({curRoot.x, curRoot.y, curRoot.z})) return false;

    alignas(16) Vec4 newRoot{curRoot.x + delta.x, curRoot.y + delta.y, curRoot.z + delta.z, curRoot.w};
    callFrameSetPos(charRoot, newRoot);
    callFrameUpdate(charRoot);
    refreshFrameIfDirty(charRoot);

    void* actor = readMem<void*>(c, 0);
    if (actor) {
        Vec4 updatedRoot = readMem<Vec4>(charRoot, 0x70u);
        writeMem(actor, 0x30u, updatedRoot);
    }
    return true;
}

inline void syncNativeLandmarks(void* c, const Rig& rig) {
    if (!c) return;
    Vec3 pts[16]{};
    pts[0]  = rig.bodies[B_PELVIS].renderX + quatRotate(rig.bodies[B_PELVIS].renderQ, rig.pelvisBoneOffsetLocal);
    pts[1]  = bodyEndpointWorld(rig.bodies[B_ABDOMEN], true, true);
    pts[2]  = bodyEndpointWorld(rig.bodies[B_THORAX], true, true);
    pts[3]  = bodyEndpointWorld(rig.bodies[B_HEAD], false, true);
    pts[4]  = bodyEndpointWorld(rig.bodies[B_UARM_L], false, true);
    pts[5]  = bodyEndpointWorld(rig.bodies[B_UARM_L], true, true);
    pts[6]  = bodyEndpointWorld(rig.bodies[B_FARM_L], true, true);
    pts[7]  = bodyEndpointWorld(rig.bodies[B_UARM_R], false, true);
    pts[8]  = bodyEndpointWorld(rig.bodies[B_UARM_R], true, true);
    pts[9]  = bodyEndpointWorld(rig.bodies[B_FARM_R], true, true);
    pts[10] = bodyEndpointWorld(rig.bodies[B_THIGH_L], false, true);
    pts[11] = bodyEndpointWorld(rig.bodies[B_THIGH_L], true, true);
    pts[12] = bodyEndpointWorld(rig.bodies[B_SHIN_L], true, true);
    pts[13] = bodyEndpointWorld(rig.bodies[B_THIGH_R], false, true);
    pts[14] = bodyEndpointWorld(rig.bodies[B_THIGH_R], true, true);
    pts[15] = bodyEndpointWorld(rig.bodies[B_SHIN_R], true, true);

    for (int i = 0; i < 16; ++i) {
        void* p = readMem<void*>(c, 0x6874u + 4u * unsigned(i));
        if (!p || !finiteVec(pts[i])) continue;
        Vec4 p4{pts[i].x, pts[i].y, pts[i].z, 1.f};
        writeMem(p, 0x30u, p4);
        writeMem(p, 0x40u, p4);
        writeMem(p, 0x100u, p4);
        writeMem(p, 0x70u, Vec4{0.f, 0.f, 0.f, 0.f});
        float qKeep = rig.asleep ? 0.f : 1.f;
        writeMem(p, 0x24u, qKeep);
        if (i < 3) {
            const ProbeState& pr = rig.probes[i];
            if (pr.inContact && finiteVec(pr.normal) && lenSq(pr.normal) > 0.25f) {
                Vec3 n = normalizeSafe(pr.normal, {0.f, 1.f, 0.f});
                writeMem(p, 0x120u, Vec4{n.x, n.y, n.z, 0.f});
                writeMem(p, 0x158u, uint8_t(1u));
            } else {
                writeMem(p, 0x158u, uint8_t(0u));
            }
        }
    }

    static const uint8_t segToBody[11] = {
        B_PELVIS, B_THORAX, B_HEAD,
        B_UARM_L, B_FARM_L, B_UARM_R, B_FARM_R,
        B_THIGH_L, B_SHIN_L, B_THIGH_R, B_SHIN_R
    };
    for (int s = 0; s < 11; ++s) {
        void* seg = readMem<void*>(c, 0x6848u + 4u * unsigned(s));
        if (!seg) continue;
        const RigidBody& b = rig.bodies[segToBody[s]];
        Vec3 prox = bodyEndpointWorld(b, false, true);
        if (!finiteVec(prox)) continue;
        Mat3 m = mat3FromQuat(b.renderQ);
        writeMem(seg, 0x60u, Vec4{m.r0.x, m.r0.y, m.r0.z, 0.f});
        writeMem(seg, 0x70u, Vec4{m.r1.x, m.r1.y, m.r1.z, 0.f});
        writeMem(seg, 0x80u, Vec4{m.r2.x, m.r2.y, m.r2.z, 0.f});
        writeMem(seg, 0x90u, Vec4{prox.x, prox.y, prox.z, 1.f});
    }
}

inline WorldHit nativeWorldSweep(void* ctx, Vec3 start, Vec3 delta, float radius, bool checkWater) {
    WorldHit out{false, false, 0, start, {0.f, 1.f, 0.f}};
    void* collider = reinterpret_cast<void*>(0x8CB480);
    if (!readMem<void*>(collider, 0x3e4u) || !finiteVec(start) || !finiteVec(delta)) return out;

    delta = limitVec(delta, 4.0f);
    if (lenSq(delta) < 1.e-8f) return out;

    alignas(16) Vec4 vStart{start.x, start.y, start.z, 0.f};
    alignas(16) Vec4 vDelta{delta.x, delta.y, delta.z, 0.f};
    alignas(16) Vec4 safePos{start.x, start.y, start.z, 0.f};
    alignas(16) Vec4 normal{0.f, 1.f, 0.f, 0.f};
    uint32_t excFlags = checkWater ? 0x220000u : 0x230000u;

    NativeSweepHit* hit = reinterpret_cast<SceneSweepFn>(0x718900)(
        collider, &vStart, &vDelta, radius, &safePos, &normal, 0xCC002u, excFlags);
    if (!hit) return out;

    Vec3 n{normal.x, normal.y, normal.z};
    Vec3 sp{safePos.x, safePos.y, safePos.z};
    if (!finiteVec(n) || !finiteVec(sp) || lenSq(n) < 0.25f) return out;
    n = normalizeSafe(n, {0.f, 1.f, 0.f});

    if (hit->flags & 0x10000u) {
        out.hit = true;
        out.water = true;
        out.normal = n;
        out.safePos = sp + n * 0.001f;
        return out;
    }

    // Respect HD2 self-mount collision skip (0x7CC64C..0x7CC6AE):
    // hit->frame (+0x04) is ONLY an I3D_frame* when (hit->flags & 0x40u) != 0.
    // On static geometry hits (e.g. flags=0x22000005), +0x04 is static BSP data.
    void* c = ctx;
    if (c && (hit->flags & 0x40u) && (readMem<uint8_t>(c, 0x6304u) & 0x10u)) {
        uintptr_t frameAddr = reinterpret_cast<uintptr_t>(hit->frame);
        if (frameAddr >= 0x10000u) {
            void* ownerPtr = readMem<void*>(hit->frame, 0xecu);
            if (reinterpret_cast<uintptr_t>(ownerPtr) >= 0x10000u &&
                readMem<void*>(ownerPtr, 0) == readMem<void*>(c, 0x6414u)) {
                return out;
            }
        }
    }

    out.hit = true;
    out.water = false;
    out.material = uint8_t((hit->flags >> 24) & 0xffu);
    out.normal = n;
    out.safePos = sp + n * 0.001f;
    return out;
}
#endif // _WIN32

} // namespace rb
