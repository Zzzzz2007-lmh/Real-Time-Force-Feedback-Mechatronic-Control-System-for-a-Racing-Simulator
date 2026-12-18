#pragma once
#include "torque_engine.hpp"
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

namespace ffb {
// AC 1.x (not ACC): only the required 4-byte fields, with documented offsets.
// Reference: https://labs.assettocorsa.jp/documents/reference/shared_memory
struct PhysicsPrefix {
    std::int32_t packet;
    std::byte unused[304]; // AC physics fields after packetId, before finalFF
    float final_ff;
};
struct GraphicsPrefix {
    std::int32_t packet;
    std::int32_t status;
};
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
static_assert(offsetof(PhysicsPrefix, final_ff) == 308);
static_assert(sizeof(PhysicsPrefix) == 312 && sizeof(GraphicsPrefix) == 8);

using Clock = std::chrono::steady_clock;
class PacketFreshness {
    std::optional<std::int32_t> id_;
    std::optional<Clock::time_point> changed_;
public:
    void reset() { id_.reset(); changed_.reset(); }
    bool observe(std::int32_t packet, Clock::time_point now,
                 Clock::duration ttl) {
        if (id_ && packet != *id_) changed_ = now;
        id_ = packet;
        // Attach to an already-frozen mapping correctly: first packet NOT fresh.
        return changed_ && now >= *changed_ && now - *changed_ <= ttl;
    }
};
}

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

namespace ffb {
template<class T>
class ReadMapping {
    HANDLE handle_ = nullptr;
    const volatile T* view_ = nullptr;
public:
    ReadMapping() = default;
    ReadMapping(const ReadMapping&) = delete;
    ReadMapping& operator=(const ReadMapping&) = delete;
    ~ReadMapping() { close(); }
    void close() {
        if (view_) UnmapViewOfFile(const_cast<const T*>(view_));
        if (handle_) CloseHandle(handle_);
        view_ = nullptr; handle_ = nullptr;
    }
    bool open(const wchar_t* name) {
        if (view_) return true;
        handle_ = OpenFileMappingW(FILE_MAP_READ, FALSE, name);
        if (!handle_) return false;
        view_ = static_cast<const volatile T*>(
            MapViewOfFile(handle_, FILE_MAP_READ, 0, 0, sizeof(T)));
        if (!view_) { close(); return false; }
        return true;
    }
    const volatile T* get() const { return view_; }
};

class AcReader {
    ReadMapping<PhysicsPrefix> physics_;
    ReadMapping<GraphicsPrefix> graphics_;
    PacketFreshness physics_age_, graphics_age_;
public:
    GameSample read() {
        using namespace std::chrono_literals;
        if (!physics_.open(L"Local\\acpmf_physics") ||
            !graphics_.open(L"Local\\acpmf_graphics")) {
            disconnect(); return {};
        }
        const volatile auto* p = physics_.get();
        const volatile auto* g = graphics_.get();
        // Best-effort consistency check; these maps do not expose a mutex.
        // Volatile forces actual loads. It does not make a snapshot atomic.
        for(int attempt = 0; attempt < 3; ++attempt) {
            auto gp = g->packet;
            auto status = g->status;
            auto pp = p->packet;
            auto raw = p->final_ff;
            MemoryBarrier();
            if(pp != p->packet || gp != g->packet || status != g->status ||
                raw != p->final_ff) continue;
            auto now = Clock::now();
            const bool phy_fresh = physics_age_.observe(pp,now,100ms);
            const bool gfx_fresh = graphics_age_.observe(gp,now,250ms);
            if (!phy_fresh || !gfx_fresh) {
                // If an old mapping remains after AC exits, release it so
                // that a subsequent poll can find a newly created mapping.
                if (!stale_since_) stale_since_ = now;
                if(now - *stale_since_ > 1s) disconnect();
            } else stale_since_.reset();
            return {raw, status == 2, phy_fresh && gfx_fresh};
        }
        return {}; // inconsistent data -> zero demand this cycle
    }
    void disconnect() {
        physics_.close(); graphics_.close();
        physics_age_.reset(); graphics_age_.reset(); stale_since_.reset();
    }
private:
    std::optional<Clock::time_point> stale_since_;
};
}
#endif
