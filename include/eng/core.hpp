#pragma once
// Unreal-style runtime core: World > Actor > Component, fixed-timestep ticking in tick groups,
// deferred spawn/destroy, BeginPlay/EndPlay lifecycle. Pure C++17.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>
#include "eng/canvas.hpp"
#include "pa/pa.hpp"

namespace eng {

class Actor;
class World;

enum class TickGroup : int { PrePhysics = 0, Physics = 1, PostPhysics = 2 };
constexpr int kTickGroupCount = 3;

struct Transform {
    pa::Vec3 position;
    pa::Quat rotation;
    pa::Vec3 scale{1, 1, 1};
};

class Component {
public:
    virtual ~Component() = default;
    virtual void BeginPlay() {}
    virtual void Tick(float /*fixedDt*/) {}
    virtual void EndPlay() {}
    virtual void Draw(Canvas& /*cv*/, const View& /*view*/) {}

    Actor* GetOwner() const { return owner_; }
    TickGroup tickGroup = TickGroup::Physics;
    bool tickEnabled = true;

private:
    friend class Actor;
    friend class World;
    Actor* owner_ = nullptr;
    bool begun_ = false;
};

class Actor {
public:
    std::string name;
    Transform transform;
    int viewport = 0;  // which View this actor is drawn into

    World* GetWorld() const { return world_; }
    void Destroy() { pendingKill_ = true; }  // removed (EndPlay called) at the end of the current step
    bool IsPendingKill() const { return pendingKill_; }

    template <class T, class... Args>
    T& AddComponent(Args&&... args) {
        static_assert(std::is_base_of<Component, T>::value, "T must derive from eng::Component");
        auto c = std::make_unique<T>(std::forward<Args>(args)...);
        T& ref = *c;
        c->owner_ = this;
        comps_.push_back(std::move(c));
        return ref;
    }
    template <class T>
    T* GetComponent() const {
        for (auto& c : comps_) if (auto* t = dynamic_cast<T*>(c.get())) return t;
        return nullptr;
    }

private:
    friend class World;
    std::vector<std::unique_ptr<Component>> comps_;
    World* world_ = nullptr;
    bool pendingKill_ = false;
};

class World {
public:
    float fixedDt = 1.0f / 60.0f;
    int maxSubSteps = 8;  // spiral-of-death guard

    World() = default;
    World(const World&) = delete;
    World& operator=(const World&) = delete;
    ~World() { for (auto& a : actors_) EndAll(*a); for (auto& a : pending_) EndAll(*a); }

    Actor& Spawn(const std::string& name, pa::Vec3 pos = {}, int viewport = 0) {
        auto a = std::make_unique<Actor>();
        a->name = name; a->transform.position = pos; a->viewport = viewport; a->world_ = this;
        Actor& ref = *a;
        (ticking_ ? pending_ : actors_).push_back(std::move(a));  // safe to spawn from inside Tick
        return ref;
    }
    Actor* Find(const std::string& name) const {
        for (auto& a : actors_) if (a->name == name && !a->pendingKill_) return a.get();
        for (auto& a : pending_) if (a->name == name) return a.get();
        return nullptr;
    }

    // One fixed simulation step: BeginPlay new components, tick group by group, then flush spawns/destroys.
    void Step() {
        ticking_ = true;
        for (size_t i = 0; i < actors_.size(); ++i) BeginAll(*actors_[i]);
        for (int g = 0; g < kTickGroupCount; ++g)
            for (size_t i = 0; i < actors_.size(); ++i) {
                Actor& a = *actors_[i];
                if (a.pendingKill_) continue;
                for (size_t k = 0; k < a.comps_.size(); ++k) {
                    Component& c = *a.comps_[k];
                    if (c.tickEnabled && c.begun_ && (int)c.tickGroup == g) c.Tick(fixedDt);
                }
            }
        ticking_ = false;
        for (auto& p : pending_) actors_.push_back(std::move(p));
        pending_.clear();
        Reap();
        time_ += fixedDt;
        ++frame_;
    }

    // Variable-rate driver: accumulates real time, runs whole fixed steps. Returns steps run.
    int Tick(float dt) {
        acc_ += dt;
        int n = 0;
        while (acc_ >= fixedDt - 1e-6f && n < maxSubSteps) { Step(); acc_ -= fixedDt; ++n; }
        if (acc_ >= fixedDt) acc_ = 0;  // hit the cap: drop the backlog instead of spiraling
        if (acc_ < 0) acc_ = 0;
        return n;
    }

    void Draw(Canvas& cv, const std::vector<View>& views) const {
        for (size_t i = 0; i < views.size(); ++i) {
            const View& v = views[i];
            cv.ResetClip();
            cv.FillRect(v.x, v.y, v.w, v.h, v.bg);
            cv.SetClip({v.x, v.y, v.x + v.w, v.y + v.h});
            if (v.grid) DrawGrid(cv, v);
            for (auto& a : actors_)
                if (a->viewport == (int)i && !a->pendingKill_)
                    for (auto& c : a->comps_) c->Draw(cv, v);
            cv.ResetClip();
            cv.StrokeRect(v.x, v.y, v.w, v.h, col::Grid(), 0.25f);
        }
    }

    double Time() const { return time_; }
    uint64_t Frame() const { return frame_; }
    size_t ActorCount() const { return actors_.size(); }

private:
    static void BeginAll(Actor& a) {
        for (size_t k = 0; k < a.comps_.size(); ++k) {
            Component& c = *a.comps_[k];
            if (!c.begun_) { c.begun_ = true; c.BeginPlay(); }
        }
    }
    static void EndAll(Actor& a) {
        for (auto& c : a.comps_) if (c->begun_) { c->begun_ = false; c->EndPlay(); }
    }
    void Reap() {
        for (auto& a : actors_) if (a->pendingKill_) EndAll(*a);
        actors_.erase(std::remove_if(actors_.begin(), actors_.end(), [](const std::unique_ptr<Actor>& a) { return a->pendingKill_; }), actors_.end());
    }

    std::vector<std::unique_ptr<Actor>> actors_, pending_;
    float acc_ = 0;
    double time_ = 0;
    uint64_t frame_ = 0;
    bool ticking_ = false;
};

}  // namespace eng
