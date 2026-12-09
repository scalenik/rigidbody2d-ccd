#pragma once
#include "body.h"
#include <vector>
#include <cstdint>

enum class Mode { Discrete, CCD, MultiRate };

enum class Scene { Tunnel, MultiRate };

struct FrameStats {
    double msFrame = 0.0;
    int ccdIters = 0;
    int subSteps = 0;
    int toiFound = 0;
    int tunneled = 0;
};

class World {
public:
    std::vector<Body> bodies;
    Mode mode = Mode::Discrete;
    Scene scene = Scene::Tunnel;
    Vec2 gravity = Vec2(0.0f, 900.0f);
    float dt60 = 1.0f / 60.0f;
    float dt240 = 1.0f / 240.0f;
    float bulletSpeed = 2000.0f;
    float restitution = 0.5f;
    int width = 1280;
    int height = 720;
    FrameStats stats;

    float wallX = 640.0f;
    float wallThickness = 10.0f;

    void build(Scene s, uint32_t seed = 12345u);
    void step();
    uint64_t stateHash() const;
    double averageSpeed() const;
    int tunneledCount() const;

private:
    uint32_t rngState = 12345u;

    float rnd(float a, float b);
    void integrate(float dt, bool moveNormal, bool moveFast);
    void resolveOverlaps();
    void stepDiscrete(float dt, bool moveNormal, bool moveFast);
    void stepCCD(float dt);
    void stepMultiRate();
    void checkTunneling(const std::vector<Vec2>& before);
};

bool sweepCircleAABB(const Vec2& p, const Vec2& v, float r,
                     const Vec2& boxMin, const Vec2& boxMax,
                     float dt, float& toi, Vec2& normal);

bool sweepCircleCircle(const Vec2& p1, const Vec2& v1, float r1,
                       const Vec2& p2, const Vec2& v2, float r2,
                       float dt, float& toi);
