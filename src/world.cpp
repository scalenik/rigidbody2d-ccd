#include "world.h"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <cmath>

bool sweepCircleAABB(const Vec2& p, const Vec2& v, float r,
                     const Vec2& boxMin, const Vec2& boxMax,
                     float dt, float& toi, Vec2& normal)
{
    const float eMinX = boxMin.x - r;
    const float eMinY = boxMin.y - r;
    const float eMaxX = boxMax.x + r;
    const float eMaxY = boxMax.y + r;

    float tEnter = -1e30f;
    float tExit = 1e30f;
    Vec2 n(0.0f, 0.0f);

    if (std::fabs(v.x) < 1e-9f) {
        if (p.x < eMinX || p.x > eMaxX) return false;
    } else {
        float t1 = (eMinX - p.x) / v.x;
        float t2 = (eMaxX - p.x) / v.x;
        float nx = -1.0f;
        if (t1 > t2) { std::swap(t1, t2); nx = 1.0f; }
        if (t1 > tEnter) { tEnter = t1; n = Vec2(nx, 0.0f); }
        if (t2 < tExit) tExit = t2;
    }

    if (std::fabs(v.y) < 1e-9f) {
        if (p.y < eMinY || p.y > eMaxY) return false;
    } else {
        float t1 = (eMinY - p.y) / v.y;
        float t2 = (eMaxY - p.y) / v.y;
        float ny = -1.0f;
        if (t1 > t2) { std::swap(t1, t2); ny = 1.0f; }
        if (t1 > tEnter) { tEnter = t1; n = Vec2(0.0f, ny); }
        if (t2 < tExit) tExit = t2;
    }

    if (tEnter > tExit) return false;
    if (tExit < 0.0f) return false;
    if (tEnter < 0.0f) return false;
    if (tEnter > dt) return false;

    toi = tEnter;
    normal = n;
    return true;
}

bool sweepCircleCircle(const Vec2& p1, const Vec2& v1, float r1,
                       const Vec2& p2, const Vec2& v2, float r2,
                       float dt, float& toi)
{
    const Vec2 d = p1 - p2;
    const Vec2 w = v1 - v2;
    const float R = r1 + r2;

    const float a = dot(w, w);
    const float b = 2.0f * dot(d, w);
    const float c = dot(d, d) - R * R;

    if (c < 0.0f) return false;
    if (a < 1e-9f) return false;

    const float disc = b * b - 4.0f * a * c;
    if (disc < 0.0f) return false;

    const float t = (-b - std::sqrt(disc)) / (2.0f * a);
    if (t < 0.0f || t > dt) return false;

    toi = t;
    return true;
}

static void resolveAgainstStatic(Body& b, const Vec2& n, float e)
{
    const float vn = dot(b.vel, n);
    if (vn >= 0.0f) return;
    b.vel -= n * ((1.0f + e) * vn);
    b.hitCount++;
}

static void resolveDynamicPair(Body& a, Body& b, const Vec2& n, float e)
{
    const Vec2 rv = b.vel - a.vel;
    const float vn = dot(rv, n);
    if (vn > 0.0f) return;

    const float invSum = a.invMass + b.invMass;
    if (invSum <= 0.0f) return;

    const float j = -(1.0f + e) * vn / invSum;
    a.vel -= n * (j * a.invMass);
    b.vel += n * (j * b.invMass);
    a.hitCount++;
    b.hitCount++;
}

float World::rnd(float a, float b)
{
    rngState ^= rngState << 13;
    rngState ^= rngState >> 17;
    rngState ^= rngState << 5;
    return a + (b - a) * (float)(rngState & 0xFFFFFF) / (float)0xFFFFFF;
}

void World::integrate(float dt, bool moveNormal, bool moveFast)
{
    for (Body& b : bodies) {
        if (b.isStatic()) continue;
        if (b.group == Group::Normal && !moveNormal) continue;
        if (b.group == Group::Fast && !moveFast) continue;
        b.vel += gravity * dt;
        b.pos += b.vel * dt;
    }
}

void World::resolveOverlaps()
{
    const float slop = 0.01f;
    const float percent = 0.8f;

    for (size_t i = 0; i < bodies.size(); ++i) {
        Body& A = bodies[i];
        if (A.isStatic()) continue;

        for (size_t j = 0; j < bodies.size(); ++j) {
            if (i == j) continue;
            Body& B = bodies[j];

            if (B.shape == Shape::AABB) {
                const Vec2 bmin = B.min();
                const Vec2 bmax = B.max();
                Vec2 closest(std::max(bmin.x, std::min(A.pos.x, bmax.x)),
                             std::max(bmin.y, std::min(A.pos.y, bmax.y)));
                Vec2 d = A.pos - closest;
                float dist = length(d);

                if (A.pos.x > bmin.x && A.pos.x < bmax.x &&
                    A.pos.y > bmin.y && A.pos.y < bmax.y) {
                    float dLeft = A.pos.x - bmin.x;
                    float dRight = bmax.x - A.pos.x;
                    float dTop = A.pos.y - bmin.y;
                    float dBottom = bmax.y - A.pos.y;
                    float m = std::min(std::min(dLeft, dRight), std::min(dTop, dBottom));
                    Vec2 n(0.0f, 0.0f);
                    if (m == dLeft) n = Vec2(-1.0f, 0.0f);
                    else if (m == dRight) n = Vec2(1.0f, 0.0f);
                    else if (m == dTop) n = Vec2(0.0f, -1.0f);
                    else n = Vec2(0.0f, 1.0f);
                    A.pos += n * (m + A.radius);
                    resolveAgainstStatic(A, n, A.restitution);
                    continue;
                }

                if (dist < A.radius && dist > 1e-9f) {
                    Vec2 n = d * (1.0f / dist);
                    float pen = A.radius - dist;
                    A.pos += n * (std::max(pen - slop, 0.0f) * percent);
                    resolveAgainstStatic(A, n, A.restitution);
                }
            } else if (j > i) {
                Vec2 d = B.pos - A.pos;
                float dist = length(d);
                float rsum = A.radius + B.radius;
                if (dist < rsum && dist > 1e-9f) {
                    Vec2 n = d * (1.0f / dist);
                    float pen = rsum - dist;
                    float inv = A.invMass + B.invMass;
                    if (inv > 0.0f) {
                        Vec2 corr = n * (std::max(pen - slop, 0.0f) * percent / inv);
                        A.pos -= corr * A.invMass;
                        B.pos += corr * B.invMass;
                    }
                    resolveDynamicPair(A, B, n, std::min(A.restitution, B.restitution));
                }
            }
        }
    }
}

void World::stepDiscrete(float dt, bool moveNormal, bool moveFast)
{
    integrate(dt, moveNormal, moveFast);
    resolveOverlaps();
}

void World::stepCCD(float dt)
{
    for (Body& b : bodies) {
        if (!b.isStatic()) b.vel += gravity * dt;
    }

    resolveOverlaps();

    float remaining = dt;
    int iter = 0;
    const int maxIter = 8;

    while (remaining > 1e-6f && iter < maxIter) {
        float bestT = remaining;
        int bi = -1;
        int bj = -1;
        Vec2 bestN(0.0f, 0.0f);
        bool found = false;

        for (size_t i = 0; i < bodies.size(); ++i) {
            const Body& A = bodies[i];
            if (A.isStatic()) continue;

            for (size_t j = 0; j < bodies.size(); ++j) {
                if (i == j) continue;
                const Body& B = bodies[j];
                float t = 0.0f;

                if (B.shape == Shape::AABB) {
                    Vec2 n;
                    Vec2 rel = A.vel - B.vel;
                    if (sweepCircleAABB(A.pos, rel, A.radius, B.min(), B.max(), remaining, t, n) && t < bestT) {
                        bestT = t;
                        bi = (int)i;
                        bj = (int)j;
                        bestN = n;
                        found = true;
                    }
                } else if (j > i) {
                    if (sweepCircleCircle(A.pos, A.vel, A.radius, B.pos, B.vel, B.radius, remaining, t) && t < bestT) {
                        bestT = t;
                        bi = (int)i;
                        bj = (int)j;
                        bestN = normalized((B.pos + B.vel * t) - (A.pos + A.vel * t));
                        found = true;
                    }
                }
            }
        }

        if (!found) break;

        for (Body& b : bodies) {
            if (!b.isStatic()) b.pos += b.vel * bestT;
        }

        if (bodies[bj].isStatic()) {
            resolveAgainstStatic(bodies[bi], bestN, bodies[bi].restitution);
        } else {
            resolveDynamicPair(bodies[bi], bodies[bj], bestN,
                               std::min(bodies[bi].restitution, bodies[bj].restitution));
        }

        remaining -= bestT;
        iter++;
        stats.toiFound++;
    }

    for (Body& b : bodies) {
        if (!b.isStatic()) b.pos += b.vel * remaining;
    }

    stats.ccdIters = iter;
}

void World::stepMultiRate()
{
    const int sub = (int)(dt60 / dt240 + 0.5f);
    stepDiscrete(dt60, true, false);
    for (int k = 0; k < sub; ++k) {
        stepDiscrete(dt240, false, true);
    }
    stats.subSteps = sub;
}

void World::checkTunneling(const std::vector<Vec2>& before)
{
    const float left = wallX - wallThickness * 0.5f;
    const float right = wallX + wallThickness * 0.5f;

    for (size_t i = 0; i < bodies.size(); ++i) {
        Body& b = bodies[i];
        if (b.isStatic() || b.tunneled) continue;
        const float x0 = before[i].x;
        const float x1 = b.pos.x;
        if ((x0 < left && x1 > right) || (x0 > right && x1 < left)) b.tunneled = true;
    }
}

void World::step()
{
    stats.ccdIters = 0;
    stats.subSteps = 1;

    std::vector<Vec2> before(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i) before[i] = bodies[i].pos;

    const auto t0 = std::chrono::high_resolution_clock::now();

    switch (mode) {
        case Mode::Discrete: stepDiscrete(dt60, true, true); break;
        case Mode::CCD: stepCCD(dt60); break;
        case Mode::MultiRate: stepMultiRate(); break;
    }

    const auto t1 = std::chrono::high_resolution_clock::now();
    stats.msFrame = std::chrono::duration<double, std::milli>(t1 - t0).count();

    checkTunneling(before);
    stats.tunneled = tunneledCount();
}

uint64_t World::stateHash() const
{
    uint64_t h = 1469598103934665603ull;
    auto mix = [&h](float f) {
        uint32_t bits;
        std::memcpy(&bits, &f, sizeof(bits));
        for (int k = 0; k < 4; ++k) {
            h ^= (bits >> (k * 8)) & 0xFF;
            h *= 1099511628211ull;
        }
    };
    for (const Body& b : bodies) {
        mix(b.pos.x);
        mix(b.pos.y);
        mix(b.vel.x);
        mix(b.vel.y);
    }
    return h;
}

double World::averageSpeed() const
{
    double sum = 0.0;
    int n = 0;
    for (const Body& b : bodies) {
        if (b.isStatic() || b.group == Group::Fast) continue;
        sum += length(b.vel);
        n++;
    }
    return n ? sum / n : 0.0;
}

int World::tunneledCount() const
{
    int n = 0;
    for (const Body& b : bodies) {
        if (b.tunneled) n++;
    }
    return n;
}

void World::build(Scene s, uint32_t seed)
{
    bodies.clear();
    scene = s;
    rngState = seed;

    auto addStaticBox = [&](float cx, float cy, float hx, float hy) {
        Body b;
        b.shape = Shape::AABB;
        b.pos = Vec2(cx, cy);
        b.half = Vec2(hx, hy);
        b.invMass = 0.0f;
        b.group = Group::Static;
        b.restitution = restitution;
        bodies.push_back(b);
    };

    if (s == Scene::Tunnel) {
        gravity = Vec2(0.0f, 0.0f);
        wallX = 640.0f;
        wallThickness = 10.0f;

        addStaticBox(wallX, 360.0f, wallThickness * 0.5f, 220.0f);
        addStaticBox(640.0f, 700.0f, 640.0f, 20.0f);
        addStaticBox(640.0f, 20.0f, 640.0f, 20.0f);
        addStaticBox(1260.0f, 360.0f, 20.0f, 360.0f);
        addStaticBox(20.0f, 360.0f, 20.0f, 360.0f);

        Body p;
        p.pos = Vec2(120.0f, 360.0f);
        p.vel = Vec2(bulletSpeed, 0.0f);
        p.radius = 7.0f;
        p.invMass = 1.0f;
        p.restitution = 0.9f;
        p.group = Group::Fast;
        bodies.push_back(p);
        return;
    }

    gravity = Vec2(0.0f, 900.0f);
    wallX = 980.0f;
    wallThickness = 10.0f;

    addStaticBox(640.0f, 710.0f, 640.0f, 20.0f);
    addStaticBox(10.0f, 360.0f, 20.0f, 360.0f);
    addStaticBox(1270.0f, 360.0f, 20.0f, 360.0f);
    addStaticBox(wallX, 500.0f, wallThickness * 0.5f, 190.0f);

    const float normalR = 12.0f;
    const float blockHalf = normalR * 2.0f;
    for (int i = 0; i < 5; ++i) {
        addStaticBox(180.0f + i * 150.0f, 560.0f, blockHalf, blockHalf);
    }

    for (int i = 0; i < 40; ++i) {
        Body b;
        b.radius = rnd(8.0f, 15.0f);
        b.pos = Vec2(rnd(60.0f, 900.0f), rnd(60.0f, 420.0f));
        b.vel = Vec2(rnd(-60.0f, 60.0f), rnd(-30.0f, 30.0f));
        b.invMass = 1.0f / (b.radius * b.radius * 0.01f);
        b.restitution = restitution;
        b.group = Group::Normal;
        bodies.push_back(b);
    }

    for (int i = 0; i < 3; ++i) {
        Body p;
        p.radius = 6.0f;
        p.pos = Vec2(60.0f, 180.0f + i * 120.0f);
        p.vel = Vec2(bulletSpeed, 0.0f);
        p.invMass = 1.0f;
        p.restitution = 0.9f;
        p.group = Group::Fast;
        bodies.push_back(p);
    }
}
