#pragma once
#include "vec2.h"

enum class Group { Static, Normal, Fast };

enum class Shape { Circle, AABB };

struct Body {
    Vec2 pos;
    Vec2 vel;
    Shape shape = Shape::Circle;
    float radius = 10.0f;
    Vec2 half = Vec2(0.0f, 0.0f);
    float invMass = 1.0f;
    float restitution = 0.5f;
    Group group = Group::Normal;
    int hitCount = 0;
    bool tunneled = false;

    bool isStatic() const { return invMass == 0.0f; }

    Vec2 min() const {
        if (shape == Shape::Circle) return Vec2(pos.x - radius, pos.y - radius);
        return Vec2(pos.x - half.x, pos.y - half.y);
    }

    Vec2 max() const {
        if (shape == Shape::Circle) return Vec2(pos.x + radius, pos.y + radius);
        return Vec2(pos.x + half.x, pos.y + half.y);
    }
};
