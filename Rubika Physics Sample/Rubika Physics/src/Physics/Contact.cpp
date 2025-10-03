#include "Contact.h"

void Contact::ResolvePenetration() {
    if (a->IsStatic() && b->IsStatic()) {
        return;
    }

    float da = depth / (a->invMass + b->invMass) * a->invMass;
    float db = depth / (a->invMass + b->invMass) * b->invMass;

    a->position -= normal * da;
    b->position += normal * db;

    float e = std::min(a->restitution, b->restitution);
    Vec2 vre1 = a->velocity - b->velocity;

    float impulseMagnitude = -(1 + e) * vre1.Dot(normal) / (a->invMass + b->invMass);

    Vec2 jn = normal * impulseMagnitude;

    a->ApplyImpulse(jn);
    b->ApplyImpulse(-jn);
}

///////////////////////////////////////////////////////////////////////////////
// Resolves the collision using the impulse method
///////////////////////////////////////////////////////////////////////////////
void Contact::ResolveCollision() {
    // Apply positional correction using the projection method
    ResolvePenetration();

    float e = std::min(a->restitution, b->restitution);
    float f = std::min(a->friction, b->friction);

    Vec2 ra = end - a->position;
    Vec2 rb = start - b->position;
    Vec2 va = a->velocity + Vec2(-a->angularVelocity * ra.y, a->angularVelocity * ra.x);
    Vec2 vb = b->velocity + Vec2(-b->angularVelocity * rb.y, b->angularVelocity * rb.x);
    const Vec2 vrel2 = va - vb;

    float vrelDotNormal = vrel2.Dot(normal);
    Vec2 impulseDirN = normal;
    float impulseMagN = (-1.0f - e) * vrelDotNormal / (a->invMass + b->invMass +
        (ra.Cross(normal) * ra.Cross(normal)) * a->invI +
        (rb.Cross(normal) * rb.Cross(normal)) * b->invI);
    Vec2 jN = impulseDirN * impulseMagN;

    Vec2 tangent = normal.Normal();
    float vrelDotTangent = vrel2.Dot(tangent);
    Vec2 impulseDirT = tangent;
    float impulseMagT = f * -(1 + e) * vrelDotTangent / (a->invMass + b->invMass +
        (ra.Cross(tangent) * ra.Cross(tangent)) * a->invI +
        (rb.Cross(tangent) * rb.Cross(tangent)) * b->invI);
    Vec2 jT = impulseDirT * impulseMagT;

    Vec2 j = jN + jT;

    a->ApplyImpulse(j, ra);
    b->ApplyImpulse(-j, rb);
}
