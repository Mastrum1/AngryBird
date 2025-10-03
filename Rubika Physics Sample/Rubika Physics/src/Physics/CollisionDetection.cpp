#include "CollisionDetection.h"
#include "../Graphics.h"
#include <limits>

bool CollisionDetection::IsColliding(Body* a, Body* b, Contact& contact) {
    bool aIsCircle = a->shape->GetType() == CIRCLE;
    bool bIsCircle = b->shape->GetType() == CIRCLE;
    bool aIsPolygon = a->shape->GetType() == POLYGON || a->shape->GetType() == BOX;
    bool bIsPolygon = b->shape->GetType() == POLYGON || b->shape->GetType() == BOX;

    if (aIsCircle && bIsCircle) {
        return IsCollidingCircleCircle(a, b, contact);
    }
    if (aIsPolygon && bIsPolygon) {
        return IsCollidingPolygonPolygon(a, b, contact);
    }
    if (aIsPolygon && bIsCircle) {
        return IsCollidingPolygonCircle(a, b, contact);
    }
    if (aIsCircle && bIsPolygon) {
        return IsCollidingPolygonCircle(b, a, contact);
    }
    return false;
}

bool CollisionDetection::IsCollidingCircleCircle(Body* a, Body* b, Contact& contact) {

    CircleShape* aShape = (CircleShape*)a->shape;
    CircleShape* bShape = (CircleShape*)b->shape;

    const float radiusSum = aShape->radius + bShape->radius;
    const Vec2 ab = b->position - a->position; 

    bool isColliding = ab.MagnitudeSquared() <= (radiusSum * radiusSum);

    if (!isColliding) return false; 

    contact.a = a;
    contact.b = b; 

    contact.normal = ab; 
    contact.normal.Normalize(); 

    contact.start = b->position - contact.normal * bShape->radius;
    contact.end = a->position + contact.normal * aShape->radius;
    contact.depth = (contact.start - contact.end).Magnitude();

    return true;
}

bool CollisionDetection::IsCollidingPolygonPolygon(Body* a, Body* b, Contact& contact) {
    
	PolygonShape* aShape = (PolygonShape*)a->shape;
	PolygonShape* bShape = (PolygonShape*)b->shape;

	Vec2 aAxis, bAxis;
	Vec2 aPoint, bPoint;

	float abSeparation = aShape->FindMinSeparation(bShape, aAxis, aPoint);
	if (abSeparation >= 0) return false;

	float baSeparation = bShape->FindMinSeparation(aShape, bAxis, bPoint);
	if (baSeparation >= 0) return false;

	contact.a = a;
	contact.b = b;

    if (abSeparation > baSeparation) {
        contact.depth = -abSeparation;
        contact.normal = aAxis;
        contact.start = aPoint;
        contact.end = aPoint + contact.normal * contact.depth;
    }
    else {
        contact.depth = -baSeparation;
        contact.normal = -bAxis;
        contact.start = bPoint;
        contact.end = bPoint + contact.normal * contact.depth;
	}
    return true;
}

bool CollisionDetection::IsCollidingPolygonCircle(Body* polygon, Body* circle, Contact& contact) {

    const PolygonShape* polygonShape = (PolygonShape*)polygon->shape;
    const CircleShape* circleShape = (CircleShape*)circle->shape;
    bool isOutside = false;
    float distanceCircleEdge = std::numeric_limits<float>::lowest();
    Vec2 minCurVertex, minNextVertex;

    for (int i = 0; i < polygonShape->worldVertices.size(); i++)
    {
        int curVertex = i;
        int nextVertex = (i + 1) % polygonShape->worldVertices.size();
        Vec2 edge = polygonShape->EdgeAt(curVertex);
        Vec2 normal = edge.Normal();

        Vec2 vertexToCircleCenter = circle->position - polygonShape->worldVertices[curVertex];
        float projection = vertexToCircleCenter.Dot(normal);

        // If the projection is > 0, the circle center is outside the polygon
        if (projection > 0)
        {
            distanceCircleEdge = projection;
            minCurVertex = polygonShape->worldVertices[curVertex];
            minNextVertex = polygonShape->worldVertices[nextVertex];
            isOutside = true;
            break;
        }
        else
        {
            // Keep the minimum penetration among all the current penetrations
            if (projection > distanceCircleEdge)
            {
                distanceCircleEdge = projection;
                minCurVertex = polygonShape->worldVertices[curVertex];
                minNextVertex = polygonShape->worldVertices[nextVertex];
            }
        }
    }

    //
    if (isOutside)
    {
        // Check region B
        Vec2 v1 = circle->position - minCurVertex;
        Vec2 v2 = minNextVertex - minCurVertex;
        if (v1.Dot(v2) < 0)
        {
            // no collision
            if (v1.Magnitude() > circleShape->radius)
            {
                return false;
            }
            else
            {
                contact.a = polygon;
                contact.b = circle;
                contact.depth = circleShape->radius - v1.Magnitude();
                contact.normal = v1.Normalize();
                contact.start = circle->position + (contact.normal * -circleShape->radius);
                contact.end = contact.start + contact.normal * contact.depth;
            }
        }
        // Check region A
        else
        {
            v1 = circle->position - minNextVertex;
            v2 = minCurVertex - minNextVertex;
            if (v1.Dot(v2) < 0)
            {
                // no collision
                if (v1.Magnitude() > circleShape->radius)
                {
                    return false;
                }
                else
                {
                    // collision in region B
                    contact.a = polygon;
                    contact.b = circle;
                    contact.depth = circleShape->radius - v1.Magnitude();
                    contact.normal = v1.Normalize();
                    contact.start = circle->position + (contact.normal * -circleShape->radius);
                    contact.end = contact.start + contact.normal * contact.depth;
                }
            }
            // Check region C
            else
            {
                if (distanceCircleEdge > circleShape->radius)
                {
                    return false;
                }
                else
                {
                    // collision in region C
                    contact.a = polygon;
                    contact.b = circle;
                    contact.depth = circleShape->radius - distanceCircleEdge;
                    contact.normal = (minNextVertex - minCurVertex).Normal();
                    contact.start = circle->position - contact.normal * circleShape->radius;
                    contact.end = contact.start + contact.normal * contact.depth;
                }
            }
        }
    }
    else
    {
        // The circle center is already inside the polygon
        contact.a = polygon;
        contact.b = circle;
        contact.depth = circleShape->radius - distanceCircleEdge;
        contact.normal = (minNextVertex - minCurVertex).Normal();
        contact.start = circle->position - contact.normal * circleShape->radius;
        contact.end = contact.start + contact.normal * contact.depth;
    }

    return true;
}

