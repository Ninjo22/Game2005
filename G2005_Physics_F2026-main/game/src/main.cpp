/*
This project uses the Raylib framework to provide us functionality for math, graphics, GUI, input etc.
See documentation here: https://www.raylib.com/, and examples here: https://www.raylib.com/examples.html
*/


//This is Eliott Mathias' Copy
//Student number 101631449
//Proof that I wrote the code and not an AI.

#include "raylib.h"
#include "raymath.h"
#define RAYGUI_IMPLEMENTATION
#include "raygui.h"
#include <vector>

int screenWidth = 1200;
int screenHeight = 800;

const unsigned int TARGET_FPS = 50;

enum ColliderShape
{
	CIRCLE,
	HALFPLANE,
	AABB_SHAPE
};

class PhysicsBody {
public:
	Vector2 position = Vector2{ 0,0 };
	Vector2 velocity = Vector2{ 0,0 };
	float mass = 1.0f;
	float SurfaceFriction = 0.5f;
	float bounciness = 0.5f;
	float drag = 0.0f;
	float gravityScale = 1.0f;
	Color color = YELLOW;
	Vector2 netForce = Vector2{ 0, 0 };

	virtual ColliderShape GetShape() = 0;
	virtual void Draw() = 0;


	void ApplyImpulse(Vector2 impulse)
	{
		velocity += impulse / mass;
	}

};

class Circle : public PhysicsBody
{
public:
	float radius;

	ColliderShape GetShape() override
	{
		return CIRCLE;
	}

	void Draw() override
	{
		DrawCircleV(position, radius, color);
	}
};

class AABB : public PhysicsBody
{
public:
	float width;
	float height;

	Vector2 GetHalfExtents()
	{
		return Vector2{ width / 2.0f, height / 2.0f };
	}

	Vector2 GetCenter() const
	{
		return Vector2{ position.x + width * 0.5f, position.y + height * 0.5f };
	}

	void SetCenter(Vector2 center)
	{
		position.x = center.x - width * 0.5f;
		position.y = center.y - height * 0.5f;
	}

	Vector2 GetMin() const { return position; }
	Vector2 GetMax() const { return Vector2{ position.x + width, position.y + height }; }

	ColliderShape GetShape() override
	{
		return AABB_SHAPE;
	}

	void Draw() override
	{
		DrawRectangleV(position, Vector2{ width, height }, color);
	}
};

class halfPlane : public PhysicsBody
{
public:
	Vector2 normal = { 0, -1 };

	Vector2 GetNormal()
	{
		return normal;
	}
	void setOrientation(float angleDeg)
	{
		Vector2 baseNormal = { 0, -1 };
		normal = Vector2Rotate(baseNormal, angleDeg * DEG2RAD);
	}

	ColliderShape GetShape() override
	{
		return HALFPLANE;
	}

	void Draw() override
	{
		Vector2 perpendicular = Vector2Rotate(normal, 90.0f * DEG2RAD);
		DrawLineEx(position - perpendicular * 10000, position + perpendicular * 10000, 1, color);
		DrawLineEx(position, position + normal * 50, 1, color);
	}
};


bool ResolveCollisionCircleCircle(Circle* a, Circle* b)
{
	Vector2 disp = b->position - a->position;
	float dist = Vector2Length(disp);

	float radA = a->radius;
	float radB = b->radius;

	float sumRadius = radA + radB;
	float overlap = sumRadius - dist;
	if (overlap > 0)
	{
		Vector2 normal = disp / dist;
		Vector2 mtv = normal * overlap;
		b->position += mtv * 0.5f;
		a->position -= mtv * 0.5f;

		//Collision added in lab 7 so that the circles bounce off each other
		Vector2 VelocityBRelativeToA = b->velocity - a->velocity;
		float velocityAlongNormal = Vector2DotProduct(VelocityBRelativeToA, normal);
		if (velocityAlongNormal < 0)
		{
			float coefficientRestitution = (a->bounciness + b->bounciness);
			float impulse = (1 + coefficientRestitution) * velocityAlongNormal * a->mass * b->mass / (a->mass + b->mass);

			Vector2 impulseForA = normal * impulse;
			Vector2 impulseForB = normal * -impulse;

			a->ApplyImpulse(impulseForA);
			b->ApplyImpulse(impulseForB);

		}
	}
	return overlap > 0;
}

bool ResolveCollisionCircleHalfPlane(Circle* circle, halfPlane* halfplane)
{
	Vector2 displacement = circle->position - halfplane->position;
	float distance = Vector2DotProduct(displacement, halfplane->GetNormal());

	float overlap = circle->radius - distance;

	if (overlap > 0)
	{
		Vector2 mtv = halfplane->GetNormal() * overlap;
		circle->position += mtv;

		//Normal force
		float netForceDotNormal = Vector2DotProduct(circle->netForce, halfplane->GetNormal());
		Vector2 normalForce = { 0.0f, 0.0f };
		if (netForceDotNormal < 0.0f)
		{
			normalForce = halfplane->GetNormal() * (-netForceDotNormal);
			circle->netForce += normalForce;
		}
		DrawLineEx(circle->position, circle->position + normalForce, 4, GREEN);

		//Tangent axis along the half-plane
		Vector2 tangent = { -halfplane->GetNormal().y, halfplane->GetNormal().x };

		//Relative velocity along the tangent
		Vector2 relVel = circle->velocity - halfplane->velocity;
		float velDotTangent = Vector2DotProduct(relVel, tangent);

		float coefficientFriction = circle->SurfaceFriction * halfplane->SurfaceFriction;
		float frictionMultiplier = 2.0f; // scale as needed
		float frictionForceMagnitude = coefficientFriction * Vector2Length(normalForce) * frictionMultiplier;

		Vector2 frictionForce = { 0.0f, 0.0f };
		if (fabsf(velDotTangent) > 1e-4f && frictionForceMagnitude > 0.0f)
		{
			//Tangential velocity
			Vector2 frictionDir = tangent * ((velDotTangent > 0.0f) ? -1.0f : 1.0f);

			//Clamp added to friction force to avoid adding energy to the magnitude
			float netForceDotTangent = Vector2DotProduct(circle->netForce, tangent);
			float maxOpposingForce = fmaxf(0.0f, netForceDotTangent * ((velDotTangent > 0.0f) ? -1.0f : 1.0f));
			float appliedMag = fminf(frictionForceMagnitude, frictionForceMagnitude); 

			frictionForce = frictionDir * frictionForceMagnitude;
			circle->netForce += frictionForce;
		}
		//Code was added to prevent circles from sinking into the half-plane when they are resting on it.
		Vector2 normal = Vector2Normalize(halfplane->GetNormal());
		float velAlongNormal = Vector2DotProduct(circle->velocity, normal);

		if (velAlongNormal < 0.0f)
		{
			const float restThreshold = 1.5f;
			float e = (-velAlongNormal < restThreshold)
				? 0.0f
				: std::min(circle->bounciness, halfplane->bounciness);

			//Remove bounce inward velocity so it stops sinking into the ground
			circle->velocity -= normal * ((1.0f + e) * velAlongNormal);
		}

		DrawLineEx(circle->position, circle->position + frictionForce, 2, ORANGE);
	}
	return overlap > 0;
}

bool ResolveCollisionAABB(AABB* a, AABB* b)
{
	Vector2 minA = a->GetMin();
	Vector2 maxA = a->GetMax();
	Vector2 minB = b->GetMin();
	Vector2 maxB = b->GetMax();

	float overlapX = std::min(maxA.x, maxB.x) - std::max(minA.x, minB.x);
	float overlapY = std::min(maxA.y, maxB.y) - std::max(minA.y, minB.y);

	if (overlapX <= 0.0f || overlapY <= 0.0f)
		return false;

	Vector2 centerA = (minA + maxA) * 0.5f;
	Vector2 centerB = (minB + maxB) * 0.5f;
	Vector2 delta = centerB - centerA;

	Vector2 normal = { 0.0f, 0.0f };
	float overlap = 0.0f;

	if (overlapX < overlapY)
	{
		overlap = overlapX;
		normal = (delta.x < 0.0f) ? Vector2{ -1.0f, 0.0f } : Vector2{ 1.0f, 0.0f };
	}
	else
	{
		overlap = overlapY;
		normal = (delta.y < 0.0f) ? Vector2{ 0.0f, -1.0f } : Vector2{ 0.0f, 1.0f };
	}

	float invMassA = (a->mass > 0.0f) ? (1.0f / a->mass) : 0.0f;
	float invMassB = (b->mass > 0.0f) ? (1.0f / b->mass) : 0.0f;
	float invMassSum = invMassA + invMassB;

	if (invMassSum <= 0.0f)
		return true;

	//Positional correction with slop
	const float slop = 0.01f;
	const float percent = 0.6f;
	float corrMag = std::max(overlap - slop, 0.0f) / invMassSum * percent;
	Vector2 correction = normal * corrMag;

	a->position -= correction * invMassA;
	b->position += correction * invMassB;

	//Normal impulse with resting-velocity threshold
	Vector2 relVel = b->velocity - a->velocity;
	float velAlongNormal = Vector2DotProduct(relVel, normal);

	if (velAlongNormal < 0.0f)
	{
		const float restThreshold = 1.5f; //Tuned world units/sec
		float e = (-velAlongNormal < restThreshold)
			? 0.0f
			: 0.5f * (a->bounciness + b->bounciness);

		float j = -(1.0f + e) * velAlongNormal / invMassSum;
		Vector2 impulse = normal * j;

		a->ApplyImpulse(impulse * -1.0f);
		b->ApplyImpulse(impulse);
	}

	return true;
}

bool ResolveCollisionCircleAABB(Circle* circle, AABB* box)
{
	Vector2 minBox = box->GetMin();
	Vector2 maxBox = box->GetMax();

	// Closest point on the AABB to the circle's center
	Vector2 closest;
	closest.x = fmaxf(minBox.x, fminf(circle->position.x, maxBox.x));
	closest.y = fmaxf(minBox.y, fminf(circle->position.y, maxBox.y));

	Vector2 delta = circle->position - closest;
	float distSq = Vector2LengthSqr(delta);
	float radius = circle->radius;

	if (distSq > radius * radius)
		return false;

	Vector2 normal = { 0.0f, 0.0f };
	float overlap = 0.0f;

	if (distSq > 1e-6f)
	{
		float dist = sqrtf(distSq);
		normal = delta / dist;
		overlap = radius - dist;
	}
	else
	{
		//Code similar to AABB-Box collision to pick shortest path out
		Vector2 center = box->GetCenter();
		Vector2 halfExtents = box->GetHalfExtents();
		Vector2 offset = circle->position - center;

		float penX = halfExtents.x - fabsf(offset.x);
		float penY = halfExtents.y - fabsf(offset.y);

		if (penX < penY)
		{
			overlap = penX + radius;
			normal = (offset.x < 0.0f) ? Vector2{ -1.0f, 0.0f } : Vector2{ 1.0f, 0.0f };
		}
		else
		{
			overlap = penY + radius;
			normal = (offset.y < 0.0f) ? Vector2{ 0.0f, -1.0f } : Vector2{ 0.0f, 1.0f };
		}
	}

	//Normal points from box (A) toward circle (B)
	float invMassCircle = (circle->mass > 0.0f) ? (1.0f / circle->mass) : 0.0f;
	float invMassBox = (box->mass > 0.0f) ? (1.0f / box->mass) : 0.0f;
	float invMassSum = invMassCircle + invMassBox;

	if (invMassSum <= 0.0f)
		return true;

	//Positional correction
	const float slop = 0.01f;
	const float percent = 0.7f;
	float corrMag = fmaxf(overlap - slop, 0.0f) / invMassSum * percent;
	Vector2 correction = normal * corrMag;

	box->position -= correction * invMassBox;
	circle->position += correction * invMassCircle;

	//Normal impulse
	Vector2 relVel = circle->velocity - box->velocity;
	float velAlongNormal = Vector2DotProduct(relVel, normal);

	if (velAlongNormal < 0.0f)
	{
		const float restThreshold = 1.5f;
		float e = (-velAlongNormal < restThreshold)
			? 0.0f
			: 0.5f * (circle->bounciness + box->bounciness);

		float j = -(1.0f + e) * velAlongNormal / invMassSum;
		Vector2 impulse = normal * j;

		box->ApplyImpulse(impulse * -1.0f);
		circle->ApplyImpulse(impulse);
	}

	return true;
}

bool ResolveCollisionAABBHalfPlane(AABB* AABB_Shape, halfPlane* halfplane)
{
	Vector2 normal = Vector2Normalize(halfplane->GetNormal());
	Vector2 center = AABB_Shape->GetCenter();
	Vector2 halfExtents = AABB_Shape->GetHalfExtents();

	float projectedRadius =
		fabsf(normal.x) * halfExtents.x +
		fabsf(normal.y) * halfExtents.y;

	float distance = Vector2DotProduct(center - halfplane->position, normal);
	float overlap = projectedRadius - distance;

	if (overlap > 0.0f)
	{
		//Positional correction
		AABB_Shape->position += normal * overlap;

		//Velocity resolution along normal (prevents sinking under top impacts)
		float velAlongNormal = Vector2DotProduct(AABB_Shape->velocity, normal);
		if (velAlongNormal < 0.0f)
		{
			float e = fminf(AABB_Shape->bounciness, halfplane->bounciness);
			if (-velAlongNormal < 1.5f) e = 0.0f; // resting threshold
			AABB_Shape->velocity -= normal * ((1.0f + e) * velAlongNormal);
		}
		return true;
	}
	return false;
}


struct Bound2D
{
	Bound2D() : min{ 0, 0 }, max{ 0, 0 } {}

	Bound2D(float top, float bottom, float left, float right)
	{
		min = { left, bottom };
		max = { right, top };
	}
	Vector2 min;
	Vector2 max;

	bool Contains(Vector2 point)
	{
		return point.x >= min.x && point.x <= max.x && point.y >= min.y && point.y <= max.y;
	}
};

//Class that containts global properties of the physics simulation
class PhysicsSimulation
{
public:
	Bound2D bounds;
	Vector2 gravity = Vector2{ 0, 200 };
	const float FIXED_DELTA_TIME = 1.0f / TARGET_FPS;
	void ResolveCollisions()
	{
		for (int i = 0; i < bodies.size(); i++)
		{
			bodies[i]->color = GREEN;
		}
		for (int i = 0; i < bodies.size(); i++)
		{
			for (int j = i + 1; j < bodies.size(); j++)
			{
				PhysicsBody* bodyA = bodies[i];
				PhysicsBody* bodyB = bodies[j];

				bool isOverlapping = false;

				if (bodyA->GetShape() == CIRCLE && bodyB->GetShape() == CIRCLE)
				{
					isOverlapping = ResolveCollisionCircleCircle((Circle*)bodyA, (Circle*)bodyB);
				}
				else if (bodyA->GetShape() == CIRCLE && bodyB->GetShape() == HALFPLANE)
				{
					isOverlapping = ResolveCollisionCircleHalfPlane((Circle*)bodyA, (halfPlane*)bodyB);
				}
				else if (bodyA->GetShape() == HALFPLANE && bodyB->GetShape() == CIRCLE)
				{
					isOverlapping = ResolveCollisionCircleHalfPlane((Circle*)bodyB, (halfPlane*)bodyA);
				}
				else if (bodyA->GetShape() == AABB_SHAPE && bodyB->GetShape() == AABB_SHAPE)
				{
					isOverlapping = ResolveCollisionAABB((AABB*)bodyA, (AABB*)bodyB);
				}
				else if (bodyA->GetShape() == CIRCLE && bodyB->GetShape() == AABB_SHAPE)
				{
					isOverlapping = ResolveCollisionCircleAABB((Circle*)bodyA, (AABB*)bodyB);
				}
				else if (bodyA->GetShape() == AABB_SHAPE && bodyB->GetShape() == CIRCLE)
				{
					isOverlapping = ResolveCollisionCircleAABB((Circle*)bodyB, (AABB*)bodyA);
				}
				else if (bodyA->GetShape() == AABB_SHAPE && bodyB->GetShape() == HALFPLANE)
				{
					isOverlapping = ResolveCollisionAABBHalfPlane((AABB*)bodyA, (halfPlane*)bodyB);
				}
				else if (bodyA->GetShape() == HALFPLANE && bodyB->GetShape() == AABB_SHAPE)
				{
					isOverlapping = ResolveCollisionAABBHalfPlane((AABB*)bodyB, (halfPlane*)bodyA);
				}

				if (isOverlapping)
				{
					bodies[i]->color = RED;
					bodies[j]->color = RED;
				}
			}
		}

	}

	void ApplyAccelerations()
	{
		//Update Positions
		for (int i = 0; i < bodies.size(); i++)
		{
			//Acceleration
			bodies[i]->velocity += (bodies[i]->netForce / bodies[i]->mass) * FIXED_DELTA_TIME;

			//Apply drag to counteract velocity 
			bodies[i]->velocity *= 1.0f - (bodies[i]->drag * FIXED_DELTA_TIME);



			DrawLineEx(bodies[i]->position, bodies[i]->position + bodies[i]->velocity, 3, RED);
		}
	}

	void Update()
	{
		for (int i = 0; i < bodies.size(); i++)
		{
			bodies[i]->netForce = Vector2{ 0,0 };

			Vector2 forceGravity = gravity * bodies[i]->mass * bodies[i]->gravityScale;
			bodies[i]->netForce += forceGravity;

			DrawLineEx(bodies[i]->position, bodies[i]->position + forceGravity, 4, PURPLE);
		}

		//Update Positions
		for (int i = 0; i < bodies.size(); i++)
		{
			//Velocty
			bodies[i]->position += bodies[i]->velocity * FIXED_DELTA_TIME;
		}

		ResolveCollisions();

		ApplyAccelerations();

	}

	void Draw()
	{
		for (int i = 0; i < bodies.size(); i++)
		{
			bodies[i]->Draw();
		}
	}

	void AddBody(PhysicsBody* body)
	{
		bodies.push_back(body);
	}


	void ClearOutOfBoundsBodies()
	{
		for (auto it = bodies.begin(); it != bodies.end(); )
		{
			if (!bounds.Contains((*it)->position))
			{
				delete* it;
				it = bodies.erase(it);
			}
			if (it != bodies.end())
			{
				++it;
			}
		}
	}
private:
	std::vector<PhysicsBody*> bodies;
};

//PhysicsBody bird;
PhysicsSimulation sim;
float margin = 50;

Vector2 launchposition; //where the bird is launched from
float launchPositionAdjusmentSpeed = 100.0f;
float launchSpeed = 0.0f; //Speed of the bird when launched
float launchAngle = 0.0f; //Angle of the bird when launched
float spawnDrag = 0.0f;
float spawnRadius = 10.0f;
float halfplaneOrientation = 0.0f;

int main()
{
	sim.bounds = Bound2D(screenHeight + margin, (float)0 - margin, 0 - margin, screenWidth - margin);
	InitWindow(screenWidth, screenHeight, "Physics-1");
	SetTargetFPS(TARGET_FPS);

	//Circle* target = new Circle();
	//target->radius = 50;
	//target->position = { 900, (float)(screenHeight - 200) };
	//target->gravityScale = 0.0f;
	//sim.AddBody(target);


	AABB* box = new AABB();
	box->width = 100;
	box->height = 100;
	box->position = { 600, (float)(screenHeight - 200) };
	box->gravityScale = 1.0f;
	box->bounciness = 0.2f;
	sim.AddBody(box);

	AABB* box2 = new AABB();
	box2->width = 100;
	box2->height = 100;
	box2->position = { 600, (float)(screenHeight - 400) };
	box2->gravityScale = 1.0f;
	sim.AddBody(box2);


	halfPlane* ground = new halfPlane();
	ground->position = { 0, (float)(screenHeight - 20) };
	ground->setOrientation(halfplaneOrientation);
	ground->gravityScale = 0.0f;
	sim.AddBody(ground);

	launchposition = { 30, (float)(screenHeight - 50) };

	while (!WindowShouldClose())
	{
		BeginDrawing();
		ClearBackground(Color{ 0,100,166,255 });
		//GUI
		DrawRectangle(0, 0, 400, 200, Color{ 100,255,255,50 });
		GuiSlider(Rectangle{ 100,0,100,20 }, "Launch Speed", TextFormat("%.2f", launchSpeed), &launchSpeed, 1, 1000);
		GuiSlider(Rectangle{ 100,30,100,20 }, "Launch Angle", TextFormat("%.2f", launchAngle), &launchAngle, -90, 0);
		GuiSlider(Rectangle{ 100,60,100,20 }, "Gravity", TextFormat("%.2f", sim.gravity.y), &sim.gravity.y, 500, 1000);
		GuiSlider(Rectangle{ 100,90,100,20 }, "Drag", TextFormat("%.2f", spawnDrag), &spawnDrag, 0, 10);
		GuiSlider(Rectangle{ 100,120,100,20 }, "Radius", TextFormat("%.2f", spawnRadius), &spawnRadius, 2, 50);
		GuiSlider(Rectangle{ 100,150,100,20 }, "Ground height", TextFormat("%.2f", ground->position.y), &ground->position.y, 0, screenHeight);
		GuiSlider(Rectangle{ 100,180,100,20 }, "Ground angle", TextFormat("%.2f", halfplaneOrientation), &halfplaneOrientation, -120, 120);
		ground->setOrientation(halfplaneOrientation);
		if (IsKeyDown(KEY_UP)) {
			launchposition.y -= launchPositionAdjusmentSpeed * GetFrameTime();
		}
		if (IsKeyDown(KEY_DOWN)) {
			launchposition.y += launchPositionAdjusmentSpeed * GetFrameTime();
		}

		Vector2 velocityPreview = { cosf(launchAngle * DEG2RAD) * launchSpeed, sinf(launchAngle * DEG2RAD) * launchSpeed }; // uses speed and angle

		DrawCircleV(launchposition, 5, BROWN);
		DrawLineEx(launchposition, launchposition + velocityPreview, 1, RED);

		if (IsKeyPressed(KEY_SPACE))
		{
			AABB* birdToLaunch = new AABB();
			birdToLaunch->color = RED;
			birdToLaunch->width = 20;
			birdToLaunch->height = 20;
			birdToLaunch->position = launchposition;
			birdToLaunch->velocity = velocityPreview;
			birdToLaunch->drag = spawnDrag;
			//birdToLaunch->radius = spawnRadius;

			sim.AddBody(birdToLaunch);
		}

		sim.Update();
		sim.Draw();
		sim.ClearOutOfBoundsBodies();

		EndDrawing();
	}

	CloseWindow();
	return 0;
}
