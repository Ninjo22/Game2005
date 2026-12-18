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
	HALFPLANE
};

class PhysicsBody{
public:
    Vector2 position = Vector2{ 0,0 };
	Vector2 velocity = Vector2{ 0,0 };
	float mass = 1.0f;
	float drag = 0.0f;
	float gravityScale = 1.0f;
    Color color = YELLOW;
	float radius = 10.0f;

	virtual ColliderShape GetShape() = 0;
	virtual void Draw() = 0;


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
		Vector2 mtv = disp/ dist * overlap;
		b->position += mtv * 0.5f;
		a->position -= mtv * 0.5f;
	}
	return overlap > 0;

}

bool IsOverlappingCircleCircle(Circle* a, Circle* b)
{
	Vector2 disp = b->position - a->position;
	float dist = Vector2LengthSqr(disp);

	float radA = a->radius;
	float radB = b->radius;
	float sumRadius = radA + radB;
	return dist < sumRadius;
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
	}
	return overlap > 0;
}

bool IsOverlappingCircleHalfPlane(Circle* circle, halfPlane* halfplane)
{
	Vector2 displacement = circle->position - halfplane->position;
	float dot = Vector2DotProduct(displacement, halfplane->GetNormal());
	return (dot <= circle->radius);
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
	void checkCollisions()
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

				if (isOverlapping)
				{
					bodies[i]->color = RED;
					bodies[j]->color = RED;
				}
            }
		}

	}
    
	void Update() 
    {
        //Update Positions
        for (int i = 0; i < bodies.size(); i++)
        {
            //velocity
            bodies[i]->position += bodies[i]->velocity * FIXED_DELTA_TIME;
            //acceleration
            bodies[i]->velocity += gravity * bodies[i]->gravityScale * FIXED_DELTA_TIME;

			//Apply drag to counteract velocity 
			bodies[i]->velocity *= 1.0f - (bodies[i]->drag * FIXED_DELTA_TIME);

        }

		checkCollisions();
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
				delete *it;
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
float halfplaneOrientation = -5.0f;

int main()
{
	sim.bounds = Bound2D(screenHeight + margin, (float)0 - margin, 0 - margin, screenWidth - margin);
    InitWindow(screenWidth, screenHeight, "Physics-1");
    SetTargetFPS(TARGET_FPS);

    Circle* target = new Circle();
    target->radius = 50;
    target->position = { 900, (float)(screenHeight - 200) };	
	target->gravityScale = 0.0f;
    sim.AddBody(target);


	halfPlane* ground = new halfPlane();
	ground->position = { 0, (float)(screenHeight - 20) };
	ground->setOrientation(halfplaneOrientation);
	ground->gravityScale = 0.0f;
	sim.AddBody(ground);

    launchposition = { 30, (float)(screenHeight - 50) };

    while (!WindowShouldClose())
    {
        BeginDrawing();
            ClearBackground(Color{0,100,166,255});
            //GUI
			DrawRectangle(0, 0, 400, 200, Color{ 100,255,255,50 });
            GuiSlider(Rectangle{100,0,100,20}, "Launch Speed", TextFormat("%.2f", launchSpeed), &launchSpeed, 1,1000 );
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
				Circle* birdToLaunch = new Circle();
				birdToLaunch->color = RED;
				birdToLaunch->radius = 10;
                birdToLaunch->position = launchposition;
                birdToLaunch->velocity = velocityPreview;
				birdToLaunch->drag = spawnDrag;
				birdToLaunch->radius = spawnRadius;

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
