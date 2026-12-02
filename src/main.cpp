#include <raylib.h>
#include <cmath>
#include "../include/pose.hpp"
#include "../include/velocity.hpp"
#include "../include/mecanum.hpp"

constexpr int SCREEN_WIDTH = 1000;
constexpr int SCREEN_HEIGHT = 700;
constexpr double SCALE = 100.0;

Vector2 WorldToScreen(double x, double y)
{
    return Vector2{
        static_cast<float>(x * SCALE),
        static_cast<float>(SCREEN_HEIGHT - y * SCALE)};
}

void DrawWorldGrid()
{
    Color gridColor{40, 48, 45, 255};

    for (int x = 0; x < SCREEN_WIDTH; x += 100)
    {
        DrawLine(x, 0, x, SCREEN_HEIGHT, gridColor);
    }

    for (int y = 0; y < SCREEN_HEIGHT; y += 100)
    {
        DrawLine(0, y, SCREEN_WIDTH, y, gridColor);
    }
}

Velocity GetRobotInput()
{
    Velocity velocity{0.0, 0.0, 0.0};

    constexpr double SPEED = 1.0;
    constexpr double ROTATION_SPEED = 1.5;

    if (IsKeyDown(KEY_W))
    {
        velocity.vx += SPEED;
    }
    if (IsKeyDown(KEY_S))
    {
        velocity.vx -= SPEED;
    }
    if (IsKeyDown(KEY_A))
    {
        velocity.vy += SPEED;
    }
    if (IsKeyDown(KEY_D))
    {
        velocity.vy -= SPEED;
    }

    if (IsKeyDown(KEY_Q))
    {
        velocity.omega += ROTATION_SPEED;
    }
    if (IsKeyDown(KEY_E))
    {
        velocity.omega -= ROTATION_SPEED;
    }

    double magnitude = std::sqrt(velocity.vx * velocity.vx + velocity.vy * velocity.vy);
    if (magnitude > SPEED)
    {
        velocity.vx = velocity.vx / magnitude * SPEED;
        velocity.vy = velocity.vy / magnitude * SPEED;
    }

    return velocity;
}

void UpdateRobot(Pose &robot, const Velocity &velocity, double dt)
{
    double c = std::cos(robot.theta);
    double s = std::sin(robot.theta);

    double worldVx = velocity.vx * c - velocity.vy * s;
    double worldVy = velocity.vx * s + velocity.vy * c;

    robot.x += worldVx * dt;
    robot.y += worldVy * dt;

    robot.theta += velocity.omega * dt;
}

void DrawRobot(const Pose &robot)
{
    Vector2 position = WorldToScreen(robot.x, robot.y);
    DrawCircleV(position, 20.0f, Color{156, 199, 165, 255});

    constexpr double HEADING_LENGTH = 0.35;
    Vector2 heading = WorldToScreen(robot.x + std::cos(robot.theta) * HEADING_LENGTH, robot.y + std::sin(robot.theta) * HEADING_LENGTH);
    DrawLineEx(position, heading, 3.0f, RAYWHITE);
}

int main()
{
    InitWindow(1000, 700, "Scout");
    SetTargetFPS(60);

    Pose robot{3.0, 2.0, 0.0};

    Mecanum drivetrain{0.05, 0.18, 0.12};

    while (!WindowShouldClose())
    {
        double dt = GetFrameTime();
        Velocity velocity = GetRobotInput();
        WheelSpeeds wheels = drivetrain.InverseKinematics(velocity);
        UpdateRobot(robot, velocity, dt);

        BeginDrawing();
        ClearBackground(Color{20, 24, 23, 255});

        DrawWorldGrid();
        DrawRobot(robot);

        DrawText("scout", 20, 20, 30, RAYWHITE);

        DrawText(TextFormat("Position: (%.2f, %.2f) m", robot.x, robot.y), 20, 60, 20, RAYWHITE);
        DrawText(TextFormat("Velocity: (%.2f, %.2f) m/s", velocity.vx, velocity.vy), 20, 85, 20, RAYWHITE);
        DrawText(TextFormat("Heading: %.2f rad", robot.theta), 20, 110, 20, RAYWHITE);

        DrawText(TextFormat("FL: %.2 rad/s", wheels.fl), 750, 20, 20, RAYWHITE);
        DrawText(TextFormat("FR: %.2f rad/s", wheels.fr), 750, 70, 20, RAYWHITE);
        DrawText(TextFormat("RL: %.2f rad/s", wheels.rl), 750, 70, 20, RAYWHITE);
        DrawText(TextFormat("RR: %.2f rad/s", wheels.rr), 750, 95, 20, RAYWHITE);

        EndDrawing();
    }

    CloseWindow();
    return 0;
}