#include "raylib.h"
#include "raymath.h"
#include <stdio.h>

#define WINDOWWIDTH 1280
#define WINDOWHEIGHT 720
#define START_OUTER_BOX_BUFFER 10

#define MAX_BALLS 500
#define MAX_LINES 40

#define MAX_MOUSE_RADIUS 150
#define MIN_MOUSE_RADIUS 10
#define ATTRACT_STRENGTH 0.5
#define MAX_RANGE 2
#define FOUNTAIN_DELAY 0.05

#define WORLD_FRICTION 0
#define WORLD_GRAVITY 90
#define CORRECTION_BUFFER 0.1f

#define DEFAULT_RESTESTUTION 0.9
#define DEFAULT_RADIUS 8

void 你好() {
    printf("你好\n");
}

//=======Enums=======
enum MouseModes {
    SINGLE_SELECT,
    CIRCLE_SELECT,
    MOUSE_ATRRACT,
    IAN_MODE, //Mouse Repel
    FOUNTAIN
};

//================Struct Definitions================
typedef struct Wall2D {
    Vector2 start;
    Vector2 end;
}Wall2D;

typedef struct KineticCircle2D {
    Vector2 pos;
    Vector2 vel;
    float radius;

    float restitution;

    Color color;

    bool selected;
} KineticCircle2D;


//========================Utility==========================

Vector2 GetLineMidpoint(Wall2D line) {
    Vector2 mid = {(line.start.x + line.end.x) / 2, (line.start.y + line.end.y) / 2};
    return mid;
}

Vector2 GetLineNormal(Wall2D line) {
    Vector2 dir = Vector2Subtract(line.start, line.end);
    Vector2 normal = { -dir.y, dir.x };
    return Vector2Normalize(normal);
}

Color RandomColor(int rangeMIN, int rangeMAX, bool randomAlpha) {
    if (randomAlpha) {
        return (Color) {GetRandomValue(rangeMIN, rangeMAX), GetRandomValue(rangeMIN, rangeMAX), GetRandomValue(rangeMIN, rangeMAX), GetRandomValue(rangeMIN, rangeMAX)};
    } else {
        return (Color) {GetRandomValue(rangeMIN, rangeMAX), GetRandomValue(rangeMIN, rangeMAX), GetRandomValue(rangeMIN, rangeMAX), 255};
    }
}

int GetModeKey(int currentMode) {
    int key = GetKeyPressed();
    while (key > 0) {
        
        switch (key) {
            case KEY_ONE:   return SINGLE_SELECT;
            case KEY_TWO:   return CIRCLE_SELECT;
            case KEY_THREE: return MOUSE_ATRRACT;
            case KEY_FOUR:  return IAN_MODE;
            case KEY_FIVE:  return FOUNTAIN;
        }
    
        key = GetKeyPressed(); // Pop the next key in the queue
    }
    return currentMode;
}

//========================Physics==========================

void UpdatePosition(KineticCircle2D *ball, float delta) {
    ball->pos.x = ball->pos.x + ball->vel.x * delta;
    ball->pos.y = ball->pos.y + ball->vel.y * delta;
}

void ApplyGravity(KineticCircle2D *ball, float gravity, float delta) {
    ball->vel.y = ball->vel.y + gravity * delta;
}

void BounceCircleOffNormal(KineticCircle2D *ball, Vector2 n) {
    float d = Vector2DotProduct(ball->vel, n);

    // Only respond if moving into the wall
    if (d >= 0) return;

    Vector2 vn = Vector2Scale(n, d);              // normal component
    Vector2 vt = Vector2Subtract(ball->vel, vn);  // tangent component

    vt = Vector2Scale(vt, 1.0f - WORLD_FRICTION);       // friction slows sliding
    vn = Vector2Scale(vn, -ball->restitution);          // flip and scale bounce

    ball->vel = Vector2Add(vt, vn);
}

void PointBounce(KineticCircle2D *ball, Vector2 point) {
    Vector2 diff = Vector2Subtract(ball->pos, point);
    float dist = Vector2Length(diff);

    if (dist >= ball->radius) { return; }

    Vector2 n = Vector2Scale(Vector2Subtract(ball->pos, point), 1.0f / dist);

    float pentration = ball->radius - Vector2Distance(ball->pos, point);

    ball->pos = Vector2Add(ball->pos, Vector2Scale(n, pentration));

    BounceCircleOffNormal(ball, n);

    return;
}

void WallCollision(Wall2D line, KineticCircle2D *ball, float friction) {
    Vector2 lineNormal = GetLineNormal(line);

    float dist;
    Vector2 toBall;

    Vector2 v1 = {ball->pos.x-line.start.x, ball->pos.y-line.start.y};
    Vector2 v2 = {-lineNormal.y, lineNormal.x};
    float distAlongLine = Vector2DotProduct(v1, v2);

    toBall = Vector2Subtract(ball->pos, line.start);
    if (Vector2DotProduct(lineNormal, toBall) < 0) {
        lineNormal = Vector2Negate(lineNormal); //Correct direction to face object
    }

    dist = Vector2DotProduct(toBall, lineNormal);

    if (dist < ball->radius) {

        if (distAlongLine < 0) { //Relative Left of Line
            PointBounce(ball, line.start);
            return;
        }
        if (distAlongLine > Vector2Distance(line.start, line.end)) { //Relative Left of Line
            PointBounce(ball, line.end);
            return;
        }

        BounceCircleOffNormal(ball, lineNormal); //On line middle
        return;
    }
}

void BallCollision(KineticCircle2D *ball1, KineticCircle2D *ball2, float friction) {
   //float dist = Vector2Distance(ball1->pos, ball2->pos);
    float dist = Vector2Length((Vector2) {ball1->pos.x - ball2->pos.x, ball1->pos.y - ball2->pos.y});

    if (dist > (ball1->radius + ball2->radius)) { return; }

    Vector2 normal;
    normal.x = (ball1->pos.x - ball2->pos.x) / dist;
    normal.y = (ball1->pos.y - ball2->pos.y) / dist;
    //In case directly on top of eachother
    if (dist < 0.0001f) normal = (Vector2){ 1, 0 };
    else normal = Vector2Scale(Vector2Subtract(ball1->pos, ball2->pos), 1.0f / dist);

    float relativeVn = Vector2DotProduct((Vector2) {ball1->vel.x - ball2->vel.x, ball1->vel.y - ball2->vel.y}, normal);
    float relativeTn = Vector2DotProduct((Vector2) {ball1->vel.x - ball2->vel.x, ball1->vel.y - ball2->vel.y}, (Vector2) {normal.y, -normal.x});

    //Sliding force
    Vector2 force;
    force.x = relativeTn/2 * normal.y * friction;
    force.y = relativeTn/2 * -normal.x * friction;

    //Elastic + Inelastic Collision
    force.x += relativeVn/2 * normal.x * (1 + ball1->restitution);
    force.y += relativeVn/2 * normal.y * (1 + ball1->restitution);

    ball1->vel = Vector2Subtract(ball1->vel, force);
    ball2->vel = Vector2Add(ball2->vel, force);

    //Eliminate Overlap
    float overlap = ball1->radius + ball2->radius - dist;
    if (overlap < relativeVn) {
        return;
    }
    ball1->pos = Vector2Subtract(ball1->pos, Vector2Scale(Vector2Negate(normal), overlap * 0.5f));
    ball2->pos = Vector2Add(ball2->pos, Vector2Scale(Vector2Negate(normal), overlap * 0.5f));

    return;
}

void OuterBoxCollision(Rectangle outerBox, KineticCircle2D *ball, float friction) {
    //Floor
    if (ball->pos.y + ball->radius >= outerBox.height+outerBox.y) {
        if (ball->vel.y > 0) {
            ball->vel.y = -ball->vel.y * ball->restitution;
            ball->vel.x = ball->vel.x * (1.0f - friction);
            ball->pos.y = outerBox.height+outerBox.y - ball->radius;
        }
    }
    //Ceiling
    if (ball->pos.y - ball->radius <= outerBox.y) {
        if (ball->vel.y < 0) {
            ball->vel.y = -ball->vel.y * ball->restitution;
            ball->vel.x = ball->vel.x * (1.0f - friction);
            ball->pos.y = outerBox.y + ball->radius;
        }
    }
    //Right wall
    if (ball->pos.x + ball->radius >= outerBox.width+outerBox.x) {
        if (ball->vel.x > 0) {
            ball->vel.x = -ball->vel.x * ball->restitution;
            ball->vel.y = ball->vel.y * (1.0f - friction);
            ball->pos.x = outerBox.width+outerBox.x - ball->radius;
        }
    }
    //Left wall
    if (ball->pos.x - ball->radius <= outerBox.x) {
        if (ball->vel.x < 0) {
            ball->vel.x = -ball->vel.x * ball->restitution;
            ball->vel.y = ball->vel.y * (1.0f - friction);
            ball->pos.x = outerBox.x + ball->radius;
        }
    }
}

int main(void) {
    //=========================Initialize Variables=========================
    你好();
    Image 猫 = LoadImage("assets/cat.png");

    int inputMode = SINGLE_SELECT;
    float mouseRadius = 30;
    float spawnTimer = 0;

    bool applyGravity = true;
    bool timeFrozen = false;

    Rectangle outerBox;
    outerBox.x = START_OUTER_BOX_BUFFER;
    outerBox.y = START_OUTER_BOX_BUFFER;
    outerBox.height = WINDOWHEIGHT - START_OUTER_BOX_BUFFER * 2;
    outerBox.width = WINDOWWIDTH - START_OUTER_BOX_BUFFER * 2;
    printf("Outer box init\n");
    
    Wall2D lines[MAX_LINES];
    int linesSpawned = 0;
    bool spawningLine = false;
    Vector2 newLineStart;

    Wall2D defaultLine = { {300, 400}, {250, 175} };
    printf("Wall init\n");

    KineticCircle2D balls[MAX_BALLS];
    int ballsSpawned = 0;
    printf("Ball init\n");

    float deltatime;

    InitWindow(WINDOWWIDTH, WINDOWHEIGHT, "Physics Engine");

    Vector2 mousePosition;
    printf("Main loop begin\n");

    //=====================================Main Loop=====================================
    while (!WindowShouldClose()) {
        deltatime = GetFrameTime();
        mousePosition = GetMousePosition();

        //=================Input=================

            inputMode = GetModeKey(inputMode);

            switch (inputMode) {

            case SINGLE_SELECT://------------------------------------------------------------------------------

            // Move balls
            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                for (int i = 0; i < ballsSpawned; i++) {
                    if (!balls[i].selected && Vector2Distance(balls[i].pos, mousePosition) <= balls[i].radius){
                    balls[i].selected = true;
                    }
                }
            } else if (IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
                for (int i = 0; i < ballsSpawned; i++) {
                    if (balls[i].selected) {
                        balls[i].selected = false;
                        balls[i].vel = Vector2Add(Vector2Subtract(mousePosition, balls[i].pos), balls[i].vel);
                    }
                }
            }
            break;
            case CIRCLE_SELECT://------------------------------------------------------------------------------

            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                for (int i = 0; i < ballsSpawned; i++) {
                    if (!balls[i].selected && Vector2Distance(balls[i].pos, mousePosition) <= balls[i].radius + mouseRadius){
                    balls[i].selected = true;
                    }
                }
            } else if (IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
                for (int i = 0; i < ballsSpawned; i++) {
                    if (balls[i].selected) {
                        balls[i].selected = false;
                        balls[i].vel = Vector2Add(Vector2Subtract(mousePosition, balls[i].pos), balls[i].vel);
                    }
                }
            }
            break;
            case MOUSE_ATRRACT://------------------------------------------------------------------------------

            if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                for (int i = 0; i < ballsSpawned; i++) {
                    if (Vector2Distance(mousePosition, balls[i].pos) > mouseRadius * MAX_RANGE) continue;
                    balls[i].vel = Vector2Add(Vector2Scale(Vector2Normalize(Vector2Subtract(mousePosition, balls[i].pos)), (mouseRadius * ATTRACT_STRENGTH) / Vector2Distance(mousePosition, balls[i].pos)), balls[i].vel);
                }
            }
            break;
            case IAN_MODE://-----------------------------------------------------------------------------------

            if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                for (int i = 0; i < ballsSpawned; i++) {
                    if (Vector2Distance(mousePosition, balls[i].pos) > mouseRadius * MAX_RANGE) continue;
                    balls[i].vel = Vector2Add(Vector2Scale(Vector2Normalize(Vector2Subtract(mousePosition, balls[i].pos)), mouseRadius * -ATTRACT_STRENGTH / Vector2Distance(mousePosition, balls[i].pos)), balls[i].vel);
                }
            }
            break;
            case FOUNTAIN://-----------------------------------------------------------------------------------

            spawnTimer += deltatime;

            if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && spawnTimer >= FOUNTAIN_DELAY) {
                if (ballsSpawned < MAX_BALLS) {
                    balls[ballsSpawned] = (KineticCircle2D) { GetMousePosition(), {0, 0}, DEFAULT_RADIUS, DEFAULT_RESTESTUTION, RandomColor(64, 255, false)};
                    ballsSpawned++;
                }
                spawnTimer = 0;
            }

            } 
            //End Of Switch


            //Spawn balls
            if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
                if (ballsSpawned < MAX_BALLS) {
                    balls[ballsSpawned] = (KineticCircle2D) { GetMousePosition(), {0, 0}, DEFAULT_RADIUS, DEFAULT_RESTESTUTION, RandomColor(128, 255, false)};
                    ballsSpawned++;
                    printf("Spawn ball %d\n", ballsSpawned);
                }
            }

            //Spawn Lines
            if (IsKeyPressed(KEY_SPACE)) {
                if (!spawningLine && linesSpawned <= MAX_LINES) {
                    printf("spawning line\n");
                    newLineStart = mousePosition;
                    spawningLine = true;
                }
            }
            if (IsKeyReleased(KEY_SPACE)) {
                if (spawningLine) {
                    lines[linesSpawned] = defaultLine;
                    lines[linesSpawned].start = newLineStart;
                    lines[linesSpawned].end = mousePosition;
                    linesSpawned++;
                    spawningLine = false;
                }
            }

            //Despawn all
            if (IsKeyPressed(KEY_C)) {
                ballsSpawned = 0;
                linesSpawned = 0;
            }

            //Despawn Lines
            if (IsKeyPressed(KEY_X)) {
                linesSpawned = 0;
            }

            //Despawn Balls
            if (IsKeyPressed(KEY_Z)) {
                ballsSpawned = 0;
            }

            //Toggle Gravity
            if (IsKeyPressed(KEY_G)) {
                applyGravity = !applyGravity;
            }

            //Freeze Time
            if (IsKeyPressed(KEY_F)) {
                timeFrozen = !timeFrozen;
            }

            //Change Radius
            if (IsKeyPressed(KEY_UP)) {
                if (mouseRadius + 10 < MAX_MOUSE_RADIUS) mouseRadius += 10;
            }
            if (IsKeyPressed(KEY_DOWN)) {
                if (mouseRadius - 10 > MIN_MOUSE_RADIUS) mouseRadius -= 10;
            }

        //====================Rendering====================
        BeginDrawing();

            ClearBackground(BLACK);

            //Draw outer box
            DrawRectangleRec(outerBox, DARKGRAY);
            DrawCircle(outerBox.x, outerBox.y, 5, BLUE);
            DrawCircle(outerBox.x + outerBox.width, outerBox.y, 5, BLUE);
            DrawCircle(outerBox.x + outerBox.width, outerBox.y + outerBox.height, 5, BLUE);
            DrawCircle(outerBox.x, outerBox.y + outerBox.height, 5, BLUE);
            
            //Draw lines
            for (int i = 0; i < linesSpawned; i++) {
                DrawLineV(lines[i].start, lines[i].end, WHITE);
            }
            if (spawningLine) {
                DrawLineV(newLineStart, mousePosition, RED);
            }

            //Draw balls
            for (int i = 0; i < ballsSpawned; i++){
                if (!balls[i].selected) {
                    DrawCircle(balls[i].pos.x, balls[i].pos.y, balls[i].radius, balls[i].color);
                } else {
                    DrawCircle(balls[i].pos.x, balls[i].pos.y, balls[i].radius, RED);
                    DrawLineV(GetMousePosition(), balls[i].pos, RED);
                }

                //Yikes
                if (timeFrozen || IsKeyDown(KEY_D)) DrawLineV(balls[i].pos, 
                    Vector2Add(balls[i].pos, 
                        Vector2Scale(Vector2Normalize(balls[i].vel), Vector2Length(balls[i].vel) / 10)), GREEN);

            }

            //Draw Text
            DrawFPS(WINDOWWIDTH - 100, 0);
            DrawText("By Dylan Ku", WINDOWWIDTH - 75, WINDOWHEIGHT - 20, 5, GREEN);

            if (!applyGravity) {
                DrawText("Gravity Off", 15, WINDOWHEIGHT - 25, 15, GREEN);
            }
            if (timeFrozen) {
                DrawText("Time Frozen", 15, WINDOWHEIGHT - 40, 15, GREEN);
            }

            switch (inputMode) {
                case SINGLE_SELECT:
                    DrawText("Mode (1): Single Select", 15, 10, 20, GREEN);
                    DrawText("Single", mousePosition.x - 30, mousePosition.y - 10, 5, WHITE);
                    break;
                case CIRCLE_SELECT:
                    DrawCircleV(mousePosition, mouseRadius, (Color) {255,255,255,64});
                    DrawText("Select", mousePosition.x - mouseRadius, mousePosition.y - mouseRadius, 5, WHITE);
                    DrawText("Mode (2): Circle Select", 15, 10, 20, GREEN);
                    break;
                case MOUSE_ATRRACT:
                    DrawCircleV(mousePosition, mouseRadius, (Color) {128,128,255,64});
                    DrawText("Attract", mousePosition.x - mouseRadius, mousePosition.y - mouseRadius, 5, WHITE);
                    DrawText("Mode (3): Mouse Attract", 15, 10, 20, GREEN);
                    break;
                case IAN_MODE:
                    DrawCircleV(mousePosition, mouseRadius, (Color) {255,128,128,64});
                    DrawText("Repel", mousePosition.x - mouseRadius, mousePosition.y - mouseRadius, 5, WHITE);
                    DrawText("Mode (4): Mouse Repel", 15, 10, 20, GREEN);
                    break;
                case FOUNTAIN:
                    DrawText("Mode (5): Fountain Spawn", 15, 10, 20, GREEN);
                    DrawText("Fountain", mousePosition.x - 40, mousePosition.y - 10, 5, WHITE);
                    break;
            }

        EndDrawing();

        //=======================Apply physics========================

        if (!timeFrozen) {

            for (int i = 0; i < ballsSpawned; i++) {

            //Ball Collision
            for (int j = 0; j < ballsSpawned; j++) {
                if (&balls[i] == &balls[j]) { continue; }
                BallCollision(&balls[i], &balls[j], WORLD_FRICTION);  
            }

            //Line Collision
            for (int j = 0; j < linesSpawned; j++) {
                WallCollision(lines[j], &balls[i], WORLD_FRICTION);
            }

            OuterBoxCollision(outerBox, &balls[i], WORLD_FRICTION);

            UpdatePosition(&balls[i], deltatime);
            
            if (applyGravity) {
            ApplyGravity(&balls[i], WORLD_GRAVITY, deltatime);}

            }
        }
    }

    CloseWindow();

    return 0;
}