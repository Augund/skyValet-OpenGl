#define STB_IMAGE_IMPLEMENTATION      // Define only in this .cpp file
#include "stb_image.h"
#include <GL/glut.h>
#include <math.h>
#include <stdio.h>

// ---- Texture paths (adjust as needed; falls back to solid color if missing) ----
#define ROAD_TEXTURE_PATH      "C:/Users/Hht20/Desktop/cgProject/texture/road.jpg"
#define BILLBOARD_TEXTURE_PATH "C:/Users/Hht20/Desktop/cgProject/texture/billboard.jpg"
#define PARKING_SPOT_TEXTURE_PATH "C:/Users/Hht20/Desktop/cgProject/texture/parking_spot.png"


// ---- scene constants ----
#define GROUND_Y      0.0f    // Must match drawGround()
#define GROUND_HALF   5.0f
#define ROAD_TILES    2.0f    // Ground texture repeat count
#define SHADOW_ALPHA  0.45f
#define PARK_X (-0.9f)
#define PARK_Z ( 2.4f)
#define PARK_YAW 180.0f
#define PARK_Y GROUND_Y
#define PARK_Y_DRONE 3.25f
#define PARK_SPOT_HALF_X 2.35f
#define PARK_SPOT_HALF_Z 1.25f

// ---- Drone hatch / flight timings (increase to slow down) ----
#define HATCH_OPEN_TIME   1.10f   // Hatch opening time
#define FLIGHT_TIME       1.05f   // Drone flight time to parking spot
#define HATCH_CLOSE_TIME  1.10f   // Hatch closing time after drone returns

// Street lamp geometry (pole base / height / arm length toward -x)
#define LAMP_X    4.2f
#define LAMP_Z   -3.6f
#define LAMP_H    4.6f
#define LAMP_ARM  1.8f

// ---- concrete steps along the back building ----
#define WALL_Z        -5.0f    // front face of back building
#define STEP_X0       -5.05f   // starts slightly inside the left building
#define STEP_X1        5.0f    // ends at the ground edge
#define STEP_LEVELS    3
#define STEP_RISE      0.08f   // height added per level
#define STEP_TREAD     0.35f   // depth added per level
#define STEP_SEGMENTS  10      // split along x so point-light shading varies

GLuint roadTex = 0, billboardTex = 0, parkingSpotTex = 0;
GLUquadric* lampQuad = NULL;

//========== Global animation state ==========
float angle = 0.0f;
float groundOffset = 0.0f;

// ---- Extended parking state machine ----
enum ParkingPhase {
    PHASE_ENTER,          // Car drives in from lower-right
    PHASE_APPROACH,       // Brief staging pause
    PHASE_LAUNCH,         // Hatch opens, drone takes off to parking spot
    PHASE_REVERSE,        // Car backs into parking spot
    PHASE_RETURN,         // Drone flies back into car pod
    PHASE_CLOSE,          // Hatch closes after drone returns
    PHASE_PARKED,         // Car stays parked for a short while
    PHASE_UNPARK_REVERSE, // Reverse out of the parking spot
    PHASE_TURN_LEFT,      // Drive forward and turn left
    PHASE_EXIT            // Drive off-screen and reset loop
};

ParkingPhase parkingPhase = PHASE_ENTER;
float phaseTime = 0.0f;
float car1X = 8.5f, car1Z = 4.5f, car1Yaw = 150.0f;
int car1Lights = 1;
float hatchAngle = 0.0f;
float droneX = -7.3f, droneY = 5.85f, droneZ = 3.7f;
int droneLightOn = 0;

// ---- Key waypoints for unpark / left-turn / exit ----
const float UNPARK_END_X   =  2.0f;   // X after reversing out of the spot
const float UNPARK_END_Z   =  3.6f;   // Z after reversing out of the spot
const float UNPARK_END_YAW = 185.0f;  // Yaw after reversing out

const float TURN_END_X     = -1.8f;   // X after the left turn
const float TURN_END_Z     =  5.2f;   // Z after the left turn
const float TURN_END_YAW   = 235.0f;  // Yaw after the left turn (facing lower-left)

const float EXIT_END_X     = -7.5f;   // Final X (off-screen)
const float EXIT_END_Z     =  9.0f;   // Final Z (off-screen)
const float EXIT_END_YAW   = 240.0f;  // Final yaw

// ---- Phase durations ----
const float PARK_STAY_DURATION = 1.5f;  // Pause while parked
const float REV_DURATION       = 2.2f;  // Reverse-out duration
const float TURN_DURATION      = 2.0f;  // Left-turn duration
const float EXIT_DURATION      = 1.5f;  // Exit off-screen duration

float clamp01(float v) {
    if (v < 0.0f) return 0.0f;
    if (v > 1.0f) return 1.0f;
    return v;
}
float smooth01(float u) {
    u = clamp01(u);
    return u * u * (3.0f - 2.0f * u);
}
void carLocalToWorld(float lx, float ly, float lz,
                     float& wx, float& wy, float& wz) {
    float a = car1Yaw * 3.1415926f / 180.0f;
    wx = car1X + cosf(a) * lx + sinf(a) * lz;
    wy = ly;
    wz = car1Z - sinf(a) * lx + cosf(a) * lz;
}

// Each phase completes before the next one starts.
void updateParkingSequence(float dt) {
    phaseTime += dt;

    // Car enters from the lower-right and settles at PARK_YAW.
    const float startX = 8.5f, startZ = 4.5f;
    const float stagingX = PARK_X - 0.6f;
    const float stagingZ = PARK_Z;

    switch (parkingPhase) {
    case PHASE_ENTER: {
        float u = smooth01(phaseTime / 5.0f);
        car1X = startX + (stagingX - startX) * u;
        car1Z = startZ + (stagingZ - startZ) * u;
        car1Yaw = 150.0f + (PARK_YAW - 150.0f) * u;
        car1Lights = 1;
        if (phaseTime >= 5.0f) {
            car1X = stagingX; car1Z = stagingZ; car1Yaw = PARK_YAW;
            parkingPhase = PHASE_APPROACH; phaseTime = 0.0f;
        }
        break;
    }
    case PHASE_APPROACH: {
        float u = smooth01(phaseTime / 0.45f);
        car1X = stagingX; car1Z = stagingZ;
        car1Yaw = PARK_YAW;
        if (phaseTime >= 0.45f) {
            parkingPhase = PHASE_LAUNCH; phaseTime = 0.0f;
        }
        break;
    }
    case PHASE_LAUNCH: {
        // Open hatch for HATCH_OPEN_TIME, then fly for FLIGHT_TIME.
        float u = smooth01((phaseTime - HATCH_OPEN_TIME) / FLIGHT_TIME);
        float sx, sy, sz;
        carLocalToWorld(-0.3f, 2.35f, 0.0f, sx, sy, sz);
        droneX = sx + (PARK_X - sx) * u;
        droneY = sy + (PARK_Y_DRONE - sy) * u;
        droneZ = sz + (PARK_Z - sz) * u;
        hatchAngle = 120.0f * smooth01(phaseTime / HATCH_OPEN_TIME);
        droneLightOn = (u > 0.85f);
        if (phaseTime >= HATCH_OPEN_TIME + FLIGHT_TIME) {
            droneX = PARK_X; droneY = PARK_Y_DRONE; droneZ = PARK_Z;
            droneLightOn = 1;
            parkingPhase = PHASE_REVERSE; phaseTime = 0.0f;
        }
        break;
    }
    case PHASE_REVERSE: {
        float u = smooth01(phaseTime / 1.6f);
        car1X = stagingX + (PARK_X - stagingX) * u;
        car1Z = PARK_Z; car1Yaw = PARK_YAW;
        droneX = PARK_X; droneY = PARK_Y_DRONE; droneZ = PARK_Z;
        droneLightOn = 1;
        if (phaseTime >= 1.6f) {
            car1X = PARK_X;
            parkingPhase = PHASE_RETURN; phaseTime = 0.0f;
        }
        break;
    }
    case PHASE_RETURN: {
        float u = smooth01(phaseTime / 1.6f);
        float tx, ty, tz;
        carLocalToWorld(-0.3f, 2.35f, 0.0f, tx, ty, tz);
        droneX = PARK_X + (tx - PARK_X) * u;
        droneY = PARK_Y_DRONE + (ty - PARK_Y_DRONE) * u;
        droneZ = PARK_Z + (tz - PARK_Z) * u;
        hatchAngle = 120.0f;              // Keep hatch fully open until drone returns
        droneLightOn = 1;
        if (phaseTime >= 1.6f) {
            car1X = PARK_X; car1Z = PARK_Z; car1Yaw = PARK_YAW;
            droneLightOn = 0;             // Drone is back inside; turn off blue light
            parkingPhase = PHASE_CLOSE; phaseTime = 0.0f;
        }
        break;
    }
    case PHASE_CLOSE: {
        // Drone is already inside the pod; only now does the hatch close.
        car1X = PARK_X; car1Z = PARK_Z; car1Yaw = PARK_YAW;
        droneLightOn = 0;
        hatchAngle = 120.0f * (1.0f - smooth01(phaseTime / HATCH_CLOSE_TIME));
        if (phaseTime >= HATCH_CLOSE_TIME) {
            hatchAngle = 0.0f;
            parkingPhase = PHASE_PARKED; phaseTime = 0.0f;
        }
        break;
    }
    case PHASE_PARKED: {
        car1X = PARK_X; car1Z = PARK_Z; car1Yaw = PARK_YAW;
        car1Lights = 0; hatchAngle = 0.0f; droneLightOn = 0;
        // After a short pause, switch lights on and start reversing out.
        if (phaseTime >= PARK_STAY_DURATION) {
            car1Lights = 1;
            parkingPhase = PHASE_UNPARK_REVERSE; phaseTime = 0.0f;
        }
        break;
    }
    case PHASE_UNPARK_REVERSE: {
        // Reverse out of the spot: PARK -> UNPARK_END.
        float u = smooth01(phaseTime / REV_DURATION);
        car1X   = PARK_X   + (UNPARK_END_X   - PARK_X)   * u;
        car1Z   = PARK_Z   + (UNPARK_END_Z   - PARK_Z)   * u;
        car1Yaw = PARK_YAW + (UNPARK_END_YAW - PARK_YAW) * u;
        car1Lights = 1;
        if (phaseTime >= REV_DURATION) {
            car1X = UNPARK_END_X; car1Z = UNPARK_END_Z; car1Yaw = UNPARK_END_YAW;
            parkingPhase = PHASE_TURN_LEFT; phaseTime = 0.0f;
        }
        break;
    }
    case PHASE_TURN_LEFT: {
        // Drive forward and turn left: UNPARK_END -> TURN_END.
        float u = smooth01(phaseTime / TURN_DURATION);
        car1X   = UNPARK_END_X   + (TURN_END_X   - UNPARK_END_X)   * u;
        car1Z   = UNPARK_END_Z   + (TURN_END_Z   - UNPARK_END_Z)   * u;
        car1Yaw = UNPARK_END_YAW + (TURN_END_YAW - UNPARK_END_YAW) * u;
        car1Lights = 1;
        if (phaseTime >= TURN_DURATION) {
            car1X = TURN_END_X; car1Z = TURN_END_Z; car1Yaw = TURN_END_YAW;
            parkingPhase = PHASE_EXIT; phaseTime = 0.0f;
        }
        break;
    }
    case PHASE_EXIT: {
        // Accelerate off-screen: TURN_END -> EXIT_END.
        float u = clamp01(phaseTime / EXIT_DURATION);
        car1X   = TURN_END_X   + (EXIT_END_X   - TURN_END_X)   * u;
        car1Z   = TURN_END_Z   + (EXIT_END_Z   - TURN_END_Z)   * u;
        car1Yaw = TURN_END_YAW + (EXIT_END_YAW - TURN_END_YAW) * u;
        car1Lights = 1;
        if (phaseTime >= EXIT_DURATION) {
            // Loop: reset to initial entry state.
            car1X = startX; car1Z = startZ; car1Yaw = 150.0f;
            parkingPhase = PHASE_ENTER; phaseTime = 0.0f;
        }
        break;
    }
    }
}

bool carLights(int i) { return i == 0 || car1Lights != 0; }

void timer(int value) {
    angle += 1.0f;
    if (angle >= 360.0f) angle -= 360.0f;
    static int last = 0;
    int now = glutGet(GLUT_ELAPSED_TIME);
    if (last == 0) last = now;
    float dt = (now - last) * 0.001f;
    if (dt > 0.1f) dt = 0.1f;
    last = now;
    updateParkingSequence(dt);
    glutPostRedisplay();
    glutTimerFunc(10, timer, 0);
}

//========== Material helpers ==========
void setGlassMaterial(float r, float g, float b)
{
    GLfloat ambient[]  = {r*0.1f, g*0.1f, b*0.1f, 0.6f};
    GLfloat diffuse[]  = {r, g, b, 0.6f};
    GLfloat specular[] = {0.5f, 0.5f, 0.5f, 1.0f};
    GLfloat shine[]    = {100.0f};

    glMaterialfv(GL_FRONT, GL_AMBIENT,   ambient);
    glMaterialfv(GL_FRONT, GL_DIFFUSE,   diffuse);
    glMaterialfv(GL_FRONT, GL_SPECULAR,  specular);
    glMaterialfv(GL_FRONT, GL_SHININESS, shine);
}

void setRubberMaterial(float r, float g, float b)
{
    GLfloat ambient[]  = {r*0.3f, g*0.3f, b*0.3f, 1.0f};
    GLfloat diffuse[]  = {r, g, b, 1.0f};
    GLfloat specular[] = {0.0f, 0.0f, 0.0f, 1.0f};
    GLfloat shine[]    = {0.0f};

    glMaterialfv(GL_FRONT, GL_AMBIENT,   ambient);
    glMaterialfv(GL_FRONT, GL_DIFFUSE,   diffuse);
    glMaterialfv(GL_FRONT, GL_SPECULAR,  specular);
    glMaterialfv(GL_FRONT, GL_SHININESS, shine);
}

void setMetalMaterial(float r, float g, float b, float shininess)
{
    GLfloat ambient[]  = {r*0.2f, g*0.2f, b*0.2f, 1.0f};
    GLfloat diffuse[]  = {r, g, b, 1.0f};
    GLfloat specular[] = {r, g, b, 1.0f};
    GLfloat shine[]    = {shininess};

    glMaterialfv(GL_FRONT, GL_AMBIENT,   ambient);
    glMaterialfv(GL_FRONT, GL_DIFFUSE,   diffuse);
    glMaterialfv(GL_FRONT, GL_SPECULAR,  specular);
    glMaterialfv(GL_FRONT, GL_SHININESS, shine);
}

// Forward declaration (setEmission is defined later)
void setEmission(float r, float g, float b);

// Lamp material: on = yellow + moderate emission, off = dark, no emission
void setLampMaterial(bool on) {
    if (on) {
        setMetalMaterial(1.0f, 1.0f, 0.0f, 10.0f);
        setEmission(0.7f, 0.65f, 0.25f);
    } else {
        setMetalMaterial(0.22f, 0.20f, 0.08f, 10.0f);
        setEmission(0.0f, 0.0f, 0.0f);
    }
}

//========== Lighting / shadow matrix ==========
// Light = street lamp bulb (world coordinates)
float lightPos[4] = { LAMP_X - LAMP_ARM, LAMP_H - 0.3f, LAMP_Z, 1.0f };

// Planar projection matrix: projects world coordinates onto y = GROUND_Y
void buildShadowMatrix(GLfloat mat[16]) {
    float lx = lightPos[0];
    float ly = lightPos[1];
    float lz = lightPos[2];
    float g  = GROUND_Y;
    float d  = ly - g;
    GLfloat m[16] = {
         d,     0.0f,  0.0f,  0.0f,
        -lx,   -g,    -lz,   -1.0f,
         0.0f,  0.0f,  d,     0.0f,
         g*lx,  g*ly,  g*lz,  ly
    };
    for (int i = 0; i < 16; ++i) mat[i] = m[i];
}
GLfloat shadowMat[16];

//========== Wheel ==========
void drawWheel(float x, float y, float z, float zoff) {
    glPushMatrix();
    glTranslatef(x, y, z);
    glRotatef(90.0f, 0.0f, 0.0f, 1.0f);

    setRubberMaterial(0.15f, 0.15f, 0.15f);
    glutSolidTorus(0.15, 0.3, 12, 24);

    setMetalMaterial(0.0f, 0.4f, 1.0f, 128.0f);
    float r = 0.25f;
    glBegin(GL_TRIANGLE_FAN);
        if (zoff > 0) glNormal3f(0.0f, 0.0f, 1.0f);
        else          glNormal3f(0.0f, 0.0f, -1.0f);
        glVertex3f(0.0f, 0.0f, zoff);
        for (int i = 0; i <= 24; i++) {
            float a = 2.0f * 3.1415926f * i / 24.0f;
            glVertex3f(r * cosf(a), r * sinf(a), zoff);
        }
    glEnd();

    glPopMatrix();
}

//========== Drawing helpers ==========
typedef struct { float x, y, z; } vec;

void drawPolygon(vec* points, int n, float nx, float ny, float nz){
    glBegin(GL_POLYGON);
    glNormal3f(nx, ny, nz);
    for (int i = 0; i < n; i++)
        glVertex3f(points[i].x, points[i].y, points[i].z);
    glEnd();
}

void drawBox(float x, float y, float z,
             float angle,
             float sx, float sy, float sz) {
    glPushMatrix();
    glTranslatef(x, y, z);
    glRotatef(angle, 0.0f, 0.0f, 1.0f);
    glScalef(sx, sy, sz);
    glutSolidCube(1.0);
    glPopMatrix();
}

//========== Grille ==========
void drawGrille()
{
    const float W     = 2.0f;
    const float H     = 0.6f;
    const float barW  = 0.035f;
    const float barD  = 0.03f;
    const int   bars  = 22;

    glNormal3f(0.0f, 0.0f, 1.0f);

    // Dark backing plate
    setRubberMaterial(0.06f, 0.06f, 0.08f);
    glBegin(GL_QUADS);
        glVertex3f(-W/2, -H/2, 0.0f);
        glVertex3f( W/2, -H/2, 0.0f);
        glVertex3f( W/2,  H/2, 0.0f);
        glVertex3f(-W/2,  H/2, 0.0f);
    glEnd();

    // Vertical bars
    setMetalMaterial(0.62f, 0.62f, 0.68f, 100.0f);
    for (int i = 0; i <= bars; i++) {
        float x = -W/2 + i * (W / bars);
        glBegin(GL_QUADS);
            glVertex3f(x - barW/2, -H/2, barD);
            glVertex3f(x + barW/2, -H/2, barD);
            glVertex3f(x + barW/2,  H/2, barD);
            glVertex3f(x - barW/2,  H/2, barD);
        glEnd();
    }

    // Horizontal bars
    glColor3f(0.55f, 0.55f, 0.6f);
    const int   hbars = 3;
    const float hbarH = 0.03f;
    for (int i = 1; i <= hbars; i++) {
        float y = -H/2 + i * (H / (hbars + 1));
        glBegin(GL_QUADS);
            glVertex3f(-W/2, y - hbarH/2, barD);
            glVertex3f( W/2, y - hbarH/2, barD);
            glVertex3f( W/2, y + hbarH/2, barD);
            glVertex3f(-W/2, y + hbarH/2, barD);
        glEnd();
    }

    // Chrome frame
    setMetalMaterial(0.85f, 0.85f, 0.9f, 128.0f);
    const float bw = 0.05f;
    const float bd = 0.04f;
    glBegin(GL_QUADS);
        glVertex3f(-W/2, H/2,      bd); glVertex3f( W/2, H/2,      bd);
        glVertex3f( W/2, H/2 - bw, bd); glVertex3f(-W/2, H/2 - bw, bd);
    glEnd();
    glBegin(GL_QUADS);
        glVertex3f(-W/2, -H/2 + bw, bd); glVertex3f( W/2, -H/2 + bw, bd);
        glVertex3f( W/2, -H/2,      bd); glVertex3f(-W/2, -H/2,      bd);
    glEnd();
    glBegin(GL_QUADS);
        glVertex3f(-W/2,      -H/2, bd); glVertex3f(-W/2 + bw, -H/2, bd);
        glVertex3f(-W/2 + bw,  H/2, bd); glVertex3f(-W/2,       H/2, bd);
    glEnd();
    glBegin(GL_QUADS);
        glVertex3f( W/2 - bw, -H/2, bd); glVertex3f( W/2,      -H/2, bd);
        glVertex3f( W/2,       H/2, bd); glVertex3f( W/2 - bw,  H/2, bd);
    glEnd();
}

//========== Car body ==========
void produceCar(bool lightsOn = true){
    // Body
    setMetalMaterial(1.0f, 0.2f, 0.2f, 30.0f);
    drawBox(0.0f, 0.8f, 0.0f, 0.0f, 4.0f, 1.0f, 2.0f);

    // Roof
    setMetalMaterial(0.9f, 0.1f, 0.1f, 30.0f);
    drawBox(-0.3f, 1.6f, 0.0f, 0.0f, 3.0f, 0.8f, 1.8f);

    // Side mirrors
    setMetalMaterial(0.9f, 0.9f, 0.9f, 40.0f);
    drawBox(1.5f, 1.4f,  1.18f, 0.0f, 0.1f, 0.2f, 0.4f);
    drawBox(1.5f, 1.4f, -1.18f, 0.0f, 0.1f, 0.2f, 0.4f);

    // Spoiler
    setMetalMaterial(1.0f, 0.0f, 0.0f, 30.0f);
    drawBox(-1.8f, 2.3f, 0.0f, -10.0f, 0.2f, 0.05f, 2.5f);
    setMetalMaterial(0.3f, 0.3f, 0.3f, 64.0f);
    drawBox(-1.8f, 1.8f,  0.5f, 0.0f, 0.1f, 1.0f, 0.1f);
    drawBox(-1.8f, 1.8f, -0.5f, 0.0f, 0.1f, 1.0f, 0.1f);
    drawBox(-1.8f, 2.3f,  1.3f, 0.0f, 0.5f, 0.5f, 0.05f);
    drawBox(-1.8f, 2.3f, -1.3f, 0.0f, 0.5f, 0.5f, 0.05f);

    // Front lights
    setLampMaterial(lightsOn);
    drawBox(1.9f, 1.0f,  0.8f, 0.0f, 0.4f, 0.2f, 0.5f);
    drawBox(1.9f, 1.0f, -0.8f, 0.0f, 0.4f, 0.2f, 0.5f);
    setEmission(0.0f, 0.0f, 0.0f);      // always reset

    // Grille
    glPushMatrix();
        glTranslatef(1.99f, 0.95f, 0.0f);
        glRotatef(90.0f, 0.0f, 1.0f, 0.0f);
        glScalef(0.5f, 0.55f, 1.0f);
        drawGrille();
    glPopMatrix();

    // Rear lights
    setLampMaterial(lightsOn);
    drawBox(-1.9f, 1.0f, 0.0f, 0.0f, 0.4f, 0.2f, 2.1f);
    setEmission(0.0f, 0.0f, 0.0f);

    // Bumpers
    setMetalMaterial(0.05f, 0.05f, 0.05f, 2.0f);
    drawBox( 1.9f, 0.5f, 0.0f, 0.0f, 0.4f, 0.5f, 2.1f);
    drawBox(-1.9f, 0.5f, 0.0f, 0.0f, 0.4f, 0.5f, 2.1f);

    // Front windshield
    setGlassMaterial(0.2f, 0.3f, 0.5f);
    vec frontWindshield[4] = {
        {1.613f, 1.299f,  0.88f},
        {1.613f, 1.299f, -0.88f},
        {1.208f, 2.001f, -0.88f},
        {1.208f, 2.001f,  0.88f}
    };
    drawPolygon(frontWindshield, 4, 0.0f, 0.0f, 1.0f);

    // Rear windshield
    setGlassMaterial(0.2f, 0.3f, 0.5f);
    glPushMatrix();
        glTranslatef(-1.83f, 1.65f, 0.0f);
        glRotatef(-90.0f, 0.0f, 1.0f, 0.0f);
        vec backWindshield[4] = {
            {-0.8f, -0.3f, 0.0f},
            { 0.8f, -0.3f, 0.0f},
            { 0.8f,  0.3f, 0.0f},
            {-0.8f,  0.3f, 0.0f}
        };
        drawPolygon(backWindshield, 4, 0.0f, 0.0f, 1.0f);
    glPopMatrix();

    // Right front window
    vec pointsR[4] = {
        {0.0f,   1.3f, 0.908f},
        {1.674f, 1.3f, 0.908f},
        {1.22f,  2.0f, 0.908f},
        {0.0f,   2.0f, 0.908f}
    };
    drawPolygon(pointsR, 4, 0.0f, 0.0f, 1.0f);

    // Left front window
    vec pointsL[4] = {
        {0.0f,   2.0f, -0.908f},
        {1.22f,  2.0f, -0.908f},
        {1.674f, 1.3f, -0.908f},
        {0.0f,   1.3f, -0.908f}
    };
    drawPolygon(pointsL, 4, 0.0f, 0.0f, -1.0f);

    // Right rear window
    setGlassMaterial(0.2f, 0.3f, 0.5f);
    vec backSideR[4] = {
        {-1.7f, 1.3f, 0.91f},
        {-0.7f, 1.3f, 0.91f},
        {-0.7f, 2.0f, 0.91f},
        {-1.7f, 2.0f, 0.91f}
    };
    drawPolygon(backSideR, 4, 0.0f, 0.0f, 1.0f);

    // Left rear window
    vec backSideL[4] = {
        {-1.7f, 1.3f, -0.91f},
        {-0.7f, 1.3f, -0.91f},
        {-0.7f, 2.0f, -0.91f},
        {-1.7f, 2.0f, -0.91f}
    };
    drawPolygon(backSideL, 4, 0.0f, 0.0f, -1.0f);

    // Four wheels
    drawWheel(-1.3f, 0.3f,  1.0f,  0.1f);
    drawWheel( 1.3f, 0.3f,  1.0f,  0.1f);
    drawWheel(-1.3f, 0.3f, -1.0f, -0.1f);
    drawWheel( 1.3f, 0.3f, -1.0f, -0.1f);
}

//========== Texture loading / glow boxes / car placement ==========
GLuint loadTexture(const char* path) {
    int w, h, n;
    stbi_set_flip_vertically_on_load(1);
    unsigned char* data = stbi_load(path, &w, &h, &n, 4);
    if (!data) {
        printf("Texture load failed: %s (%s)\n", path, stbi_failure_reason());
        return 0;
    }
    GLuint id;
    glGenTextures(1, &id);
    glBindTexture(GL_TEXTURE_2D, id);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    gluBuild2DMipmaps(GL_TEXTURE_2D, GL_RGBA, w, h, GL_RGBA, GL_UNSIGNED_BYTE, data);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    stbi_image_free(data);
    return id;
}

void setEmission(float r, float g, float b) {
    GLfloat e[] = { r, g, b, 1.0f };
    glMaterialfv(GL_FRONT, GL_EMISSION, e);
}

// Self-illuminated box (sign / lit window)
void drawGlowBox(float x, float y, float z,
                 float sx, float sy, float sz,
                 float r, float g, float b) {
    setRubberMaterial(r * 0.3f, g * 0.3f, b * 0.3f);
    setEmission(r, g, b);
    drawBox(x, y, z, 0.0f, sx, sy, sz);
    setEmission(0.0f, 0.0f, 0.0f);
}

// Place car 0/1 (world-space transform)
void placeCar(int i) {
    if (i == 0) {
        glTranslatef(0.0f, -0.09f, -2.0f);
    } else {
        glTranslatef(car1X, 0.0f, car1Z);
        glRotatef(car1Yaw, 0.0f, 1.0f, 0.0f);   // local +x = car front
    }
}

//========== Drone / parking spot ==========
void drawDrone(float scale) {
    glPushMatrix();
    glScalef(scale, scale, scale);
    setMetalMaterial(0.12f, 0.15f, 0.19f, 70.0f);
    glutSolidCube(0.42f);
    setMetalMaterial(0.28f, 0.30f, 0.34f, 45.0f);
    for (int sx = -1; sx <= 1; sx += 2)
        for (int sz = -1; sz <= 1; sz += 2) {
            glPushMatrix();
            glTranslatef(sx * 0.48f, 0.02f, sz * 0.48f);
            glRotatef((sx == sz) ? 135.0f : -135.0f, 0, 1, 0);
            drawBox(0, 0, 0, 0, 0.95f, 0.07f, 0.10f);
            glPopMatrix();
            glPushMatrix();
            glTranslatef(sx * 0.88f, 0.06f, sz * 0.88f);
            glRotatef(90.0f, 1.0f, 0.0f, 0.0f);
            glutSolidTorus(0.035, 0.23, 8, 20);
            drawBox(0, 0.025f, 0, 0, 0.42f, 0.025f, 0.045f);
            glPopMatrix();
        }
    setRubberMaterial(0.15f, 0.15f, 0.16f);
    setEmission(0.05f, 0.75f, 1.0f);
    glPushMatrix(); glTranslatef(0, -0.25f, 0); glutSolidSphere(0.12, 12, 8); glPopMatrix();
    setEmission(0, 0, 0);
    glPopMatrix();
}

void drawDronePod(bool activeCar) {
    glPushMatrix();
    setMetalMaterial(0.10f, 0.12f, 0.16f, 45.0f);
    drawBox(-0.3f, 2.13f, 0, 0, 1.15f, 0.22f, 0.92f);
    // Show drone inside the pod only when it is not in the air.
    if (!activeCar || parkingPhase == PHASE_ENTER ||
        parkingPhase == PHASE_APPROACH ||
        parkingPhase == PHASE_CLOSE || parkingPhase == PHASE_PARKED ||
        parkingPhase == PHASE_UNPARK_REVERSE || parkingPhase == PHASE_TURN_LEFT ||
        parkingPhase == PHASE_EXIT) {
        glPushMatrix(); glTranslatef(-0.3f, 2.2f, 0); drawDrone(0.38f); glPopMatrix();
    }
    setMetalMaterial(0.30f, 0.34f, 0.40f, 55.0f);
    glPushMatrix();
    glTranslatef(-0.86f, 2.27f, 0);
    glRotatef((activeCar ? hatchAngle : 0.0f), 0, 0, 1);
    drawBox(0.56f, 0, 0, 0, 1.12f, 0.06f, 0.94f);
    glPopMatrix();
    glPopMatrix();
}

void drawParkingSpot() {
    // Show the parking projection only after the drone reaches its highest point.
    if (parkingPhase != PHASE_REVERSE) return;
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(-2.0f, -2.0f);
    glColor4f(1, 1, 1, 0.58f);
    if (parkingSpotTex) {
        glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, parkingSpotTex);
        glBegin(GL_QUADS);
        glTexCoord2f(0,0); glVertex3f(PARK_X-PARK_SPOT_HALF_X, PARK_Y+0.025f, PARK_Z-PARK_SPOT_HALF_Z);
        glTexCoord2f(1,0); glVertex3f(PARK_X+PARK_SPOT_HALF_X, PARK_Y+0.025f, PARK_Z-PARK_SPOT_HALF_Z);
        glTexCoord2f(1,1); glVertex3f(PARK_X+PARK_SPOT_HALF_X, PARK_Y+0.025f, PARK_Z+PARK_SPOT_HALF_Z);
        glTexCoord2f(0,1); glVertex3f(PARK_X-PARK_SPOT_HALF_X, PARK_Y+0.025f, PARK_Z+PARK_SPOT_HALF_Z);
        glEnd(); glDisable(GL_TEXTURE_2D);
    } else {
        glColor4f(0.1f, 0.85f, 1.0f, 0.75f);
        glBegin(GL_LINE_LOOP);
        glVertex3f(PARK_X-PARK_SPOT_HALF_X, PARK_Y+0.03f, PARK_Z-PARK_SPOT_HALF_Z);
        glVertex3f(PARK_X+PARK_SPOT_HALF_X, PARK_Y+0.03f, PARK_Z-PARK_SPOT_HALF_Z);
        glVertex3f(PARK_X+PARK_SPOT_HALF_X, PARK_Y+0.03f, PARK_Z+PARK_SPOT_HALF_Z);
        glVertex3f(PARK_X-PARK_SPOT_HALF_X, PARK_Y+0.03f, PARK_Z+PARK_SPOT_HALF_Z);
        glEnd();
    }
    glDisable(GL_POLYGON_OFFSET_FILL); glDisable(GL_BLEND); glEnable(GL_LIGHTING);
}

//========== Unified shadow rendering ==========
void drawShadow() {
    // 1) Mark projected car silhouettes in the stencil buffer (no color/depth writes)
    glEnable(GL_STENCIL_TEST);
    glStencilMask(0xFF);
    glStencilFunc(GL_ALWAYS, 1, 0xFF);
    glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glDisable(GL_DEPTH_TEST);

    for (int i = 0; i < 2; i++) {
        glPushMatrix();
            glMultMatrixf(shadowMat);  // Apply projection first (world space)
            placeCar(i);               // Then apply the car's own transform
            produceCar(carLights(i));
        glPopMatrix();
    }

    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glEnable(GL_DEPTH_TEST);

    // 2) Fill marked area once with semi-transparent black
    glStencilFunc(GL_EQUAL, 1, 0xFF);
    glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
    glDisable(GL_LIGHTING);
    glDisable(GL_TEXTURE_2D);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(-1.0f, -1.0f);
    glColor4f(0.0f, 0.0f, 0.0f, SHADOW_ALPHA);

    const float L = GROUND_HALF, y = GROUND_Y + 0.01f;
    glBegin(GL_QUADS);
        glVertex3f(-L, y, -L);
        glVertex3f( L, y, -L);
        glVertex3f( L, y,  L);
        glVertex3f(-L, y,  L);
    glEnd();

    // 3) Restore state
    glDisable(GL_POLYGON_OFFSET_FILL);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);
    glDisable(GL_STENCIL_TEST);
}

//========== Ground (grid + optional texture) ==========
void drawGround() {
    GLfloat spec[]  = { 0.0f, 0.0f, 0.0f, 1.0f };
    GLfloat shine[] = { 0.0f };

    if (roadTex) {
        GLfloat amb[] = { 0.6f, 0.6f, 0.6f, 1.0f };
        GLfloat dif[] = { 1.0f, 1.0f, 1.0f, 1.0f };
        glMaterialfv(GL_FRONT, GL_AMBIENT,  amb);
        glMaterialfv(GL_FRONT, GL_DIFFUSE,  dif);
        glEnable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, roadTex);
    } else {
        // Fallback: dark asphalt
        GLfloat amb[] = { 0.15f, 0.15f, 0.17f, 1.0f };
        GLfloat dif[] = { 0.30f, 0.30f, 0.33f, 1.0f };
        glMaterialfv(GL_FRONT, GL_AMBIENT,  amb);
        glMaterialfv(GL_FRONT, GL_DIFFUSE,  dif);
    }
    glMaterialfv(GL_FRONT, GL_SPECULAR,  spec);
    glMaterialfv(GL_FRONT, GL_SHININESS, shine);

    // Offset ground slightly in depth to avoid z-fighting with shadows
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);

    const int   N    = 40;
    const float L    = GROUND_HALF;
    const float step = 2.0f * L / N;
    glNormal3f(0.0f, 1.0f, 0.0f);
    for (int i = 0; i < N; i++) {
        float z0 = -L + i * step;
        float z1 = z0 + step;
        glBegin(GL_QUAD_STRIP);
        for (int j = 0; j <= N; j++) {
            float x = -L + j * step;
            // Rotate UVs 90 deg: s runs along Z, t runs along -X, so the lane
            // markings follow the +X -> -X direction of the red arrow.
            float t = (L - x) / (2.0f * L) * ROAD_TILES;
            glTexCoord2f((z0 + L) / (2.0f * L) * ROAD_TILES, t);
            glVertex3f(x, GROUND_Y, z0);
            glTexCoord2f((z1 + L) / (2.0f * L) * ROAD_TILES, t);
            glVertex3f(x, GROUND_Y, z1);
        }
        glEnd();
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
    glDisable(GL_TEXTURE_2D);
}

//========== Buildings / billboard / street lamp ==========
void drawBuildings() {
    setMetalMaterial(0.28f, 0.28f, 0.33f, 8.0f);
    drawBox( 0.0f, 2.5f, -6.5f, 0.0f, 16.0f, 5.0f,  3.0f);  // Back building, front face at z=-5
    drawBox(-6.5f, 2.5f,  0.0f, 0.0f,  3.0f, 5.0f, 10.0f);  // Left building, front face at x=-5

    // Storefront: lit window + pink/blue signs
    drawGlowBox( 3.0f, 1.4f, -4.97f, 4.0f, 1.8f, 0.06f, 1.0f, 0.80f, 0.50f);
    drawGlowBox( 3.0f, 3.0f, -4.95f, 4.0f, 0.5f, 0.10f, 1.0f, 0.25f, 0.60f);
    drawGlowBox( 3.0f, 2.6f, -4.95f, 4.0f, 0.3f, 0.10f, 0.2f, 0.50f, 1.00f);

    // "24H open" panel: white glowing box (front face at z = -4.90)
    drawGlowBox(-0.6f, 3.6f, -4.95f, 2.0f, 0.9f, 0.10f, 0.95f, 0.95f, 1.0f);

    // 3D stroke text on the box front (z=-4.89), parallel to the box
    glDisable(GL_LIGHTING);
    glColor3f(0.1f, 0.3f, 0.9f);

    const char* text = "24H open";
    float totalW = 0.0f;
    for (const char* c = text; *c; c++)
        totalW += glutStrokeWidth(GLUT_STROKE_ROMAN, *c);

    float scale = 1.9f / totalW;          // Fit within panel width 2.0 with margin
    if (100.0f * scale > 0.80f)            // Fit within panel height 0.9
        scale = 0.50f / 100.0f;

    glPushMatrix();
    // Panel center (-0.6, 3.6), front face z=-4.89
    glTranslatef(-0.6f - (totalW * scale) * 0.5f,
                  3.6f - 50.0f * scale,
                 -4.89f);
    glScalef(scale, scale, scale);
    glLineWidth(2.5f);
    for (const char* c = text; *c; c++)
        glutStrokeCharacter(GLUT_STROKE_ROMAN, *c);
    glLineWidth(1.0f);
    glPopMatrix();

    glEnable(GL_LIGHTING);
}

// Low concrete steps in front of the back building (highest level next to the wall)
void drawSteps() {
    setRubberMaterial(0.50f, 0.50f, 0.50f);          // matte light-gray concrete
    const float segW = (STEP_X1 - STEP_X0) / STEP_SEGMENTS;

    for (int k = 1; k <= STEP_LEVELS; k++) {
        float top   = STEP_RISE * k;                 // level top height
        float sy    = top + 0.02f;                   // sunk 0.02 below ground (no coplanar faces)
        float yc    = top * 0.5f - 0.01f;
        float sz    = STEP_TREAD * (STEP_LEVELS - k + 1) + 0.05f;  // 0.05 embedded in wall
        float zc    = WALL_Z - 0.05f + sz * 0.5f;

        for (int i = 0; i < STEP_SEGMENTS; i++) {
            float xc = STEP_X0 + segW * (i + 0.5f);
            drawBox(xc, yc, zc, 0.0f, segW, sy, sz);
        }
    }
}

void drawBillboard(float x, float z, float angle) {
    const float W = 3.2f, H = 2.6f;
    glPushMatrix();
    glTranslatef(x, GROUND_Y, z);
    glRotatef(angle, 0.0f, 1.0f, 0.0f);

    setMetalMaterial(0.10f, 0.30f, 0.80f, 60.0f);            // Blue pillars
    drawBox(-W / 2, H / 2, 0.0f, 0.0f, 0.12f, H, 0.12f);
    drawBox( W / 2, H / 2, 0.0f, 0.0f, 0.12f, H, 0.12f);
    drawBox( 0.0f, 1.55f, 0.0f, 0.0f, W, 1.5f, 0.08f);       // Panel frame
    setMetalMaterial(0.80f, 0.80f, 0.85f, 30.0f);            // Canopy
    drawBox( 0.0f, H + 0.05f, 0.1f, 0.0f, W + 0.5f, 0.1f, 0.8f);

    // Front advertisement panel
    const float pw = (W - 0.2f) / 2;
    const float ph = 0.65f;
    const float pz = 0.045f;
    if (billboardTex) {
        setRubberMaterial(1.0f, 1.0f, 1.0f);
        glEnable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, billboardTex);
    } else {
        setRubberMaterial(0.70f, 0.80f, 0.85f);
    }
    glNormal3f(0.0f, 0.0f, 1.0f);
    glBegin(GL_QUADS);
        glTexCoord2f(0.0f, 0.0f); glVertex3f(-pw, 1.55f - ph, pz);
        glTexCoord2f(1.0f, 0.0f); glVertex3f( pw, 1.55f - ph, pz);
        glTexCoord2f(1.0f, 1.0f); glVertex3f( pw, 1.55f + ph, pz);
        glTexCoord2f(0.0f, 1.0f); glVertex3f(-pw, 1.55f + ph, pz);
    glEnd();
    glDisable(GL_TEXTURE_2D);
    glPopMatrix();
}

void drawStreetLamp() {
    const float hx = LAMP_X - LAMP_ARM;

    setMetalMaterial(0.08f, 0.08f, 0.10f, 40.0f);

    // Pole
    glPushMatrix();
        glTranslatef(LAMP_X, GROUND_Y, LAMP_Z);
        glRotatef(-90.0f, 1.0f, 0.0f, 0.0f);
        gluCylinder(lampQuad, 0.09, 0.06, LAMP_H, 12, 1);
    glPopMatrix();

    // Arm (toward -x)
    glPushMatrix();
        glTranslatef(LAMP_X, LAMP_H, LAMP_Z);
        glRotatef(-90.0f, 0.0f, 1.0f, 0.0f);
        gluCylinder(lampQuad, 0.05, 0.05, LAMP_ARM, 10, 1);
    glPopMatrix();

    // Lampshade (cone, opening down)
    glPushMatrix();
        glTranslatef(hx, LAMP_H - 0.25f, LAMP_Z);
        glRotatef(-90.0f, 1.0f, 0.0f, 0.0f);
        glutSolidCone(0.4, 0.3, 16, 1);
    glPopMatrix();

    // Emissive bulb (position == lightPos)
    glPushMatrix();
        glTranslatef(hx, LAMP_H - 0.3f, LAMP_Z);
        setRubberMaterial(0.3f, 0.25f, 0.1f);
        setEmission(1.0f, 0.85f, 0.45f);
        gluSphere(lampQuad, 0.14, 16, 12);
        setEmission(0.0f, 0.0f, 0.0f);
    glPopMatrix();
}

//========== Tables ==========
void drawTable(float x, float y, float z,
               float angle,
               float w, float d, float h)
{
    const float topT = 0.06f;
    const float legT = 0.06f;
    const float legH = h - topT;

    glPushMatrix();
    glTranslatef(x, y, z);
    glRotatef(angle, 0.0f, 1.0f, 0.0f);

    setMetalMaterial(0.35f, 0.20f, 0.09f, 16.0f);
    float lx = w * 0.5f - legT * 0.5f - 0.04f;
    float lz = d * 0.5f - legT * 0.5f - 0.04f;

    drawBox( lx, legH * 0.5f,  lz, 0.0f, legT, legH, legT);
    drawBox( lx, legH * 0.5f, -lz, 0.0f, legT, legH, legT);
    drawBox(-lx, legH * 0.5f,  lz, 0.0f, legT, legH, legT);
    drawBox(-lx, legH * 0.5f, -lz, 0.0f, legT, legH, legT);

    setMetalMaterial(0.32f, 0.18f, 0.08f, 16.0f);
    const float barH = 0.05f;
    const float barY = legH * 0.30f;
    drawBox(0.0f, barY,  lz, 0.0f, w - 0.08f, barH, 0.03f);
    drawBox(0.0f, barY, -lz, 0.0f, w - 0.08f, barH, 0.03f);

    setMetalMaterial(0.60f, 0.36f, 0.16f, 32.0f);
    drawBox(0.0f, legH + topT * 0.5f, 0.0f, 0.0f, w, topT, d);

    glPopMatrix();
}

void drawTables(){
    // Left table, rotated 90 degrees along the wall
    drawTable(-3.6f, GROUND_Y, -1.8f, 90.0f, 1.8f, 0.8f, 0.75f);

    // Right table beside the lamp pole
    drawTable( 3.0f, GROUND_Y, -3.6f,  0.0f, 1.8f, 0.8f, 0.75f);
}

//========== Main render ==========
void display() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(60.0, 1.0, 1.0, 100.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    gluLookAt(6.0, 5.0, 8.0,
              0.0, 1.0, 0.0,
              0.0, 1.0, 0.0);

    // Light positions (must be set after camera transform)
    GLfloat moonDir[4] = { 0.3f, 1.0f, 0.5f, 0.0f };
    glLightfv(GL_LIGHT0, GL_POSITION, moonDir);
    glLightfv(GL_LIGHT1, GL_POSITION, lightPos);
    GLfloat droneLightPos[4] = { droneX, droneY - 0.18f, droneZ, 1.0f };
    glLightfv(GL_LIGHT2, GL_POSITION, droneLightPos);
    glLightf(GL_LIGHT2, GL_CONSTANT_ATTENUATION, 1.0f);
    glLightf(GL_LIGHT2, GL_LINEAR_ATTENUATION, 0.45f);
    glLightf(GL_LIGHT2, GL_QUADRATIC_ATTENUATION, 0.18f);
    if (droneLightOn) glEnable(GL_LIGHT2); else glDisable(GL_LIGHT2);

    drawGround();
    drawParkingSpot();
    drawBuildings();
    drawSteps();
    drawTables();
    drawBillboard(-4.35f, 1.2f, 90.0f);
    drawStreetLamp();

    drawShadow();                      // Shadows: after ground, before cars

    // Both cars
    for (int i = 0; i < 2; i++) {
        glPushMatrix();
            placeCar(i);
            produceCar(carLights(i));
            drawDronePod(i == 1);
        glPopMatrix();
    }

    if (parkingPhase == PHASE_LAUNCH || parkingPhase == PHASE_REVERSE ||
        parkingPhase == PHASE_RETURN) {
        glPushMatrix();
        glTranslatef(droneX, droneY, droneZ);
        drawDrone(0.3f);
        glPopMatrix();
    }

    glutSwapBuffers();
}

//========== Initialization ==========
void init() {
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_NORMALIZE);
    glClearColor(0.05f, 0.05f, 0.09f, 1.0f);
    buildShadowMatrix(shadowMat);

    glEnable(GL_LIGHTING);
    GLfloat globalAmb[] = { 0.05f, 0.05f, 0.08f, 1.0f };
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, globalAmb);

    // LIGHT0: faint cool moonlight
    glEnable(GL_LIGHT0);
    GLfloat l0a[] = { 0.06f, 0.06f, 0.10f, 1.0f };
    GLfloat l0d[] = { 0.18f, 0.20f, 0.30f, 1.0f };
    GLfloat l0s[] = { 0.10f, 0.10f, 0.15f, 1.0f };
    glLightfv(GL_LIGHT0, GL_AMBIENT,  l0a);
    glLightfv(GL_LIGHT0, GL_DIFFUSE,  l0d);
    glLightfv(GL_LIGHT0, GL_SPECULAR, l0s);

    // LIGHT1: warm street lamp (position set each frame in display)
    glEnable(GL_LIGHT1);
    GLfloat l1a[] = { 0.0f,  0.0f,  0.0f,  1.0f };
    GLfloat l1d[] = { 1.0f,  0.82f, 0.45f, 1.0f };
    GLfloat l1s[] = { 1.0f,  0.90f, 0.60f, 1.0f };
    glLightfv(GL_LIGHT1, GL_AMBIENT,  l1a);
    glLightfv(GL_LIGHT1, GL_DIFFUSE,  l1d);
    glLightfv(GL_LIGHT1, GL_SPECULAR, l1s);

    // LIGHT2: drone blue guiding light
    GLfloat l2a[] = { 0.0f, 0.02f, 0.03f, 1.0f };
    GLfloat l2d[] = { 0.18f, 0.65f, 0.85f, 1.0f };
    GLfloat l2s[] = { 0.15f, 0.65f, 0.85f, 1.0f };
    glLightfv(GL_LIGHT2, GL_AMBIENT,  l2a);
    glLightfv(GL_LIGHT2, GL_DIFFUSE,  l2d);
    glLightfv(GL_LIGHT2, GL_SPECULAR, l2s);
    glDisable(GL_LIGHT2);

    glLightf(GL_LIGHT1, GL_CONSTANT_ATTENUATION,  1.0f);
    glLightf(GL_LIGHT1, GL_LINEAR_ATTENUATION,    0.05f);
    glLightf(GL_LIGHT1, GL_QUADRATIC_ATTENUATION, 0.01f);

    lampQuad       = gluNewQuadric();
    roadTex        = loadTexture(ROAD_TEXTURE_PATH);
    billboardTex   = loadTexture(BILLBOARD_TEXTURE_PATH);
    parkingSpotTex = loadTexture(PARKING_SPOT_TEXTURE_PATH);
}

int main(int argc, char* argv[]){
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH | GLUT_STENCIL);
    glutInitWindowSize(800, 800);
    glutCreateWindow("SkyValet");

    init();

    glutDisplayFunc(display);
    glutTimerFunc(10, timer, 0);
    glutMainLoop();
    return 0;
}
