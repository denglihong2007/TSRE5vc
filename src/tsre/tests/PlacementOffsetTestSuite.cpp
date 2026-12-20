#include <tsre/tests/PlacementOffsetTestSuite.h>

#include <tsre/tests/TokenTestSupport.h>
#include <tsre/math3d/GLMatrix.h>
#include <tsre/world/Route.h>
#include <cmath>

namespace {
bool near(float a, float b, float eps = 0.0001f) {
    return std::fabs(a - b) <= eps;
}

void apply(const float *translation, const float *rotationDeg, float *p, float *q) {
    Route::applyPlacementOffset(translation, rotationDeg, p, q);
}
}

int TsreTests::runPlacementOffsetSuite(bool verbose) {
    TokenTest::Suite test{"[tests:placement-offset]", verbose};
    const float zero3[3] = {0, 0, 0};

    {
        float p[3] = {10, 20, 30};
        float q[4] = {0, 0, 0, 1};
        apply(zero3, zero3, p, q);
        test.check(near(p[0], 10) && near(p[1], 20) && near(p[2], 30), "zero offset keeps the position");
        test.check(near(q[0], 0) && near(q[1], 0) && near(q[2], 0) && near(q[3], 1), "zero offset keeps the rotation");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4] = {0, 0, 0, 1};
        const float t[3] = {1, 2, 3};
        apply(t, zero3, p, q);
        test.check(near(p[0], 1) && near(p[1], 2) && near(p[2], 3), "translation offset moves the pose");
        test.check(near(q[0], 0) && near(q[1], 0) && near(q[2], 0) && near(q[3], 1), "translation offset keeps the rotation");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4];
        Quat::fill(q);
        Quat::rotateY(q, q, float(M_PI) / 2);
        const float t[3] = {1, 0, 0};
        apply(t, zero3, p, q);
        test.check(near(p[0], 0) && near(p[1], 0) && near(p[2], -1),
                   "translation offset turns with the snapped rotation");
        test.check(near(q[1], std::sin(float(M_PI) / 4)) && near(q[3], std::cos(float(M_PI) / 4)),
                   "base rotation kept");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4] = {0, 0, 0, 1};
        const float rotY[3] = {0, 90, 0};
        apply(zero3, rotY, p, q);
        test.check(near(p[0], 0) && near(p[1], 0) && near(p[2], 0), "rotation offset keeps the position");
        test.check(near(q[1], std::sin(float(M_PI) / 4)) && near(q[3], std::cos(float(M_PI) / 4)),
                   "Y rotation offset turns the pose");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4] = {0, 0, 0, 1};
        const float rotX[3] = {90, 0, 0};
        apply(zero3, rotX, p, q);
        test.check(near(q[0], std::sin(float(M_PI) / 4)) && near(q[3], std::cos(float(M_PI) / 4)),
                   "X rotation offset turns the pose");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4] = {0, 0, 0, 1};
        const float rotZ[3] = {0, 0, 90};
        apply(zero3, rotZ, p, q);
        test.check(near(q[2], std::sin(float(M_PI) / 4)) && near(q[3], std::cos(float(M_PI) / 4)),
                   "Z rotation offset turns the pose");
    }

    {
        float p[3] = {0, 0, 0};
        float q[4];
        Quat::fill(q);
        Quat::rotateY(q, q, float(M_PI) / 2);
        const float t[3] = {1, 0, 0};
        const float rotY[3] = {0, 90, 0};
        apply(t, rotY, p, q);
        test.check(near(p[0], 0) && near(p[1], 0) && near(p[2], -1),
                   "translation offset uses the snapped rotation, not the rotation offset");
        test.check(near(q[1], 1) && near(q[3], 0),
                   "rotation offset adds to the snapped rotation");
    }

    return test.finish();
}
